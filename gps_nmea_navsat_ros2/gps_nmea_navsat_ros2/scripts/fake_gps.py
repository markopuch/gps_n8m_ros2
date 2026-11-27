#!/usr/bin/env python3
"""Emit fake NMEA sentences for local testing without a real GPS.

Run directly with Python, for example:
    python3 gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/fake_gps.py --count 5

Default position:
    Jiron Medrano Silva 165, Barranco 15063, Lima, Peru
"""

from __future__ import annotations

import argparse
import datetime as dt
import math
import os
import sys
import time

import serial


EARTH_RADIUS_METERS = 6378137.0
KNOTS_TO_MPS = 0.514444444444


def build_arg_parser() -> argparse.ArgumentParser:
    """Create the CLI parser for the fake GPS utility."""
    parser = argparse.ArgumentParser(
        description="Generate fake NMEA GPS data and write it to stdout or a serial port."
    )
    output_group = parser.add_mutually_exclusive_group()
    output_group.add_argument(
        "--port",
        default="",
        help=(
            "Existing serial port or pyserial URL to write to (for example one end of a "
            "socat pair that is still running). If omitted, writes to stdout."
        ),
    )
    output_group.add_argument(
        "--virtual",
        default="",
        metavar="PATH",
        help=(
            "Create a virtual serial port and expose it at PATH (no socat needed). "
            "Open PATH from gps_viewer.py, gps_map_viewer.py or nmea_serial_node."
        ),
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=4800,
        help="Baud rate for the serial device.",
    )
    parser.add_argument(
        "--rate-hz",
        type=float,
        default=1.0,
        help="How many update cycles to publish per second.",
    )
    parser.add_argument(
        "--count",
        type=int,
        default=0,
        help="Number of update cycles to emit. Use 0 to run forever.",
    )
    parser.add_argument(
        "--use-rmc",
        action="store_true",
        help="Publish RMC sentences instead of the default GGA + VTG pair.",
    )
    parser.add_argument(
        "--lat",
        type=float,
        default=-12.1351351,
        help="Initial latitude in decimal degrees. Default: Jiron Medrano Silva 165, Barranco.",
    )
    parser.add_argument(
        "--lon",
        type=float,
        default=-77.0221296,
        help="Initial longitude in decimal degrees. Default: Jiron Medrano Silva 165, Barranco.",
    )
    parser.add_argument(
        "--altitude",
        type=float,
        default=120.0,
        help="Altitude in meters above the ellipsoid for GGA output.",
    )
    parser.add_argument(
        "--speed-knots",
        type=float,
        default=3.5,
        help="Ground speed in knots.",
    )
    parser.add_argument(
        "--course-deg",
        type=float,
        default=45.0,
        help="True course in degrees.",
    )
    parser.add_argument(
        "--hdop",
        type=float,
        default=0.9,
        help="HDOP value for GGA output.",
    )
    parser.add_argument(
        "--num-sats",
        type=int,
        default=10,
        help="Number of satellites reported in GGA output.",
    )
    parser.add_argument(
        "--fix-quality",
        type=int,
        default=1,
        help="GGA fix quality: 0 no fix, 1 GPS fix, 2 DGPS, 4/5 RTK, 9 WAAS.",
    )
    parser.add_argument(
        "--geoid-separation",
        type=float,
        default=0.0,
        help="Geoid separation in meters for GGA output.",
    )
    return parser


def compute_nmea_checksum(payload: str) -> str:
    """Compute the NMEA XOR checksum for the provided payload."""
    checksum = 0
    for char in payload:
        checksum ^= ord(char)
    return f"{checksum:02X}"


def wrap_sentence(payload: str) -> str:
    """Wrap an NMEA payload with '$', checksum, and CRLF."""
    return f"${payload}*{compute_nmea_checksum(payload)}\r\n"


def decimal_to_nmea_lat(latitude: float) -> tuple[str, str]:
    """Convert decimal latitude to NMEA DDMM.MMM format."""
    direction = "N" if latitude >= 0.0 else "S"
    latitude = abs(latitude)
    degrees = int(latitude)
    minutes = (latitude - degrees) * 60.0
    return (f"{degrees:02d}{minutes:06.3f}", direction)


def decimal_to_nmea_lon(longitude: float) -> tuple[str, str]:
    """Convert decimal longitude to NMEA DDDMM.MMM format."""
    direction = "E" if longitude >= 0.0 else "W"
    longitude = abs(longitude)
    degrees = int(longitude)
    minutes = (longitude - degrees) * 60.0
    return (f"{degrees:03d}{minutes:06.3f}", direction)


def build_gga(
    timestamp: dt.datetime,
    latitude: float,
    longitude: float,
    altitude: float,
    fix_quality: int,
    num_sats: int,
    hdop: float,
    geoid_separation: float,
) -> str:
    """Build a GGA sentence."""
    lat_value, lat_dir = decimal_to_nmea_lat(latitude)
    lon_value, lon_dir = decimal_to_nmea_lon(longitude)
    time_str = timestamp.strftime("%H%M%S")
    payload = (
        f"GPGGA,{time_str},{lat_value},{lat_dir},{lon_value},{lon_dir},"
        f"{fix_quality:d},{num_sats:02d},{hdop:.1f},{altitude:.1f},M,"
        f"{geoid_separation:.1f},M,,"
    )
    return wrap_sentence(payload)


def build_vtg(speed_knots: float, course_deg: float) -> str:
    """Build a VTG sentence."""
    speed_kmh = speed_knots * 1.852
    payload = (
        f"GPVTG,{course_deg:.1f},T,,M,{speed_knots:.1f},N,{speed_kmh:.1f},K"
    )
    return wrap_sentence(payload)


def build_rmc(
    timestamp: dt.datetime,
    latitude: float,
    longitude: float,
    speed_knots: float,
    course_deg: float,
) -> str:
    """Build an RMC sentence."""
    lat_value, lat_dir = decimal_to_nmea_lat(latitude)
    lon_value, lon_dir = decimal_to_nmea_lon(longitude)
    time_str = timestamp.strftime("%H%M%S")
    date_str = timestamp.strftime("%d%m%y")
    payload = (
        f"GPRMC,{time_str},A,{lat_value},{lat_dir},{lon_value},{lon_dir},"
        f"{speed_knots:.1f},{course_deg:.1f},{date_str},,,A"
    )
    return wrap_sentence(payload)


def advance_position(
    latitude: float,
    longitude: float,
    speed_knots: float,
    course_deg: float,
    delta_seconds: float,
) -> tuple[float, float]:
    """Advance a latitude/longitude pair using a simple local-earth approximation."""
    distance = speed_knots * KNOTS_TO_MPS * delta_seconds
    if distance <= 0.0:
        return (latitude, longitude)

    course_radians = math.radians(course_deg)
    north_meters = distance * math.cos(course_radians)
    east_meters = distance * math.sin(course_radians)

    delta_lat = north_meters / EARTH_RADIUS_METERS
    cos_lat = math.cos(math.radians(latitude))
    if abs(cos_lat) < 1e-9:
        delta_lon = 0.0
    else:
        delta_lon = east_meters / (EARTH_RADIUS_METERS * cos_lat)

    return (
        latitude + math.degrees(delta_lat),
        longitude + math.degrees(delta_lon),
    )


class VirtualSerialPort:
    """Pseudo-terminal whose reader end is exposed through a symlink, like socat."""

    def __init__(self, link_path: str) -> None:
        import pty
        import tty

        self.link_path = os.path.abspath(link_path)
        if os.path.exists(self.link_path) and not os.path.islink(self.link_path):
            raise SystemExit(
                f"{self.link_path} already exists and is not a symlink; choose another path."
            )

        self._master_fd, self._slave_fd = pty.openpty()
        # Raw mode without echo, equivalent to socat's "pty,raw,echo=0".
        tty.setraw(self._slave_fd)
        os.set_blocking(self._master_fd, False)
        self.device = os.ttyname(self._slave_fd)

        # Replace a stale link left behind by a previous run.
        if os.path.islink(self.link_path):
            os.unlink(self.link_path)
        os.symlink(self.device, self.link_path)

    def discard_unread(self) -> None:
        """Drop data nobody has read yet so a newly connected reader gets fresh fixes."""
        import termios

        termios.tcflush(self._slave_fd, termios.TCIFLUSH)

    def write(self, data: bytes) -> None:
        """Write data for the reader; drop it if the pseudo-terminal buffer is full."""
        try:
            os.write(self._master_fd, data)
        except BlockingIOError:
            pass

    def flush(self) -> None:
        """Match the serial API; os.write is unbuffered."""

    def close(self) -> None:
        """Remove the symlink and release the pseudo-terminal."""
        try:
            if os.path.islink(self.link_path) and os.readlink(self.link_path) == self.device:
                os.unlink(self.link_path)
        finally:
            os.close(self._master_fd)
            os.close(self._slave_fd)


def open_output(port: str, baud: int, virtual_path: str = ""):
    """Open the output stream for generated NMEA data."""
    if virtual_path:
        output = VirtualSerialPort(virtual_path)
        print(
            f"Virtual serial port ready at {output.link_path} -> {output.device}. "
            "Leave this running and open that path from the viewer or the ROS node.",
            file=sys.stderr,
        )
        return output
    if not port:
        return sys.stdout
    try:
        return serial.serial_for_url(port, baudrate=baud, timeout=1.0)
    except serial.SerialException as exc:
        raise SystemExit(
            f"Could not open {port}: {exc.strerror or exc}\n"
            "If this is a socat virtual port, socat must keep running in another "
            "terminal (see README), or use --virtual PATH so this script creates the "
            "port itself."
        ) from exc


def write_sentence(output, sentence: str):
    """Write one sentence to either stdout or a serial device."""
    if output is sys.stdout:
        output.write(sentence)
        output.flush()
        return

    output.write(sentence.encode("ascii"))
    output.flush()


def main(args=None):
    """Run the fake GPS sentence generator."""
    parser = build_arg_parser()
    options = parser.parse_args(args=args)

    if options.rate_hz <= 0.0:
        parser.error("--rate-hz must be greater than zero")
    if options.count < 0:
        parser.error("--count must be zero or a positive integer")

    output = open_output(options.port, options.baud, options.virtual)
    latitude = options.lat
    longitude = options.lon
    cycle = 0
    sleep_seconds = 1.0 / options.rate_hz

    try:
        while options.count == 0 or cycle < options.count:
            if isinstance(output, VirtualSerialPort):
                output.discard_unread()
            now = dt.datetime.now(dt.timezone.utc)
            if options.use_rmc:
                sentences = [
                    build_rmc(
                        now,
                        latitude,
                        longitude,
                        options.speed_knots,
                        options.course_deg,
                    )
                ]
            else:
                sentences = [
                    build_gga(
                        now,
                        latitude,
                        longitude,
                        options.altitude,
                        options.fix_quality,
                        options.num_sats,
                        options.hdop,
                        options.geoid_separation,
                    ),
                    build_vtg(options.speed_knots, options.course_deg),
                ]

            for sentence in sentences:
                write_sentence(output, sentence)

            cycle += 1
            latitude, longitude = advance_position(
                latitude,
                longitude,
                options.speed_knots,
                options.course_deg,
                sleep_seconds,
            )

            if options.count == 0 or cycle < options.count:
                time.sleep(sleep_seconds)
    except KeyboardInterrupt:
        return
    finally:
        if output is not sys.stdout:
            output.close()


if __name__ == "__main__":
    main()
