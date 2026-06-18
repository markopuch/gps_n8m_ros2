"""Core logic for converting NMEA sentences into ROS 2 messages."""

from dataclasses import dataclass
import math
from typing import Optional

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus, TimeReference

from .checksum_utils import check_nmea_checksum
from .parser import parse_nmea_sentence


@dataclass
class DriverOutputs:
    """Messages produced from a single NMEA sentence."""

    fix: Optional[NavSatFix] = None
    vel: Optional[TwistStamped] = None
    time_reference: Optional[TimeReference] = None


class NMEADriverCore:
    """Stateful converter from NMEA sentences to ROS 2 messages."""

    def __init__(self, frame_id: str, time_ref_source: str = "", use_rmc: bool = False):
        self.frame_id = frame_id
        self.time_ref_source = time_ref_source or frame_id
        self.use_rmc = use_rmc
        self._has_valid_fix = False

    def process_sentence(self, nmea_sentence: str, stamp: Time) -> DriverOutputs:
        """Process one NMEA sentence and return the messages to publish."""
        if not check_nmea_checksum(nmea_sentence):
            return DriverOutputs()

        parsed_sentence = parse_nmea_sentence(nmea_sentence)
        if not parsed_sentence:
            return DriverOutputs()

        if not self.use_rmc and "GGA" in parsed_sentence:
            return self._handle_gga(parsed_sentence["GGA"], stamp)

        if not self.use_rmc and "VTG" in parsed_sentence:
            return self._handle_vtg(parsed_sentence["VTG"], stamp)

        if "RMC" in parsed_sentence:
            return self._handle_rmc(parsed_sentence["RMC"], stamp)

        return DriverOutputs()

    def _handle_gga(self, data: dict, stamp: Time) -> DriverOutputs:
        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = self.frame_id

        gps_quality = data["fix_type"]
        fix.status.status = self._quality_to_status(gps_quality)
        fix.status.service = NavSatStatus.SERVICE_GPS
        self._has_valid_fix = gps_quality > 0

        fix.latitude = self._signed_coordinate(
            data["latitude"], data["latitude_direction"], negative_flag="S"
        )
        fix.longitude = self._signed_coordinate(
            data["longitude"], data["longitude_direction"], negative_flag="W"
        )

        hdop = data["hdop"]
        fix.position_covariance[0] = hdop ** 2
        fix.position_covariance[4] = hdop ** 2
        fix.position_covariance[8] = (2.0 * hdop) ** 2
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED

        fix.altitude = data["altitude"] + data["mean_sea_level"]

        outputs = DriverOutputs(fix=fix)
        outputs.time_reference = self._build_time_reference(data["utc_time"], stamp)
        return outputs

    def _handle_vtg(self, data: dict, stamp: Time) -> DriverOutputs:
        if not self._has_valid_fix:
            return DriverOutputs()

        vel = TwistStamped()
        vel.header.stamp = stamp
        vel.header.frame_id = self.frame_id

        true_course_radians = math.radians(data["true_course"])
        vel.twist.linear.x = data["speed"] * math.sin(true_course_radians)
        vel.twist.linear.y = data["speed"] * math.cos(true_course_radians)
        return DriverOutputs(vel=vel)

    def _handle_rmc(self, data: dict, stamp: Time) -> DriverOutputs:
        outputs = DriverOutputs()
        outputs.time_reference = self._build_time_reference(data["utc_time"], stamp)

        if self.use_rmc:
            fix = NavSatFix()
            fix.header.stamp = stamp
            fix.header.frame_id = self.frame_id
            fix.status.status = (
                NavSatStatus.STATUS_FIX if data["fix_valid"] else NavSatStatus.STATUS_NO_FIX
            )
            fix.status.service = NavSatStatus.SERVICE_GPS
            fix.latitude = self._signed_coordinate(
                data["latitude"], data["latitude_direction"], negative_flag="S"
            )
            fix.longitude = self._signed_coordinate(
                data["longitude"], data["longitude_direction"], negative_flag="W"
            )
            fix.altitude = float("nan")
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            outputs.fix = fix
            self._has_valid_fix = data["fix_valid"]

        if data["fix_valid"]:
            vel = TwistStamped()
            vel.header.stamp = stamp
            vel.header.frame_id = self.frame_id
            true_course_radians = math.radians(data["true_course"])
            vel.twist.linear.x = data["speed"] * math.sin(true_course_radians)
            vel.twist.linear.y = data["speed"] * math.cos(true_course_radians)
            outputs.vel = vel

        return outputs

    def _build_time_reference(self, utc_time: tuple, stamp: Time) -> Optional[TimeReference]:
        if not utc_time or math.isnan(utc_time[0]):
            return None

        time_reference = TimeReference()
        time_reference.header.stamp = stamp
        time_reference.header.frame_id = self.frame_id
        time_reference.time_ref = self._utc_tuple_to_time(utc_time)
        time_reference.source = self.time_ref_source
        return time_reference

    @staticmethod
    def _utc_tuple_to_time(utc_time: tuple) -> Time:
        return Time(sec=int(utc_time[0]), nanosec=int(utc_time[1]))

    @staticmethod
    def _signed_coordinate(value: float, direction: str, negative_flag: str) -> float:
        return -value if direction == negative_flag else value

    @staticmethod
    def _quality_to_status(gps_quality: int) -> int:
        if gps_quality == 0:
            return NavSatStatus.STATUS_NO_FIX
        if gps_quality == 1:
            return NavSatStatus.STATUS_FIX
        if gps_quality == 2 or gps_quality == 9:
            return NavSatStatus.STATUS_SBAS_FIX
        if gps_quality in (4, 5):
            return NavSatStatus.STATUS_GBAS_FIX
        return NavSatStatus.STATUS_NO_FIX
