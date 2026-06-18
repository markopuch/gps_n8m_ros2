#!/usr/bin/env python3
"""Simple read-only NMEA viewer for GPS data.

Run directly with Python, for example:
    python3 gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_viewer.py
    python3 gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_viewer.py --port /tmp/gps_node --autoconnect
"""

from __future__ import annotations

import argparse
import datetime as dt
from pathlib import Path
import queue
import sys
import threading
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk

import serial
from serial.tools import list_ports


if __package__ in (None, ""):
    package_root = Path(__file__).resolve().parents[2]
    if str(package_root) not in sys.path:
        sys.path.insert(0, str(package_root))

from gps_nmea_navsat_ros2.gps_lib.checksum_utils import check_nmea_checksum
from gps_nmea_navsat_ros2.gps_lib.parser import parse_nmea_sentence


MAX_LOG_LINES = 200
FIX_QUALITY_LABELS = {
    0: "No fix",
    1: "GPS fix",
    2: "DGPS / SBAS",
    4: "RTK fixed",
    5: "RTK float",
    9: "WAAS / SBAS",
}


def build_arg_parser() -> argparse.ArgumentParser:
    """Build the command line parser."""
    parser = argparse.ArgumentParser(
        description="Simple interactive GPS monitor for NMEA serial data."
    )
    parser.add_argument(
        "--port",
        default="",
        help="Initial serial port or pyserial URL to show in the UI.",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=4800,
        help="Initial baud rate to show in the UI.",
    )
    parser.add_argument(
        "--autoconnect",
        action="store_true",
        help="Connect automatically when the window opens.",
    )
    return parser


def signed_coordinate(value: float, direction: str, negative_flag: str) -> float:
    """Apply the NMEA direction flag to a coordinate value."""
    return -value if direction == negative_flag else value


def format_utc_time(utc_time: tuple[float, float]) -> str:
    """Format the parsed UTC tuple into a readable string."""
    if not utc_time:
        return "No data"

    seconds, nanoseconds = utc_time
    if isinstance(seconds, float) and seconds != seconds:
        return "Invalid"

    timestamp = dt.datetime.fromtimestamp(int(seconds), tz=dt.timezone.utc)
    if nanoseconds:
        millis = int(nanoseconds / 1_000_000)
        return f"{timestamp:%Y-%m-%d %H:%M:%S}.{millis:03d} UTC"
    return f"{timestamp:%Y-%m-%d %H:%M:%S} UTC"


class GPSViewerApp:
    """Read-only desktop viewer for NMEA GPS data."""

    def __init__(self, root: tk.Tk, initial_port: str = "", initial_baud: int = 4800):
        self.root = root
        self.root.title("GPS NMEA Viewer")
        self.root.geometry("1120x760")
        self.root.minsize(960, 680)

        self._queue: queue.Queue[tuple[str, object]] = queue.Queue()
        self._reader_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._serial: serial.SerialBase | None = None
        self._raw_line_count = 0

        self.port_var = tk.StringVar(value=initial_port)
        self.baud_var = tk.StringVar(value=str(initial_baud))
        self.connection_state_var = tk.StringVar(value="Disconnected")
        self.last_update_var = tk.StringVar(value="No data")
        self.total_sentences_var = tk.StringVar(value="0")
        self.valid_sentences_var = tk.StringVar(value="0")
        self.invalid_sentences_var = tk.StringVar(value="0")
        self.fix_status_var = tk.StringVar(value="Unknown")
        self.fix_quality_var = tk.StringVar(value="No data")
        self.satellites_var = tk.StringVar(value="No data")
        self.hdop_var = tk.StringVar(value="No data")
        self.latitude_var = tk.StringVar(value="No data")
        self.longitude_var = tk.StringVar(value="No data")
        self.altitude_var = tk.StringVar(value="No data")
        self.utc_time_var = tk.StringVar(value="No data")
        self.speed_mps_var = tk.StringVar(value="No data")
        self.speed_kmh_var = tk.StringVar(value="No data")
        self.course_var = tk.StringVar(value="No data")
        self.last_sentence_type_var = tk.StringVar(value="No data")

        self.total_sentences = 0
        self.valid_sentences = 0
        self.invalid_sentences = 0

        self._build_ui()
        self._refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._process_queue)

    def _build_ui(self):
        style = ttk.Style(self.root)
        if "clam" in style.theme_names():
            style.theme_use("clam")

        root_frame = ttk.Frame(self.root, padding=12)
        root_frame.pack(fill="both", expand=True)
        root_frame.columnconfigure(0, weight=2)
        root_frame.columnconfigure(1, weight=1)
        root_frame.rowconfigure(2, weight=1)

        title_label = ttk.Label(
            root_frame,
            text="GPS NMEA Viewer",
            font=("TkDefaultFont", 18, "bold"),
        )
        title_label.grid(row=0, column=0, columnspan=2, sticky="w")

        subtitle_label = ttk.Label(
            root_frame,
            text="Read-only monitor for NMEA GPS data over serial",
        )
        subtitle_label.grid(row=1, column=0, columnspan=2, sticky="w", pady=(0, 10))

        connection_frame = ttk.LabelFrame(root_frame, text="Connection", padding=12)
        connection_frame.grid(row=2, column=0, sticky="nsew", padx=(0, 8), pady=(0, 8))
        connection_frame.columnconfigure(1, weight=1)

        ttk.Label(connection_frame, text="Port").grid(row=0, column=0, sticky="w")
        self.port_combo = ttk.Combobox(
            connection_frame,
            textvariable=self.port_var,
            state="normal",
            width=28,
        )
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=(8, 8))

        ttk.Button(
            connection_frame,
            text="Refresh Ports",
            command=self._refresh_ports,
        ).grid(row=0, column=2, sticky="ew")

        ttk.Label(connection_frame, text="Baud").grid(row=1, column=0, sticky="w", pady=(8, 0))
        baud_combo = ttk.Combobox(
            connection_frame,
            textvariable=self.baud_var,
            values=["4800", "9600", "19200", "38400", "57600", "115200"],
            state="normal",
            width=12,
        )
        baud_combo.grid(row=1, column=1, sticky="w", padx=(8, 8), pady=(8, 0))

        button_row = ttk.Frame(connection_frame)
        button_row.grid(row=1, column=2, sticky="e", pady=(8, 0))
        self.connect_button = ttk.Button(button_row, text="Connect", command=self.connect)
        self.connect_button.pack(side="left")
        self.disconnect_button = ttk.Button(
            button_row,
            text="Disconnect",
            command=self.disconnect,
            state="disabled",
        )
        self.disconnect_button.pack(side="left", padx=(8, 0))

        status_row = ttk.Frame(connection_frame)
        status_row.grid(row=2, column=0, columnspan=3, sticky="ew", pady=(12, 0))
        status_row.columnconfigure(1, weight=1)
        self.status_badge = tk.Label(
            status_row,
            textvariable=self.connection_state_var,
            bg="#8B1E2D",
            fg="white",
            padx=10,
            pady=4,
        )
        self.status_badge.grid(row=0, column=0, sticky="w")
        ttk.Label(status_row, text="Last update").grid(row=0, column=1, sticky="e", padx=(12, 8))
        ttk.Label(status_row, textvariable=self.last_update_var).grid(row=0, column=2, sticky="w")

        info_frame = ttk.Frame(root_frame)
        info_frame.grid(row=2, column=1, sticky="nsew", pady=(0, 8))
        info_frame.columnconfigure(0, weight=1)
        info_frame.rowconfigure(0, weight=1)
        info_frame.rowconfigure(1, weight=1)

        receiver_frame = ttk.LabelFrame(info_frame, text="Receiver", padding=12)
        receiver_frame.grid(row=0, column=0, sticky="nsew", pady=(0, 8))
        self._build_value_grid(
            receiver_frame,
            [
                ("Fix status", self.fix_status_var),
                ("Fix quality", self.fix_quality_var),
                ("Satellites", self.satellites_var),
                ("HDOP", self.hdop_var),
                ("GNSS time", self.utc_time_var),
                ("Last sentence", self.last_sentence_type_var),
            ],
        )

        stream_frame = ttk.LabelFrame(info_frame, text="Stream", padding=12)
        stream_frame.grid(row=1, column=0, sticky="nsew")
        self._build_value_grid(
            stream_frame,
            [
                ("Total", self.total_sentences_var),
                ("Valid", self.valid_sentences_var),
                ("Invalid", self.invalid_sentences_var),
            ],
        )

        bottom_frame = ttk.Frame(root_frame)
        bottom_frame.grid(row=3, column=0, columnspan=2, sticky="nsew")
        bottom_frame.columnconfigure(0, weight=1)
        bottom_frame.columnconfigure(1, weight=1)
        bottom_frame.rowconfigure(1, weight=1)

        navigation_frame = ttk.LabelFrame(bottom_frame, text="Navigation", padding=12)
        navigation_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 8), pady=(0, 8))
        self._build_value_grid(
            navigation_frame,
            [
                ("Latitude", self.latitude_var),
                ("Longitude", self.longitude_var),
                ("Altitude", self.altitude_var),
                ("Speed (m/s)", self.speed_mps_var),
                ("Speed (km/h)", self.speed_kmh_var),
                ("Course", self.course_var),
            ],
        )

        raw_frame = ttk.LabelFrame(bottom_frame, text="NMEA Log", padding=12)
        raw_frame.grid(row=1, column=0, columnspan=2, sticky="nsew")
        raw_frame.columnconfigure(0, weight=1)
        raw_frame.rowconfigure(0, weight=1)

        self.log_text = scrolledtext.ScrolledText(
            raw_frame,
            wrap="none",
            height=18,
            font=("Courier New", 10),
            state="disabled",
        )
        self.log_text.grid(row=0, column=0, sticky="nsew")

        clear_button = ttk.Button(raw_frame, text="Clear Log", command=self._clear_log)
        clear_button.grid(row=1, column=0, sticky="e", pady=(8, 0))

    def _build_value_grid(self, parent: ttk.LabelFrame, items: list[tuple[str, tk.StringVar]]):
        parent.columnconfigure(1, weight=1)
        for row, (label, variable) in enumerate(items):
            ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=2)
            ttk.Label(parent, textvariable=variable).grid(
                row=row,
                column=1,
                sticky="e",
                padx=(12, 0),
                pady=2,
            )

    def _refresh_ports(self):
        ports = sorted({port.device for port in list_ports.comports()})
        current = self.port_var.get().strip()
        if current and current not in ports:
            ports.insert(0, current)
        self.port_combo["values"] = ports

    def connect(self):
        if self._serial is not None:
            return

        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("Missing port", "Enter a serial port or pyserial URL.")
            return

        try:
            baud = int(self.baud_var.get().strip())
        except ValueError:
            messagebox.showwarning("Invalid baud", "Baud rate must be an integer.")
            return

        try:
            self._serial = serial.serial_for_url(port, baudrate=baud, timeout=0.5)
        except serial.SerialException as exc:
            messagebox.showerror("Connection error", f"Could not open {port}:\n{exc}")
            return

        self._stop_event.clear()
        self._reader_thread = threading.Thread(
            target=self._reader_loop,
            name="gps-viewer-reader",
            daemon=True,
        )
        self._reader_thread.start()
        self._set_connection_state(f"Connected to {port}", connected=True)
        self.connect_button.configure(state="disabled")
        self.disconnect_button.configure(state="normal")
        self._append_log_line(f"# Connected to {port} at {baud} baud")

    def disconnect(self):
        self._stop_event.set()
        serial_obj = self._serial
        self._serial = None

        if serial_obj is not None:
            try:
                serial_obj.close()
            except serial.SerialException:
                pass

        self._set_connection_state("Disconnected", connected=False)
        self.connect_button.configure(state="normal")
        self.disconnect_button.configure(state="disabled")
        self._append_log_line("# Disconnected")

    def _reader_loop(self):
        while not self._stop_event.is_set():
            serial_obj = self._serial
            if serial_obj is None:
                return

            try:
                raw_sentence = serial_obj.readline()
            except serial.SerialException as exc:
                self._queue.put(("error", f"Serial read failed: {exc}"))
                self._queue.put(("disconnect", None))
                return

            if not raw_sentence:
                continue

            sentence = raw_sentence.decode("ascii", errors="ignore").strip()
            if sentence:
                self._queue.put(("sentence", sentence))

    def _process_queue(self):
        while True:
            try:
                event_name, payload = self._queue.get_nowait()
            except queue.Empty:
                break

            if event_name == "sentence":
                self._handle_sentence(str(payload))
            elif event_name == "error":
                self._append_log_line(f"# ERROR: {payload}")
            elif event_name == "disconnect":
                self.disconnect()

        self.root.after(100, self._process_queue)

    def _handle_sentence(self, sentence: str):
        self.total_sentences += 1
        self.total_sentences_var.set(str(self.total_sentences))
        self.last_update_var.set(dt.datetime.now().strftime("%H:%M:%S"))
        self._append_log_line(sentence)

        checksum_valid = check_nmea_checksum(sentence)
        if not checksum_valid:
            self.invalid_sentences += 1
            self.invalid_sentences_var.set(str(self.invalid_sentences))
            self.last_sentence_type_var.set("Invalid checksum")
            return

        parsed = parse_nmea_sentence(sentence)
        if not parsed:
            self.invalid_sentences += 1
            self.invalid_sentences_var.set(str(self.invalid_sentences))
            self.last_sentence_type_var.set("Unsupported / invalid")
            return

        self.valid_sentences += 1
        self.valid_sentences_var.set(str(self.valid_sentences))

        sentence_type = next(iter(parsed.keys()))
        self.last_sentence_type_var.set(sentence_type)
        data = parsed[sentence_type]

        if sentence_type == "GGA":
            latitude = signed_coordinate(data["latitude"], data["latitude_direction"], "S")
            longitude = signed_coordinate(data["longitude"], data["longitude_direction"], "W")
            altitude = data["altitude"] + data["mean_sea_level"]

            self.latitude_var.set(f"{latitude:.6f} deg")
            self.longitude_var.set(f"{longitude:.6f} deg")
            self.altitude_var.set(f"{altitude:.2f} m")
            self.satellites_var.set(str(data["num_satellites"]))
            self.hdop_var.set(f"{data['hdop']:.2f}")
            self.utc_time_var.set(format_utc_time(data["utc_time"]))
            self.fix_quality_var.set(FIX_QUALITY_LABELS.get(data["fix_type"], f"Code {data['fix_type']}"))
            self.fix_status_var.set("Valid" if data["fix_type"] > 0 else "No fix")

        elif sentence_type == "RMC":
            latitude = signed_coordinate(data["latitude"], data["latitude_direction"], "S")
            longitude = signed_coordinate(data["longitude"], data["longitude_direction"], "W")

            self.latitude_var.set(f"{latitude:.6f} deg")
            self.longitude_var.set(f"{longitude:.6f} deg")
            self.speed_mps_var.set(f"{data['speed']:.3f}")
            self.speed_kmh_var.set(f"{data['speed'] * 3.6:.3f}")
            self.course_var.set(f"{data['true_course']:.2f} deg")
            self.utc_time_var.set(format_utc_time(data["utc_time"]))
            self.fix_status_var.set("Active" if data["fix_valid"] else "Void")
            self.fix_quality_var.set("RMC mode")

        elif sentence_type == "VTG":
            self.speed_mps_var.set(f"{data['speed']:.3f}")
            self.speed_kmh_var.set(f"{data['speed'] * 3.6:.3f}")
            self.course_var.set(f"{data['true_course']:.2f} deg")

    def _append_log_line(self, line: str):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", line + "\n")
        self._raw_line_count += 1

        while self._raw_line_count > MAX_LOG_LINES:
            self.log_text.delete("1.0", "2.0")
            self._raw_line_count -= 1

        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _clear_log(self):
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")
        self._raw_line_count = 0

    def _set_connection_state(self, label: str, connected: bool):
        self.connection_state_var.set(label)
        self.status_badge.configure(bg="#216E39" if connected else "#8B1E2D")

    def _on_close(self):
        self.disconnect()
        self.root.destroy()


def main(args=None):
    """Run the interactive GPS viewer."""
    parser = build_arg_parser()
    options = parser.parse_args(args=args)

    root = tk.Tk()
    app = GPSViewerApp(root, initial_port=options.port, initial_baud=options.baud)
    if options.autoconnect:
        root.after(150, app.connect)
    root.mainloop()


if __name__ == "__main__":
    main()
