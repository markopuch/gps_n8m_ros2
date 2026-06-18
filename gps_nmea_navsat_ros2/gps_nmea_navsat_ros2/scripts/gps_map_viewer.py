#!/usr/bin/env python3
"""Interactive read-only GPS viewer with a live OSM map panel.

Run directly with Python, for example:
    python3 gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_map_viewer.py
    python3 gps_nmea_navsat_ros2/gps_nmea_navsat_ros2/scripts/gps_map_viewer.py --port /tmp/gps_node --autoconnect
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import datetime as dt
import math
from pathlib import Path
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk

from PIL import Image, ImageDraw, ImageFont, ImageOps, ImageTk
import requests
import serial
from serial.tools import list_ports


if __package__ in (None, ""):
    package_root = Path(__file__).resolve().parents[2]
    if str(package_root) not in sys.path:
        sys.path.insert(0, str(package_root))

from gps_nmea_navsat_ros2.gps_lib.checksum_utils import check_nmea_checksum
from gps_nmea_navsat_ros2.gps_lib.parser import parse_nmea_sentence


TILE_SIZE = 256
TILE_GRID_SIZE = 3
MAX_LOG_LINES = 200
CACHE_TTL_SECONDS = 7 * 24 * 60 * 60
MAP_USER_AGENT = "gps_nmea_navsat_ros2-gps_map_viewer/1.0"
FIX_QUALITY_LABELS = {
    0: "No fix",
    1: "GPS fix",
    2: "DGPS / SBAS",
    4: "RTK fixed",
    5: "RTK float",
    9: "WAAS / SBAS",
}

try:
    RESAMPLING_LANCZOS = Image.Resampling.LANCZOS
except AttributeError:  # Pillow < 9.1
    RESAMPLING_LANCZOS = Image.LANCZOS


@dataclass(frozen=True)
class MapRequest:
    """Coordinates and settings for one map refresh."""

    latitude: float
    longitude: float
    zoom: int


@dataclass
class MapRenderResult:
    """Result of rendering or refreshing the map image."""

    image: Image.Image
    status: str
    latitude: float
    longitude: float
    center_tile: tuple[int, int]


def build_arg_parser() -> argparse.ArgumentParser:
    """Build the command line parser."""
    parser = argparse.ArgumentParser(
        description="Interactive read-only GPS monitor with a live OSM map."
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
    parser.add_argument(
        "--zoom",
        type=int,
        default=18,
        help="OSM zoom level for the map panel.",
    )
    parser.add_argument(
        "--refresh-seconds",
        type=float,
        default=2.0,
        help="Minimum delay between map refreshes when the position stays in the same tile.",
    )
    parser.add_argument(
        "--min-move-meters",
        type=float,
        default=5.0,
        help="Minimum movement required before refreshing the map in the same tile.",
    )
    parser.add_argument(
        "--tile-cache-dir",
        default="",
        help="Optional directory for cached OSM tiles.",
    )
    return parser


def default_tile_cache_dir() -> Path:
    """Return the default tile cache directory."""
    return Path.home() / ".cache" / "gps_nmea_navsat_ros2" / "osm_tiles"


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


def clamp_latitude(latitude: float) -> float:
    """Clamp latitude to the valid Web Mercator range."""
    return max(min(latitude, 85.05112878), -85.05112878)


def latlon_to_world_pixels(latitude: float, longitude: float, zoom: int) -> tuple[float, float]:
    """Convert latitude and longitude to world pixel coordinates at a zoom level."""
    latitude = clamp_latitude(latitude)
    longitude = ((longitude + 180.0) % 360.0) - 180.0
    scale = TILE_SIZE * (2 ** zoom)

    x = (longitude + 180.0) / 360.0 * scale
    lat_radians = math.radians(latitude)
    mercator = math.log(math.tan(math.pi / 4.0 + lat_radians / 2.0))
    y = (1.0 - mercator / math.pi) / 2.0 * scale
    return (x, y)


def center_tile_for_point(latitude: float, longitude: float, zoom: int) -> tuple[int, int]:
    """Return the center tile indices for a position."""
    world_x, world_y = latlon_to_world_pixels(latitude, longitude, zoom)
    return (int(world_x // TILE_SIZE), int(world_y // TILE_SIZE))


def haversine_meters(
    latitude_a: float,
    longitude_a: float,
    latitude_b: float,
    longitude_b: float,
) -> float:
    """Compute the great-circle distance between two positions."""
    earth_radius = 6371000.0
    lat1 = math.radians(latitude_a)
    lat2 = math.radians(latitude_b)
    delta_lat = lat2 - lat1
    delta_lon = math.radians(longitude_b - longitude_a)

    hav = (
        math.sin(delta_lat / 2.0) ** 2
        + math.cos(lat1) * math.cos(lat2) * math.sin(delta_lon / 2.0) ** 2
    )
    return 2.0 * earth_radius * math.asin(math.sqrt(hav))


def tile_cache_path(cache_dir: Path, zoom: int, tile_x: int, tile_y: int) -> Path:
    """Return the path for a cached OSM tile."""
    return cache_dir / str(zoom) / str(tile_x) / f"{tile_y}.png"


def create_placeholder_map(width: int, height: int, title: str, subtitle: str) -> Image.Image:
    """Create a simple placeholder image for the map panel."""
    image = Image.new("RGB", (max(width, 64), max(height, 64)), "#E9EEF4")
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default()

    draw.rectangle((0, 0, image.width - 1, image.height - 1), outline="#9CAABD", width=2)
    title_box = text_bbox(draw, title, font)
    subtitle_box = text_bbox(draw, subtitle, font)

    title_x = (image.width - (title_box[2] - title_box[0])) / 2.0
    subtitle_x = (image.width - (subtitle_box[2] - subtitle_box[0])) / 2.0
    center_y = image.height / 2.0

    draw.text((title_x, center_y - 20), title, fill="#1F2D3D", font=font)
    draw.text((subtitle_x, center_y + 4), subtitle, fill="#45556B", font=font)
    return image


def draw_marker(image: Image.Image, pixel_x: float, pixel_y: float):
    """Draw a location marker on a map image."""
    draw = ImageDraw.Draw(image)
    radius = 9
    draw.ellipse(
        (
            pixel_x - radius,
            pixel_y - radius,
            pixel_x + radius,
            pixel_y + radius,
        ),
        fill="#D62828",
        outline="white",
        width=3,
    )
    draw.ellipse(
        (
            pixel_x - 3,
            pixel_y - 3,
            pixel_x + 3,
            pixel_y + 3,
        ),
        fill="white",
    )


def draw_map_overlay(image: Image.Image, latitude: float, longitude: float):
    """Draw coordinates and attribution on top of the map image."""
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default()

    info_text = f"{latitude:.6f}, {longitude:.6f}"
    attribution_text = "© OpenStreetMap contributors"

    info_box = text_bbox(draw, info_text, font)
    attrib_box = text_bbox(draw, attribution_text, font)

    info_width = info_box[2] - info_box[0]
    info_height = info_box[3] - info_box[1]
    attrib_width = attrib_box[2] - attrib_box[0]
    attrib_height = attrib_box[3] - attrib_box[1]

    draw.rounded_rectangle(
        (10, 10, 26 + info_width, 22 + info_height),
        radius=8,
        fill=(20, 30, 40),
    )
    draw.text((18, 16), info_text, fill="white", font=font)

    right = image.width - 10
    bottom = image.height - 10
    draw.rounded_rectangle(
        (
            right - attrib_width - 18,
            bottom - attrib_height - 12,
            right,
            bottom,
        ),
        radius=8,
        fill=(20, 30, 40),
    )
    draw.text(
        (right - attrib_width - 9, bottom - attrib_height - 6),
        attribution_text,
        fill="white",
        font=font,
    )


def text_bbox(draw: ImageDraw.ImageDraw, text: str, font: ImageFont.ImageFont) -> tuple[int, int, int, int]:
    """Measure text for Pillow versions that lack full textbbox support."""
    try:
        return draw.textbbox((0, 0), text, font=font)
    except ValueError:
        width, height = draw.textsize(text, font=font)
        return (0, 0, width, height)


class GPSMapViewerApp:
    """Read-only desktop viewer for NMEA GPS data with an OSM map."""

    def __init__(
        self,
        root: tk.Tk,
        initial_port: str = "",
        initial_baud: int = 4800,
        zoom: int = 18,
        refresh_seconds: float = 2.0,
        min_move_meters: float = 5.0,
        tile_cache_dir: Path | None = None,
    ):
        self.root = root
        self.root.title("GPS NMEA Map Viewer")
        self.root.geometry("1360x860")
        self.root.minsize(1120, 760)

        self.zoom = max(1, min(zoom, 19))
        self.refresh_seconds = max(refresh_seconds, 0.25)
        self.min_move_meters = max(min_move_meters, 0.0)
        self.tile_cache_dir = tile_cache_dir or default_tile_cache_dir()
        self.tile_cache_dir.mkdir(parents=True, exist_ok=True)

        self._queue: queue.Queue[tuple[str, object]] = queue.Queue()
        self._reader_thread: threading.Thread | None = None
        self._map_thread: threading.Thread | None = None
        self._map_lock = threading.Lock()
        self._pending_map_request: MapRequest | None = None
        self._serial: serial.SerialBase | None = None
        self._stop_event = threading.Event()
        self._http = requests.Session()
        self._http.headers.update({"User-Agent": MAP_USER_AGENT})

        self._raw_line_count = 0
        self._map_photo: ImageTk.PhotoImage | None = None
        self._map_base_image: Image.Image | None = None
        self._last_map_position: tuple[float, float] | None = None
        self._last_map_request_at = 0.0
        self._last_map_center_tile: tuple[int, int] | None = None

        self.port_var = tk.StringVar(value=initial_port)
        self.baud_var = tk.StringVar(value=str(initial_baud))
        self.connection_state_var = tk.StringVar(value="Disconnected")
        self.map_status_var = tk.StringVar(value="Waiting for fix")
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
        self._set_placeholder_map("Waiting for fix", "Connect and wait for a valid GPS position")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._process_queue)

    def _build_ui(self):
        style = ttk.Style(self.root)
        if "clam" in style.theme_names():
            style.theme_use("clam")

        root_frame = ttk.Frame(self.root, padding=12)
        root_frame.pack(fill="both", expand=True)
        root_frame.columnconfigure(0, weight=3)
        root_frame.columnconfigure(1, weight=2)
        root_frame.rowconfigure(3, weight=1)
        root_frame.rowconfigure(4, weight=1)

        ttk.Label(
            root_frame,
            text="GPS NMEA Map Viewer",
            font=("TkDefaultFont", 18, "bold"),
        ).grid(row=0, column=0, columnspan=2, sticky="w")

        ttk.Label(
            root_frame,
            text="Read-only monitor with a live OpenStreetMap view",
        ).grid(row=1, column=0, columnspan=2, sticky="w", pady=(0, 10))

        connection_frame = ttk.LabelFrame(root_frame, text="Connection", padding=12)
        connection_frame.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(0, 8))
        connection_frame.columnconfigure(1, weight=1)

        ttk.Label(connection_frame, text="Port").grid(row=0, column=0, sticky="w")
        self.port_combo = ttk.Combobox(
            connection_frame,
            textvariable=self.port_var,
            state="normal",
            width=34,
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
        status_row.columnconfigure(2, weight=1)
        self.status_badge = tk.Label(
            status_row,
            textvariable=self.connection_state_var,
            bg="#8B1E2D",
            fg="white",
            padx=10,
            pady=4,
        )
        self.status_badge.grid(row=0, column=0, sticky="w")
        ttk.Label(status_row, text="Last update").grid(row=0, column=1, sticky="w", padx=(12, 8))
        ttk.Label(status_row, textvariable=self.last_update_var).grid(row=0, column=2, sticky="w")
        ttk.Label(status_row, text="Map").grid(row=0, column=3, sticky="e", padx=(12, 8))
        ttk.Label(status_row, textvariable=self.map_status_var).grid(row=0, column=4, sticky="w")

        map_frame = ttk.LabelFrame(root_frame, text="Map", padding=12)
        map_frame.grid(row=3, column=0, rowspan=2, sticky="nsew", padx=(0, 8), pady=(0, 8))
        map_frame.columnconfigure(0, weight=1)
        map_frame.rowconfigure(0, weight=1)

        self.map_canvas = tk.Canvas(map_frame, background="#DDE6EF", highlightthickness=0)
        self.map_canvas.grid(row=0, column=0, sticky="nsew")
        self.map_canvas.bind("<Configure>", self._on_map_canvas_resize)

        info_container = ttk.Frame(root_frame)
        info_container.grid(row=3, column=1, sticky="nsew", pady=(0, 8))
        info_container.columnconfigure(0, weight=1)
        info_container.rowconfigure(0, weight=1)

        self.info_canvas = tk.Canvas(info_container, highlightthickness=0)
        self.info_canvas.grid(row=0, column=0, sticky="nsew")

        info_scrollbar = ttk.Scrollbar(
            info_container,
            orient="vertical",
            command=self.info_canvas.yview,
        )
        info_scrollbar.grid(row=0, column=1, sticky="ns")
        self.info_canvas.configure(yscrollcommand=info_scrollbar.set)

        info_frame = ttk.Frame(self.info_canvas)
        info_frame.columnconfigure(0, weight=1)
        self._info_window = self.info_canvas.create_window(
            (0, 0),
            window=info_frame,
            anchor="nw",
        )
        self.info_canvas.bind("<Configure>", self._on_info_canvas_configure)
        info_frame.bind("<Configure>", self._on_info_content_configure)
        self.info_canvas.bind("<Enter>", self._bind_info_mousewheel)
        self.info_canvas.bind("<Leave>", self._unbind_info_mousewheel)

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
        stream_frame.grid(row=1, column=0, sticky="nsew", pady=(0, 8))
        self._build_value_grid(
            stream_frame,
            [
                ("Total", self.total_sentences_var),
                ("Valid", self.valid_sentences_var),
                ("Invalid", self.invalid_sentences_var),
            ],
        )

        navigation_frame = ttk.LabelFrame(info_frame, text="Navigation", padding=12)
        navigation_frame.grid(row=2, column=0, sticky="nsew")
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

        raw_frame = ttk.LabelFrame(root_frame, text="NMEA Log", padding=12)
        raw_frame.grid(row=4, column=1, sticky="nsew")
        raw_frame.columnconfigure(0, weight=1)
        raw_frame.rowconfigure(0, weight=1)

        self.log_text = scrolledtext.ScrolledText(
            raw_frame,
            wrap="none",
            height=14,
            font=("Courier New", 10),
            state="disabled",
        )
        self.log_text.grid(row=0, column=0, sticky="nsew")
        ttk.Button(raw_frame, text="Clear Log", command=self._clear_log).grid(
            row=1,
            column=0,
            sticky="e",
            pady=(8, 0),
        )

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
            name="gps-map-viewer-reader",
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
            elif event_name == "map_ready":
                self._apply_map_result(payload)
            elif event_name == "map_status":
                self.map_status_var.set(str(payload))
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

        if not check_nmea_checksum(sentence):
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

            if data["fix_type"] > 0:
                self._request_map_refresh(latitude, longitude)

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

            if data["fix_valid"]:
                self._request_map_refresh(latitude, longitude)

        elif sentence_type == "VTG":
            self.speed_mps_var.set(f"{data['speed']:.3f}")
            self.speed_kmh_var.set(f"{data['speed'] * 3.6:.3f}")
            self.course_var.set(f"{data['true_course']:.2f} deg")

    def _request_map_refresh(self, latitude: float, longitude: float):
        now = time.monotonic()
        center_tile = center_tile_for_point(latitude, longitude, self.zoom)

        if self._last_map_center_tile != center_tile:
            should_refresh = True
        elif self._last_map_position is None:
            should_refresh = True
        elif now - self._last_map_request_at < self.refresh_seconds:
            should_refresh = False
        else:
            moved = haversine_meters(
                self._last_map_position[0],
                self._last_map_position[1],
                latitude,
                longitude,
            )
            should_refresh = moved >= self.min_move_meters

        if not should_refresh:
            return

        request = MapRequest(latitude=latitude, longitude=longitude, zoom=self.zoom)
        with self._map_lock:
            self._pending_map_request = request
            if self._map_thread is None or not self._map_thread.is_alive():
                self._map_thread = threading.Thread(
                    target=self._map_worker_loop,
                    name="gps-map-viewer-map",
                    daemon=True,
                )
                self._map_thread.start()

    def _map_worker_loop(self):
        while not self._stop_event.is_set():
            with self._map_lock:
                request = self._pending_map_request
                self._pending_map_request = None

            if request is None:
                return

            self._last_map_request_at = time.monotonic()
            try:
                result = self._build_map_image(request)
            except Exception as exc:  # pragma: no cover - defensive UI path
                self._queue.put(("map_status", f"Map unavailable: {exc}"))
                continue

            self._queue.put(("map_ready", result))

    def _build_map_image(self, request: MapRequest) -> MapRenderResult:
        center_tile_x, center_tile_y = center_tile_for_point(
            request.latitude,
            request.longitude,
            request.zoom,
        )
        world_x, world_y = latlon_to_world_pixels(request.latitude, request.longitude, request.zoom)
        tiles_per_axis = 2 ** request.zoom
        top_left_tile_x = center_tile_x - 1
        top_left_tile_y = center_tile_y - 1
        top_left_world_x = top_left_tile_x * TILE_SIZE
        top_left_world_y = top_left_tile_y * TILE_SIZE

        composite = Image.new("RGB", (TILE_GRID_SIZE * TILE_SIZE, TILE_GRID_SIZE * TILE_SIZE))
        used_cache = True

        for grid_y in range(TILE_GRID_SIZE):
            source_tile_y = top_left_tile_y + grid_y
            for grid_x in range(TILE_GRID_SIZE):
                source_tile_x = (top_left_tile_x + grid_x) % tiles_per_axis
                if 0 <= source_tile_y < tiles_per_axis:
                    tile_image, fetched_from_cache = self._load_or_download_tile(
                        request.zoom,
                        source_tile_x,
                        source_tile_y,
                    )
                    used_cache = used_cache and fetched_from_cache
                else:
                    tile_image = create_placeholder_map(TILE_SIZE, TILE_SIZE, "Map edge", "No tile")
                composite.paste(tile_image, (grid_x * TILE_SIZE, grid_y * TILE_SIZE))

        marker_x = world_x - top_left_world_x
        marker_y = world_y - top_left_world_y
        draw_marker(composite, marker_x, marker_y)
        draw_map_overlay(composite, request.latitude, request.longitude)

        if used_cache:
            status = f"Map ready from cache (z{request.zoom})"
        else:
            status = f"Map refreshed online (z{request.zoom})"

        return MapRenderResult(
            image=composite,
            status=status,
            latitude=request.latitude,
            longitude=request.longitude,
            center_tile=(center_tile_x, center_tile_y),
        )

    def _load_or_download_tile(self, zoom: int, tile_x: int, tile_y: int) -> tuple[Image.Image, bool]:
        cache_path = tile_cache_path(self.tile_cache_dir, zoom, tile_x, tile_y)
        cache_path.parent.mkdir(parents=True, exist_ok=True)

        if cache_path.exists():
            age_seconds = time.time() - cache_path.stat().st_mtime
            if age_seconds <= CACHE_TTL_SECONDS:
                return (Image.open(cache_path).convert("RGB"), True)

        tile_url = f"https://tile.openstreetmap.org/{zoom}/{tile_x}/{tile_y}.png"
        try:
            response = self._http.get(tile_url, timeout=6.0)
            response.raise_for_status()
            cache_path.write_bytes(response.content)
            return (Image.open(cache_path).convert("RGB"), False)
        except requests.RequestException:
            if cache_path.exists():
                return (Image.open(cache_path).convert("RGB"), True)
            raise

    def _apply_map_result(self, result: MapRenderResult):
        self._map_base_image = result.image
        self._last_map_position = (result.latitude, result.longitude)
        self._last_map_center_tile = result.center_tile
        self.map_status_var.set(result.status)
        self._render_current_map_image()

    def _set_placeholder_map(self, title: str, subtitle: str):
        width = max(self.map_canvas.winfo_width(), 480)
        height = max(self.map_canvas.winfo_height(), 480)
        self._map_base_image = create_placeholder_map(width, height, title, subtitle)
        self._render_current_map_image()

    def _render_current_map_image(self):
        if self._map_base_image is None:
            return

        width = max(self.map_canvas.winfo_width(), 480)
        height = max(self.map_canvas.winfo_height(), 480)
        display_image = ImageOps.contain(
            self._map_base_image,
            (width, height),
            method=RESAMPLING_LANCZOS,
        )

        self._map_photo = ImageTk.PhotoImage(display_image)
        self.map_canvas.delete("all")
        self.map_canvas.create_image(width / 2.0, height / 2.0, image=self._map_photo)

    def _on_map_canvas_resize(self, _event):
        self.root.after_idle(self._render_current_map_image)

    def _on_info_canvas_configure(self, event):
        self.info_canvas.itemconfigure(self._info_window, width=event.width)

    def _on_info_content_configure(self, _event):
        self.info_canvas.configure(scrollregion=self.info_canvas.bbox("all"))

    def _bind_info_mousewheel(self, _event):
        self.info_canvas.bind_all("<MouseWheel>", self._on_info_mousewheel)
        self.info_canvas.bind_all("<Button-4>", self._on_info_mousewheel_linux)
        self.info_canvas.bind_all("<Button-5>", self._on_info_mousewheel_linux)

    def _unbind_info_mousewheel(self, _event):
        self.info_canvas.unbind_all("<MouseWheel>")
        self.info_canvas.unbind_all("<Button-4>")
        self.info_canvas.unbind_all("<Button-5>")

    def _on_info_mousewheel(self, event):
        delta = -1 if event.delta > 0 else 1
        self.info_canvas.yview_scroll(delta, "units")

    def _on_info_mousewheel_linux(self, event):
        if event.num == 4:
            self.info_canvas.yview_scroll(-1, "units")
        elif event.num == 5:
            self.info_canvas.yview_scroll(1, "units")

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
        try:
            self._http.close()
        finally:
            self.root.destroy()


def main(args=None):
    """Run the interactive GPS map viewer."""
    parser = build_arg_parser()
    options = parser.parse_args(args=args)

    cache_dir = Path(options.tile_cache_dir).expanduser() if options.tile_cache_dir else None

    root = tk.Tk()
    app = GPSMapViewerApp(
        root,
        initial_port=options.port,
        initial_baud=options.baud,
        zoom=options.zoom,
        refresh_seconds=options.refresh_seconds,
        min_move_meters=options.min_move_meters,
        tile_cache_dir=cache_dir,
    )
    if options.autoconnect:
        root.after(150, app.connect)
    root.mainloop()


if __name__ == "__main__":
    main()
