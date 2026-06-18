"""ROS 2 node that reads NMEA data from a serial device."""

import serial

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, TimeReference

from gps_nmea_navsat_ros2.gps_lib import NMEADriverCore


class NMEASerialNode(Node):
    """Read NMEA data from serial and publish ROS 2 GPS topics."""

    def __init__(self):
        super().__init__("nmea_serial_node")

        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 4800)
        self.declare_parameter("frame_id", "gps")
        self.declare_parameter("time_ref_source", "")
        self.declare_parameter("use_rmc", False)

        self._port = self.get_parameter("port").value
        self._baud = self.get_parameter("baud").value
        self._frame_id = self.get_parameter("frame_id").value
        self._time_ref_source = self.get_parameter("time_ref_source").value
        self._use_rmc = self.get_parameter("use_rmc").value

        self._driver = NMEADriverCore(
            frame_id=self._frame_id,
            time_ref_source=self._time_ref_source,
            use_rmc=self._use_rmc,
        )

        self._fix_pub = self.create_publisher(NavSatFix, "fix", 10)
        self._vel_pub = self.create_publisher(TwistStamped, "vel", 10)
        self._time_ref_pub = self.create_publisher(TimeReference, "time_reference", 10)

        try:
            self._serial = serial.serial_for_url(
                self._port,
                baudrate=self._baud,
                timeout=0.2,
            )
        except serial.SerialException as exc:
            self.get_logger().fatal(f"Could not open serial port {self._port}: {exc}")
            raise RuntimeError(f"Could not open serial port {self._port}") from exc

        self.get_logger().info(
            f"Listening for NMEA data on {self._port} at {self._baud} baud."
        )

    def poll_serial(self):
        """Read one sentence from the serial port and publish outputs."""
        try:
            raw_sentence = self._serial.readline()
        except serial.SerialException as exc:
            self.get_logger().error(f"Serial read failed: {exc}")
            return

        if not raw_sentence:
            return

        sentence = raw_sentence.decode("ascii", errors="ignore").strip()
        if not sentence:
            return

        outputs = self._driver.process_sentence(sentence, self.get_clock().now().to_msg())
        if outputs.fix is not None:
            self._fix_pub.publish(outputs.fix)
        if outputs.vel is not None:
            self._vel_pub.publish(outputs.vel)
        if outputs.time_reference is not None:
            self._time_ref_pub.publish(outputs.time_reference)

    def destroy_node(self):
        """Close the serial port before shutting down."""
        if hasattr(self, "_serial") and self._serial.is_open:
            self._serial.close()
        super().destroy_node()


def main(args=None):
    """Run the serial GPS node."""
    rclpy.init(args=args)
    node = None
    try:
        node = NMEASerialNode()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            node.poll_serial()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
