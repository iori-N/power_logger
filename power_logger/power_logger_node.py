"""ROS2 node for the ESP32-based current/voltage (power) logger.

Ported from a standalone, ROS2-independent script (reference/pc_logger.py)
that read CSV lines from an ESP32 over serial and wrote them straight to a
CSV file. This node performs the same serial read + parse, but publishes a
bme_common_msgs/PowerLog message instead of writing to a file, so the
measurement can be captured in rosbag alongside the rest of the vehicle's
telemetry (e.g. by look_ahead_control's rosbag_recorder_node, which records
all topics with `ros2 bag record -a`).

ESP32 CSV line format (unchanged from pc_logger.py):
    esp_ms,bus_V,current_A,power_W
Lines that are empty, start with '#', or do not have exactly 4 columns are
skipped, matching pc_logger.py's behavior.
"""

from __future__ import annotations

import threading
import time

from bme_common_msgs.msg import PowerLog
import rclpy
from rclpy.node import Node
import serial

# Same ESP32 (CP2102N USB-UART bridge) used by reference/pc_logger.py.
# Override via the 'port' parameter -- prefer a /dev/serial/by-id/... path.
DEFAULT_PORT = (
    '/dev/serial/by-id/'
    'usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_'
    'c8a87815484fea1185da8b8b7d77156c-if00-port0'
)
DEFAULT_BAUDRATE = 115200
RECONNECT_DELAY_SEC = 2.0


class PowerLoggerNode(Node):
    """ROS2 node that reads ESP32 power-log CSV lines and publishes them."""

    def __init__(self) -> None:
        super().__init__('power_logger_node')

        # Parameters
        self.declare_parameter('port', DEFAULT_PORT)
        self.declare_parameter('baudrate', DEFAULT_BAUDRATE)

        self._port: str = self.get_parameter('port').value
        self._baudrate: int = int(self.get_parameter('baudrate').value)

        # Publisher
        self._pub_power_log = self.create_publisher(PowerLog, 'power_log', 10)

        # Serial port (opened lazily by the read loop below)
        self._ser: serial.Serial | None = None

        self.get_logger().info(
            f'power_logger_node started: port={self._port}, '
            f'baudrate={self._baudrate}')

    # ---- Serial connection management ----

    def _connect_serial(self) -> None:
        """Open (or reopen) the serial port."""
        try:
            self._ser = serial.Serial(
                port=self._port, baudrate=self._baudrate, timeout=1.0)
            self.get_logger().info(f'Serial port opened: {self._port}')
        except serial.SerialException as e:
            self.get_logger().error(
                f'Failed to open serial port: {e}',
                throttle_duration_sec=RECONNECT_DELAY_SEC)
            self._ser = None

    def read_loop(self) -> None:
        """Run the blocking serial read loop (called from main thread)."""
        while rclpy.ok():
            try:
                if self._ser is None or not self._ser.is_open:
                    self._connect_serial()
                    if self._ser is None:
                        time.sleep(RECONNECT_DELAY_SEC)
                        continue

                raw = self._ser.readline()
                if not raw:
                    continue  # read timeout, no data

                line = raw.decode('utf-8', errors='ignore').strip()
                self._handle_line(line)

            except serial.SerialException as e:
                self.get_logger().error(f'Serial error: {e}. Reconnecting...')
                if self._ser is not None:
                    try:
                        self._ser.close()
                    except Exception:
                        pass
                self._ser = None
                time.sleep(RECONNECT_DELAY_SEC)
            except Exception as e:
                self.get_logger().error(f'Unexpected error in read loop: {e}')
                time.sleep(0.1)

    # ---- Line parsing / publish ----

    def _handle_line(self, line: str) -> None:
        """Parse one ESP32 CSV line and publish it as a PowerLog message."""
        if not line or line.startswith('#'):
            return  # blank line or header/comment line

        cols = line.split(',')
        if len(cols) != 4:
            self.get_logger().warn(
                f'Malformed power log line, ignoring: {line!r}',
                throttle_duration_sec=5.0)
            return

        try:
            esp_ms = int(cols[0])
            bus_voltage = float(cols[1])
            current = float(cols[2])
            power = float(cols[3])
        except ValueError:
            self.get_logger().warn(
                f'Failed to parse power log line, ignoring: {line!r}',
                throttle_duration_sec=5.0)
            return

        msg = PowerLog()
        msg.stamp = self.get_clock().now().to_msg()
        msg.esp_ms = esp_ms
        msg.bus_voltage = bus_voltage
        msg.current = current
        msg.power = power
        self._pub_power_log.publish(msg)

    # ---- Cleanup ----

    def destroy_node(self) -> None:
        if self._ser is not None and self._ser.is_open:
            self._ser.close()
            self.get_logger().info('Serial port closed')
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    """Entry point for power_logger_node."""
    rclpy.init(args=args)
    node = PowerLoggerNode()

    spin_thread = threading.Thread(
        target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        node.read_loop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
