"""Read dual INA228 serial data and publish measurements and audit topics."""

from __future__ import annotations

import math
import re
import threading
import time
import uuid

from bme_common_msgs.msg import (
    Ina228Measurement, PowerLoggerRaw, PowerLoggerSession,
)
import rclpy
from rclpy.node import Node
import serial

# Same ESP32 (CP2102N USB-UART bridge) used by reference/pc_logger.py.
# Override via the 'port' parameter -- prefer a /dev/serial/by-id/... path.
DEFAULT_PORT = (
    '/dev/ttyUSB0'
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
        self.declare_parameter('session_publish_period', 5.0)

        self._port: str = self.get_parameter('port').value
        self._baudrate: int = int(self.get_parameter('baudrate').value)

        # Publisher
        self._pub_power_log = self.create_publisher(
            Ina228Measurement, 'power_log', 100)
        self._pub_raw = self.create_publisher(
            PowerLoggerRaw, 'power_logger/raw', 100)
        self._pub_session = self.create_publisher(
            PowerLoggerSession, 'power_logger/session', 10)
        self._lock = threading.RLock()
        self._buffer = bytearray()
        self._connected_once = False
        self._new_session('receiver_start_midstream')
        period = float(self.get_parameter('session_publish_period').value)
        if not math.isfinite(period) or period <= 0:
            raise ValueError('session_publish_period must be positive and finite')
        self.create_timer(period, self._publish_session)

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
            if self._connected_once:
                self._new_session('serial_reconnect_unknown_boot')
            self._connected_once = True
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

                self._feed_bytes(raw)

            except serial.SerialException as e:
                self.get_logger().error(f'Serial error: {e}. Reconnecting...')
                if self._ser is not None:
                    try:
                        self._ser.close()
                    except Exception:
                        pass
                self._discard_fragment()
                self._ser = None
                time.sleep(RECONNECT_DELAY_SEC)
            except Exception as e:
                self.get_logger().error(f'Unexpected error in read loop: {e}')
                time.sleep(0.1)

    # ---- Line parsing / publish ----

    def _new_session(self, reason):
        """Start a conservative receiver session without inferring sensor resets."""
        with self._lock:
            self._session_id = str(uuid.uuid4())
            self._started_at = self.get_clock().now().to_msg()
            self._reason = reason
            self._settings = []
            self._settings_truncated = False
            self._last = {}
            self._publish_session()

    def _publish_session(self):
        """Repeat metadata so a recorder started later receives it too."""
        with self._lock:
            msg = PowerLoggerSession()
            msg.stamp = self.get_clock().now().to_msg()
            msg.started_at = self._started_at
            msg.session_id = self._session_id
            msg.reason = self._reason
            msg.settings_observed = bool(self._settings)
            msg.settings_truncated = self._settings_truncated
            msg.settings = list(self._settings)
            self._pub_session.publish(msg)

    def _publish_raw(self, text, complete=True, stamp=None):
        """Preserve serial text independently from numeric measurements."""
        msg = PowerLoggerRaw()
        msg.stamp = stamp or self.get_clock().now().to_msg()
        msg.session_id = self._session_id
        msg.complete = complete
        msg.text = text
        self._pub_raw.publish(msg)

    def _discard_fragment(self):
        """Preserve incomplete bytes without parsing them as a measurement."""
        if self._buffer:
            self._publish_raw(self._buffer.decode('utf-8', errors='replace'), False)
            self._buffer.clear()

    def _feed_bytes(self, data):
        """Accumulate timeout fragments until LF, accepting CRLF too."""
        self._buffer.extend(data)
        while b'\n' in self._buffer:
            line, _, rest = self._buffer.partition(b'\n')
            self._buffer = bytearray(rest)
            self._handle_line(line.decode('utf-8', errors='replace').rstrip('\r'))
        if len(self._buffer) > 65536:
            self._discard_fragment()

    def _handle_line(self, line):
        """Validate one complete row, preserving errors, signs and counters."""
        with self._lock:
            stamp = self.get_clock().now().to_msg()
            if re.match(r'^(?:rst:|ESP-ROM:)', line.strip()):
                self._new_session('esp32_boot_message')
            stripped = line.strip()
            if stripped.startswith('#') or re.match(
                    r'^(?:rst:|boot:|load:|entry|ESP-ROM:)', stripped):
                # Bound the periodic snapshot; full text remains on raw.
                if len(self._settings) < 256:
                    self._settings.append(line)
                else:
                    self._settings_truncated = True
                self._publish_raw(line, stamp=stamp)
                self._publish_session()
                return
            if not stripped:
                self._publish_raw(line, stamp=stamp)
                return
            try:
                cols = [c.strip() for c in line.split(',')]
                if len(cols) != 11:
                    raise ValueError('expected 11 columns')
                counters = []
                for index, bits in ((0, 64), (1, 64), (2, 64),
                                    (4, 64), (5, 16), (6, 16)):
                    if not re.fullmatch(r'[0-9]+', cols[index]):
                        raise ValueError('invalid unsigned integer')
                    value = int(cols[index])
                    if value >= 2 ** bits:
                        raise ValueError('integer out of range')
                    counters.append(value)
                if cols[3] not in ('0x40', '0x41'):
                    raise ValueError('unknown sensor address')
                address = int(cols[3], 16)
                values = [float(c) for c in cols[7:]]
                if any(math.isinf(v) for v in values):
                    raise ValueError('infinite measurement')
            except ValueError as exc:
                self._publish_raw(line, stamp=stamp)
                self.get_logger().warn(
                    f'Invalid power log row: {exc}', throttle_duration_sec=5.0)
                return
            seq, started, duration, epoch, status, diag = counters
            previous = self._last.get(address)
            if previous and (seq < previous[0] or started < previous[1]):
                self._new_session('sensor_counter_regression')
            self._last[address] = (seq, started)
            self._publish_raw(line, stamp=stamp)
            msg = Ina228Measurement()
            msg.stamp = stamp
            msg.session_id = self._session_id
            msg.seq = seq
            msg.read_start_us = started
            msg.read_duration_us = duration
            msg.address = address
            msg.epoch = epoch
            msg.status = status
            msg.diag = diag
            msg.bus_voltage = values[0]
            msg.current = values[1] / 1000.0
            msg.power = values[2] / 1000.0
            msg.energy = values[3]
            self._pub_power_log.publish(msg)

    # ---- Cleanup ----

    def destroy_node(self) -> None:
        self._discard_fragment()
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
