"""Exercise dual CSV parsing and receiver session boundaries."""

import math

from power_logger.power_logger_node import PowerLoggerNode
import pytest
import rclpy


class Capture:
    """Collect published messages without requiring DDS discovery."""

    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


@pytest.fixture
def node():
    """Create a real node with generated message types and capture outputs."""
    rclpy.init()
    instance = PowerLoggerNode()
    instance._pub_power_log = Capture()
    instance._pub_raw = Capture()
    instance._pub_session = Capture()
    yield instance
    instance.destroy_node()
    rclpy.shutdown()


ROW = '3935,531343871,7266,0x41,2,0,32771,26.492188,-253.868103,6725.280762,833.161133'


def test_fragment_and_units(node):
    """Timeout fragments are not rows; CRLF completes a signed SI sample."""
    node._feed_bytes(ROW[:30].encode())
    assert not node._pub_power_log.messages
    node._feed_bytes((ROW[30:] + '\r\n').encode())
    msg = node._pub_power_log.messages[0]
    assert msg.address == 0x41
    assert msg.current == pytest.approx(-0.253868103)
    assert msg.power == pytest.approx(6.725280762)
    assert msg.energy == pytest.approx(833.161133)
    assert msg.diag == 32771
    assert msg.status == 0


def test_error_and_malformed(node):
    """Preserve NaN errors while rejecting invalid columns and unsigned fields."""
    node._handle_line('0,25649,0,0x40,0,128,0,nan,nan,nan,nan')
    msg = node._pub_power_log.messages[-1]
    assert msg.status == 128 and math.isnan(msg.current)
    for line in ('1,2,3,4', ROW.replace('3935,', '-1,', 1),
                 ROW.replace('0x41', '0x42'), ROW.replace('32771', '65536')):
        node._handle_line(line)
    assert len(node._pub_power_log.messages) == 1
    assert len(node._pub_raw.messages) == 5


def test_sensor_independence_and_reboot(node):
    """Different counters and sensor epochs do not imply an ESP32 reboot."""
    node._handle_line(ROW)
    session = node._session_id
    node._handle_line('10,531371215,7267,0x40,1,0,32771,26,-400,10000,200')
    node._handle_line(ROW.replace('3935,', '3936,', 1).replace(',2,0,', ',3,0,'))
    assert node._session_id == session
    node._handle_line('0,1000,1,0x41,1,0,32771,26,-1,26,0')
    assert node._session_id != session
    assert node._reason == 'sensor_counter_regression'
    assert node._pub_power_log.messages[-1].session_id == node._session_id


def test_metadata_and_disconnect(node):
    """Repeat observed metadata, preserve partial lines and clear stale settings."""
    node._handle_line('# MAX_AMPS=70')
    session = node._session_id
    node._handle_line('# INIT 0x40')
    assert node._session_id == session
    node._publish_session()
    assert '# MAX_AMPS=70' in node._pub_session.messages[-1].settings
    node._feed_bytes(b'incomplete')
    node._discard_fragment()
    assert not node._pub_raw.messages[-1].complete
    node._new_session('serial_reconnect_unknown_boot')
    assert not node._pub_session.messages[-1].settings_observed
    node._handle_line('rst:0x1')
    assert node._reason == 'esp32_boot_message'
