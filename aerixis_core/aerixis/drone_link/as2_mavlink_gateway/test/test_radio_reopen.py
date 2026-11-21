"""Telemetry radio reopen on the aircraft (2026-11-18): the radio dropped off the Pi's USB and came back as
ttyUSB1; the gateway kept the dead handle and stayed deaf until a restart. Now a read error reopens the radio
by its stable path (GatewayNode._radio_lost + pymavlink autoreconnect)."""
import os
import pty
import tempfile
import time
import unittest
from types import SimpleNamespace

from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink

try:
    from as2_mavlink_gateway.gateway_node import MavlinkGateway as GatewayNode
except Exception as exc:  # ROS / AS2 python API missing in this environment
    GatewayNode = None
    IMPORT_ERROR = exc


class FakeRadio:
    """A pty behind a fixed path, like /dev/serial/by-id/... for the radio."""

    def __init__(self, path):
        self.path = path
        self.master, slave = pty.openpty()
        target = os.ttyname(slave)
        os.close(slave)
        if os.path.lexists(path):
            os.remove(path)
        os.symlink(target, path)

    def unplug(self):
        os.remove(self.path)
        os.close(self.master)

    def send(self, data):
        os.write(self.master, data)


def heartbeat():
    enc = mavlink.MAVLink(None, srcSystem=255, srcComponent=190)
    return enc.heartbeat_encode(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0).pack(enc)


class Logger:
    def __init__(self):
        self.lines = []

    def error(self, text):
        self.lines.append(('E', text))

    def info(self, text):
        self.lines.append(('I', text))


@unittest.skipIf(GatewayNode is None, 'gateway node not importable here')
class GatewayRadioReopen(unittest.TestCase):
    def test_read_error_reopens_the_radio_when_it_is_back(self):
        folder = tempfile.mkdtemp()
        path = os.path.join(folder, 'radio')
        radio = FakeRadio(path)
        conn = mavutil.mavlink_connection(path, baud=57600, source_system=1, source_component=190,
                                          dialect='common', autoreconnect=True)
        log = Logger()
        node = SimpleNamespace(connection=conn, radio_lost_since=None, radio_retry_at=0.0,
                               get_logger=lambda: log,
                               get_parameter=lambda name: SimpleNamespace(value=path))
        lost = GatewayNode._radio_lost.__get__(node)

        radio.unplug()                                   # USB drop: reads now fail
        with self.assertRaises(OSError):
            for _ in range(20):
                conn.recv_match(blocking=False)
                time.sleep(0.02)
        lost(OSError('device reports readiness to read but returned no data'))
        self.assertIsNotNone(node.radio_lost_since)
        for _ in range(10):                              # repeated errors: one log line, no reopen spam
            lost(OSError('again'))
        self.assertEqual(sum(1 for level, _ in log.lines if level == 'E'), 1)

        radio = FakeRadio(path)                          # back under a new device node
        node.radio_retry_at = 0.0
        lost(OSError('still'))
        self.assertIsNone(node.radio_lost_since, log.lines)
        radio.send(heartbeat())
        msg = None
        for _ in range(50):
            msg = conn.recv_match(blocking=False)
            if msg is not None:
                break
            time.sleep(0.02)
        self.assertIsNotNone(msg, 'no MAVLink after the reopen')
        self.assertEqual(msg.get_type(), 'HEARTBEAT')
        radio.unplug()


if __name__ == '__main__':
    unittest.main()
