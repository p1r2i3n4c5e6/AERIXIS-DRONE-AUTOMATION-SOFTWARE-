"""Telemetry radio reopen (2026-11-18): when the radio drops off USB the GCS drops the dead handle and
reopens the radio by itself when it is back; a link closed by the operator stays closed."""
import os
import pty
import socket
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'as2_link'))
from mavlink_bridge import MavlinkBridge  # noqa: E402
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402


def heartbeat():
    enc = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    return enc.heartbeat_encode(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_PX4, 0, 0, 0).pack(enc)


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


def wait(cond, timeout=6.0):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


class RadioReopenTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.tmp.name, 'radio')
        self.bridge = MavlinkBridge('127.0.0.1', 0, '127.0.0.1', 0, 47.0, 8.0, 488.0, diagnostics_port=0)
        self.bridge.mode = 'real'

    def tearDown(self):
        self.bridge.close()
        self.tmp.cleanup()

    def test_reopens_after_unplug(self):
        radio = FakeRadio(self.path)
        self.bridge.connect({'type': 'serial', 'port': self.path, 'baud': 57600})
        first = self.bridge.serial_conn
        radio.unplug()
        self.assertTrue(wait(lambda: self.bridge.serial_conn is None), 'dead handle not dropped')
        radio = FakeRadio(self.path)                       # plugged back in
        self.assertTrue(wait(lambda: self.bridge.serial_conn is not None), 'radio not reopened')
        self.assertIsNot(self.bridge.serial_conn, first)
        for _ in range(3):
            radio.send(heartbeat())
            time.sleep(0.3)
        self.assertTrue(wait(lambda: self.bridge.state_snapshot()['connected']), 'no heartbeat after reopen')
        traffic = self.bridge.state_snapshot()['traffic']
        self.assertGreater(traffic['rx_bytes'], 0, 'radio bytes not counted')
        self.assertGreaterEqual(traffic['rx_packets'], 1)
        radio.unplug()

    def test_radio_not_taking_data_never_freezes_the_link(self):
        """The radio stops reading (stuck / full): writes time out and are dropped, the link keeps running."""
        radio = FakeRadio(self.path)
        self.bridge.connect({'type': 'serial', 'port': self.path, 'baud': 57600})
        msg = self.bridge.encoder.statustext_encode(6, b'x' * 50)
        t0 = time.time()
        for _ in range(400):                    # ~25 KB into a pty nobody reads (its buffer is ~4 KB)
            self.bridge._send(msg)
        self.assertLess(time.time() - t0, 20)
        self.assertGreater(self.bridge.tx_dropped, 0)
        sent = self.bridge.tx_packets
        self.assertTrue(wait(lambda: self.bridge.tx_packets > sent, 4), 'link loop frozen')
        radio.unplug()

    def test_close_during_read_keeps_the_link_thread_alive(self):
        """Closing the link while a read runs once killed the link thread (TypeError, fd None)."""
        radio = FakeRadio(self.path)
        for _ in range(20):
            self.bridge.connect({'type': 'serial', 'port': self.path, 'baud': 57600})
            time.sleep(0.03)
            self.bridge.disconnect()
        self.assertTrue(self.bridge.worker.is_alive())
        self.bridge.connect({'type': 'serial', 'port': self.path, 'baud': 57600})
        for _ in range(3):
            radio.send(heartbeat())
            time.sleep(0.3)
        self.assertTrue(wait(lambda: self.bridge.state_snapshot()['connected']), 'no heartbeat after reconnects')
        radio.unplug()

    def test_one_main_link_at_a_time(self):
        # After a change from network to radio the old socket stayed: with the radio unplugged an emergency command was "sent" to nobody.
        radio = FakeRadio(self.path)
        self.assertTrue(self.bridge.any_link_open())
        self.bridge.connect({'type': 'serial', 'port': self.path, 'baud': 57600})
        self.assertIsNone(self.bridge.socket)
        radio.send(heartbeat())
        self.assertTrue(wait(lambda: self.bridge.state_snapshot()['connected']))
        radio.unplug()
        self.assertTrue(wait(lambda: not self.bridge.any_link_open()))
        with self.assertRaises(ValueError):
            self.bridge.emergency([1], 'RTL')
        radio = FakeRadio(self.path)
        self.assertTrue(wait(self.bridge.any_link_open))
        port = self.bridge.serial_conn
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('127.0.0.1', 0)); free = probe.getsockname()[1]
        with mock.patch.object(self.bridge, '_own_addresses', return_value=set()):
            self.bridge.connect({'type': 'udp', 'host': '192.0.2.1', 'port': 14550, 'listen_port': free})
        self.assertFalse(port.is_open)      # the radio's port is free for other programs again
        self.assertIsNone(self.bridge.serial_conn)
        time.sleep(1.3)
        self.assertIsNone(self.bridge.serial_conn, 'the link loop took the radio back')

    def test_operator_close_stays_closed(self):
        radio = FakeRadio(self.path)
        self.bridge.connect({'type': 'serial', 'port': self.path, 'baud': 57600})
        self.bridge.disconnect()
        time.sleep(1.5)
        self.assertIsNone(self.bridge.serial_conn)
        radio.unplug()


class LossyRadioTests(unittest.TestCase):
    """A real 12 s capture from the CP2102 radio (2026-11-18): 45 frames, 10 cut short, 2 damaged.
    The strict decoder fell behind for good ("Telemetry link lost"); every intact frame must decode."""

    def test_recovers_intact_frames(self):
        data = (Path(__file__).parent / 'data' / 'radio_lossy_20261118.bin').read_bytes()
        bridge = MavlinkBridge('127.0.0.1', 0, '127.0.0.1', 0, 47.0, 8.0, 488.0, diagnostics_port=0)
        try:
            for size in (1, 7, 64):
                bridge.rx_buf = b''
                types = []
                for i in range(0, len(data), size):
                    types += [m.get_type() for m in bridge._radio_frames(data[i:i + size])]
                self.assertGreaterEqual(len(types), 31, size)
                self.assertGreaterEqual(types.count('HEARTBEAT'), 5, size)
                self.assertFalse([t for t in types if t.startswith('UNKNOWN_') or t == 'BAD_DATA'], size)
        finally:
            bridge.close()


if __name__ == '__main__':
    unittest.main()
