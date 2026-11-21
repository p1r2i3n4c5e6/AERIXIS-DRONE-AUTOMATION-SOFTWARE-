"""2026-11-20: Open link kept connecting the GCS to the laptop's own address (192.168.144.30) saved as
"Drone IP"; and after a GCS restart the field link stayed closed. Refuse own address; reopen the last link."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'as2_link'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'backend'))
from mavlink_bridge import MavlinkBridge  # noqa: E402
import socket


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


class OwnAddress(unittest.TestCase):
    def setUp(self):
        self.b = MavlinkBridge('127.0.0.1', 0, '127.0.0.1', 0, 47.0, 8.0, 488.0, diagnostics_port=0)
        self.b.mode = 'real'

    def tearDown(self):
        self.b.close()

    def test_own_address_is_refused(self):
        own = sorted(MavlinkBridge._own_addresses())
        if not own:
            self.skipTest('no IPv4 address on this computer')
        with self.assertRaises(ValueError) as ctx:
            self.b.connect({'type': 'udp', 'host': own[0], 'port': 14550, 'listen_port': 14551})
        self.assertIn("THIS laptop's own address", str(ctx.exception))

    def test_other_address_is_accepted(self):
        res = self.b.connect({'type': 'udp', 'host': '192.0.2.20', 'port': 14550, 'listen_port': free_port()})
        self.assertTrue(res['ok'])


class ReopenLastLink(unittest.TestCase):
    def test_saved_link_is_reopened(self):
        import server
        with tempfile.TemporaryDirectory() as tmp:
            server.LAST_FIELD_LINK = Path(tmp) / 'last.json'
            self.assertIsNone(server.reopen_field_link(object()))          # nothing saved: nothing happens
            server.save_field_link({'type': 'udp', 'host': '192.0.2.20', 'port': 14550, 'listen_port': free_port(), 'junk': 1})
            self.assertNotIn('junk', json.loads(server.LAST_FIELD_LINK.read_text()))
            b = MavlinkBridge('127.0.0.1', 0, '127.0.0.1', 0, 47.0, 8.0, 488.0, diagnostics_port=0)
            try:
                self.assertEqual(server.reopen_field_link(b)['host'], '192.0.2.20')
                self.assertEqual(b.state['connection']['type'], 'udp')
            finally:
                b.close()


if __name__ == '__main__':
    unittest.main()


class FindDrones(unittest.TestCase):
    """HM30-cable drones first, then other wired, then Wi-Fi; each says which laptop connection found it."""

    def test_order_and_labels(self):
        import networks
        import onboard_discovery
        panels = [{'address': '10.105.45.84', 'drone_id': 'drone0', 'system_id': '1', 'hostname': 'pi', 'fc_connected': True},
                  {'address': '192.168.144.20', 'drone_id': 'drone0', 'system_id': '1', 'hostname': 'pi', 'fc_connected': True}]
        ifaces = [dict(device='wlp8s0', type='wifi', connection='pixel', addresses=['10.105.45.132/24'], up=True, speed_mbps=None, ssid='pixel'),
                  dict(device='enx0', type='ethernet', connection='siyi-usb', addresses=['192.168.144.30/24'], up=True, speed_mbps=100, ssid='')]
        old = (onboard_discovery.discover, networks.interfaces)
        onboard_discovery.discover, networks.interfaces = (lambda fresh=False, hints=(): panels), (lambda: ifaces)
        try:
            found = networks.find_drones()
        finally:
            onboard_discovery.discover, networks.interfaces = old
        self.assertEqual([d['address'] for d in found], ['192.168.144.20', '10.105.45.84'])
        self.assertTrue(found[0]['siyi'] and found[0]['wired'])
        self.assertEqual(found[0]['via_device'], 'enx0')
        self.assertIn('HM30', found[0]['via_label'])
        self.assertFalse(found[1]['wired'])


class FollowDrone(unittest.TestCase):
    """Telemetry arriving from the drone at another address than the saved one: the link follows it."""

    def test_link_moves_to_where_heartbeats_come_from(self):
        import time
        from pymavlink.dialects.v20 import common as mavlink
        own = sorted(MavlinkBridge._own_addresses())
        if not own:
            self.skipTest('no IPv4 address on this computer')
        b = MavlinkBridge('127.0.0.1', 0, '127.0.0.1', 0, 47.0, 8.0, 488.0, diagnostics_port=0)
        b.mode = 'real'
        moved = []
        b.on_retarget = lambda host, port: moved.append((host, port))
        listen = free_port()
        try:
            b.connect({'type': 'udp', 'host': '192.0.2.99', 'port': 14550, 'listen_port': listen})
            drone = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); drone.bind((own[0], 0))
            enc = mavlink.MAVLink(None, srcSystem=1, srcComponent=190)
            for n in range(5):
                drone.sendto(enc.heartbeat_encode(2, 12, 0, 0, 0).pack(enc), (own[0], listen)); enc.seq += 1
                time.sleep(0.15)
                if n == 1:
                    self.assertEqual(b.udp_gateway[0], '192.0.2.99', 'moved before 3 heartbeats')
            for _ in range(30):
                if moved:
                    break
                time.sleep(0.1)
            self.assertEqual(b.udp_gateway, (own[0], drone.getsockname()[1]))
            self.assertEqual(moved, [(own[0], drone.getsockname()[1])])
            self.assertTrue(b.state['connection']['target'].startswith(own[0]))
            drone.close()
        finally:
            b.close()
