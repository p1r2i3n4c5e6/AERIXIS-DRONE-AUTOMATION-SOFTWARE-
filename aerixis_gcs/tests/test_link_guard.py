"""2026-11-20: Open link kept connecting the GCS to the laptop's own address (192.168.144.30) saved as
"Drone IP"; and after a GCS restart the field link stayed closed. Refuse own address; reopen the last link."""
import json
import sys
import tempfile
import time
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


class AnotherGroundStation(unittest.TestCase):
    """QGroundControl open beside AERIXIS (2026-12-24). Its heartbeat carries the armed flag: taken for a drone's, the page showed
    a connected, armed aircraft with no drone there, and the network scan and updates waited for it to land."""

    def setUp(self):
        from pymavlink.dialects.v20 import common as mavlink
        own = sorted(MavlinkBridge._own_addresses())
        if not own:
            self.skipTest('no IPv4 address on this computer')
        self.mavlink, self.own, self.listen, self.moved = mavlink, own[0], free_port(), []
        self.b = MavlinkBridge('127.0.0.1', 0, '127.0.0.1', 0, 47.0, 8.0, 488.0, diagnostics_port=0)
        self.addCleanup(self.b.close)
        self.b.mode = 'real'; self.b.on_retarget = lambda host, port: self.moved.append(host)
        self.b.connect({'type': 'udp', 'host': '192.0.2.99', 'port': 14550, 'listen_port': self.listen})
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.sock.bind((self.own, 0)); self.addCleanup(self.sock.close)

    def heartbeats(self, system, kind, autopilot, base_mode, count=5):
        """Send some and wait until the bridge has read them all."""
        enc = self.mavlink.MAVLink(None, srcSystem=system, srcComponent=190)
        before = self.b.rx_packets
        for _ in range(count):
            self.sock.sendto(enc.heartbeat_encode(kind, autopilot, base_mode, 0, 4).pack(enc), (self.own, self.listen)); enc.seq += 1
        end = time.monotonic() + 5
        while self.b.rx_packets < before + count and time.monotonic() < end:
            time.sleep(0.02)
        self.assertEqual(self.b.rx_packets, before + count)
        return self.b.state_snapshot()

    def station(self, system):
        m = self.mavlink
        return self.heartbeats(system, m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, m.MAV_MODE_FLAG_SAFETY_ARMED | m.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED)

    def test_it_is_no_drone(self):
        from swarm_facts import SwarmFacts
        for system in (255, 200):                 # its usual number, and one chosen in its settings
            with self.subTest(system=system):
                state = self.station(system)
                self.assertFalse(state['connected'])
                self.assertFalse(state['armed'])
                self.assertNotIn(str(system), state['systems'])
                self.assertIsNone(state['link_quality'])
        self.assertEqual(SwarmFacts(self.b).busy(), '', 'the network scan and updates would wait')
        self.assertEqual(self.b.udp_gateway[0], '192.0.2.99', 'the saved drone address moved to the other ground station')
        self.assertEqual((self.moved, self.b.udp_peers), ([], {}))
        said = [e['message'] for e in self.b.state_snapshot()['logs'] if 'ground station' in e['message'].lower()]
        self.assertEqual(len(said), 1, 'say it once, not with every heartbeat')

    def test_the_drone_beside_it_keeps_its_own_state(self):
        m = self.mavlink
        drone = lambda mode: self.heartbeats(1, m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_PX4, mode, count=2)
        self.assertEqual([drone(0)[k] for k in ('connected', 'armed')], [True, False])
        self.assertFalse(self.station(255)['armed'], 'a disarmed drone reads as armed')
        self.assertTrue(drone(m.MAV_MODE_FLAG_SAFETY_ARMED)['armed'])

    def test_the_same_on_a_radio(self):
        m = self.mavlink; enc = m.MAVLink(None, srcSystem=255, srcComponent=190)
        self.b._deliver(self.b._radio_frames(enc.heartbeat_encode(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 192, 0, 4).pack(enc)))
        self.assertFalse(self.b.state_snapshot()['armed'] or self.b.state_snapshot()['connected'])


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
        # One drone on two links is one entry (2026-12-10, user): the HM30 link first, the hotspot as "also at".
        self.assertEqual([d['address'] for d in found], ['192.168.144.20'])
        self.assertEqual(found[0]['also'], ['10.105.45.84'])
        self.assertTrue(found[0]['siyi'] and found[0]['wired'])
        self.assertEqual(found[0]['via_device'], 'enx0')
        self.assertIn('HM30', found[0]['via_label'])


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
