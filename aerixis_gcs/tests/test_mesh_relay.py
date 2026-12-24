"""GCS mesh relay (2026-12-05): forwards each drone's (signed, opaque) frame to every OTHER drone it heard
from, never back to the sender, never anything of its own; oversized datagrams are dropped."""
import socket
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'backend'))
from mesh_relay import MeshRelay, MAX_DATAGRAM  # noqa: E402


def udp():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    s.settimeout(0.5)
    return s


def drain(sock):
    got = []
    while True:
        try:
            got.append(sock.recvfrom(65535)[0])
        except socket.timeout:
            return got


class MeshRelayTests(unittest.TestCase):
    def setUp(self):
        probe = udp()
        self.port = probe.getsockname()[1]
        probe.close()
        self.relay = MeshRelay(port=self.port, bind='127.0.0.1')
        self.relay.start()
        self.assertTrue(self.relay.running, self.relay.error)
        self.a, self.b, self.c = udp(), udp(), udp()
        self.addr = ('127.0.0.1', self.port)

    def tearDown(self):
        self.relay.stop()
        for s in (self.a, self.b, self.c):
            s.close()

    def test_frames_reach_every_other_drone_but_not_the_sender(self):
        for s in (self.a, self.b, self.c):         # each drone announces itself with its first frame
            s.sendto(b'hello', self.addr)
        time.sleep(0.2)
        for s in (self.a, self.b, self.c):
            drain(s)
        self.a.sendto(b'frame-from-a', self.addr)
        time.sleep(0.2)
        self.assertEqual(drain(self.b), [b'frame-from-a'])
        self.assertEqual(drain(self.c), [b'frame-from-a'])
        self.assertEqual(drain(self.a), [])        # never echoed back
        status = self.relay.status()
        self.assertEqual(status['live'], 3)
        self.assertGreaterEqual(status['tx'], 2)

    def test_oversized_datagrams_are_dropped(self):
        self.b.sendto(b'hello', self.addr)
        time.sleep(0.1)
        self.a.sendto(b'x' * (MAX_DATAGRAM + 1), self.addr)
        time.sleep(0.2)
        self.assertEqual(drain(self.b), [])
        self.assertEqual(self.relay.status()['dropped'], 1)

    def test_a_port_in_use_is_reported_not_raised(self):
        other = MeshRelay(port=self.port, bind='127.0.0.1')
        try:
            other.start()
        except OSError:          # SO_REUSEADDR on UDP may allow it on some systems
            pass
        self.assertTrue(other.running or 'unavailable' in other.error)
        other.stop()


if __name__ == '__main__':
    unittest.main()
