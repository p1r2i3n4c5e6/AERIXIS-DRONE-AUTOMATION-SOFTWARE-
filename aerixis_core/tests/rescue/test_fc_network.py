"""fc_network: which FC is on Ethernet and whether the Pi owns the address it sends DDS to (2026-11-16)."""
import socket
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'aerixis/onboard_tools'))
import fc_network  # noqa: E402

FC_MAC = bytes.fromhex('d20298000001')
PI_MAC = bytes.fromhex('88a29e000002')


def udp_frame(src, dst, sport, dport, payload, src_mac=FC_MAC):
    ip = struct.pack('!BBHHHBBH4s4s', 0x45, 0, 20 + 8 + len(payload), 0, 0, 64, 17, 0,
                     socket.inet_aton(src), socket.inet_aton(dst))
    udp = struct.pack('!HHHH', sport, dport, 8 + len(payload), 0)
    return b'\xff' * 6 + src_mac + b'\x08\x00' + ip + udp + payload


def arp_request(sender, target, src_mac=FC_MAC):
    arp = struct.pack('!HHBBH6s4s6s4s', 1, 0x0800, 6, 4, 1, src_mac, socket.inet_aton(sender), b'\0' * 6,
                      socket.inet_aton(target))
    return b'\xff' * 6 + src_mac + b'\x08\x06' + arp


HEARTBEAT_V2 = bytes([0xFD, 9, 0, 0, 0, 1, 1, 0, 0, 0]) + b'\0' * 11   # system 1, msg 0


class ParseFrames(unittest.TestCase):
    def fold(self, frames, own_macs=('88:a2:9e:00:00:02',), port=8888):
        seen = {}
        for frame in frames:
            fc_network.parse_frame(frame, set(own_macs), port, seen)
        return seen

    def test_heartbeat_and_dds_to_the_agent(self):
        seen = self.fold([udp_frame('192.168.1.10', '192.168.1.255', 14550, 14550, HEARTBEAT_V2),
                          udp_frame('192.168.1.10', '192.168.1.50', 40000, 8888, b'xrce')])
        fc = seen['192.168.1.10']
        self.assertEqual(fc['mavlink'], dict(system_id=1, port=14550))
        self.assertEqual(fc['dds_to'], {'192.168.1.50:8888'})

    def test_fc_asking_for_a_missing_agent_address_is_reported(self):
        # The Aeromind6X case: the Pi had no 192.168.1.50, so the FC only ARPs for it.
        seen = self.fold([udp_frame('192.168.1.10', '192.168.1.255', 14550, 14550, HEARTBEAT_V2),
                          arp_request('192.168.1.10', '192.168.1.50')])
        self.assertEqual(seen['192.168.1.10']['asks_for'], {'192.168.1.50'})

    def test_own_frames_are_ignored(self):
        seen = self.fold([udp_frame('192.168.1.50', '192.168.1.10', 8888, 40000, b'x', src_mac=PI_MAC)])
        self.assertEqual(seen, {})


if __name__ == '__main__':
    unittest.main()
