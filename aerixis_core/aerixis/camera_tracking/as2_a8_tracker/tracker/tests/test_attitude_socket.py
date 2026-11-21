"""A8 mini answers to the port of the LATEST packet: the attitude reader must share the command socket
(found live 2026-11-17: 0x0D answers went to the controller's port, the reader got ~40 %)."""
import socket
import struct
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from as2_link import AttitudeReader  # noqa: E402
from siyi_startup import crc16  # noqa: E402


def frame(command, payload, sequence=0):
    body = b'\x55\x66\x02' + struct.pack('<HHB', len(payload), sequence, command) + payload
    return body + struct.pack('<H', crc16(body))


class FakeA8:
    """Answers 0x0D with an attitude and acknowledges 0x07 about 20 ms later, always to the sender of the
    LATEST packet at that moment (the A8 mini behaviour seen live)."""

    DELAY = 0.02

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 0))
        self.sock.settimeout(0.05)
        self.address = self.sock.getsockname()
        self.latest = None
        self.due = []                    # (send_at, reply)
        self.lock = threading.Lock()
        self.running = True
        self.threads = [threading.Thread(target=self.receive, daemon=True),
                        threading.Thread(target=self.answer, daemon=True)]
        for thread in self.threads:
            thread.start()

    def receive(self):
        while self.running:
            try:
                data, sender = self.sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                return
            reply = (frame(0x0D, struct.pack('<6h', 123, -200, 0, 0, 0, 0)) if data[7] == 0x0D
                     else frame(0x07, b'\x01'))
            with self.lock:
                self.latest = sender
                self.due.append((time.monotonic() + self.DELAY, reply))

    def answer(self):
        while self.running:
            now = time.monotonic()
            with self.lock:
                ready = [r for t, r in self.due if t <= now]
                self.due = [(t, r) for t, r in self.due if t > now]
                target = self.latest
            for reply in ready:
                try:
                    self.sock.sendto(reply, target)
                except OSError:
                    return
            time.sleep(0.002)

    def close(self):
        self.running = False
        self.sock.close()


class SharedSocket(unittest.TestCase):
    def setUp(self):
        self.a8 = FakeA8()
        self.control = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)   # the gimbal controller's
        self.stop = threading.Event()

        def speed_commands():                       # 0x07 at 100/s, like a busy gimbal loop
            while not self.stop.is_set():
                try:
                    self.control.sendto(frame(0x07, b'\x00\x00'), self.a8.address)
                except OSError:
                    return
                time.sleep(0.01)
        self.sender = threading.Thread(target=speed_commands, daemon=True)
        self.sender.start()

    def tearDown(self):
        self.stop.set()
        self.sender.join(timeout=1)
        self.a8.close()
        self.control.close()

    def fresh_samples(self, reader, seconds=1.5):
        fresh = 0
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            sample = reader.latest()
            if sample is not None and sample['age_s'] < 0.3:
                fresh += 1
            time.sleep(0.05)
        return fresh

    def test_own_socket_loses_the_answers_while_commands_flow(self):
        reader = AttitudeReader(*self.a8.address, rate_hz=10)
        try:
            self.assertLess(self.fresh_samples(reader), 10)          # old behaviour: mostly stale
        finally:
            reader.close()

    def test_shared_socket_gets_fresh_attitude(self):
        reader = AttitudeReader(*self.a8.address, rate_hz=10, sock=self.control, start=False)
        try:
            self.assertIsNone(reader.latest())                        # not reading before start()
            reader.start()
            fresh = self.fresh_samples(reader)
            self.assertGreater(fresh, 20)                             # nearly every 50 ms poll is fresh
            sample = reader.latest()
            self.assertAlmostEqual(sample['yaw'], 12.3, places=3)
            self.assertAlmostEqual(sample['pitch'], -20.0, places=3)
        finally:
            reader.close()
        self.control.sendto(b'x', self.a8.address)                    # shared socket left open


if __name__ == '__main__':
    unittest.main()
