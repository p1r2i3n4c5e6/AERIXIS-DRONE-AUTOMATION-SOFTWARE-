"""Pi without a time source (2026-11-19): away from Wi-Fi the Pi booted 4.5 days behind and the radio relay
silently dropped every GCS request (its time window), while MAVLink telemetry kept working: "mission manager
ERROR, download fails". The relay now follows the GCS clock from an AUTHENTIC frame, but never back to a GCS
time it has already seen (replay guard, kept in a file across reboots)."""
import json
import os
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

try:
    from as2_rescue_runtime.radio_rpc import RadioClient, RadioRelay
    from as2_rescue_runtime.radio import encode
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'as2_link'))
    from radio_rpc import RadioClient, RadioRelay
    from radio_codec import encode

TOKEN = 'c' * 40
DAY = 86400.0


class Manager:
    def __init__(self):
        runs = self.runs = {}

        class Handler(BaseHTTPRequestHandler):
            def _answer(self):
                runs[self.path] = runs.get(self.path, 0) + 1
                body = json.dumps({'ok': True, 'path': self.path}).encode()
                self.send_response(200); self.send_header('Content-Type', 'application/json'); self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                self._answer()

            def do_POST(self):
                self.rfile.read(int(self.headers.get('Content-Length', 0))); self._answer()

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.endpoint = 'http://127.0.0.1:%d' % self.server.server_address[1]


class Link:
    """GCS client <-> drone relay; `taps` records every request frame (what an eavesdropper could keep)."""

    def __init__(self, manager, clock_file, drone_offset):
        self.logs, self.taps = [], []
        self.client = RadioClient(self.client_send)
        self.relay = RadioRelay('drone0', TOKEN.encode(), lambda f: self.client.receive(1, f), manager.endpoint,
                                clock_file=clock_file, clock=lambda: time.time() + drone_offset, log=self.logs.append)

    def client_send(self, system, frame):
        self.taps.append(frame)
        self.relay.receive(frame)


PROFILE = dict(system_id=1, token=TOKEN, drone_id='drone0')


class RadioClock(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.clock_file = os.path.join(self.tmp.name, 'radio_clock.json')
        self.manager = Manager()

    def tearDown(self):
        self.manager.server.shutdown()
        self.tmp.cleanup()

    def test_drone_days_behind_follows_the_gcs(self):
        link = Link(self.manager, self.clock_file, -4.5 * DAY)
        try:
            self.assertTrue(link.client.request(PROFILE, '/api/mission/reconcile', body={}, timeout=10)['ok'])
            self.assertEqual(self.manager.runs.get('/api/mission/reconcile'), 1)
            self.assertAlmostEqual(link.relay.now(), time.time(), delta=3)
            self.assertEqual(len(link.logs), 1, link.logs)
            self.assertTrue(os.path.exists(self.clock_file), 'replay floor not kept')
            self.assertTrue(link.client.request(PROFILE, '/api/status', timeout=9)['ok'])
            self.assertEqual(len(link.logs), 1, 'clock must not move again once it agrees')
        finally:
            link.relay.close()

    def test_drone_minutes_behind_still_answers(self):
        # 2026-12-10, Pi 5 after a power cycle: 145 s behind is INSIDE the relay's window, so its clock does not
        # follow the GCS, and every reply (stamped drone time + 60 s) looked expired: "mission manager ERROR".
        link = Link(self.manager, self.clock_file, -145)
        try:
            self.assertTrue(link.client.request(PROFILE, '/api/status', timeout=9)['ok'])
            self.assertTrue(link.client.request(PROFILE, '/api/mission/reconcile', body={}, timeout=10)['ok'])
        finally:
            link.relay.close()

    def test_drone_ahead_follows_the_gcs(self):
        link = Link(self.manager, self.clock_file, +600)
        try:
            self.assertTrue(link.client.request(PROFILE, '/api/status', timeout=9)['ok'])
        finally:
            link.relay.close()

    def test_recorded_request_cannot_be_replayed_after_a_reboot(self):
        first = Link(self.manager, self.clock_file, -4.5 * DAY)
        first.client.request(PROFILE, '/api/mission/start', body={'id': 'm1'}, timeout=10)
        first.relay.close()
        self.assertEqual(self.manager.runs.get('/api/mission/start'), 1)
        recorded = list(first.taps)
        time.sleep(1.1)
        rebooted = Link(self.manager, self.clock_file, -4.5 * DAY)       # same floor file, clock behind again
        try:
            for frame in recorded:
                rebooted.relay.receive(frame)
            time.sleep(0.5)
            self.assertEqual(self.manager.runs.get('/api/mission/start'), 1, 'old recorded start ran again')
            self.assertEqual(rebooted.logs, [], 'an old frame moved the clock')
            self.assertTrue(rebooted.client.request(PROFILE, '/api/status', timeout=9)['ok'])   # the real GCS still gets in
        finally:
            rebooted.relay.close()

    def test_forged_frame_does_not_move_the_clock(self):
        link = Link(self.manager, self.clock_file, -4.5 * DAY)
        try:
            for frame in encode(dict(request_id='f' * 32, drone_id='drone0', path='/api/status'), b'x' * 40, time.time()):
                link.relay.receive(frame)
            self.assertEqual(link.relay.offset, 0.0)
            self.assertEqual(link.logs, [])
        finally:
            link.relay.close()



class RelayRepeats(unittest.TestCase):
    """A repeat of a COMPLETED request transfer (same frames, 2026-11-19) is answered from the reply cache, at most
    every 2 s - the GCS resends a big upload's frames when the reply was lost."""

    def test_completed_transfer_gets_the_cached_reply_again(self):
        manager = Manager()
        sent = []
        relay = RadioRelay('drone0', TOKEN.encode(), sent.append, manager.endpoint)
        try:
            frames = encode(dict(request_id='a' * 32, drone_id='drone0', path='/api/mission/cancel', body={}),
                            TOKEN.encode(), time.time(), ttl=60)
            for frame in frames:
                relay.receive(frame)
            deadline = time.time() + 5
            while not sent and time.time() < deadline:
                time.sleep(0.05)
            first = list(sent)
            self.assertTrue(first, 'no reply')
            for frame in frames:                     # the same frames again: reply lost at the GCS
                relay.receive(frame)
            time.sleep(0.5)
            self.assertEqual(sent, first + first, 'cached reply not resent exactly once')
            self.assertEqual(manager.runs.get('/api/mission/cancel'), 1)
        finally:
            relay.close(); manager.server.shutdown()


if __name__ == '__main__':
    unittest.main()
