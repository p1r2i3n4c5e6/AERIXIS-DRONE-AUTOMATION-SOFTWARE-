"""Radio request resend (2026-11-18): a lost chunk at range used to fail the request after 25 s. The client
now resends the SAME request; the onboard relay answers repeats from its cache, so a command still runs
exactly once."""
import json
import os
import sys
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'as2_link'))
from radio_rpc import RadioClient, RadioRelay  # noqa: E402

TOKEN = 'k' * 40


class Manager:
    """Fake onboard mission manager: counts how often each path really ran."""

    def __init__(self, delay=0.0, big=False):
        runs = self.runs = {}

        class Handler(BaseHTTPRequestHandler):
            def _answer(self):
                runs[self.path] = runs.get(self.path, 0) + 1
                time.sleep(delay)
                body = json.dumps({'ok': True, 'path': self.path, 'run': runs[self.path],
                                   'pad': os.urandom(1500).hex() if big else ''}).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                self._answer()

            def do_POST(self):
                self.rfile.read(int(self.headers.get('Content-Length', 0)))
                self._answer()

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.endpoint = 'http://127.0.0.1:%d' % self.server.server_address[1]

    def close(self):
        self.server.shutdown()


class LossyLink:
    """Uplink and downlink frames; drop_up/drop_down decide per frame whether it is lost."""

    def __init__(self, drop_up, drop_down):
        self.drop_up, self.drop_down = drop_up, drop_down
        self.up = self.down = 0
        self.client = self.relay = None

    def client_send(self, system, frame):
        self.up += 1
        if not self.drop_up(self.up):
            self.relay.receive(frame)

    def relay_send(self, frame):
        self.down += 1
        if not self.drop_down(self.down):
            self.client.receive(1, frame)


def link_with(drop_up, drop_down, delay=0.0, big=False):
    manager = Manager(delay, big)
    link = LossyLink(drop_up, drop_down)
    link.client = RadioClient(link.client_send)
    link.relay = RadioRelay('drone0', TOKEN.encode(), link.relay_send, manager.endpoint)
    profile = dict(system_id=1, token=TOKEN, drone_id='drone0')
    return manager, link, profile


class ResendTests(unittest.TestCase):
    def test_lost_reply_is_recovered_and_command_runs_once(self):
        # The whole first reply is lost: the resend gets the cached reply, the start ran once.
        manager, link, profile = link_with(lambda n: False, lambda n: n <= 1)
        try:
            t0 = time.monotonic()
            result = link.client.request(profile, '/api/mission/start', body={'id': 'm1'}, timeout=25)
            self.assertEqual(result['path'], '/api/mission/start')
            self.assertEqual(manager.runs.get('/api/mission/start'), 1)
            self.assertLess(time.monotonic() - t0, 15)
        finally:
            link.relay.close(); manager.close()

    def test_lossy_downlink_reply_is_completed_from_repeats(self):
        """Every 3rd reply chunk is lost (the 2026-11-18 radio: 8 of 10, 8 of 11 arrived). The relay repeats the
        same frames, the client merges them: the status still arrives, well inside the 9 s status limit."""
        manager, link, profile = link_with(lambda n: False, lambda n: n % 3 == 0, big=True)
        try:
            t0 = time.monotonic()
            result = link.client.request(profile, '/api/status', timeout=9)
            self.assertTrue(result['ok'])
            self.assertGreater(link.down, 12, 'reply should span many chunks')
            self.assertLess(time.monotonic() - t0, 9)
            self.assertEqual(manager.runs.get('/api/status'), 1)
        finally:
            link.relay.close(); manager.close()

    def test_silent_aircraft_status_gives_up_after_first_wait(self):
        manager, link, profile = link_with(lambda n: True, lambda n: True)
        try:
            t0 = time.monotonic()
            with self.assertRaises(ValueError):
                link.client.request(profile, '/api/status', timeout=9)
            self.assertLess(time.monotonic() - t0, 7.0)
        finally:
            link.relay.close(); manager.close()

    def test_lost_status_request_is_resent_once(self):
        manager, link, profile = link_with(lambda n: n == 1, lambda n: False)
        try:
            t0 = time.monotonic()
            self.assertTrue(link.client.request(profile, '/api/status', timeout=9)['ok'])
            self.assertLess(time.monotonic() - t0, 6.0)
            self.assertEqual(manager.runs.get('/api/status'), 1)
        finally:
            link.relay.close(); manager.close()

    def test_lost_request_is_resent(self):
        manager, link, profile = link_with(lambda n: n == 1, lambda n: False)
        try:   # a command whose request frame was lost: resent, runs once
            self.assertTrue(link.client.request(profile, '/api/mission/reconcile', body={}, timeout=25)['ok'])
            self.assertEqual(manager.runs.get('/api/mission/reconcile'), 1)
        finally:
            link.relay.close(); manager.close()

    def test_slow_command_is_not_run_twice(self):
        # The manager takes 7 s (longer than one wait): resends arrive while it runs and are ignored.
        manager, link, profile = link_with(lambda n: False, lambda n: False, delay=7.0)
        try:
            link.client.request(profile, '/api/mission/cancel', body={}, timeout=25)
            self.assertEqual(manager.runs.get('/api/mission/cancel'), 1)
        finally:
            link.relay.close(); manager.close()

    def test_dead_link_still_times_out(self):
        manager, link, profile = link_with(lambda n: True, lambda n: True)
        try:
            t0 = time.monotonic()
            with self.assertRaises(ValueError):
                link.client.request(profile, '/api/status', timeout=8)
            self.assertLess(time.monotonic() - t0, 10)
            self.assertEqual(manager.runs, {})
        finally:
            link.relay.close(); manager.close()



class UploadTests(unittest.TestCase):
    """2026-11-19 ("connects, disconnects, unable to upload"): a resend re-encoded the request under a NEW transfer
    id, so a big upload started from zero on every try and the relay only recognised a repeat once the whole
    upload had arrived again. Now the SAME frames are resent: gaps fill, a finished upload is answered from the
    reply cache. The mission is staged exactly once."""

    BODY = {'xml': os.urandom(4000).hex()}

    def test_large_upload_over_lossy_uplink_completes(self):
        manager, link, profile = link_with(lambda n: n % 5 == 0, lambda n: False)     # every 5th uplink frame lost
        try:
            self.assertTrue(link.client.request(profile, '/api/mission/stage', body=self.BODY, timeout=25)['ok'])
            self.assertGreater(link.up, 30, 'upload should span many frames')
            self.assertEqual(manager.runs.get('/api/mission/stage'), 1)
        finally:
            link.relay.close(); manager.close()

    def test_lost_reply_of_an_upload_is_answered_from_the_cache(self):
        # Upload arrives and runs; its reply is lost; every resend then loses one uplink frame.
        from radio_codec import HEADER
        manager, link, profile = link_with(lambda n: False, lambda n: n == 1)
        attempts = [0]

        def client_send(system, frame):
            index = HEADER.unpack(frame[:HEADER.size])[2]
            if index == 0:
                attempts[0] += 1
            link.up += 1
            if not (attempts[0] >= 2 and index == 3):
                link.relay.receive(frame)
        link.client.send = client_send
        try:
            self.assertTrue(link.client.request(profile, '/api/mission/stage', body=self.BODY, timeout=25)['ok'])
            self.assertEqual(manager.runs.get('/api/mission/stage'), 1)
        finally:
            link.relay.close(); manager.close()


if __name__ == '__main__':
    unittest.main()
