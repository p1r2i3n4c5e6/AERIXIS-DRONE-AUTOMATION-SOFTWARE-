"""Link quality and upload progress for the operator (2026-11-19): link % from the MAVLink sequence numbers of
each aircraft (lost = gaps), and chunks/bytes/speed/phase of the last upload or command over the link."""
import os
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'as2_link'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from mavlink_bridge import MavlinkBridge  # noqa: E402
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402


def stream(count, lost_every=0):
    """`count` heartbeats from system 1 / component 190; every `lost_every`-th one is lost on the way."""
    enc = mavlink.MAVLink(None, srcSystem=1, srcComponent=190)
    out = b''
    for n in range(1, count + 1):
        packet = enc.heartbeat_encode(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_GENERIC, 0, 0, 0).pack(enc)
        enc.seq = (enc.seq + 1) % 256   # pack() does not advance it; send() does (as the gateway uses)
        if not (lost_every and n % lost_every == 0):
            out += packet
    return out


class LinkQuality(unittest.TestCase):
    def setUp(self):
        self.bridge = MavlinkBridge('127.0.0.1', 0, '127.0.0.1', 0, 47.0, 8.0, 488.0, diagnostics_port=0)

    def tearDown(self):
        self.bridge.close()

    def feed(self, data):
        with self.bridge.lock:
            for msg in self.bridge._radio_frames(data):
                self.bridge._handle(msg)

    def test_every_tenth_packet_lost_reads_90_percent(self):
        self.feed(stream(201, lost_every=10))   # ends on a received packet: a loss shows at the next one
        state = self.bridge.state_snapshot()
        self.assertEqual(state['systems']['1']['link_pct'], 90)
        self.assertEqual(state['link_quality'], 90)
        self.assertEqual(state['systems']['1']['link_lost'], 20)

    def test_clean_link_reads_100_and_silence_reads_0(self):
        self.feed(stream(50))
        self.assertEqual(self.bridge.state_snapshot()['link_quality'], 100)
        entry = self.bridge.systems[1]
        self.assertEqual(self.bridge._link_quality(entry, time.monotonic() + 4)[0], 0)

    def test_link_back_after_silence_calls_the_hook_once(self):
        calls = []
        self.bridge.on_link_back = calls.append
        self.feed(stream(5))
        self.assertEqual(calls, [], 'no hook while packets keep coming')
        self.bridge.systems[1]['last_rx'] -= 6.0           # 6 s of silence (cable out)
        self.feed(stream(3))
        self.assertEqual(calls, [1])

    def test_no_packets_yet_is_unknown(self):
        self.assertIsNone(self.bridge.state_snapshot()['link_quality'])


class UploadProgress(unittest.TestCase):
    def test_upload_reports_chunks_bytes_speed_and_done(self):
        from test_radio_resend import link_with
        manager, link, profile = link_with(lambda n: False, lambda n: False)
        seen = []
        stop = threading.Event()

        def sample():
            while not stop.is_set():
                p = link.client.progress()
                if p:
                    seen.append(p)
                time.sleep(0.02)
        sampler = threading.Thread(target=sample, daemon=True)
        sampler.start()
        try:
            body = {'xml': os.urandom(3000).hex()}
            link.client.request(profile, '/api/mission/stage', body=body, timeout=25)
            stop.set(); sampler.join(1)
            final = link.client.progress()
            self.assertEqual(final['phase'], 'done'); self.assertTrue(final['ok'])
            self.assertEqual(final['path'], '/api/mission/stage')
            self.assertEqual(final['sent'], final['frames']); self.assertGreater(final['frames'], 10)
            self.assertEqual(final['sent_bytes'], final['bytes']); self.assertGreater(final['raw_bytes'], final['bytes'])
            self.assertGreater(final['kbps'], 0)
            sending = [p for p in seen if p['phase'] == 'sending' and 0 < p['sent'] < p['frames']]
            self.assertTrue(sending, 'no progress seen while sending')
            link.client.request(profile, '/api/status', timeout=9)
            self.assertEqual(link.client.progress()['path'], '/api/mission/stage', 'status polls must not replace it')
        finally:
            stop.set(); link.relay.close(); manager.close()


if __name__ == '__main__':
    unittest.main()
