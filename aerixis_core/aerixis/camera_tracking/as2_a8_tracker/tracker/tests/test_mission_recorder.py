"""Mission video recorder (as2_link.MissionRecorder, 2026-11-12): started and stopped by the mission,
stops by itself when nobody is tracked any more. No camera or video codec needed."""
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from as2_link import MissionRecorder  # noqa: E402


class FakeWriter:
    def __init__(self, path, size):
        self.path, self.size, self.frames, self.released = path, size, [], False

    def write(self, frame):
        self.frames.append(frame.shape)

    def release(self):
        self.released = True


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.t = 100.0
        self.tmp = tempfile.TemporaryDirectory()
        self.writers = []
        def factory(path, size):
            self.writers.append(FakeWriter(path, size))
            return self.writers[-1]
        self.rec = MissionRecorder(folder=self.tmp.name, clock=lambda: self.t, writer_factory=factory)
        self.frame = np.zeros((720, 1280, 3), np.uint8)

    def tearDown(self):
        self.tmp.cleanup()

    def feed(self, n, locked=True, dt=0.04):
        for _ in range(n):
            self.rec.write(self.frame, locked)
            self.t += dt

    def test_nothing_is_written_until_the_mission_asks(self):
        self.feed(50)
        self.assertEqual(self.writers, [])
        self.assertFalse(self.rec.telemetry()['recording'])

    def test_records_half_the_frames_scaled_down_and_stops_on_command(self):
        self.rec.command(True, 'L3/../x')
        self.feed(50)
        w = self.writers[0]
        self.assertEqual(len(w.frames), 25)                       # every 2nd frame
        self.assertEqual(w.size, (960, 540))
        self.assertEqual(w.frames[0][:2], (540, 960))
        self.assertIn('track-L3x-', Path(w.path).name)            # the name cannot leave the folder
        self.assertEqual(Path(w.path).parent, Path(self.tmp.name))
        self.assertTrue(self.rec.telemetry()['recording'])
        self.rec.command(False)
        self.assertTrue(w.released)
        self.feed(10)
        self.assertEqual(len(self.writers), 1)

    def test_stops_by_itself_when_nobody_is_tracked(self):
        self.rec.command(True, 'L1')
        self.feed(20)
        self.feed(int(21 / 0.04), locked=False)                   # 21 s without a lock
        self.assertTrue(self.writers[0].released)
        self.assertFalse(self.rec.wanted)

    def test_a_folder_that_cannot_be_written_does_not_stop_tracking(self):
        def broken(path, size):
            raise OSError('disk full')
        rec = MissionRecorder(folder=self.tmp.name, clock=lambda: self.t, writer_factory=broken)
        rec.command(True, 'L1')
        rec.write(self.frame, True); rec.write(self.frame, True)
        self.assertFalse(rec.wanted)
        self.assertIn('disk full', rec.telemetry()['record_error'])


if __name__ == '__main__':
    unittest.main()
