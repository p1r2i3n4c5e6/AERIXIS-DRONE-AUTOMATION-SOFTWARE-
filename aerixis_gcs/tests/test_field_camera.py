"""Field camera window controller (2026-11-19): the GUI's "Camera window" button starts tools/camera_window.sh
on this laptop. One window at a time, a plain rtsp:// address only, no display = refused, close really stops it."""
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'backend'))
from field_camera import FieldCamera  # noqa: E402


class FieldCameraTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.args = Path(self.tmp.name) / 'args'
        self.script = Path(self.tmp.name) / 'fake_window.sh'
        self.script.write_text(f'#!/bin/bash\necho "$1" >> {self.args}\nsleep 30\n')
        self.cam = FieldCamera(script=self.script, log_path=Path(self.tmp.name) / 'log', env={'WAYLAND_DISPLAY': 'wayland-0', 'PATH': os.environ['PATH']})

    def tearDown(self):
        self.cam.close()
        self.tmp.cleanup()

    def test_open_once_then_close(self):
        self.assertEqual(self.cam.open(), 'opened')
        st = self.cam.status()
        self.assertTrue(st['running']); self.assertEqual(st['url'], 'rtsp://192.168.144.25:8554/main.264')
        self.assertEqual(self.cam.open(), 'already open')
        pid = self.cam.proc.pid
        time.sleep(0.3)
        self.assertEqual(self.args.read_text().split(), ['rtsp://192.168.144.25:8554/main.264'])
        self.assertEqual(self.cam.close(), 'closed')
        self.assertFalse(self.cam.status()['running'])
        with self.assertRaises(ProcessLookupError):
            os.kill(pid, 0)
        self.assertEqual(self.cam.close(), 'not open')

    def test_other_address_replaces_the_window(self):
        self.cam.open()
        first = self.cam.proc
        self.assertEqual(self.cam.open('rtsp://192.168.144.26:8554/main.264'), 'opened')
        self.assertIsNotNone(first.poll(), 'old window still running')
        self.assertEqual(self.cam.status()['url'], 'rtsp://192.168.144.26:8554/main.264')

    def test_bad_addresses_are_refused(self):
        for url in ('http://192.168.144.25/x', 'rtsp://x;rm -rf /', 'rtsp://a b', 'rtsp://h/$(id)', ''):
            if url == '':
                continue        # empty = the default camera
            with self.assertRaises(ValueError, msg=url):
                self.cam.open(url)
        self.assertIsNone(self.cam.proc)

    def test_no_display_is_refused(self):
        cam = FieldCamera(script=self.script, log_path=Path(self.tmp.name) / 'log2', env={'PATH': os.environ['PATH']})
        with self.assertRaises(RuntimeError):
            cam.open()

    def test_window_closed_by_the_user_shows_closed(self):
        self.script.write_text('#!/bin/bash\nexit 0\n')
        self.cam.open()
        time.sleep(0.5)
        self.assertFalse(self.cam.status()['running'])


if __name__ == '__main__':
    unittest.main()
