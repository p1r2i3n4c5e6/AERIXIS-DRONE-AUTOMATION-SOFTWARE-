"""Field camera window controller (2026-11-19): the GUI's "Camera window" button starts backend/camera_window.sh
on this laptop. One window at a time, a plain rtsp:// address only, no display = refused, close really stops it."""
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / d) for d in ('backend', 'as2_link')]
from field_camera import SCRIPT, FieldCamera, player  # noqa: E402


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

    def test_the_real_script_gives_up_when_the_ground_station_is_gone(self):
        """2026-12-24: it went on asking the camera every 2 s after the ground station was closed, for hours."""
        tools = Path(self.tmp.name) / 'bin'; tools.mkdir()
        (tools / 'gst-launch-1.0').write_text('#!/bin/sh\necho error; exit 1\n'); (tools / 'gst-launch-1.0').chmod(0o755)
        (tools / 'sleep').write_text('#!/bin/sh\nexec /bin/sleep 0.05\n'); (tools / 'sleep').chmod(0o755)
        gone = subprocess.Popen(['true']); gone.wait()
        for pid, ends in ((os.getpid(), False), (gone.pid, True)):
            p = subprocess.Popen(['bash', str(SCRIPT), 'rtsp://127.0.0.1:1/x'], stdout=subprocess.DEVNULL, start_new_session=True,
                                 env={'PATH': f'{tools}:{os.environ["PATH"]}', 'DISPLAY': ':0', 'AERIXIS_GCS_PID': str(pid)})
            try:
                p.wait(timeout=1.0); self.assertTrue(ends, 'it must keep trying while the ground station runs')
            except subprocess.TimeoutExpired:
                self.assertFalse(ends, 'still trying for nobody'); os.killpg(p.pid, signal.SIGKILL); p.wait()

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

    # Windows, and Linux without GStreamer (2026-12-24): the window came from a script that no package had, and that needs bash.
    def test_the_script_is_part_of_the_program(self):
        self.assertTrue(SCRIPT.is_file() and SCRIPT.parent.name == 'backend', 'tools/ is left out of every package')

    def test_windows_uses_an_installed_player_over_tcp(self):
        vlc = Path(self.tmp.name) / 'VideoLAN' / 'VLC' / 'vlc.exe'
        env = {'PROGRAMFILES': self.tmp.name, 'PATH': self.tmp.name, 'LOCALAPPDATA': self.tmp.name}
        cam = FieldCamera(env=env, windows=True)
        with self.assertRaisesRegex(RuntimeError, 'Install VLC'):
            cam.open()
        vlc.parent.mkdir(parents=True)
        vlc.write_text('#!/bin/bash\necho "$@" > "$(dirname "$0")/args"\nexec sleep 30\n')
        vlc.chmod(0o755)
        env['PATH'] = os.environ['PATH']
        self.assertEqual(cam.open('rtsp://192.168.43.1:8554/main.264'), 'opened')
        time.sleep(0.3)
        args = (vlc.parent / 'args').read_text()
        self.assertIn('--rtsp-tcp', args); self.assertTrue(args.strip().endswith('rtsp://192.168.43.1:8554/main.264'))
        self.assertEqual(cam.close(), 'closed'); self.assertFalse(cam.status()['running'])

    def test_every_player_gets_the_address_last(self):
        for name in ('vlc', 'mpv', 'ffplay'):
            folder = Path(self.tmp.name) / name; folder.mkdir()
            (folder / name).write_text('#!/bin/sh\n'); (folder / name).chmod(0o755)
            command = player('rtsp://192.168.144.25:8554/main.264', {'PATH': str(folder)}, windows=False)
            self.assertEqual((Path(command[0]).name, command[-1]), (name, 'rtsp://192.168.144.25:8554/main.264'))


if __name__ == '__main__':
    unittest.main()
