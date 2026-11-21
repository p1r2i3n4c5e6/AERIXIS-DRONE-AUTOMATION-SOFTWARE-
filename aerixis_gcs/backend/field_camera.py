"""Field drone camera window (2026-11-19): the drone camera's RTSP video in its own window on this laptop, over an
IP radio link (SIYI MK15 air unit + HM30 ground unit). Runs tools/camera_window.sh (GStreamer, low latency,
read-only: it never uses the camera's control port, which the Pi's tracker needs for the gimbal).
One window at a time; the GCS server opens and closes it for the GUI's "Camera window" button."""
import os
import re
import signal
import subprocess
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'tools' / 'camera_window.sh'
DEFAULT_URL = 'rtsp://192.168.144.25:8554/main.264'
# Passed as one argument (no shell), still kept to a plain rtsp://host[:port]/path.
URL_RE = re.compile(r'^rtsp://[A-Za-z0-9.\-]{1,253}(:\d{1,5})?(/[A-Za-z0-9._\-/]{0,200})?$')


class FieldCamera:
    def __init__(self, script=SCRIPT, log_path=None, env=None):
        self.script = Path(script)
        self.env = env if env is not None else os.environ
        self.log_path = Path(log_path or Path(self.env.get('XDG_RUNTIME_DIR') or '/tmp') / 'aerixis_camera_window.log')
        self.proc = None
        self.url = None
        self.lock = threading.Lock()

    def status(self):
        with self.lock:
            running = self.proc is not None and self.proc.poll() is None
            return {'running': running, 'url': self.url if running else None}

    def open(self, url=None):
        url = (url or DEFAULT_URL).strip()
        if not URL_RE.match(url):
            raise ValueError('Camera address must look like rtsp://192.168.144.25:8554/main.264')
        if not (self.env.get('DISPLAY') or self.env.get('WAYLAND_DISPLAY')):
            raise RuntimeError('The GCS server has no desktop display: start it from your desktop session')
        if not self.script.exists():
            raise RuntimeError(f'{self.script} is missing')
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                if url == self.url:
                    return 'already open'
                self._stop()
            with open(self.log_path, 'ab') as log:
                self.proc = subprocess.Popen(['bash', str(self.script), url], stdin=subprocess.DEVNULL, stdout=log,
                                             stderr=subprocess.STDOUT, start_new_session=True, cwd=str(ROOT),
                                             env=dict(self.env))
            self.url = url
            return 'opened'

    def close(self):
        with self.lock:
            was_open = self.proc is not None and self.proc.poll() is None
            self._stop()
            return 'closed' if was_open else 'not open'

    def _stop(self):
        proc, self.proc, self.url = self.proc, None, None
        if proc is None or proc.poll() is not None:
            return
        for sig, wait in ((signal.SIGINT, 3), (signal.SIGKILL, 2)):   # the script and its player are one group
            try:
                os.killpg(proc.pid, sig)
                proc.wait(timeout=wait)
                return
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                continue
