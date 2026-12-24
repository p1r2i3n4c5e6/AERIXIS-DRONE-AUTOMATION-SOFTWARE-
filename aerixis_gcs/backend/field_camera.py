"""Field drone camera window (2026-11-19): the drone camera's RTSP video in its own window on this laptop, over an
IP radio link (SIYI MK15 air unit + HM30 ground unit). Linux runs backend/camera_window.sh (GStreamer, low latency); Windows,
and Linux without GStreamer, use VLC, mpv or ffplay, whichever is installed (2026-12-24).
Read-only: it never uses the camera's control port, which the Pi's tracker needs for the gimbal.
One window at a time; the GCS server opens and closes it for the GUI's "Camera window" button."""
import os
import re
import shutil
import signal
import socket
import subprocess
import threading
from pathlib import Path

import osnet

SCRIPT = Path(__file__).resolve().parent / 'camera_window.sh'
TITLE = 'AERIXIS camera'
DEFAULT_URL = 'rtsp://192.168.144.25:8554/main.264'
# Passed as one argument (no shell), still kept to a plain rtsp://host[:port]/path.
URL_RE = re.compile(r'^rtsp://[A-Za-z0-9.\-]{1,253}(:\d{1,5})?(/[A-Za-z0-9._\-/]{0,200})?$')


def describe(url, timeout=2.0):
    """What an RTSP camera says about its video (its own address, H.264 or H.265), '' when it does not answer. Opens no video."""
    host, _, port = url[7:].split('/')[0].partition(':')
    text = b''
    try:
        with socket.create_connection((host, int(port or 554)), timeout=timeout) as link:
            link.settimeout(timeout)
            link.sendall(f'DESCRIBE {url} RTSP/1.0\r\nCSeq: 2\r\nAccept: application/sdp\r\nUser-Agent: AERIXIS\r\n\r\n'.encode())
            while len(text) < 16000 and b'm=video' not in text:
                part = link.recv(4096)
                if not part:
                    break
                text += part
            if b'a=rtpmap' not in text:
                text += link.recv(4096)
    except (OSError, ValueError):
        pass
    return text.decode('utf-8', 'replace')


def player(url, env, windows=osnet.WINDOWS):
    """The command of an installed video player for live video, or None. Always over TCP: Windows Firewall drops the camera's UDP
    video to a player it does not know, and through an MK15 UDP lost 14-30 % of the packets."""
    folders = [Path(env[v]) / 'VideoLAN' / 'VLC' / 'vlc.exe' for v in ('PROGRAMFILES', 'PROGRAMFILES(X86)', 'LOCALAPPDATA') if env.get(v)] if windows else []
    vlc = shutil.which('vlc', path=env.get('PATH')) or next((str(p) for p in folders if p.is_file()), None)
    if vlc:
        return [vlc, '--no-one-instance', '--no-video-title-show', '--rtsp-tcp', '--network-caching=150', '--drop-late-frames', '--skip-frames',
                '--video-title', TITLE, url]
    mpv = shutil.which('mpv', path=env.get('PATH'))
    if mpv:
        return [mpv, '--profile=low-latency', '--untimed', '--rtsp-transport=tcp', '--force-window=immediate', f'--title={TITLE}', url]
    ffplay = shutil.which('ffplay', path=env.get('PATH'))
    if ffplay:
        return [ffplay, '-loglevel', 'error', '-fflags', 'nobuffer', '-flags', 'low_delay', '-framedrop', '-rtsp_transport', 'tcp', '-window_title', TITLE, url]
    return None


class FieldCamera:
    def __init__(self, script=SCRIPT, log_path=None, env=None, windows=osnet.WINDOWS):
        self.script, self.windows = Path(script), windows
        self.env = env if env is not None else os.environ
        folder = self.env.get('LOCALAPPDATA') or str(Path.home()) if windows else self.env.get('XDG_RUNTIME_DIR') or '/tmp'
        self.log_path = Path(log_path or Path(folder, 'AERIXIS' if windows else '', 'aerixis_camera_window.log'))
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
        command = self.command(url)
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                if url == self.url:
                    return 'already open'
                self._stop()
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            with open(self.log_path, 'ab') as log:
                self.proc = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                             start_new_session=True, env=dict(self.env, AERIXIS_GCS_PID=str(os.getpid())))
            self.url = url
            return 'opened'

    def command(self, url):
        """What shows the video on this computer, or an error that says what to install."""
        if not self.windows:
            if not (self.env.get('DISPLAY') or self.env.get('WAYLAND_DISPLAY')):
                raise RuntimeError('The GCS server has no desktop display: start it from your desktop session')
            if self.script.exists() and (self.script != SCRIPT or shutil.which('gst-launch-1.0', path=self.env.get('PATH'))):
                return ['bash', str(self.script), url]
        command = player(url, self.env, self.windows)
        if command is None:
            raise RuntimeError('No video player found. ' + ('Install VLC (videolan.org), then press the button again.' if self.windows else
                               'Install one in a terminal: sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-libav') +
                               ' Live detection works without it.')
        return command

    def close(self):
        with self.lock:
            was_open = self.proc is not None and self.proc.poll() is None
            self._stop()
            return 'closed' if was_open else 'not open'

    def _stop(self):
        proc, self.proc, self.url = self.proc, None, None
        if proc is None or proc.poll() is not None:
            return
        if self.windows:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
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
