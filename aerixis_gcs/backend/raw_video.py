"""Raw feed (2026-12-24): every drone camera in one window, straight from the cameras and never through a drone computer.

One video program per camera (GStreamer; ffmpeg or VLC where that is missing) turns its RTSP video into JPEG pictures, and only
while somebody watches. The page gets all cameras over ONE connection, because a browser opens only six to one address:

    kind (1 byte) | camera (1 byte) | length (4 bytes, big endian) | data
    kind 0 = the cameras and how they are doing (JSON, once per second), kind 1 = one picture (JPEG)

Only the newest picture of a camera is kept: a slow page or tablet skips pictures, it never falls behind.
Read-only: the camera's control port belongs to the drone computer's tracker.
"""
import ipaddress
import json
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import tempfile
import threading
import time
from collections import deque
from pathlib import Path

import hardware
import osnet
from field_camera import DEFAULT_URL, URL_RE, describe
from gatekeeper import security_headers

MOST = 9                      # cameras in one window
LIST, PICTURE = 0, 1
STUCK_S = 2.5                 # no picture for this long: start again. When the link is crowded for a moment, the A8 stops sending on
                              # that connection for good; only a new one brings its video back (measured behind an HM30).
START_S = 14.0                # the first picture may take longer: a radio link, and an H.265 stream starts with a whole picture
VLC_START_S = 25.0            # VLC takes longer: on its first start it reads all its parts, and it holds the first pictures back
KEEP_S = 4.0                  # after the last viewer: a page that is reloaded finds its video still running
RETRY_S = 2.0                 # a camera that does not answer is asked again after this long
AGAIN_S = 0.3                 # and one that just stopped, after this long
APT = 'sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-libav'


def camera_url(text):
    """A camera address typed by the operator: only rtsp://, and only on a private network."""
    text = str(text or '').strip()
    if not URL_RE.match(text):
        return ''
    try:
        return text if ipaddress.ip_address(text[7:].split('/')[0].split(':')[0]).is_private else ''
    except ValueError:
        return ''


def program(url, size, codec='', env=os.environ, windows=osnet.WINDOWS):
    """(command, port): what turns this camera into JPEG pictures on this computer. Pictures come out of the program itself, or
    (VLC) from this port of this computer. (None, 0) when nothing is installed. Always TCP: over Wi-Fi UDP lost 14-30 %.

    codec, "H265/96" from the camera's description: the decoder then starts at the first whole picture. The A8 sends one every two
    seconds, and until then the decoder showed a green window (it takes its settings from the description and starts too early)."""
    path, (width, height) = env.get('PATH'), size
    gst = shutil.which('gst-launch-1.0', path=path)
    if gst:
        name, _, payload = codec.partition('/')
        clean = ['capssetter', 'replace=true', f'caps=application/x-rtp,media=video,clock-rate=90000,encoding-name={name},payload={payload}', '!'] if name else []
        return [gst, '-q', 'rtspsrc', f'location={url}', 'protocols=tcp', 'latency=100', 'tcp-timeout=5000000', '!', *clean, 'decodebin', '!',
                'queue', 'max-size-buffers=2', 'leaky=downstream', '!', 'videoconvert', '!', 'videoscale', '!', 'videoconvert', '!',
                # The colours of a JPEG picture: full range, BT.601. Without it black came out as dark grey.
                f'video/x-raw,format=I420,colorimetry=1:4:7:1,width={width},height={height}', '!',
                'jpegenc', 'quality=80', '!', 'multipartmux', 'boundary=aerixis', '!', 'fdsink', 'fd=1'], 0
    ffmpeg = shutil.which('ffmpeg', path=path)
    if ffmpeg:
        return [ffmpeg, '-loglevel', 'error', '-nostdin', '-rtsp_transport', 'tcp', '-fflags', 'nobuffer', '-flags', 'low_delay', '-i', url, '-an',
                '-vf', f'scale={width}:{height}:force_original_aspect_ratio=decrease', '-q:v', '5', '-f', 'mpjpeg', 'pipe:1'], 0
    folders = [Path(env[v]) / 'VideoLAN' / 'VLC' / 'vlc.exe' for v in ('PROGRAMFILES', 'PROGRAMFILES(X86)', 'LOCALAPPDATA') if env.get(v)] if windows else []
    vlc = shutil.which('vlc', path=path) or next((str(p) for p in folders if p.is_file()), None)
    if vlc:
        with socket.socket() as free:                      # Windows programs with a window have no usable output of their own
            free.bind(('127.0.0.1', 0))
            port = free.getsockname()[1]
        quiet = ['--dummy-quiet'] if windows else []       # only Windows knows it: without it VLC opens a black text window
        # Pictures decoded by the graphics card cannot be turned into JPEG there, so the processor decodes them. strict=-1: newer
        # versions of VLC refuse to make JPEG from a camera's video without it, and then never send a picture (2026-12-25).
        return [vlc, '-I', 'dummy', *quiet, '--no-one-instance', '--rtsp-tcp', '--network-caching=150', '--sout-mux-caching=100',
                '--avcodec-hw=none', '--no-audio', url, '--sout',
                f'#transcode{{vcodec=MJPG,venc=avcodec{{strict=-1}},vb=8000,width={width},height={height},acodec=none}}:standard{{access=http,mux=mpjpeg,dst=127.0.0.1:{port}/}}'], port
    return None, 0


def codec_of(description):
    """"H265/96" (its name and its number in the stream) of H.264 or H.265 video, else ''."""
    found = re.search(r'^a=rtpmap:(\d{1,3}) (H26[45])/90000', description, re.M)
    return f'{found.group(2)}/{found.group(1)}' if found else ''


def pictures(stream):
    """The JPEG pictures of a multipart stream (GStreamer, ffmpeg and VLC write it with different headers)."""
    size = 0
    while True:
        line = stream.readline(2048)
        if not line:
            return
        name, _, value = line.partition(b':')
        if name.strip().lower() == b'content-length' and value.strip().isdigit():
            size = int(value)
        elif not line.strip() and size:
            data = stream.read(size) if size <= 8_000_000 else b''
            if len(data) < size:
                return
            yield data
            size = 0


class Pull:
    """One camera, from its first viewer until a few seconds after the last one."""
    def __init__(self, url, size, arrived, make=program, ask=describe):
        self.url, self.size, self.arrived, self.make, self.ask = url, size, arrived, make, ask
        self.picture, self.number, self.state, self.why = None, 0, 'wait', ''
        self.times = deque(maxlen=60)
        self.stops = deque(maxlen=20)     # when it stopped by itself
        self.flat = False                 # its pictures use only the brightness 16 to 235, as VLC makes them: the page spreads them again
        self.viewers, self.left, self.started = set(), time.monotonic(), time.monotonic()
        self.running, self.proc, self.patience = True, None, START_S
        self.thread = threading.Thread(target=self._run, name='raw-video', daemon=True)
        self.thread.start()

    def _pictures(self, proc, port):
        """The pictures of the program, from its output or from its port on this computer. VLC hangs up after ten seconds without a
        picture, and on a slow computer its first one takes longer than that: then its port is opened again."""
        if not port:
            yield from pictures(proc.stdout)
            return
        before, end = self.number, time.monotonic() + self.patience
        while self.running and proc.poll() is None and self.number == before and time.monotonic() < end:
            try:
                with socket.create_connection(('127.0.0.1', port), timeout=2) as link, link.makefile('rb') as stream:
                    link.settimeout(self.patience + 5)         # stuck() decides when it takes too long
                    link.sendall(b'GET / HTTP/1.0\r\n\r\n')
                    yield from pictures(stream)
            except OSError:
                pass                                           # not open yet, or hung up
            if self.number == before:
                time.sleep(0.2)

    def _lost(self, why):
        self.state, self.why = 'lost', why
        with self.arrived:
            self.arrived.notify_all()
        time.sleep(RETRY_S)

    def _run(self):
        plain = False                     # a camera that never repeats its settings needs the ones from its description
        while self.running:
            description = self.ask(self.url)
            if not description:
                self._lost('The camera does not answer.')
                continue
            command, port = self.make(self.url, self.size, '' if plain else codec_of(description))
            if command is None:
                self._lost('No video program on this computer. ' + ('Install VLC (videolan.org).' if osnet.WINDOWS else APT))
                continue
            self.started, before, self.patience = time.monotonic(), self.number, VLC_START_S if port else START_S
            with tempfile.TemporaryFile() as said:
                try:
                    self.proc = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=said, start_new_session=not osnet.WINDOWS,
                                                 creationflags=osnet.NO_WINDOW)
                    for data in self._pictures(self.proc, port):
                        self._keep(data)
                        if not self.running:
                            break
                except OSError as exc:
                    said.write(str(exc).encode())
                self._kill()
                said.seek(0)
                text = said.read(20000).decode('utf-8', 'replace')
            if self.running and self.number > before:         # it worked until now: straight away again
                self.stops.append(time.monotonic())
                self.state, self.why = 'wait', ''
                time.sleep(AGAIN_S)
            elif self.running:
                plain = not plain
                self._lost('The video decoder is missing. ' + APT if 'missing' in text and 'plug' in text else 'The video stopped.')

    def _keep(self, data):
        self.picture, self.flat = data, b'CS=ITU601' in data[:800]
        self.number += 1
        self.state, self.why = 'live', ''
        self.times.append(time.monotonic())
        with self.arrived:
            self.arrived.notify_all()

    def rate(self):
        """Pictures per second, over the last two seconds."""
        now = time.monotonic()
        return round(sum(1 for t in list(self.times) if now - t <= 2.0) / 2)

    def shaky(self):
        """It stopped three times or more within the last minute: something disturbs the link."""
        now = time.monotonic()
        return sum(1 for t in list(self.stops) if now - t < 60) >= 3

    def stuck(self, now):
        last = max(self.times[-1] if self.times else 0, self.started)
        fresh = bool(self.times) and self.times[-1] >= self.started
        return self.proc is not None and now - last > (STUCK_S if fresh else self.patience)

    def _kill(self):
        proc = self.proc
        if proc is None or proc.poll() is not None:
            return
        try:
            proc.kill() if osnet.WINDOWS else os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(3)
        except (OSError, subprocess.TimeoutExpired):
            pass

    def close(self):
        self.running = False
        self._kill()


class RawVideo:
    def __init__(self, cameras, make=program, light=None, ask=describe):
        """cameras() -> [{id, name, radio, drone, address, url}], see netscan.Scanner.cameras."""
        self.cameras, self.make, self.ask = cameras, make, ask
        self.light = light if light is not None else lambda: hardware.specs()['recommended'] == 'light'
        self.arrived = threading.Condition()
        self.lock = threading.Lock()
        self.pulls = {}                       # url -> Pull
        self.running, self.keeper = True, None

    # ------------------------------------------------------------------------------------------- cameras
    def found(self, custom='', guess=True):
        """The cameras for one viewer: what the network scan found, plus an address the operator typed. When the scan knows none
        (it pauses while a drone is armed), the A8's own address is tried if this computer has a way to it."""
        out = [c for c in self.cameras() if URL_RE.match(c['url'])][:MOST]
        extra = camera_url(custom)
        if guess and not extra and not out and osnet.path_rank('192.168.144.25') < 4:
            extra = DEFAULT_URL
        if extra and extra not in [c['url'] for c in out]:
            address = extra[7:].split('/')[0].split(':')[0]
            out.append(dict(id=extra, name='Camera', radio='', drone='', address=address, url=extra))
        return out

    def _pull(self, url, many, viewer):
        with self.lock:
            pull = self.pulls.get(url)
            if pull is None and self.running:
                size = (960, 540) if many or self.light() else (1280, 720)
                pull = self.pulls[url] = Pull(url, size, self.arrived, self.make, self.ask)
                if self.keeper is None or not self.keeper.is_alive():
                    self.keeper = threading.Thread(target=self._keep, name='raw-video-keeper', daemon=True)
                    self.keeper.start()
            if pull is not None:
                pull.viewers.add(viewer)
            return pull

    def _leave(self, viewer):
        with self.lock:
            for pull in self.pulls.values():
                if viewer in pull.viewers:
                    pull.viewers.discard(viewer)
                    pull.left = time.monotonic()

    def _keep(self):
        """Ends what nobody watches any more and restarts what is stuck, until nothing is left."""
        while True:
            time.sleep(0.5)
            now = time.monotonic()
            with self.lock:
                old = [url for url, p in self.pulls.items() if not p.viewers and now - p.left > KEEP_S or not self.running]
                ended = [self.pulls.pop(url) for url in old]
                stuck = [p for p in self.pulls.values() if p.stuck(now)]
                if not self.pulls:
                    self.keeper = None
                done = not self.pulls
            for pull in ended:
                pull.close()
            for pull in stuck:
                pull.state = 'wait'
                pull._kill()                       # its thread starts a new one
            if done:
                return

    def close(self):
        self.running = False
        with self.lock:
            pulls, self.pulls = list(self.pulls.values()), {}
        for pull in pulls:
            pull.close()

    # ------------------------------------------------------------------------------------------- viewers
    def serve(self, handler, custom=''):
        """Sends the stream to one page until it goes away."""
        handler.connection.settimeout(10)
        handler.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 400_000)      # two or three pictures: old ones must not queue up
        handler.send_response(200)
        for name, value in (('Content-Type', 'application/octet-stream'), ('Cache-Control', 'no-store'), *security_headers().items()):
            handler.send_header(name, value)
        handler.end_headers()
        shown, sent, order, next_list, viewer = {}, {}, [], 0.0, object()

        def send(kind, index, data):
            handler.wfile.write(struct.pack('>BBI', kind, index, len(data)) + data)
        try:
            while self.running:
                now = time.monotonic()
                if now >= next_list:
                    next_list = now + 1.0
                    # A camera that drops out keeps its place in the window: it comes back by itself. One that never worked goes.
                    found = {c['id']: c for c in self.found(custom, guess=not shown)}
                    shown = {i: found.get(i) or c for i, c in shown.items() if i in found or self.pulls.get(c['url']) and self.pulls[c['url']].number}
                    shown.update([(i, c) for i, c in found.items() if i not in shown][:MOST - len(shown)])
                    pulls = [self._pull(c['url'], len(shown) > 2, viewer) for c in shown.values()]
                    if order != list(shown):
                        order, sent = list(shown), {}
                    items = [dict({k: c[k] for k in ('id', 'name', 'radio', 'drone', 'address', 'url')}, state=p.state, why=p.why, rate=p.rate(), shaky=p.shaky(), flat=p.flat)
                             for c, p in zip(shown.values(), pulls) if p is not None]
                    send(LIST, 0, json.dumps(dict(cameras=items)).encode())
                fresh = [(i, p, p.number) for i, p in enumerate(pulls) if p is not None and p.number != sent.get(i, 0) and p.picture]
                for i, p, number in fresh:
                    send(PICTURE, i, p.picture)
                    sent[i] = number
                handler.wfile.flush()
                if not fresh:
                    with self.arrived:
                        if all(p is None or p.number == sent.get(i, 0) for i, p in enumerate(pulls)):
                            self.arrived.wait(0.25)
        except OSError:
            pass                                    # the page was closed
        finally:
            self._leave(viewer)
