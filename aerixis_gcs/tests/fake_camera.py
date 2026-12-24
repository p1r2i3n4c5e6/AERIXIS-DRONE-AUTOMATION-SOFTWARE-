"""A camera like the A8 mini, played by this computer (2026-12-24): H.265 video over RTSP, a whole picture only every two seconds.

    python tests/fake_camera.py                                          plays until Ctrl+C
    python tests/fake_camera.py http://127.0.0.1:8765 [picture.jpg]      checks the Raw feed of a running ground station with it

GitHub does that on Ubuntu (GStreamer) and on Windows (VLC) for every version (tools/github/aerixis-gcs.yml). The video, a ball that
moves over dark blue, is fake_camera.rtp: 50 pictures as RTP packets, each with its length in front (RFC 4571).
"""
import json
import socket
import struct
import sys
import threading
import time
import urllib.request
from pathlib import Path
from urllib.parse import quote

VIDEO = Path(__file__).with_suffix('.rtp')
PICTURES, STEP = 50, 3600                                     # 25 pictures per second on the 90 kHz clock
SDP = """v=0
o=- 1 1 IN IP4 {host}
s=Session streamed by "fake camera"
t=0 0
m=video 0 RTP/AVP 96
c=IN IP4 0.0.0.0
a=rtpmap:96 H265/90000
a=fmtp:96 sprop-vps=QAEMAf//AWAAAAMAkAAAAwAAAwBdloCQ;sprop-sps=QgEBAWAAAAMAkAAAAwAAAwBdoAKAgC0WWWpJMr/8AAQABagICAggAAADACAAAAMDIQ==;sprop-pps=RAHBcrRiQA==
a=control:track1
"""


def packets():
    data, at, out = VIDEO.read_bytes(), 0, []
    while at < len(data):
        size = struct.unpack('>H', data[at:at + 2])[0]
        out.append(data[at + 2:at + 2 + size])
        at += 2 + size
    return out


class FakeCamera:
    def __init__(self, host='127.0.0.1', port=0):
        self.packets, self.viewers, self.opened, self.lock = packets(), 0, 0, threading.Lock()
        self.server = socket.create_server((host, port))
        self.host, self.port = self.server.getsockname()[:2]
        self.url = f'rtsp://{self.host}:{self.port}/main.264'
        threading.Thread(target=self._accept, daemon=True).start()

    def __enter__(self): return self
    def __exit__(self, *a): self.close()
    def close(self): self.server.close()

    def _accept(self):
        while True:
            try:
                link, _ = self.server.accept()
            except OSError:
                return
            threading.Thread(target=self._talk, args=(link,), daemon=True).start()

    def _talk(self, link):
        reader, send, playing = link.makefile('rb'), threading.Lock(), threading.Event()
        try:
            while True:
                first = reader.read(1)
                if not first:
                    return
                if first == b'$':                              # the player's own reports, between its questions
                    reader.read(struct.unpack('>BH', reader.read(3))[1])
                    continue
                lines = [(first + reader.readline()).decode('latin-1').strip()]
                while lines[-1]:
                    lines.append(reader.readline().decode('latin-1').strip())
                method, heads = lines[0].split(' ')[0], {k.strip().lower(): v.strip() for k, _, v in (x.partition(':') for x in lines[1:-1])}
                status, extra, body = '200 OK', [], ''
                if method == 'OPTIONS':
                    extra = ['Public: OPTIONS, DESCRIBE, SETUP, PLAY, GET_PARAMETER, TEARDOWN']
                elif method == 'DESCRIBE':
                    body = SDP.format(host=self.host).replace('\n', '\r\n')
                    extra = [f'Content-Base: {self.url}/', 'Content-Type: application/sdp', f'Content-Length: {len(body)}']
                elif method == 'SETUP' and 'interleaved' in heads.get('transport', ''):
                    extra = ['Transport: RTP/AVP/TCP;unicast;interleaved=0-1;ssrc=00000001', 'Session: 12345678;timeout=60']
                elif method == 'SETUP':
                    status = '461 Unsupported Transport'
                elif method == 'PLAY':
                    extra = ['Session: 12345678', 'Range: npt=0.000-']
                with send:
                    link.sendall('\r\n'.join([f'RTSP/1.0 {status}', f"CSeq: {heads.get('cseq', '0')}", *extra, '', body]).encode())
                if method == 'PLAY' and not playing.is_set():
                    playing.set()
                    threading.Thread(target=self._play, args=(link, send), daemon=True).start()
                if method == 'TEARDOWN':
                    return
        except (OSError, struct.error):
            pass
        finally:
            for close in (lambda: link.shutdown(socket.SHUT_RDWR), reader.close, link.close):
                try:
                    close()
                except OSError:
                    pass

    def _play(self, link, send):
        with self.lock:
            self.viewers += 1; self.opened += 1
        try:
            began, number, skip = time.monotonic(), 0, 12 * STEP          # whoever comes in, comes in between two whole pictures
            for turn in range(100000):
                for p in self.packets:
                    at = turn * PICTURES * STEP + struct.unpack('>I', p[4:8])[0] - skip
                    if at < 0:
                        continue
                    time.sleep(max(0.0, began + at / 90000 - time.monotonic()))
                    data = p[:2] + struct.pack('>HI', number & 0xffff, at & 0xffffffff) + p[8:]
                    number += 1
                    with send:
                        link.sendall(struct.pack('>cBH', b'$', 0, len(data)) + data)
        except OSError:
            pass
        finally:
            with self.lock:
                self.viewers -= 1


def jpeg_size(data):
    """(width, height) of a JPEG picture, or None."""
    at = 2
    while data[:2] == b'\xff\xd8' and at + 9 < len(data) and data[at] == 0xff:
        if data[at + 1] in (0xc0, 0xc1, 0xc2):
            height, width = struct.unpack('>HH', data[at + 5:at + 9])
            return width, height
        at += 2 + struct.unpack('>H', data[at + 2:at + 4])[0]
    return None


def look(url, camera, seconds=30.0, enough=60):
    """What one page of the ground station at url gets from this camera: (times, last picture, what it said last)."""
    times, picture, said = [], b'', {}
    with urllib.request.urlopen(f'{url}/api/raw/stream?camera={quote(camera.url)}', timeout=15) as stream:
        end, mine = time.monotonic() + seconds, None
        while time.monotonic() < end and len(times) < enough:
            kind, index, size = struct.unpack('>BBI', stream.read(6))
            data = stream.read(size)
            if kind == 0:
                cameras = json.loads(data)['cameras']
                mine = next((i for i, c in enumerate(cameras) if c['url'] == camera.url), None)
                said = cameras[mine] if mine is not None else {}
            elif index == mine:
                times.append(time.monotonic()); picture = data
    return times, picture, said


def check_raw_feed(url, check, save=None):
    """check(what, ok, detail): one line per check. Returns what the ground station said about this camera."""
    with FakeCamera() as camera:
        began = time.monotonic()
        times, picture, said = look(url, camera, 45.0)
        if not check('the Raw feed shows a camera', times, said.get('why') or said.get('state') or 'not on the list'):
            return said
        rate = (len(times) - 1) / max(0.01, times[-1] - times[0])
        check('its pictures are whole and have the right size', jpeg_size(picture) in ((1280, 720), (960, 540)) and b'\xff\xd9' in picture[-4:],
              f'{jpeg_size(picture)}, {len(picture)} bytes')
        check('it moves', rate > 12, f'{rate:.0f} pictures per second, the first after {times[0] - began:.1f} s')
        if save:
            Path(save).write_bytes(picture)
        end = time.monotonic() + 12
        while camera.viewers and time.monotonic() < end:
            time.sleep(0.2)
        check('the video program ends when nobody watches', not camera.viewers, f'{camera.opened} connection(s) in all')
    return said


if __name__ == '__main__':
    if len(sys.argv) > 1:
        bad = []

        def line(what, ok, detail=''):
            print(f"{'ok    ' if ok else 'FAILED'} {what} ({detail})", flush=True)
            if not ok:
                bad.append(what)
            return ok
        check_raw_feed(sys.argv[1].rstrip('/'), line, sys.argv[2] if len(sys.argv) > 2 else None)
        sys.exit(len(bad))
    with FakeCamera(port=8554) as player:
        print(player.url, flush=True)
        try:
            threading.Event().wait()
        except KeyboardInterrupt:
            pass
