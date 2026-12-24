"""Raw feed (2026-12-24): all cameras in one stream, straight from the cameras. Small scripts play the video program."""
import io
import json
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time

import pytest

import raw_video
from fake_camera import FakeCamera, jpeg_size
from raw_video import LIST, PICTURE, RawVideo, camera_url, codec_of, pictures, program

SDP = 'RTSP/1.0 200 OK\r\n\r\nv=0\r\nm=video 0 RTP/AVP 96\r\na=rtpmap:96 H265/90000\r\n'
# A program that writes pictures like GStreamer does: "<number of the picture>|<camera>".
PLAY = """import sys, time
out = sys.stdout.buffer
for n in range(int(sys.argv[2])):
    data = b'%d|' % n + sys.argv[1].encode() + b'x' * int(sys.argv[3])
    out.write(b'\\r\\n--aerixis\\r\\nContent-Type: image/jpeg\\r\\nContent-Length: %d\\r\\n\\r\\n' % len(data) + data); out.flush(); time.sleep(0.01)
"""


def camera(n, **more):
    return dict(dict(id=f'cam{n}', name='A8 mini camera', radio=f'MK15 {n}', drone=f'drone{n}', address='192.168.144.25', url=f'rtsp://192.168.1.{30 + n}:8554/main.264'), **more)


def player(count=100000, size=100):
    return lambda url, size_, codec='': ([sys.executable, '-c', PLAY, url, str(count), str(size)], 0)


class Page:
    """A browser page: the other end of the connection."""
    def __init__(self, raw, custom=''):
        self.connection, self.end = socket.socketpair()
        self.wfile, self.head = self.connection.makefile('wb'), []
        self.end.settimeout(5)
        self.stream = self.end.makefile('rb')
        self.thread = threading.Thread(target=raw.serve, args=(self, custom), daemon=True)
        self.thread.start()

    def send_response(self, status): self.head.append(status)
    def send_header(self, name, value): self.head.append((name, value))
    def end_headers(self): pass

    def record(self):
        kind, index, size = struct.unpack('>BBI', self.stream.read(6))
        data = self.stream.read(size)
        return (kind, index, json.loads(data)['cameras'] if kind == LIST else data)

    def until(self, wanted, seconds=8):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            record = self.record()
            if wanted(record):
                return record
        raise AssertionError('not seen in time')

    def close(self):
        self.stream.close(); self.end.close(); self.thread.join(5); self.connection.close()
        assert not self.thread.is_alive()


@pytest.fixture
def raw(monkeypatch):
    monkeypatch.setattr(raw_video, 'KEEP_S', 0.2); monkeypatch.setattr(raw_video, 'RETRY_S', 0.1)
    made = []

    def make(cameras, **more):
        made.append(RawVideo(lambda: list(cameras), **dict(dict(make=player(), light=lambda: False, ask=lambda url: SDP), **more)))
        return made[-1]
    yield make
    for one in made:
        one.close()


def test_two_cameras_share_one_connection_and_end_with_the_page(raw):
    video = raw([camera(1), camera(2)])
    page = Page(video)
    first = page.record()
    assert page.head[0] == 200 and first[0] == LIST and [(c['radio'], c['state']) for c in first[2]] == [('MK15 1', 'wait'), ('MK15 2', 'wait')]
    a = page.until(lambda r: r[0] == PICTURE and r[1] == 0)
    b = page.until(lambda r: r[0] == PICTURE and r[1] == 1)
    assert b'192.168.1.31' in a[2] and b'192.168.1.32' in b[2]
    live = page.until(lambda r: r[0] == LIST and all(c['state'] == 'live' for c in r[2]))
    assert all(c['rate'] > 0 for c in live[2])
    second = Page(video)                                       # another window: the camera is still asked only once
    second.until(lambda r: r[0] == PICTURE)
    programs = [p.proc for p in video.pulls.values()]
    assert len(programs) == 2
    page.close(); second.close()
    end = time.monotonic() + 6
    while time.monotonic() < end and any(p.poll() is None for p in programs):
        time.sleep(0.05)
    assert all(p.poll() is not None for p in programs) and not video.pulls, 'nobody watches: no video over the radio'


def test_a_slow_page_skips_pictures_instead_of_falling_behind(raw):
    page = Page(raw([camera(1)], make=player(size=60000)))
    numbers = []
    page.until(lambda r: r[0] == PICTURE)
    while len(numbers) < 40 and (not numbers or numbers[-1] < 40):       # what was on the way already comes first
        time.sleep(0.25)
        numbers.append(int(page.until(lambda r: r[0] == PICTURE)[2].split(b'|')[0]))
    assert numbers[-1] > 3 * len(numbers), f'it stays near the newest picture and does not get every one: {numbers}'
    page.close()


def test_a_camera_that_does_not_answer_says_so_and_comes_back(raw):
    there = {'on': False}
    page = Page(raw([camera(1)], ask=lambda url: SDP if there['on'] else ''))
    lost = page.until(lambda r: r[0] == LIST and r[2][0]['state'] == 'lost')
    assert lost[2][0]['why'] == 'The camera does not answer.'
    there['on'] = True
    assert page.until(lambda r: r[0] == PICTURE)
    page.close()


def test_a_camera_that_drops_out_keeps_its_place_and_a_false_one_goes(raw):
    known = [camera(1), camera(2, url='rtsp://192.168.1.32:8554/x')]
    video = raw(known, ask=lambda url: SDP if url.endswith('main.264') else '')
    page = Page(video)
    page.until(lambda r: r[0] == PICTURE and r[1] == 0)
    known.clear()                                              # the network scan lost both
    left = page.until(lambda r: r[0] == LIST and len(r[2]) == 1)
    assert left[2][0]['id'] == 'cam1'
    page.close()


# Like VLC: its port is open and answers at once, the first picture comes much later (a whole picture every two seconds, then it
# holds the first ones back), and it hangs up when there is none for some time. One argument per connection: how long it waits.
SLOW_VLC = """import socket, sys, time
door = socket.create_server(('127.0.0.1', int(sys.argv[1])))
for turn, wait in enumerate(sys.argv[2:], 3):
    link, _ = door.accept(); link.recv(1000)
    link.sendall(b'HTTP/1.0 200 OK\\r\\nContent-type: application/octet-stream\\r\\n\\r\\n'); time.sleep(float(wait))
    if turn < len(sys.argv): link.close()
while True:
    link.sendall(b'\\r\\n--7b3\\r\\nContent-Type: image/jpeg\\r\\nContent-Length: 5\\r\\n\\r\\n1|vlc'); time.sleep(0.02)
"""


@pytest.mark.parametrize('waits', [['2.5'], ['0.4', '0.4', '1']])
def test_a_video_program_with_a_slow_start_is_not_cut_off(raw, monkeypatch, waits):
    monkeypatch.setattr(raw_video, 'STUCK_S', 0.5)

    def make(url, size, codec=''):
        with socket.socket() as free:
            free.bind(('127.0.0.1', 0))
            port = free.getsockname()[1]
        started.append(port)
        return [sys.executable, '-c', SLOW_VLC, str(port), *waits], port
    started = []
    page = Page(raw([camera(1)], make=make))
    states = []
    page.until(lambda r: states.append(r[2][0]['state']) if r[0] == LIST else r[2] == b'1|vlc')
    assert len(started) == 1 and 'lost' not in states, (started, states)
    page.close()


def test_greyish_pictures_are_marked_for_the_page(raw):
    """VLC's pictures use only a part of the brightness, and say so in a comment at their beginning."""
    flat = lambda url, size, codec='': ([sys.executable, '-c', PLAY.replace("b'%d|' % n", "b'%d|' % n + b'\\xff\\xfe\\x00\\x0bCS=ITU601'"), url, '100000', '100'], 0)
    for make, expected in ((flat, True), (player(), False)):
        page = Page(raw([camera(1)], make=make))
        page.until(lambda r: r[0] == PICTURE)
        assert page.until(lambda r: r[0] == LIST and r[2][0]['state'] == 'live')[2][0]['flat'] is expected
        page.close()


def test_a_program_that_stops_is_started_again(raw):
    video = raw([camera(1)], make=player(count=3))
    page = Page(video)
    seen = [page.until(lambda r: r[0] == PICTURE)[2].split(b'|')[0] for _ in range(8)]
    assert seen.count(b'0') + seen.count(b'1') >= 2, seen
    page.close()


def test_a_camera_that_falls_silent_is_connected_again_at_once(raw):
    """What an A8 behind an HM30 does when the link was crowded: the connection stays open and nothing comes any more."""
    silent = PLAY + 'time.sleep(60)\n'
    video = raw([camera(1)], make=lambda url, size, codec='': ([sys.executable, '-c', silent, url, '5', '100'], 0))
    page = Page(video)
    page.until(lambda r: r[0] == PICTURE and r[2].startswith(b'4|'))
    began = time.monotonic()
    seen = []
    page.until(lambda r: seen.append(r[2][0]['state']) if r[0] == LIST else r[2].startswith(b'0|'))
    assert time.monotonic() - began < raw_video.STUCK_S + 2 and 'lost' not in seen, 'yellow while it reconnects, not red'
    assert not next(iter(video.pulls.values())).shaky()
    for _ in range(2):
        page.until(lambda r: r[0] == PICTURE and r[2].startswith(b'0|'))
    assert page.until(lambda r: r[0] == LIST and r[2][0]['shaky']), 'three times within a minute: the page says what disturbs it'
    page.close()


def test_no_video_program_is_told_with_the_way_to_get_one(raw):
    page = Page(raw([camera(1)], make=lambda url, size, codec='': (None, 0)))
    said = page.until(lambda r: r[0] == LIST and r[2][0]['state'] == 'lost')[2][0]['why']
    assert 'No video program' in said and ('apt install' in said or 'VLC' in said)
    page.close()


def test_only_private_cameras_can_be_typed_in(raw):
    assert camera_url('rtsp://192.168.144.26:8554/main.264') == 'rtsp://192.168.144.26:8554/main.264'
    for bad in ('rtsp://8.8.8.8:554/x', 'http://192.168.1.5/x', 'rtsp://camera.example.com/x', 'rtsp://192.168.1.5/x ! filesink location=/tmp/x', '', None):
        assert camera_url(bad) == ''
    video = raw([camera(1)])
    assert [c['id'] for c in video.found('rtsp://10.0.0.9:554/live')] == ['cam1', 'rtsp://10.0.0.9:554/live']
    assert len(video.found(camera(1)['url'])) == 1, 'the same camera is not shown twice'


def test_when_the_scan_knows_nothing_the_usual_address_is_tried(raw, monkeypatch):
    monkeypatch.setattr(raw_video.osnet, 'path_rank', lambda ip: 0)
    assert [c['url'] for c in raw([]).found()] == ['rtsp://192.168.144.25:8554/main.264']
    monkeypatch.setattr(raw_video.osnet, 'path_rank', lambda ip: 4)
    assert raw([]).found() == []


def test_pictures_of_gstreamer_ffmpeg_and_vlc():
    gst = b'\r\n--aerixis\r\nContent-Type: image/jpeg\r\nContent-Length: 3\r\n\r\nabc\r\n--aerixis\r\nContent-Type: image/jpeg\r\nContent-Length: 2\r\n\r\nde'
    ffmpeg = b'--ffmpeg\r\nContent-type: image/jpeg\r\nContent-length: 3\r\n\r\nabc\r\n--ffmpeg\r\nContent-type: image/jpeg\r\nContent-length: 2\r\n\r\nde\r\n'
    vlc = b'HTTP/1.0 200 OK\r\nContent-type: multipart/x-mixed-replace; boundary=7b3\r\nCache-Control: no-cache\r\n\r\n--7b3\r\nContent-Type: image/jpeg\r\nContent-Length: 3\r\n\r\nabc\r\n--7b3\r\nContent-Length: 2\r\n\r\nde'
    for stream in (gst, ffmpeg, vlc):
        assert list(pictures(io.BytesIO(stream))) == [b'abc', b'de']
    assert list(pictures(io.BytesIO(gst[:-1]))) == [b'abc'], 'half a picture is no picture'


def test_the_decoder_starts_at_a_whole_picture(monkeypatch):
    assert codec_of(SDP) == 'H265/96' and codec_of(SDP.replace('H265', 'H264').replace('96', '97')) == 'H264/97' and codec_of(SDP.replace('H265', 'JPEG')) == ''
    monkeypatch.setattr(shutil, 'which', lambda name, path=None: '/usr/bin/' + name if name == 'gst-launch-1.0' else None)
    command, port = program('rtsp://192.168.144.25:8554/main.264', (1280, 720), 'H265/96')
    line = ' '.join(command)
    assert port == 0 and 'protocols=tcp' in line and 'capssetter replace=true caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=H265,payload=96 ! decodebin' in line
    assert 'capssetter' not in ' '.join(program('rtsp://192.168.144.25:8554/main.264', (1280, 720), '')[0])


def test_windows_without_gstreamer_uses_ffmpeg_or_vlc(tmp_path, monkeypatch):
    monkeypatch.setattr(shutil, 'which', lambda name, path=None: 'C:/ffmpeg.exe' if name == 'ffmpeg' else None)
    assert program('rtsp://192.168.144.25:8554/main.264', (960, 540), windows=True)[0][0] == 'C:/ffmpeg.exe'
    monkeypatch.setattr(shutil, 'which', lambda name, path=None: None)
    vlc = tmp_path / 'VideoLAN' / 'VLC' / 'vlc.exe'; vlc.parent.mkdir(parents=True); vlc.write_text('')
    command, port = program('rtsp://192.168.144.25:8554/main.264', (960, 540), env={'PROGRAMFILES': str(tmp_path)}, windows=True)
    assert command[0] == str(vlc) and '--dummy-quiet' in command and f'dst=127.0.0.1:{port}/' in command[-1] and port > 1024
    assert command[-1].startswith('#transcode{vcodec=MJPG,venc=avcodec{strict=-1},') and ',width=960,height=540,' in command[-1]
    assert program('rtsp://192.168.144.25:8554/main.264', (960, 540), env={}, windows=True) == (None, 0)


def test_pictures_from_a_port_of_this_computer(raw):
    """VLC on Windows hands its pictures out on a port instead of its output."""
    with socket.socket() as free:
        free.bind(('127.0.0.1', 0)); port = free.getsockname()[1]
    code = f"""import socket, time
s = socket.create_server(('127.0.0.1', {port})); c, _ = s.accept(); c.recv(100)
c.sendall(b'HTTP/1.0 200 OK\\r\\n\\r\\n')
for n in range(200):
    c.sendall(b'--b\\r\\nContent-Length: 5\\r\\n\\r\\nhello\\r\\n'); time.sleep(0.02)
"""
    page = Page(raw([camera(1)], make=lambda url, size, codec='': ([sys.executable, '-c', code], port)))
    assert page.until(lambda r: r[0] == PICTURE)[2] == b'hello'
    page.close()


def decodes_h265():
    return bool(shutil.which('gst-inspect-1.0')) and subprocess.run(['gst-inspect-1.0', '--exists', 'avdec_h265'], capture_output=True).returncode == 0


@pytest.mark.skipif(not decodes_h265(), reason='GStreamer with H.265 is not installed here')
def test_an_h265_camera_with_the_real_video_program(raw):
    """The camera is met between two whole pictures, like a real one: the first picture shown must be right, not green."""
    with FakeCamera() as player:
        page = Page(raw([camera(1, url=player.url)], make=program, ask=raw_video.describe))
        data = page.until(lambda r: r[0] == PICTURE, 20)[2]
        assert jpeg_size(data) == (1280, 720)
        image = pytest.importorskip('PIL.Image').open(io.BytesIO(data)).convert('RGB')
        red, green, blue = image.getpixel((1270, 10))
        assert abs(red - 11) < 12 and abs(green - 35) < 12 and abs(blue - 71) < 12, (red, green, blue)
        page.close()
        end = time.monotonic() + 8
        while player.viewers and time.monotonic() < end:
            time.sleep(0.1)
        assert not player.viewers and player.opened == 1
