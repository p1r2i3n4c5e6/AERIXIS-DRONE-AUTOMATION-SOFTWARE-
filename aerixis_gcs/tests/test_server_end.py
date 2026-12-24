"""The ground station ends tidily when it is stopped from outside (2026-12-24): the camera window goes with it."""
import json
import os
import signal
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def free_port(kind=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def alive(pid):
    try:
        return open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()[0] != 'Z'
    except OSError:
        return False


def test_stopping_the_server_closes_the_camera_window(tmp_path):
    tools = tmp_path / 'bin'; tools.mkdir()
    (tools / 'gst-launch-1.0').write_text('#!/bin/sh\necho error; exit 1\n'); (tools / 'gst-launch-1.0').chmod(0o755)
    port, udp = free_port(), [str(free_port(socket.SOCK_DGRAM)) for _ in range(3)]
    env = dict(os.environ, AERIXIS_CONFIG_DIR=str(tmp_path / 'config'), HOME=str(tmp_path), DISPLAY=':0', XDG_RUNTIME_DIR=str(tmp_path), PATH=f'{tools}:{os.environ["PATH"]}',
               PYTHONPATH=os.pathsep.join(p for p in sys.path if p))
    server = subprocess.Popen([sys.executable, str(ROOT / 'backend/server.py'), '--web-port', str(port), '--gateway-port', udp[0], '--listen-port', udp[1], '--diagnostics-port', udp[2]],
                              env=env, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    url = f'http://127.0.0.1:{port}'

    def ask(path, body=None):
        request = urllib.request.Request(url + path, data=None if body is None else json.dumps(body).encode(), headers={'X-AS2-GCS': '1', 'Content-Type': 'application/json'})
        with urllib.request.urlopen(request, timeout=5) as reply:
            return json.loads(reply.read())
    try:
        end = time.monotonic() + 15
        while True:
            try:
                ask('/api/state'); break
            except OSError:
                assert server.poll() is None and time.monotonic() < end, server.stderr.read() if server.poll() is not None else 'the server never answered'
                time.sleep(0.1)
        assert ask('/api/camera/window', dict(action='open', url='rtsp://127.0.0.1:1/x'))['running']
        script = subprocess.run(['pgrep', '-P', str(server.pid)], capture_output=True, text=True).stdout.split()
        assert script and all(alive(p) for p in script)
        server.send_signal(signal.SIGTERM); assert server.wait(timeout=15) == 0
        time.sleep(0.2); assert not any(alive(p) for p in script), 'the camera window script runs on'
        assert 'Traceback' not in server.stderr.read()
    finally:
        if server.poll() is None: server.kill()
