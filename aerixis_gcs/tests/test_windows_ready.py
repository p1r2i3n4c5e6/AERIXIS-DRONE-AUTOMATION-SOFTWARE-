"""Windows (2026-12-24): 1.4.5 opened there but never heard a drone. The program starts without anything only Linux has, every
page answers, a drone on UDP connects, and the installer allows exactly what the drones need."""
import json
import os
import re
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / d) for d in ('backend', 'as2_link', 'installer/windows')]
import windows_setup as setup  # noqa: E402
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402


def free(kind=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class Gcs:
    def __init__(self, folder, env=()):
        self.web, self.listen = free(), free(socket.SOCK_DGRAM)
        self.log = folder / 'gcs.log'
        with open(self.log, 'wb') as log:
            self.process = subprocess.Popen(
                [sys.executable, '-X', 'utf8', '-u', str(ROOT / 'tests/like_windows.py'), str(ROOT / 'backend/server.py'), '--web-host', '127.0.0.1',
                 '--web-port', str(self.web), '--gateway-host', '127.0.0.1', '--gateway-port', str(free(socket.SOCK_DGRAM)), '--listen-host', '0.0.0.0',
                 '--listen-port', str(self.listen), '--diagnostics-port', str(free(socket.SOCK_DGRAM))], stdout=log, stderr=subprocess.STDOUT,
                env=dict(os.environ, AERIXIS_CONFIG_DIR=str(folder / 'config'), LOCALAPPDATA=str(folder / 'local'), AERIXIS_MISSIONS_DIR=str(folder / 'missions'), **dict(env)))

    def ask(self, path, body=None):
        request = urllib.request.Request(f'http://127.0.0.1:{self.web}{path}', data=None if body is None else json.dumps(body).encode(),
                                         headers={'X-AS2-GCS': '1', 'Content-Type': 'application/json'})
        with urllib.request.urlopen(request, timeout=20) as reply:
            data = reply.read()
            return json.loads(data) if 'json' in reply.headers.get('Content-Type', '') else data

    def wait(self, what, seconds=20):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            assert self.process.poll() is None, self.log.read_text(errors='replace')[-3000:]
            try:
                value = what()
                if value:
                    return value
            except (OSError, ValueError):
                pass
            time.sleep(0.2)
        raise AssertionError('Nothing happened: ' + self.log.read_text(errors='replace')[-3000:])


@pytest.fixture(scope='module')
def gcs(tmp_path_factory):
    folder = tmp_path_factory.mktemp('windows')
    (folder / 'config').mkdir()
    program = Gcs(folder)
    try:
        program.wait(lambda: program.ask('/api/state'))
        yield program
    finally:
        program.process.terminate()
        program.process.wait(10)


@pytest.mark.parametrize('page', ['/', '/gui2/', '/ui/js/main.js', '/ui/css/pro.css', '/api/session', '/api/net', '/api/hardware', '/api/hardware/detect', '/api/updates', '/api/help',
                                  '/api/help/report', '/api/lan', '/api/access', '/api/security', '/api/activity', '/api/ports', '/api/state'])
def test_every_page_answers(gcs, page):
    assert gcs.ask(page)


def test_it_knows_that_it_is_windows(gcs):
    access = gcs.ask('/api/access')
    assert access['system'] == 'windows' and access['can_repair'] and gcs.ask('/api/updates')['system'] == 'windows'


def test_a_drone_on_udp_is_heard_and_answered(gcs):
    drone = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    drone.bind(('127.0.0.1', 0)); drone.settimeout(0.05)
    mav = mavlink.MAVLink(None, srcSystem=2, srcComponent=1)
    gcs.ask('/api/connect', dict(type='udp', host='127.0.0.1', port=drone.getsockname()[1], listen_port=gcs.listen))
    answers = []

    def beat():
        drone.sendto(mav.heartbeat_encode(2, 12, 0, 0, 4).pack(mav), ('127.0.0.1', gcs.listen))
        try:
            answers.append(drone.recv(2048))
        except OSError:
            pass
        return gcs.ask('/api/state').get('connected') and answers
    gcs.wait(beat)


def test_nothing_failed_quietly(gcs):
    text = gcs.log.read_text(errors='replace')
    assert 'Traceback' not in text and 'has no attribute' not in text and 'Linux only' not in text, text[-3000:]


# ------------------------------------------------------------------------------------------- the installer
def test_firewall_rules_for_this_program_only(capsys):
    lines = []
    assert setup.allow(r'C:\Program Files\AERIXIS Mission Control\python', run=lambda line: lines.append(line) or 0) == 0
    added = [line for line in lines if line.startswith('add')]
    assert len(added) == 6 and all(re.search(r'program="C:\\Program Files\\AERIXIS Mission Control\\python\\pythonw?\.exe"', line) for line in added)
    inside = [line for line in added if 'dir=in' in line]
    assert len(inside) == 4 and all('remoteip=10.0.0.0/8,172.16.0.0/12,192.168.0.0/16,169.254.0.0/16' in line for line in inside), 'never open to the internet'
    assert any('protocol=UDP' in line for line in inside) and all('localport=8767' in line for line in inside if 'protocol=TCP' in line)
    blocks = [n for n, line in enumerate(lines) if line.startswith('delete rule name=all dir=in program=')]
    assert blocks and max(blocks) < max(n for n, line in enumerate(lines) if line.startswith('add')), 'an old block rule beats every allow rule'
    assert 'off' not in ' '.join(lines) and 'set ' not in ' '.join(lines) and 'stays on' in capsys.readouterr().out
    assert setup.allow('x', run=lambda line: line.startswith('add')) == 6


def test_the_rule_the_program_looks_for_is_the_one_installed():
    import system_access
    assert system_access.RULE == f'{setup.NAME} data' and system_access._windows_tool().name == 'windows_setup.py'
    import lan_door
    assert setup.PHONE_PORT == lan_door.PORT


def test_only_a_private_gateway(monkeypatch):
    asked = []; monkeypatch.setattr(setup, 'windows_tool', lambda name, line: asked.append((name, line)) or 0)
    assert setup.main(['route', '192.168.43.1']) == 0 and asked[-1] == ('route.exe', 'ADD 192.168.144.0 MASK 255.255.255.0 192.168.43.1')
    count = len(asked)
    for bad in ('8.8.8.8', '127.0.0.1', '169.254.1.1', 'x & calc', ''):
        assert setup.main(['route', bad]) == 2
    assert len(asked) == count


def test_the_running_program_is_closed_before_an_update(monkeypatch, capsys):
    alive = {11: 'pythonw.exe', 12: 'pythonw.exe'}; killed = []
    monkeypatch.setattr(setup, 'windows_tool', lambda name, line: killed.append(line) or alive.clear() or 0)
    seen = []
    assert setup.stop('C:/x', look=lambda folder: seen.append(folder.name) or dict(alive), family=dict) == 0
    assert seen[0] == 'python' and killed[0] == '/F /PID 11 /PID 12', 'only programs of the python folder, not the uninstaller'
    assert setup.stop('C:/x', timeout_s=0.1, look=lambda folder: {13: 'x'}, family=dict) == 1


def test_an_update_does_not_close_its_own_installer():
    """2026-12-25: "Install" on the Updates page is pressed in the program, so the installer is one of the programs it started. It closed
    itself together with the program: no new version, and no program any more."""
    window, server, video, page, installer, me = 11, 12, 20, 22, 30, 31
    family = {4: (0, 0), 5: (4, 1), window: (5, 10), server: (window, 11), video: (server, 50), 21: (video, 51), page: (window, 52),
              installer: (server, 100), me: (installer, 101), 32: (installer, 102), 40: (5, 5),
              41: (server, 3)}                                  # older than the server: Windows gave the number of its real parent away
    assert setup.to_close({window: 'x', server: 'x'}, family, me) == [window, server, video, 21, page]
    by_hand = {**family, installer: (5, 100)}
    assert setup.to_close({window: 'x', server: 'x'}, by_hand, me) == [window, server, video, 21, page]
    assert setup.to_close({window: 'x', server: 'x'}, {}, me) == [window, server], 'Windows tells nothing: at least the program itself'
    asked_by_shell = {**family, installer: (29, 100), 29: (server, 99)}
    assert setup.to_close({server: 'x'}, asked_by_shell, me) == [server, video, 21], 'whatever lies between the program and its installer'


def test_the_installer_script():
    text = (ROOT / 'installer/windows/aerixis.nsi').read_text()
    for part in ('/UPDATE=', 'windows_setup.py" allow', 'windows_setup.py" remove', 'windows_setup.py" stop', '-X utf8 "$INSTDIR\\AERIXIS.pyw"', 'explorer.exe'):
        assert part in text, part
    code = '\n'.join(line for line in text.splitlines() if not line.lstrip().startswith(';'))
    assert 'advfirewall set' not in code and 'powershell' not in code.lower()
    boxes = [line for line in code.splitlines() if 'MessageBox' in line]
    assert boxes and all('/SD' in line for line in boxes), 'a silent update must never wait for a click'
    assert "'-X', 'utf8'" in (ROOT / 'installer/windows/AERIXIS.pyw').read_text()
