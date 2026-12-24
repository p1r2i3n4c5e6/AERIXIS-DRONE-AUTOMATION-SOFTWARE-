"""The whole server with its new gate (2026-12-24): real HTTP requests against a throwaway configuration folder."""
import http.client
import io
import json
import threading
import zipfile
from pathlib import Path

import pytest

import components
import server as gcs
import services
from lan_door import Server


class Bridge:
    """Just enough of MavlinkBridge: no sockets, no radio, and every command is only written down."""
    def __init__(self):
        self.systems, self.routes, self.extra, self.mode, self.safety_safe = {}, {}, None, 'real', True
        self.state, self.state_lock, self.sent = {'armed': False, 'last_seen': 0, 'connection': {}}, threading.RLock(), []

    def state_snapshot(self): return dict(self.state, connected=False, logs=[dict(message='hello', severity='INFO')])
    def _append_log(self, *a): pass
    def emergency(self, ids, action, reason=''): self.sent.append(('emergency', action, ids)); return {'ok': True}
    def arm(self, ids, on): self.sent.append(('arm', on, ids)); return {'ok': True}
    def connect(self, request): self.sent.append(('connect', request)); return {'ok': True}
    def positions(self): return {}


class FleetStub:
    path = 'fleet.json'
    profiles = {'drone0': dict(transport='mavlink', system_id=1)}
    states = {}

    def __init__(self): self.armed, self.sent = False, []
    def snapshot(self): return {'drones': [dict(drone_id='drone0', system_id=1, label='Drone 1', fresh=True, data=dict(ros=dict(platform=dict(armed=self.armed))))]}
    def command(self, r): self.sent.append(r); return {'ok': True}
    def kick(self): pass


@pytest.fixture
def gui(tmp_path, monkeypatch):
    monkeypatch.setattr(gcs, 'save_field_link', lambda c: None)
    bridge, fleet = Bridge(), FleetStub()
    office = services.Services(tmp_path, bridge, fleet, None, '1.5.0')
    monkeypatch.setattr(office.scanner, '_find_networks', lambda: [])
    handler = gcs.make_handler(bridge, fleet, gcs.MissionStore(tmp_path / 'm'), gcs.TreeStore(tmp_path / 't'), office)
    web = Server(('127.0.0.1', 0), handler); threading.Thread(target=web.serve_forever, daemon=True).start()

    class Gui:
        def __init__(self): self.cookie, self.office, self.bridge, self.fleet, self.port = '', office, bridge, fleet, web.server_port

        def ask(self, path, body=None, host=None, client=None, **head):
            h = {k.replace('_', '-'): v for k, v in head.items()}
            if host: h['Host'] = host
            if self.cookie: h['Cookie'] = 'other=1; ' + self.cookie
            if body is not None: h.setdefault('X-AS2-GCS', '1')
            c = http.client.HTTPConnection('127.0.0.1', web.server_port, timeout=5)
            c.request('GET' if body is None else 'POST', path, None if body is None else json.dumps(body), h)
            r = c.getresponse(); data = r.read(); c.close(); self.headers = r.headers
            if r.headers.get('Set-Cookie'): self.cookie = r.headers['Set-Cookie'].split(';')[0]
            try: return r.status, json.loads(data)
            except ValueError: return r.status, data
    yield Gui()
    web.shutdown(); web.server_close(); office.close()


@pytest.fixture
def phone(gui, monkeypatch):
    """Requests that look as if another device sent them."""
    real = services.Services.admit

    def as_phone(self, handler, request=None):
        handler.client_address = ('192.168.1.77', 5555); return real(self, handler, request)
    monkeypatch.setattr(services.Services, 'admit', as_phone)
    return gui


def test_without_accounts_this_computer_works_as_before(gui):
    status, s = gui.ask('/api/session')
    assert status == 200 and s['role'] == 'admin' and s['accounts'] is False and s['user'] is None and s['hardware']['set_up'] is False
    assert gui.ask('/api/state')[0] == 200 and gui.ask('/api/connect', {'type': 'udp', 'host': '10.0.0.2'})[0] == 200
    assert gui.ask('/api/emergency', {'drone_ids': 'all', 'action': 'RTL'})[0] == 200 and gui.bridge.sent[-1][:2] == ('emergency', 'RTL')
    lines = [(a['what'], a['who']) for a in gui.ask('/api/activity')[1]['activity']]
    assert ('emergency RTL all drones', 'this computer') in lines and ('open link 10.0.0.2', 'this computer') in lines


def test_foreign_pages_cannot_command(gui):
    kill = {'drone_ids': 'all', 'action': 'KILL', 'confirm': 'KILL'}
    assert gui.ask('/api/emergency', kill, host='evil.example')[0] == 403                          # DNS rebinding
    assert gui.ask('/api/emergency', kill, Origin='http://evil.example')[0] == 403
    assert gui.ask('/api/emergency', kill, X_AS2_GCS='0')[0] == 403 and gui.ask('/api/state', Sec_Fetch_Site='cross-site')[0] == 403
    assert gui.ask('/', host='evil.example')[0] == 403 and gui.bridge.sent == []


def test_every_answer_carries_the_security_headers(gui):
    for path in ('/api/state', '/', '/gui2/', '/ui/js/main.js', '/api/nothing'):
        gui.ask(path); assert gui.headers['X-Content-Type-Options'] == 'nosniff' and gui.headers['X-Frame-Options'] == 'SAMEORIGIN', path
        assert 'Python' not in gui.headers['Server']
    gui.ask('/'); policy = gui.headers['Content-Security-Policy']; assert "object-src 'none'" in policy
    assert "'unsafe-inline'" not in policy.split('script-src')[1].split(';')[0]


def test_a_status_answer_never_looks_like_a_refusal(gui):
    """The pages take an answer with "error" for a refused request. The Updates page was empty whenever its list was out of reach."""
    gui.office.updates.error = gui.office.door.error = 'Something to tell'
    paths = [p for p in gui.office.GET if p != '/api/hardware/detect']
    assert len(paths) > 6
    for path in paths:
        status, answer = gui.ask(path)
        assert status != 200 or not isinstance(answer, dict) or 'error' not in answer, path
    assert gui.ask('/api/updates')[1]['problem'] == gui.ask('/api/lan')[1]['problem'] == 'Something to tell'


def test_first_account_signs_in_and_locks_out_other_devices(gui, phone):
    assert gui.ask('/api/session')[1]['role'] == 'observer' and gui.ask('/api/fleet')[0] == 200           # a phone may watch
    status, r = gui.ask('/api/arm', {'drone_ids': 'all', 'arm': False}); assert status == 403 and r['code'] == 'account'
    assert gui.ask('/api/accounts/create', {'name': 'Eve', 'password': 'long enough 1'})[0] == 403        # and not make itself admin
    gui.office.accounts.create('Meera', 'rescue-Boat-7')
    assert gui.ask('/api/fleet')[0] == 401 and gui.ask('/api/session')[1]['role'] == ''
    assert gui.ask('/api/emergency', {'drone_ids': 'all', 'action': 'RTL'})[0] == 401
    assert gui.ask('/api/session/sign-in', {'name': 'meera', 'password': 'wrong one'})[0] == 401
    status, s = gui.ask('/api/session/sign-in', {'name': 'meera', 'password': 'rescue-Boat-7'})
    assert status == 200 and s['user']['name'] == 'Meera' and 'HttpOnly' in gui.headers['Set-Cookie'] and 'SameSite=Strict' in gui.headers['Set-Cookie']
    assert gui.ask('/api/emergency', {'drone_ids': 'all', 'action': 'RTL'})[0] == 200
    for path in ('/api/updates/install', '/api/access/repair', '/api/lan/remote'): assert gui.ask(path, {})[1]['code'] == 'local', path
    assert gui.ask('/api/session/sign-out', {})[0] == 200 and gui.ask('/api/fleet')[0] == 401


def test_account_life_on_this_computer(gui):
    status, r = gui.ask('/api/accounts/create', {'name': 'Meera', 'password': 'rescue-Boat-7', 'role': 'observer'})
    assert status == 200 and r['first'] and r['role'] == 'admin' and gui.ask('/api/session')[1]['user']['name'] == 'Meera'
    assert gui.ask('/api/accounts/create', {'name': 'Asha', 'password': 'high-Water-3', 'role': 'pilot'})[0] == 200
    assert [a['name'] for a in gui.ask('/api/accounts')[1]['accounts']] == ['Asha', 'Meera']
    assert gui.ask('/api/session/password', {'old': 'nope', 'new': 'even-Better-9'})[0] == 400
    assert gui.ask('/api/session/password', {'old': 'rescue-Boat-7', 'new': 'even-Better-9'})[0] == 200
    assert gui.ask('/api/security', {'lock_this_computer': True})[1]['settings']['lock_this_computer'] is True
    gui.ask('/api/session/sign-out', {}); gui.cookie = ''
    assert gui.ask('/api/connect', {})[0] == 401 and gui.ask('/api/fleet')[0] == 200                      # locked: look only
    assert gui.ask('/api/emergency', {'drone_ids': 'all', 'action': 'LAND'})[0] == 200                    # but never this
    assert gui.ask('/api/fleet/command', {'drone_id': 'drone0', 'action': 'cancel'})[0] == 200
    assert gui.ask('/api/fleet/command', {'drone_id': 'drone0', 'action': 'start'})[0] == 401
    gui.ask('/api/session/sign-in', {'name': 'Asha', 'password': 'high-Water-3'})
    status, r = gui.ask('/api/hardware', {'chosen': {'link': ['hm30']}}); assert status == 403 and 'pilot' in r['error']
    assert not any('password' in json.dumps(a).lower() and 'Boat' in json.dumps(a) for a in gui.office.accounts.activity())


def test_hardware_updates_network_help(gui):
    s = gui.ask('/api/hardware', {'chosen': {'link': ['hm30'], 'camera': 'none'}, 'name': 'Boat 1'})[1]
    assert s['set_up'] and s['name'] == 'Boat 1' and 'camera' in gui.ask('/api/session')[1]['hardware']['off'] and s['computer']['cores']
    assert gui.ask('/api/hardware', {'chosen': {'link': []}})[0] == 400
    assert gui.ask('/api/updates')[1]['version'] == '1.5.0' and gui.ask('/api/updates/settings', {'channel': 'beta'})[1]['channel'] == 'beta'
    gui.fleet.armed = True; status, r = gui.ask('/api/updates/install', {'version': '9.9.9'}); assert status == 400 and 'after landing' in r['error']
    assert gui.ask('/api/session')[1]['flying'] == ['drone0'] and 'paused' in gui.ask('/api/net')[1]['paused']
    assert {c['id'] for c in gui.ask('/api/help')[1]['checks']} >= {'mode', 'network', 'heartbeat'}
    status, data = gui.ask('/api/help/report'); assert status == 200 and 'summary.txt' in zipfile.ZipFile(io.BytesIO(data)).namelist()
    assert 'AERIXIS-report-' in gui.headers['Content-Disposition']


def test_pages_and_version(gui):
    assert gui.ask('/')[0] == 200 and gui.ask('/gui2/')[0] == 200 and gui.ask('/../backend/server.py')[0] == 404
    assert gcs.VERSION == (Path(components.GCS_DIR) / 'VERSION').read_text().strip()
