"""Accounts and the gatekeeper (2026-12-24): who may command drones, and that an emergency is never locked away."""
import json
import os
import stat
import sys

import pytest

import accounts as acc
from gatekeeper import Gatekeeper, Refused, logged, security_headers

GOOD = 'rescue-Boat-7'


class Clock:
    now = 1_000_000.0
    def __call__(self): return self.now


@pytest.fixture(autouse=True)
def fast(monkeypatch):
    """The real scrypt cost is checked once below; the rest of the tests use a light one."""
    real = acc._derive
    monkeypatch.setattr(acc, '_derive', lambda p, s, k: acc.hashlib.pbkdf2_hmac('sha256', p.encode(), s, 10, 32))
    return real


@pytest.fixture
def lab(tmp_path):
    clock, flying = Clock(), []
    a = acc.Accounts(tmp_path, flying=lambda: flying, clock=clock)
    return a, Gatekeeper(a, own_addresses=lambda: {'192.168.1.36'}), clock, flying


def ask(gate, path, client='127.0.0.1', token='', body=None, method=None, **headers):
    base = {'Host': 'localhost:8765' if client.startswith('127') else '192.168.1.36:8765', 'X-AS2-GCS': '1'}
    base.update({k.replace('_', '-'): v for k, v in headers.items()})
    return gate.check(method or ('GET' if body is None else 'POST'), path, {k: v for k, v in base.items() if v is not None}, client, token, body)


def test_the_real_password_hash(fast):
    salt = bytes(16)
    assert fast('x' * 8, salt, 'scrypt') != fast('y' * 8, salt, 'scrypt') and len(fast('x' * 8, salt, 'pbkdf2')) == 32


def test_without_accounts_this_computer_works_as_before_and_others_only_watch(lab):
    a, gate, _, _ = lab
    assert ask(gate, '/api/arm', body={'arm': False})['role'] == 'admin'
    assert ask(gate, '/api/state', client='192.168.1.50')['role'] == 'observer'
    with pytest.raises(Refused, match='Create an account'): ask(gate, '/api/arm', client='192.168.1.50', body={'arm': True})
    with pytest.raises(Refused): ask(gate, '/api/emergency', client='192.168.1.50', body={'action': 'KILL'})


def test_foreign_pages_are_refused(lab):
    _, gate, _, _ = lab
    for headers in (dict(Host='evil.example:8765'), dict(Host='10.9.9.9'), dict(Host=None), dict(X_AS2_GCS=None), dict(Origin='http://evil.example'),
                    dict(Origin='null'), dict(Sec_Fetch_Site='cross-site')):
        with pytest.raises(Refused) as e: ask(gate, '/api/emergency', body={'action': 'KILL'}, **headers)
        assert e.value.status == 403
    assert ask(gate, '/api/connect', body={}, Origin='http://localhost:8765', Sec_Fetch_Site='same-origin')
    assert ask(gate, '/', Host='[::1]:8765', client='::1') and ask(gate, '/ui/js/main.js', client='192.168.1.50')
    with pytest.raises(Refused): ask(gate, '/api/state', Host='attacker.example')


def test_first_account_is_admin_and_roles_hold(lab):
    a, gate, _, _ = lab
    assert a.create('Meera', GOOD, role='observer')['role'] == 'admin'
    a.create('Asha', GOOD + 'x', role='pilot'); a.create('Guest', GOOD + 'y', role='observer')
    tokens = {n: a.sign_in(n, GOOD + s, '192.168.1.50') for n, s in (('meera', ''), ('ASHA', 'x'), ('Guest', 'y'))}
    may = lambda n, path, body: ask(gate, path, client='192.168.1.50', token=tokens[n], body=body)
    assert may('meera', '/api/accounts/create', {}) and may('ASHA', '/api/fleet/command', {'action': 'start'}) and may('Guest', '/api/state', None)
    for n, path in (('Guest', '/api/arm'), ('Guest', '/api/emergency'), ('ASHA', '/api/accounts/create'), ('ASHA', '/api/security'), ('ASHA', '/api/hardware')):
        with pytest.raises(Refused, match='may not'): may(n, path, {})
    with pytest.raises(Refused) as e: may('meera', '/api/updates/install', {})       # an update is installed at the computer
    assert e.value.code == 'local'
    with pytest.raises(Refused) as e: ask(gate, '/api/state', client='192.168.1.50')
    assert e.value.status == 401


def test_locked_screen_still_sends_an_emergency(lab):
    a, gate, _, _ = lab
    a.create('Meera', GOOD); assert ask(gate, '/api/fleet/command', body={'action': 'start'})['role'] == 'pilot'
    with pytest.raises(Refused, match='admin'): ask(gate, '/api/components', body={})
    a.set_settings(lock_this_computer=True)
    with pytest.raises(Refused) as e: ask(gate, '/api/fleet/command', body={'action': 'start'})
    assert e.value.status == 401
    for body, path in (({'action': 'RTL'}, '/api/emergency'), ({'action': 'KILL', 'confirm': 'KILL'}, '/api/emergency'), ({'action': 'cancel'}, '/api/fleet/command')):
        assert ask(gate, path, body=body)
    assert ask(gate, '/api/state') and ask(gate, '/api/session')


def test_wrong_passwords_wait_longer_and_longer(lab):
    a, _, clock, _ = lab
    a.create('Meera', GOOD)
    for _ in range(5):
        with pytest.raises(acc.SignInRefused, match='not right'): a.sign_in('meera', 'wrong', '10.0.0.9')
    with pytest.raises(acc.SignInRefused, match='Too many'): a.sign_in('meera', GOOD, '10.0.0.9')
    clock.now += 31; 
    with pytest.raises(acc.SignInRefused, match='not right'): a.sign_in('meera', 'wrong', '10.0.0.9')
    clock.now += 31
    with pytest.raises(acc.SignInRefused, match='Too many'): a.sign_in('meera', GOOD, '10.0.0.9')      # now a full minute
    clock.now += 31; assert a.sign_in('meera', GOOD, '10.0.0.9')
    with pytest.raises(acc.SignInRefused, match='not right'): a.sign_in('nobody', GOOD, '10.0.0.8')


def test_nobody_is_signed_out_in_flight(lab):
    a, _, clock, flying = lab
    a.create('Meera', GOOD); a.set_settings(idle_hours=1); token = a.sign_in('meera', GOOD)
    flying.append('drone0'); clock.now += 5 * 3600; assert a.who(token)['name'] == 'Meera'
    flying.clear(); clock.now += 1800; assert a.who(token)
    clock.now += 3 * 3600; assert a.who(token) is None


def test_sessions_survive_a_restart_and_hold_no_secret(lab, tmp_path):
    a, _, clock, _ = lab
    a.create('Meera', GOOD); token = a.sign_in('meera', GOOD)
    again = acc.Accounts(tmp_path, clock=clock); assert again.who(token)['role'] == 'admin'
    text = ''.join((tmp_path / f).read_text() for f in ('accounts.json', 'sessions.json', 'activity.jsonl'))
    assert GOOD not in text and token not in text
    if sys.platform != 'win32':
        for f in ('accounts.json', 'sessions.json', 'activity.jsonl'): assert stat.S_IMODE(os.stat(tmp_path / f).st_mode) == 0o600
    again.sign_out(token); assert again.who(token) is None


def test_new_password_signs_the_other_devices_out(lab):
    a, _, _, _ = lab
    a.create('Meera', GOOD); here, phone = a.sign_in('meera', GOOD), a.sign_in('meera', GOOD)
    with pytest.raises(ValueError, match='current password'): a.change_password('meera', 'nope', 'Another-One-9')
    a.change_password('meera', GOOD, 'Another-One-9', here)
    assert a.who(here) and a.who(phone) is None and a.sign_in('meera', 'Another-One-9')


def test_last_admin_and_bad_input(lab):
    a, _, _, _ = lab
    for name, password in (('', GOOD), ('a/b', GOOD), ('x' * 40, GOOD), ('Meera', 'short'), ('Meera', 'password'), ('Meera', 'aaaaaaaaaa')):
        with pytest.raises(ValueError): a.create(name, password)
    a.create('Meera', GOOD); a.create('Asha', GOOD + 'x')
    for call in (lambda: a.remove('meera'), lambda: a.update('meera', role='pilot'), lambda: a.create('MEERA', GOOD), lambda: a.update('asha', role='king')):
        with pytest.raises(ValueError): call()
    a.set_settings(lock_this_computer=True); a.remove('asha'); a.remove('meera')
    assert not a.exist and a.settings['lock_this_computer'] is False


def test_a_damaged_account_file_never_opens_the_door(tmp_path):
    (tmp_path / 'accounts.json').write_text('{"users": ')
    a = acc.Accounts(tmp_path); gate = Gatekeeper(a, own_addresses=lambda: {'192.168.1.36'})
    with pytest.raises(Refused): ask(gate, '/api/arm', client='192.168.1.50', body={})
    with pytest.raises(ValueError, match='damaged'): a.create('Eve', GOOD)
    assert ask(gate, '/api/emergency', body={'action': 'LAND'})


def test_activity_list(lab):
    a, _, _, _ = lab
    a.log(logged('/api/arm', {'arm': False, 'drone_ids': ['drone0']}), 'Meera'); a.log(logged('/api/fleet/command', {'action': 'start', 'drone_id': 'drone1'}), 'Asha')
    assert [(e['what'], e['who']) for e in a.activity()] == [('start mission drone1', 'Asha'), ('disarm drone0', 'Meera')]
    assert logged('/api/fleet/command', {'action': 'tuning'}) == '' and logged('/api/tuning', {}) == ''


def test_headers():
    page = security_headers(page=True)
    assert "'unsafe-inline'" not in page['Content-Security-Policy'].split('style-src')[0] and page['X-Content-Type-Options'] == 'nosniff'
    assert 'Content-Security-Policy' not in security_headers()
