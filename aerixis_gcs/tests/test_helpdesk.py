"""Help desk checks, support report, and the LAN door (2026-12-24)."""
import hashlib
import io
import json
import urllib.error
import urllib.request
import zipfile

import pytest

import helpdesk
import lan_door
from accounts import Accounts

ACCESS = dict(system='windows', firewall='allowed', serial='allowed', can_repair=True, text='Fine.')
ROUTER = dict(kind='router', ip='192.168.1.1', name='Router', label='', status='on', app='', behind=[], drone=None)


def facts(devices=(), mode='real', drones=(), access=None, state=None, networks=None):
    nets = [dict(network='192.168.1.0/24', ssid='Office_5G', adapter='Wi-Fi', own_ip='192.168.1.36', scanned_at=1, devices=[ROUTER, *devices])] if networks is None else networks
    return dict(net=dict(networks=nets), state=state or {}, access=dict(ACCESS, **(access or {})), drones=list(drones), mode=mode, version='1.5.0')


def mk15(status='on', app='AERIXIS Link', pi='on'):
    return dict(kind='mk15', ip='192.168.1.33', name='MK15 controller', label='', status=status, app=app, drone=None,
                behind=[dict(kind='pi', status=pi)] if app else [])


def by_id(f): return {c['id']: c for c in helpdesk.checks(f)}


def test_everything_fine():
    c = by_id(facts([mk15()], drones=[dict(drone_id='drone1', heard=True, listed=True, status='connected')]))
    assert {x['state'] for x in c.values()} == {'ok'} and 'drone1 sends' in c['heartbeat']['text']


def test_each_break_in_the_chain_names_its_repair():
    assert by_id(facts(mode='sim'))['mode']['fix']['action'] == 'field'
    assert by_id(facts(networks=[]))['network']['state'] == 'bad'
    assert by_id(facts(access=dict(firewall='missing')))['firewall']['fix']['action'] == 'firewall'
    assert 'client isolation' in by_id(facts())['hub']['text']                       # only the router answers
    assert 'was here before' in by_id(facts([mk15('missing')]))['hub']['text']
    assert by_id(facts([mk15('wait', app='')]))['app-192.168.1.33']['fix']['action'] == 'guide:mk15'
    assert 'must not use 192.168.144.20' in by_id(facts([mk15('wait', pi='missing')]))['pi']['text']
    assert by_id(facts([mk15()], drones=[dict(drone_id='drone1', status='not_paired')]))['pair']['fix']['action'] == 'pair'
    assert by_id(facts([mk15()], drones=[dict(drone_id='drone1', status='available', listed=False)]))['ready']['fix']['action'] == 'connect'
    assert 'silent' in by_id(facts([mk15()], drones=[dict(drone_id='drone1', status='connected', listed=True, heard=False)]))['heartbeat']['text']
    assert 'System ID 2' in by_id(facts(state=dict(link_conflicts={'2': ['A', 'B']})))['twin-2']['text']


def test_the_support_report_holds_no_secret():
    token, mac = 'tok_' + 'x' * 60, '00:0a:f5:00:00:30'
    f = facts([dict(mk15(), mac=mac)], state=dict(logs=[dict(time='10:00', severity='INFO', message=f'token={token} password: hunter22 from {mac}')], secret='abcd1234'))
    pack = zipfile.ZipFile(io.BytesIO(helpdesk.report(f, {'gcs.log': json.dumps(dict(token=token, pin='4711', note='link open'))})))
    text = ''.join(pack.read(n).decode() for n in pack.namelist())
    assert token not in text and 'hunter22' not in text and '4711' not in text and 'abcd1234' not in text and 'db:30' not in text
    assert 'link open' in text and '00:0a:f5:xx' in text and '192.168.1.33' in text


@pytest.fixture
def door(tmp_path):
    apps = tmp_path / 'apps'; apps.mkdir(); (apps / 'Link-1.0.apk').write_bytes(b'APK'); (apps / 'bad.apk').write_bytes(b'changed')
    rows = [dict(id='a', name='AERIXIS Link', version='1.0', file='Link-1.0.apk', sha256=hashlib.sha256(b'APK').hexdigest(), **{'for': 'MK15'}),
            dict(id='b', name='Bad', file='bad.apk', sha256='0' * 64), dict(id='c', name='Only a link', source='https://example.org')]
    (apps / 'apps.json').write_text(json.dumps(rows))
    d = lan_door.LanDoor(tmp_path, Accounts(tmp_path), port=0, apps=apps); yield d; d.close()


def get(door, path):
    try:
        with urllib.request.urlopen(f'http://127.0.0.1:{door.port}{path}', timeout=3) as r: return r.status, r.read()
    except urllib.error.HTTPError as e: return e.code, e.read()


def test_the_door_offers_the_apps_only_while_open(door):
    door.start(None); assert door.server is None                                      # nothing listens until asked
    s = door.open_apps(); assert s['apps_open'] and [a['ready'] for a in s['apps']] == [True, False, False]
    assert get(door, '/get/Link-1.0.apk') == (200, b'APK') and b'AERIXIS Link' in get(door, '/')[1]
    for path in ('/get/bad.apk', '/get/apps.json', '/get/../accounts.json', '/api/state', '/index.html'): assert get(door, path)[0] == 404, path
    door.apps_until = 0; assert get(door, '/get/Link-1.0.apk')[0] == 403


def test_remote_needs_an_account(door):
    door.start(None)
    with pytest.raises(ValueError, match='account'): door.set_remote(True)
    door.accounts.create('Prince', 'rescue-Boat-7'); assert door.set_remote(True)['remote_open']
    door.set_remote(False); assert door.server is None
