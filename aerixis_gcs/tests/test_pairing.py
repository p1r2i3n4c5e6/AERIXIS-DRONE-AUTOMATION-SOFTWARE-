"""AXP1 pairing protocol, GCS side (2026-12-03): the same golden packets as the drone's C++ gtests
(aerostack2 aerixis/drone_link/as2_gcs_pairing/test/test_protocol.cpp), reply checks, the identity file,
and the discovery manager against a stand-in drone on UDP (list, PIN pairing, Connect data, no token leak)."""
import hashlib
import hmac
import json
import os
import socket
import stat
import threading
import time

import pytest

import aerixis_pairing as axp
import pairing_discovery as pd

GCS = bytes(range(1, 9))
KEY = bytes(range(32))
NONCE = bytes(range(100, 112))
DRONE_NONCE = bytes(range(200, 208))
TOKEN = 'tok_' + 'x' * 60


def test_golden_packets_match_the_drone():
    assert axp.make_discover(GCS, KEY, NONCE).hex() == \
        '415850310101020304050607086465666768696a6b6c6d6e6fc6035f9645d9f3fea8ec6f54233bf81d'
    assert axp.make_pair_pin(GCS, KEY, NONCE, 'Laptop A', 'drone1').hex() == (
        '415850310301020304050607086465666768696a6b6c6d6e6f084c6170746f705f41d980550753c412dbb3bf8f321cdaf12b48'
        '99c283e8302496f58121369e41abb5a7fb26e1de7eb3559e719ccff3b45f8e')
    assert axp.make_pair_token(GCS, KEY, NONCE, 'Laptop A', TOKEN).hex() == (
        '415850310401020304050607086465666768696a6b6c6d6e6f084c6170746f705f41a8c420ca96cf08a1402210be8732cc8e23'
        'c54eb0afda032354afdd327a64ef24da4b33e95eba940a2de201e7134b5a36')
    offer = axp.make_offer(GCS, KEY, NONCE, DRONE_NONCE, 1, 'drone1', 2, 14550, TOKEN)
    assert offer.hex().startswith('415850310201020304050607086465666768696a6b6c6d6e6f01c8c9cacbcccdcecf0238d6')
    reply = axp.read_reply(offer, GCS, KEY, NONCE)
    assert reply == dict(kind='offer', drone_id='drone1', system_id=2, gateway_port=14550, token=TOKEN, paired_now=True)


def test_reply_is_bound_to_gcs_key_and_request():
    offer = axp.make_offer(GCS, KEY, NONCE, DRONE_NONCE, 0, 'drone0', 1, 14550, TOKEN)
    assert axp.read_reply(offer + bytes(249 - len(offer)), GCS, KEY, NONCE)['token'] == TOKEN   # MAVLink padding
    assert axp.read_reply(offer, GCS, KEY, bytes(12)) is None                # other request
    assert axp.read_reply(offer, bytes(8), KEY, NONCE) is None               # other GCS
    assert axp.read_reply(offer, GCS, bytes(32), NONCE) is None              # other key
    for i in range(len(offer)):                                               # any damaged byte
        bad = bytearray(offer); bad[i] ^= 1
        assert axp.read_reply(bytes(bad), GCS, KEY, NONCE) is None, i
    assert TOKEN.encode() not in offer                                        # token never in clear
    assert axp.read_reply(b'short', GCS, KEY, NONCE) is None


def test_not_paired_reply_has_no_secret():
    packet = axp._header(axp.NOT_PAIRED, GCS, NONCE) + bytes([3, 6]) + b'drone2'
    assert axp.read_reply(packet, GCS, KEY, NONCE) == dict(kind='not_paired', drone_id='drone2', system_id=3)


def test_pin_key_is_slow_and_salted_per_request():
    a = axp._auth_key(axp.PAIR_PIN, GCS, NONCE, '1234')
    assert a == hashlib.pbkdf2_hmac('sha256', b'1234', b'AXP1-pin' + GCS + NONCE, 20000, 32)
    assert a != axp._auth_key(axp.PAIR_PIN, GCS, bytes(12), '1234')


def test_identity_is_created_once_and_private(tmp_path):
    path = tmp_path / 'cfg' / 'gcs_identity.json'
    one = axp.Identity(path)
    assert stat.S_IMODE(os.stat(path).st_mode) == 0o600
    two = axp.Identity(path)
    assert (one.gcs_id, one.key, one.name) == (two.gcs_id, two.key, two.name)
    path.write_text('{broken')
    three = axp.Identity(path)
    assert three.gcs_id != one.gcs_id and (tmp_path / 'cfg' / 'gcs_identity.json.bad').exists()


def test_parse_target():
    assert pd.parse_target('192.168.144.20') == ('192.168.144.20', 14590)
    assert pd.parse_target('192.168.144.255:14591') == ('192.168.144.255', 14591)
    assert pd.parse_target('drone-1.local') == ('drone-1.local', 14590)
    for bad in ('', '1.2.3.4:0', '1.2.3.4:x', 'a b', 'x:1:2', 'bad_host!'):
        with pytest.raises(ValueError):
            pd.parse_target(bad)


class FakeDrone:
    """Stand-in for the drone's C++ responder on UDP (same rules: paired store, PIN, NOT_PAIRED)."""

    def __init__(self, drone_id, system_id, token, pin):
        self.drone_id, self.system_id, self.token, self.pin = drone_id, system_id, token, pin
        self.paired = {}
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 0)); self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.running = True
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        while self.running:
            try:
                packet, sender = self.sock.recvfrom(512)
            except (socket.timeout, OSError):
                continue
            reply = self.handle(packet)
            if reply:
                self.sock.sendto(reply, sender)

    def handle(self, p):
        kind, gid, nonce = p[4], p[5:13], p[13:25]
        if kind == axp.DISCOVER:
            key = self.paired.get(gid)
            if key is None:
                return axp._header(axp.NOT_PAIRED, gid, nonce) + bytes([self.system_id, len(self.drone_id)]) + self.drone_id.encode()
            if not hmac.compare_digest(p[25:41], axp._mac(key, p[:25])[:16]):
                return None
            return axp.make_offer(gid, key, nonce, os.urandom(8), 0, self.drone_id, self.system_id, 14550, self.token)
        if kind == axp.PAIR_PIN:
            n = p[25]
            auth = axp._auth_key(axp.PAIR_PIN, gid, nonce, self.pin)
            body = 26 + n + 32
            if not hmac.compare_digest(p[body:body + 16], axp._mac(axp._mac(auth, b'AXP1-mac'), p[:body])[:16]):
                return None
            wrap = axp._mac(auth, b'AXP1-wrap')
            self.paired[gid] = bytes(a ^ b for a, b in zip(p[26 + n:body], wrap))
            return axp.make_offer(gid, self.paired[gid], nonce, os.urandom(8), 1, self.drone_id, self.system_id, 14550, self.token)
        return None


class FakeFleet:
    profiles = {}


def wait_for(fn, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end:
        value = fn()
        if value:
            return value
        time.sleep(0.05)
    return fn()


def test_discovery_lists_pairs_and_connects_two_drones(tmp_path):
    a = FakeDrone('drone0', 1, 'A' * 64, '4321')
    b = FakeDrone('drone1', 2, 'B' * 64, '4321')
    disc = pd.Discovery(tmp_path, bridge=None, fleet=FakeFleet())
    try:
        disc.set_targets([f'127.0.0.1:{a.port}', f'127.0.0.1:{b.port}'])
        rows = wait_for(lambda: len(disc.snapshot()['drones']) == 2 and disc.snapshot()['drones'])
        assert {r['status'] for r in rows} == {'not_paired'}
        with pytest.raises(ValueError, match='not paired'):
            disc.offer('drone0#1')
        with pytest.raises(ValueError, match='PIN'):
            disc.pair_pin('12')
        assert disc.pair_pin('4321')['sent'] == 2
        rows = wait_for(lambda: all(r['status'] == 'available' for r in disc.snapshot()['drones']) and disc.snapshot()['drones'])
        assert sorted((r['drone_id'], r['system_id']) for r in rows) == [('drone0', 1), ('drone1', 2)]
        assert 'token' not in json.dumps(disc.snapshot())          # tokens stay in the server
        assert disc.offer('drone1#2')['token'] == 'B' * 64
        assert disc.offer('drone0#1')['host'] == '127.0.0.1'
        assert any('paired with this GCS' in m['text'] for m in disc.snapshot()['messages'])
        # Already in the aircraft list with the same token -> 'connected'.
        FakeFleet.profiles = {'drone0': dict(transport='mavlink', system_id=1, token='A' * 64)}
        status = {r['drone_id']: r['status'] for r in disc.snapshot()['drones']}
        assert status == {'drone0': 'connected', 'drone1': 'available'}
        # Targets are saved for the next start.
        assert json.loads((tmp_path / 'pairing.json').read_text())['targets'] == [f'127.0.0.1:{a.port}', f'127.0.0.1:{b.port}']
    finally:
        disc.close(); a.running = b.running = False
        FakeFleet.profiles = {}


def test_wrong_pin_and_unrequested_replies_are_ignored(tmp_path):
    a = FakeDrone('drone0', 1, 'A' * 64, '4321')
    disc = pd.Discovery(tmp_path, bridge=None, fleet=FakeFleet())
    try:
        disc.set_targets([f'127.0.0.1:{a.port}'])
        disc.pair_pin('9999')
        time.sleep(1.0)
        assert all(r['status'] == 'not_paired' for r in disc.snapshot()['drones'])
        # A valid-looking offer for a nonce this GCS never sent is dropped.
        fake = axp.make_offer(disc.identity.gcs_id, disc.identity.key, bytes(12), bytes(8), 0, 'evil', 9, 1, 'T' * 40)
        assert disc.receive(fake, 'udp', ('127.0.0.1', 1)) is None
        assert 'evil' not in json.dumps(disc.snapshot())
    finally:
        disc.close(); a.running = False


def test_field_mode_skips_loopback_targets(tmp_path):
    class Bridge:
        mode = 'real'; conn_type = 'udp'; socket = None; on_pairing = None
    disc = pd.Discovery(tmp_path, bridge=Bridge(), fleet=FakeFleet())
    try:
        disc.set_targets(['127.0.0.1:14590', '192.168.144.255'])
        assert [t[0] for t in disc._udp_targets()] == ['192.168.144.255']
        with pytest.raises(ValueError):
            disc.set_targets(['not an address'])
    finally:
        disc.close()
