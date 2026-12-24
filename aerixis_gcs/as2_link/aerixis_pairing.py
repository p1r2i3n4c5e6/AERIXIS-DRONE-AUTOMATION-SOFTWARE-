"""AERIXIS GCS pairing protocol "AXP1" - GCS side (2026-12-03).

Byte-for-byte the same protocol as the drone's C++ responder (aerostack2 aerixis/drone_link/as2_gcs_pairing,
include/as2_gcs_pairing/protocol.hpp has the full packet layout). Only the protocol is shared, no files or
code: the GCS never reads anything from the onboard software.

* Each GCS has its own identity: gcs_id (8 random bytes) + key (32 random bytes), kept in
  <config>/gcs_identity.json (0600). The drone stores the GCS identities it trusts.
* DISCOVER (signed with the GCS key) -> a drone that stores this GCS answers OFFER: drone ID, MAVLink
  system ID, gateway port and the fleet token encrypted for this GCS and bound to the request's nonce.
  A drone that does not know this GCS answers NOT_PAIRED (drone ID + system ID only).
* First time: PAIR_PIN (the drone's panel PIN, PBKDF2) or PAIR_TOKEN (the token typed in by hand) gives
  the drone this GCS's key; the drone then answers with an OFFER at once.
"""
import hashlib
import hmac
import json
import os
import secrets
import struct

MAGIC = b'AXP1'
MAVLINK_MESSAGE_TYPE = 42002
MAX_PACKET = 249
HEADER_SIZE = 25
TAG = 16
KEY_SIZE = 32
PIN_ITERATIONS = 20000
MAX_ID, MAX_NAME, MAX_TOKEN = 32, 32, 96
DISCOVER, OFFER, PAIR_PIN, PAIR_TOKEN, NOT_PAIRED = 1, 2, 3, 4, 5
FLAG_PAIRED_NOW = 1
DEFAULT_PORT = 14590


def _mac(key, data):
    return hmac.new(key, data, hashlib.sha256).digest()


def _header(kind, gcs_id, nonce):
    if len(gcs_id) != 8 or len(nonce) != 12:
        raise ValueError('gcs_id must be 8 bytes and nonce 12 bytes')
    return MAGIC + bytes([kind]) + gcs_id + nonce


def clean_name(name):
    out = ''.join(c if 32 < ord(c) < 127 else '_' for c in str(name))[:MAX_NAME]
    return out or 'GCS'


def _auth_key(kind, gcs_id, nonce, secret):
    secret = secret.encode() if isinstance(secret, str) else bytes(secret)
    if kind == PAIR_PIN:
        return hashlib.pbkdf2_hmac('sha256', secret, b'AXP1-pin' + gcs_id + nonce, PIN_ITERATIONS, KEY_SIZE)
    return _mac(secret, b'AXP1-token' + gcs_id + nonce)


def _keystream(key, nonce, drone_nonce, size):
    out, counter = b'', 0
    while len(out) < size:
        out += _mac(key, b'AXP1-ks' + nonce + drone_nonce + bytes([counter]))
        counter += 1
    return out[:size]


def make_discover(gcs_id, key, nonce):
    packet = _header(DISCOVER, gcs_id, nonce)
    return packet + _mac(key, packet)[:TAG]


def _make_pair(kind, gcs_id, key, nonce, name, secret):
    name = clean_name(name).encode()
    auth = _auth_key(kind, gcs_id, nonce, secret)
    wrap = _mac(auth, b'AXP1-wrap')
    packet = _header(kind, gcs_id, nonce) + bytes([len(name)]) + name + bytes(a ^ b for a, b in zip(key, wrap))
    return packet + _mac(_mac(auth, b'AXP1-mac'), packet)[:TAG]


def make_pair_pin(gcs_id, key, nonce, name, pin):
    return _make_pair(PAIR_PIN, gcs_id, key, nonce, name, pin)


def make_pair_token(gcs_id, key, nonce, name, token):
    return _make_pair(PAIR_TOKEN, gcs_id, key, nonce, name, token)


def make_offer(gcs_id, key, nonce, drone_nonce, flags, drone_id, system_id, gateway_port, token):
    """Drone side (tests and the SITL stand-in only; the drone runs the C++ responder)."""
    drone_id, token = drone_id.encode(), token.encode()
    packet = (_header(OFFER, gcs_id, nonce) + bytes([flags]) + drone_nonce + bytes([system_id])
              + struct.pack('>H', gateway_port) + bytes([len(drone_id)]) + drone_id + bytes([len(token)])
              + bytes(a ^ b for a, b in zip(token, _keystream(key, nonce, drone_nonce, len(token)))))
    return packet + _mac(key, packet)[:TAG]


def read_reply(packet, gcs_id, key, nonce):
    """An OFFER / NOT_PAIRED for THIS GCS and THIS request, as a dict, else None (forged, damaged, for
    another GCS or an older request). OFFER carries the decrypted token."""
    packet = bytes(packet)
    if len(packet) < HEADER_SIZE or packet[:4] != MAGIC or packet[5:13] != gcs_id or packet[13:25] != nonce:
        return None
    kind, at = packet[4], HEADER_SIZE
    if kind == NOT_PAIRED:
        if len(packet) < at + 2:
            return None
        system_id, size = packet[at], packet[at + 1]
        drone_id = packet[at + 2:at + 2 + size]
        if not 0 < size <= MAX_ID or len(drone_id) != size:
            return None
        return dict(kind='not_paired', drone_id=drone_id.decode('ascii', 'replace'), system_id=system_id)
    if kind != OFFER or len(packet) < at + 13:
        return None
    flags, drone_nonce, system_id = packet[at], packet[at + 1:at + 9], packet[at + 9]
    gateway_port = struct.unpack('>H', packet[at + 10:at + 12])[0]
    at += 12
    size = packet[at]
    at += 1
    if not 0 < size <= MAX_ID or len(packet) < at + size + 1:
        return None
    drone_id = packet[at:at + size]
    at += size
    token_size = packet[at]
    at += 1
    if token_size > MAX_TOKEN or len(packet) < at + token_size + TAG:
        return None
    if not hmac.compare_digest(packet[at + token_size:at + token_size + TAG], _mac(key, packet[:at + token_size])[:TAG]):
        return None
    token = bytes(a ^ b for a, b in zip(packet[at:at + token_size], _keystream(key, nonce, drone_nonce, token_size)))
    try:
        return dict(kind='offer', drone_id=drone_id.decode('ascii'), system_id=system_id, gateway_port=gateway_port,
                    token=token.decode('ascii'), paired_now=bool(flags & FLAG_PAIRED_NOW))
    except UnicodeDecodeError:
        return None


class Identity:
    """This GCS's pairing identity, created once (<config>/gcs_identity.json, mode 0600)."""

    def __init__(self, path, default_name='AERIXIS GCS'):
        self.path = str(path)
        try:
            with open(self.path) as stream:
                data = json.load(stream)
            self.gcs_id = bytes.fromhex(data['gcs_id'])
            self.key = bytes.fromhex(data['key'])
            self.name = clean_name(data.get('name') or default_name)
            if len(self.gcs_id) != 8 or len(self.key) != KEY_SIZE:
                raise ValueError('bad sizes')
        except (OSError, ValueError, KeyError, TypeError):
            if os.path.exists(self.path):
                os.replace(self.path, self.path + '.bad')      # keep a damaged file for a look, never reuse it
            self.gcs_id, self.key = secrets.token_bytes(8), secrets.token_bytes(KEY_SIZE)
            import socket
            self.name = clean_name('%s-%s' % (default_name.replace(' ', '-'), socket.gethostname()))
            self._save()

    def _save(self):
        os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)
        tmp = self.path + '.tmp'
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'w') as stream:
            json.dump(dict(gcs_id=self.gcs_id.hex(), key=self.key.hex(), name=self.name), stream)
        os.replace(tmp, self.path)

    @property
    def short_id(self):
        return self.gcs_id.hex()
