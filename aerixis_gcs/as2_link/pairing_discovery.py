"""Automatic drone discovery for the GCS (2026-12-03) - "Nearby drones" on the Connect page.

Keeps asking, on its own, every drone it can reach whether it is paired with this GCS (AXP1 protocol,
aerixis_pairing.py):
  * over the open MAVLink link (telemetry radio or the UDP link): V2_EXTENSION 42002 to every system;
  * over the HM30 / Ethernet networks: one UDP datagram to each address the operator entered
    (a drone's IP, IP:port, or a broadcast address such as 192.168.144.255), drone pairing port 14590.
Every drone that answers with a valid offer is listed as "available" with its drone ID, system ID and
token (the token never leaves this server); one click on Connect adds it to the aircraft list. A drone
that answers "not paired" is listed too, so the operator can pair it once with its panel PIN.
No file link with the onboard software: everything arrives over the link.
"""
import ipaddress
import json
import os
import secrets
import select
import socket
import threading
import time

import aerixis_pairing as axp

UDP_PERIOD_S = 3.0        # per UDP target
LINK_PERIOD_S = 6.0       # over the MAVLink link (shared radio: keep it light, ~0.3 KB each round)
REQUEST_TTL_S = 20.0      # replies to older requests are ignored
STALE_S = 20.0            # a drone not heard for this long drops out of the list
MAX_TARGETS = 32


def parse_target(text, default_port=axp.DEFAULT_PORT):
    """'192.168.144.20', '192.168.144.255', '10.0.0.7:14591' or a host name -> (host, port)."""
    text = str(text or '').strip()
    if not text or len(text) > 255 or any(c.isspace() for c in text):
        raise ValueError('Enter an IP address, IP:port or host name')
    host, port = text, default_port
    if text.count(':') == 1:
        host, port_text = text.rsplit(':', 1)
        if not port_text.isdigit() or not 1 <= int(port_text) <= 65535:
            raise ValueError(f'{text}: port must be 1-65535')
        port = int(port_text)
    try:
        ipaddress.IPv4Address(host)
    except ValueError:
        if not all(part and (part.replace('-', '').isalnum()) for part in host.split('.')):
            raise ValueError(f'{text}: not an IPv4 address or host name')
    return host, port


class Discovery:
    def __init__(self, config_dir, bridge=None, fleet=None, clock=time.monotonic):
        self.config_path = os.path.join(str(config_dir), 'pairing.json')
        self.identity = axp.Identity(os.path.join(str(config_dir), 'gcs_identity.json'))
        self.bridge, self.fleet, self.clock = bridge, fleet, clock
        self.lock = threading.RLock()
        self.pending = {}       # nonce -> {'at', 'kind', 'target'}
        self.found = {}         # (drone_id, system_id) -> entry (with token)
        self.messages = []      # last pairing results for the page
        self.targets = []
        self.auto = []          # addresses the network scan found (Networks page), asked like typed ones, never saved
        self.enabled = True
        self._load()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind(('0.0.0.0', 0))
        self.next_udp = 0.0
        self.next_link = 0.0
        self.running = True
        if bridge is not None:
            bridge.on_pairing = lambda packet: self.receive(packet, 'link', None)
        self.threads = [threading.Thread(target=self._send_loop, name='pairing-send', daemon=True),
                        threading.Thread(target=self._recv_loop, name='pairing-recv', daemon=True)]
        for thread in self.threads:
            thread.start()

    # ---------------------------------------------------------------- settings
    def _load(self):
        try:
            with open(self.config_path) as stream:
                data = json.load(stream)
            self.targets = [t for t in data.get('targets', []) if isinstance(t, str)][:MAX_TARGETS]
            self.enabled = bool(data.get('enabled', True))
        except (OSError, ValueError, AttributeError):
            pass

    def _save(self):
        tmp = self.config_path + '.tmp'
        with open(tmp, 'w') as stream:
            json.dump(dict(targets=self.targets, enabled=self.enabled), stream)
        os.replace(tmp, self.config_path)

    def set_targets(self, targets, enabled=None):
        if not isinstance(targets, list) or len(targets) > MAX_TARGETS:
            raise ValueError(f'Up to {MAX_TARGETS} addresses')
        clean = []
        for text in targets:
            text = str(text).strip()
            if text:
                parse_target(text)          # raises with a readable message
                if text not in clean:
                    clean.append(text)
        with self.lock:
            self.targets = clean
            if enabled is not None:
                self.enabled = bool(enabled)
            self._save()
            self.next_udp = 0.0             # ask the new addresses at once
            self.next_link = 0.0
        return self.snapshot()

    def set_auto(self, hosts):
        """Every MK15 and drone computer the network scan finds is asked too (2026-12-24): a paired drone shows up
        with its token by itself, on whatever address the router gave its MK15 today."""
        hosts = list(dict.fromkeys(str(h) for h in hosts))[:MAX_TARGETS]
        with self.lock:
            if set(hosts) - set(self.auto):
                self.next_udp = 0.0         # someone new: ask at once
            self.auto = hosts

    # ---------------------------------------------------------------- sending
    def _mode(self):
        return getattr(self.bridge, 'mode', None) if self.bridge is not None else None

    def _udp_targets(self):
        out = []
        for text in self.targets:
            try:
                host, port = parse_target(text)
            except ValueError:
                continue
            # Field and Simulation stay apart: no loopback (simulated) drones in Field mode.
            if self._mode() == 'real' and host.startswith('127.'):
                continue
            out.append((text, host, port))
        if self._mode() != 'sim':           # real MK15s are never asked in Simulation mode
            known = {host for _, host, _ in out}
            out += [(host, host, axp.DEFAULT_PORT) for host in self.auto if host not in known]
        return out[:2 * MAX_TARGETS]

    def _link_open(self):
        bridge = self.bridge
        if bridge is None:
            return False
        if getattr(bridge, 'extra', None) is not None and bridge.extra.open_links():
            return True
        if bridge.conn_type == 'serial':
            return bool(bridge.serial_conn and getattr(bridge.serial_conn, 'is_open', False))
        return bridge.socket is not None

    def _new_nonce(self, kind, target):
        nonce = secrets.token_bytes(12)
        with self.lock:
            now = self.clock()
            self.pending = {n: p for n, p in self.pending.items() if now - p['at'] < REQUEST_TTL_S}
            self.pending[nonce] = dict(at=now, kind=kind, target=target)
        return nonce

    def _send(self, kind, builder, udp=True, link=True):
        sent = 0
        if udp:
            for text, host, port in self._udp_targets():
                nonce = self._new_nonce(kind, text)
                try:
                    self.sock.sendto(builder(nonce), (host, port))
                    sent += 1
                except OSError:
                    pass        # network not up yet (HM30 off): next round
        if link and self._link_open():
            nonce = self._new_nonce(kind, 'link')
            try:
                self.bridge.send_pairing(builder(nonce))
                sent += 1
            except Exception:
                pass
        return sent

    def discover_now(self):
        ident = self.identity
        return self._send('discover', lambda n: axp.make_discover(ident.gcs_id, ident.key, n))

    def pair_pin(self, pin):
        pin = str(pin or '').strip()
        if not 4 <= len(pin) <= 32:
            raise ValueError('Panel PIN: 4-32 characters')
        ident = self.identity
        sent = self._send('pin', lambda n: axp.make_pair_pin(ident.gcs_id, ident.key, n, ident.name, pin))
        if not sent:
            raise ValueError('No link and no network address to send the pairing request: open a link or add an address')
        return dict(ok=True, sent=sent)

    def pair_token(self, token):
        """After a drone was added by hand with its token: that drone stores this GCS, so next time it is
        found automatically. Only the drone that owns the token accepts it."""
        ident = self.identity
        if not isinstance(token, str) or len(token) < 32:
            return 0
        return self._send('token', lambda n: axp.make_pair_token(ident.gcs_id, ident.key, n, ident.name, token))

    def _send_loop(self):
        while self.running:
            time.sleep(0.25)
            try:
                if not self.enabled:
                    continue
                now = self.clock()
                ident = self.identity
                builder = lambda n: axp.make_discover(ident.gcs_id, ident.key, n)
                if now >= self.next_udp:
                    self.next_udp = now + UDP_PERIOD_S
                    self._send('discover', builder, udp=True, link=False)
                if now >= self.next_link:
                    self.next_link = now + LINK_PERIOD_S
                    self._send('discover', builder, udp=False, link=True)
            except Exception as exc:     # never let discovery die
                print(f'pairing discovery: {exc!r}', flush=True)

    # ---------------------------------------------------------------- receiving
    def _recv_loop(self):
        while self.running:
            try:
                readable, _, _ = select.select([self.sock], [], [], 0.5)
                if readable:
                    packet, sender = self.sock.recvfrom(1024)
                    self.receive(packet, 'udp', sender)
            except OSError:
                time.sleep(0.2)

    def receive(self, packet, via, sender):
        packet = bytes(packet)
        if len(packet) < axp.HEADER_SIZE:
            return None
        nonce = packet[13:25]
        with self.lock:
            request = self.pending.get(nonce)
        if request is None:
            return None
        reply = axp.read_reply(packet, self.identity.gcs_id, self.identity.key, nonce)
        if reply is None:
            return None
        key = (reply['drone_id'], int(reply['system_id']))
        with self.lock:
            entry = self.found.get(key, {})
            entry.update(drone_id=reply['drone_id'], system_id=int(reply['system_id']), last_seen=self.clock())
            if via == 'udp':
                entry.update(host=sender[0], pairing_port=sender[1])
                entry.setdefault('via', 'udp')
                if via != entry['via'] and entry['via'] == 'link':
                    entry['via'] = 'link+udp'
            else:
                entry['via'] = 'link+udp' if entry.get('host') else 'link'
            if reply['kind'] == 'offer':
                # One note per drone that was not available before (it answers on every path: link and UDP).
                newly = entry.get('status') != 'available'
                entry.update(status='available', token=reply['token'], gateway_port=reply['gateway_port'])
                if reply['paired_now'] and newly:
                    self._note(f"{reply['drone_id']} paired with this GCS ({'panel PIN' if request['kind'] == 'pin' else 'token'})")
            elif entry.get('status') != 'available' or self.clock() - entry.get('offer_at', 0) > STALE_S:
                entry['status'] = 'not_paired'
            if reply['kind'] == 'offer':
                entry['offer_at'] = self.clock()
            self.found[key] = entry
        return reply

    def _note(self, text):
        self.messages = (self.messages + [dict(time=time.time(), text=text)])[-10:]

    # ---------------------------------------------------------------- page / connect
    def snapshot(self):
        now = self.clock()
        profiles = dict(getattr(self.fleet, 'profiles', {}) or {}) if self.fleet is not None else {}
        rows = []
        with self.lock:
            for (drone_id, system_id), e in sorted(self.found.items()):
                age = now - e['last_seen']
                if age > STALE_S:
                    continue
                profile = profiles.get(drone_id) or {}
                connected = (profile.get('transport') == 'mavlink' and int(profile.get('system_id') or 0) == system_id
                             and e.get('token') and profile.get('token') == e.get('token'))
                rows.append(dict(key=f'{drone_id}#{system_id}', drone_id=drone_id, system_id=system_id,
                                 status='connected' if connected else e.get('status', 'not_paired'),
                                 via=e.get('via'), host=e.get('host'), gateway_port=e.get('gateway_port'),
                                 age_s=round(age, 1),
                                 conflict=bool(profile) and not connected and e.get('status') == 'available'))
            targets, auto = list(self.targets), list(self.auto)
        return dict(auto=auto, gcs_id=self.identity.short_id, gcs_name=self.identity.name, enabled=self.enabled,
                    targets=targets, link_open=self._link_open(), drones=rows, messages=list(self.messages))

    def offer(self, key):
        """The full entry (with token) of an available drone, for Connect."""
        drone_id, _, system = str(key).rpartition('#')
        with self.lock:
            entry = self.found.get((drone_id, int(system) if system.isdigit() else -1))
            if entry is None or self.clock() - entry['last_seen'] > STALE_S:
                raise ValueError('That drone is no longer answering: wait for it to appear again')
            if entry.get('status') != 'available' or not entry.get('token'):
                raise ValueError(f'{drone_id} is not paired with this GCS yet: enter its panel PIN first')
            return dict(entry)

    def close(self):
        self.running = False
        try:
            self.sock.close()
        except OSError:
            pass
