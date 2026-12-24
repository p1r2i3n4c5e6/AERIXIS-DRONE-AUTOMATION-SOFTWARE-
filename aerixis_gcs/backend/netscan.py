"""Finds the drones on this computer's networks: router -> every MK15 on it -> what is behind each MK15 (2026-12-24).

For the Networks page. Nothing is typed in: the networks this computer is on are swept, every device is named from what
it answers, and each one gets a state the page shows as a dot:

    on       green    answered just now
    wait     yellow   connecting: it is there, but the next step is still missing (the hint says which)
    missing  red      expected (seen here before, or part of a drone) but does not answer
    unknown  hollow   cannot be known yet, e.g. the flight controller while its drone computer is silent

An MK15 is recognised by AERIXIS Link, the app that passes the drone on to the router's network: its ports 2222 and 8554
are open together. Those ports accept even when the drone is off, so what is behind them is only "on" after it answered
itself: the onboard panel its /api/state, the camera an RTSP OPTIONS, the drone computer its SSH greeting. The camera's
control port 37260 is never touched (the onboard tracker owns it) and no video is opened.

While a drone is armed or flies a mission nothing is sent: the scan pauses and the last states stay.
"""
import copy
import gzip
import ipaddress
import json
import os
import re
import socket
import threading
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import osnet

PORTS = (2222, 8554, 8090, 8080, 22, 80, 443, 445, 53)
SERVICE_NAMES = {2222: 'SSH to the drone', 8554: 'camera video', 8090: 'onboard panel', 8080: 'detection video', 22: 'SSH',
                 80: 'web page', 443: 'web page', 445: 'file sharing', 53: 'DNS'}
SIYI_NET = ipaddress.ip_network('192.168.144.0/24')
AIR, GROUND, PI, CAMERA = '192.168.144.11', '192.168.144.12', '192.168.144.20', '192.168.144.25'
# Fixed addresses of an AERIXIS drone (docs/FOUR_DRONE_LINKS.md): the laptop reaches them on the HM30 cable.
FIXED = {AIR: ('air', 'Air unit on the drone'), GROUND: ('ground', 'HM30 ground unit'), PI: ('pi', 'Drone computer (Raspberry Pi)'),
         CAMERA: ('camera', 'A8 mini camera')}
FIXED.update({f'192.168.144.{20 + n}': ('pi', f'Drone computer {n + 1} (Raspberry Pi)') for n in (1, 2, 3)})
FIXED.update({f'192.168.144.{25 + n}': ('camera', f'A8 mini camera {n + 1}') for n in (1, 2, 3)})
OTHER = ('device', 'Another device')
FC_ADDRESS = '192.168.1.10'
# Behind an MK15 two of these addresses are the controller itself (docs/FOUR_DRONE_LINKS.md): a Pi there is .21 to .23.
MK15_OWN = {GROUND: 'MK15 radio', PI: 'This MK15 (Android)'}
NAMES = dict(router='Router', mk15='MK15 controller', pi='Drone computer (Raspberry Pi)', camera='A8 mini camera',
             air='Air unit on the drone', ground='HM30 ground unit', fc='Flight controller', this='This computer',
             computer='Computer', phone='Phone or tablet', device='Device')
KINDS = tuple(NAMES)
REMEMBERED = ('mk15', 'pi', 'camera', 'ground', 'air')       # stay on the page in red when they stop answering
MK15_MAKER = '00:0a:f5'                                       # Wi-Fi card seen in a real MK15 (2026-12-23)
SWEEP_S, SWEEP_IDLE_S, CHECK_S, CHECK_IDLE_S = 30.0, 150.0, 4.0, 15.0
WATCHED_S = 12.0                                              # the page asked for the list this recently
MISSING_S = 10.0
GONE_S = 75.0                                                 # an ordinary device that left the network


class Probe:
    """Everything that touches the network, so the tests can play a router with three MK15s."""
    networks = staticmethod(osnet.local_networks)
    ping_many = staticmethod(osnet.ping_many)

    @staticmethod
    def neighbours():
        return osnet.neighbours(fresh=True)

    @staticmethod
    def routes():
        return osnet.read()['routes']

    @staticmethod
    def idle_adapters():
        return [a for a in osnet.adapters() if not a['up'] or not a['addresses']]

    @staticmethod
    def port_open(ip, port, timeout=0.6):
        try:
            with socket.create_connection((ip, port), timeout=timeout):
                return True
        except OSError:
            return False

    @staticmethod
    def panel(ip, port=8090, timeout=2.5):
        """The onboard panel's own state, or None. Read only, no PIN needed."""
        try:
            with urllib.request.urlopen(f'http://{ip}:{port}/api/state', timeout=timeout) as reply:
                data = json.loads(reply.read(400000).decode('utf-8', 'replace'))
        except (OSError, ValueError):
            return None
        return data if isinstance(data, dict) and 'drone_id' in data and 'web_port' in data else None

    @staticmethod
    def camera(ip, port=8554, timeout=2.0):
        """True when an RTSP server answers OPTIONS. Opens no video."""
        try:
            with socket.create_connection((ip, port), timeout=timeout) as link:
                link.settimeout(timeout)
                link.sendall(f'OPTIONS rtsp://{ip}:{port}/main.264 RTSP/1.0\r\nCSeq: 1\r\nUser-Agent: AERIXIS\r\n\r\n'.encode())
                return link.recv(256).startswith(b'RTSP/1.')
        except OSError:
            return False

    @staticmethod
    def ssh(ip, port, timeout=2.0):
        """True when an SSH server greets."""
        try:
            with socket.create_connection((ip, port), timeout=timeout) as link:
                link.settimeout(timeout)
                return link.recv(64).startswith(b'SSH-')
        except OSError:
            return False

    @staticmethod
    def link_app(ip, timeout=1.5):
        """AERIXIS Link 1.1 and later tell what they see on the drone's own network; 1.0 does not (None).
        {"app": "AERIXIS Link", "version": "1.1.0", "devices": [{"ip": "192.168.144.21", "ms": 12}, ...]}"""
        try:
            with urllib.request.urlopen(f'http://{ip}:14591/status', timeout=timeout) as reply:
                data = json.loads(reply.read(60000).decode('utf-8', 'replace'))
            return data if isinstance(data, dict) and data.get('app') == 'AERIXIS Link' else None
        except (OSError, ValueError):
            return None

    @staticmethod
    def host_name(ip):
        try:
            return socket.gethostbyaddr(ip)[0].split('.')[0]
        except OSError:
            return ''


_makers = None


def maker(mac):
    """Who built a network card, from the bundled IEEE list ('' = unknown)."""
    global _makers
    if _makers is None:
        _makers = {}
        try:
            with gzip.open(Path(__file__).resolve().parent / 'data' / 'mac_makers.tsv.gz', 'rt', encoding='utf-8') as lines:
                _makers = dict(line.rstrip('\n').split('\t', 1) for line in lines if '\t' in line)
        except (OSError, ValueError):
            pass
    return _makers.get(mac.replace(':', '').upper()[:6], '') if mac else ''


def private_mac(mac):
    """Phones hide their real card behind a random, locally administered address."""
    return bool(mac) and int(mac[1], 16) & 2 == 2


def recognise(ip, mac, ports, gateway='', panel=None, ssid=''):
    """(kind, name) of one device from what it answers."""
    if {2222, 8554} <= set(ports) or (ip == gateway and re.search(r'mk ?15|mk ?32|siyi', ssid, re.I)):
        return 'mk15', NAMES['mk15']                   # the app answers, or this computer is on an MK15's own hotspot
    if ip in FIXED:
        return FIXED[ip]
    if panel:
        return 'pi', NAMES['pi']
    if ip == gateway:
        return 'router', NAMES['router']
    if 8554 in ports:
        return 'camera', 'Camera'
    if mac.startswith(MK15_MAKER):
        return 'mk15', NAMES['mk15']
    made_by = maker(mac)
    if 'Raspberry' in made_by:
        return 'computer', 'Raspberry Pi'
    if 445 in ports or 22 in ports:
        return 'computer', NAMES['computer']
    if private_mac(mac):
        return 'phone', NAMES['phone']
    return 'device', f'{made_by} device' if made_by else NAMES['device']


class Scanner:
    def __init__(self, config_dir, probe=None, busy=None, drones=None, on_found=None, clock=time.monotonic, wall=time.time):
        """busy() -> text while nothing may be sent; drones() -> what telemetry and pairing know, for the badges;
        on_found(ips) gets every address a drone may answer on (automatic pairing asks them)."""
        self.path = os.path.join(str(config_dir), 'net_devices.json')
        self.probe = probe or Probe()
        self.busy, self.drones, self.on_found = busy or (lambda: ''), drones or (lambda: []), on_found or (lambda ips: None)
        self.clock, self.wall = clock, wall
        self.lock = threading.RLock()
        self.nets = {}
        self.idle = []
        self.memory = self._load()
        self.asked = -1e9                     # last time a page wanted the list
        self.wanted = False                   # "Scan now"
        self.scanning = False
        self.hosts = {}                       # ip+mac -> host name ('' = asked, none)
        self.namers = ThreadPoolExecutor(max_workers=6, thread_name_prefix='net-names')
        self.wake = threading.Event()
        self.running = False
        self.thread = None
        self.errors = 0

    # ------------------------------------------------------------------------------- remembered devices
    def _load(self):
        try:
            data = json.loads(Path(self.path).read_text(encoding='utf-8'))
            return {str(k): v for k, v in data.items() if isinstance(v, dict) and v.get('kind') in KINDS} if isinstance(data, dict) else {}
        except (OSError, ValueError):
            return {}

    def _save(self):
        try:
            tmp = self.path + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as stream:
                json.dump(self.memory, stream, indent=1)
            os.replace(tmp, self.path)
        except OSError:
            pass                              # a full or read-only disk never stops the scan

    @staticmethod
    def _key(site, ip, mac):
        return mac or f'{site}/{ip}'

    def _remember(self, net, device):
        if device['kind'] not in REMEMBERED and not device['label']:
            return
        key = device['id']
        old = self.memory.get(key)
        new = dict(kind=device['kind'], label=device['label'], ip=device['ip'], mac=device['mac'], site=net['site'],
                   name=device['name'], drone_id=(device.get('drone') or {}).get('drone_id') or (old or {}).get('drone_id') or '',
                   chosen=bool((old or {}).get('chosen')), seen=round(self.wall()))
        if old is None or {k: v for k, v in old.items() if k != 'seen'} != {k: v for k, v in new.items() if k != 'seen'} \
                or new['seen'] - (old.get('seen') or 0) > 300:
            self.memory[key] = new
            self._save()

    def name(self, device_id, label=None, kind=None):
        """The operator's own name for a device, and what it is when the scan cannot tell."""
        with self.lock:
            found = next((d for n in self.nets.values() for d in n['devices'].values() if d['id'] == device_id), None)
            if found is None and device_id not in self.memory:
                raise ValueError('That device is no longer on the list')
            if kind is not None and kind not in KINDS + ('auto',):
                raise ValueError('Unknown kind of device')
            entry = self.memory.setdefault(device_id, dict(kind=found['kind'] if found else 'device', label='', site='', chosen=False,
                                                           ip=found['ip'] if found else '', mac=found['mac'] if found else '',
                                                           name=found['name'] if found else '', drone_id='', seen=round(self.wall())))
            if label is not None:
                entry['label'] = ' '.join(str(label).split())[:40]
            net = next((n for n in self.nets.values() if found is not None and n['devices'].get(found['ip']) is found), None)
            if kind == 'auto':                    # the operator takes the choice back: what the scan makes of it counts again
                entry['chosen'] = False
                if net is not None:
                    entry['kind'], entry['name'] = recognise(found['ip'], found['mac'], found['ports'], net['gateway'], found['drone'], net['ssid'])
            elif kind is not None:
                entry.update(kind=kind, name=NAMES[kind], chosen=True)
            if net is not None:
                found.update(label=entry['label'], kind=entry['kind'], name=entry['name'] or found['name'])
                entry['site'] = net['site']
            self._save()
        self.wake.set()
        return dict(ok=True)

    def forget(self, device_id):
        with self.lock:
            self.memory.pop(device_id, None)
            for net in self.nets.values():
                for ip in [ip for ip, d in net['devices'].items() if d['id'] == device_id]:
                    net['devices'].pop(ip)
            self._save()
        return dict(ok=True)

    # --------------------------------------------------------------------------------------- one network
    def _find_networks(self):
        """The networks this computer is on now; a cable and a Wi-Fi on the same router count once."""
        found, taken = [], set()
        order = {'ethernet': 0, 'wifi': 1}
        for net, own, adapter in sorted(self.probe.networks(), key=lambda n: order.get(n[2]['type'], 2)):
            gateway = adapter['gateway'] if adapter['gateway'] and ipaddress.ip_address(adapter['gateway']) in net else ''
            if gateway and (net, gateway) in taken:
                continue
            taken.add((net, gateway))
            siyi = net.overlaps(SIYI_NET)
            found.append(dict(id=f"{adapter['device']}|{net}", network=str(net), own_ip=str(own), device=adapter['device'],
                              type=adapter['type'], ssid=adapter['ssid'], adapter=adapter['name'], gateway=gateway,
                              speed_mbps=adapter['speed_mbps'], category=adapter['category'],
                              kind='siyi' if siyi else 'hotspot' if adapter['hotspot'] else 'router' if gateway else 'direct'))
        return found

    def _sync_networks(self):
        fresh = self._find_networks()
        idle = [dict(device=a['device'], type=a['type'], name=a['name'], up=a['up']) for a in self.probe.idle_adapters()]
        with self.lock:
            self.idle = idle
            for net_id in [n for n in self.nets if n not in {f['id'] for f in fresh}]:
                self.nets.pop(net_id)
            for f in fresh:
                old = self.nets.get(f['id'])
                if old is None or old['own_ip'] != f['own_ip'] or old['gateway'] != f['gateway']:
                    self.nets[f['id']] = dict(f, devices={}, site=f['network'], scanned_at=None, swept=-1e9, scanning=False)
                else:
                    old.update(f)

    def _blank(self, net, ip, mac, now):
        return dict(id=self._key(net['site'], ip, mac), ip=ip, mac=mac, maker=maker(mac), host='', kind='device', name='', label='',
                    status='wait', hint='', ms=None, ports=[], app='', app_version='', behind=[], drone=None, seen=now,
                    seen_at=round(self.wall()), first=now, checked=False)

    def _ping(self, ips, timeout_s=1.0):
        """{address: whole milliseconds} of those that answer."""
        return {ip: max(1, round(ms)) for ip, ms in self.probe.ping_many(ips, timeout_s).items()}

    def _sweep(self, net):
        """Ping every address, read the neighbour table (devices that ignore pings), then ask each one what it is."""
        network = ipaddress.ip_network(net['network'])
        hosts = [str(h) for h in network.hosts() if str(h) != net['own_ip']]
        times = self._ping(hosts)
        neighbours = {ip: mac for ip, mac in self.probe.neighbours().items() if ip in set(hosts)}
        found = sorted(set(times) | set(neighbours), key=ipaddress.ip_address)
        checks = [(ip, port) for ip in found for port in PORTS]
        with ThreadPoolExecutor(max_workers=96) as pool:
            opened = {}
            for (ip, port), is_open in zip(checks, pool.map(lambda c: self.probe.port_open(*c), checks)):
                if is_open:
                    opened.setdefault(ip, []).append(port)
        panels = {ip: self.probe.panel(ip) for ip in found if 8090 in opened.get(ip, []) and not {2222, 8554} <= set(opened[ip])}
        now = self.clock()
        site = neighbours.get(net['gateway']) or net['network']
        with self.lock:
            net['site'] = site
            for ip in found:
                mac, ports = neighbours.get(ip, ''), opened.get(ip, [])
                device = net['devices'].get(ip)
                if device is None or (mac and device['mac'] and device['mac'] != mac):
                    device = net['devices'][ip] = self._blank(net, ip, mac, now)
                if mac and not device['mac']:
                    device.update(mac=mac, maker=maker(mac), id=self._key(site, ip, mac))
                kind, name = recognise(ip, mac, ports, net['gateway'], panels.get(ip), net['ssid'])
                memory = self.memory.get(device['id']) or {}
                if memory.get('chosen'):
                    kind, name = memory['kind'], memory.get('name') or NAMES[memory['kind']]
                elif memory.get('kind') == 'mk15' and kind in ('device', 'phone', 'computer'):
                    kind, name = 'mk15', NAMES['mk15']           # the same controller with its app closed
                if ip == net['gateway'] and kind == 'device':
                    kind, name = 'router', NAMES['router']
                device.update(kind=kind, name=name, label=memory.get('label', ''), ports=ports, ms=times.get(ip), seen=now,
                              seen_at=round(self.wall()), status='on' if kind != 'mk15' or net['kind'] == 'siyi' else device['status'])
                if panels.get(ip):
                    self._read_panel(device, panels[ip])
            for ip, d in list(net['devices'].items()):
                if ip not in found and d['kind'] not in REMEMBERED + ('router',):
                    d.update(status='missing', ms=None)
                    if now - d['seen'] > GONE_S and d['id'] not in self.memory:
                        net['devices'].pop(ip)
            # The same card with a new address (DHCP): keep one entry.
            for ip, device in list(net['devices'].items()):
                if device['mac'] and any(o['mac'] == device['mac'] and o['seen'] > device['seen'] for o in net['devices'].values()):
                    net['devices'].pop(ip, None)
            self._expect(net, now)
            net.update(scanned_at=self.wall(), swept=now)
        for ip in found:
            self._ask_name(ip, neighbours.get(ip, ''))

    def _expect(self, net, now):
        """What should be here but did not answer: devices of earlier visits, and the drone on an HM30 cable."""
        present = {d['id'] for d in net['devices'].values()}
        for key, m in self.memory.items():
            if m.get('site') == net['site'] and key not in present and m.get('ip') and m['ip'] not in net['devices']:
                net['devices'][m['ip']] = dict(self._blank(net, m['ip'], m.get('mac', ''), now - MISSING_S), id=key, kind=m['kind'],
                                               name=m.get('name') or NAMES[m['kind']], label=m.get('label', ''), status='missing',
                                               seen_at=m.get('seen'), drone=dict(drone_id=m['drone_id']) if m.get('drone_id') else None)
        if net['kind'] == 'siyi':
            for ip in (GROUND, AIR, PI, CAMERA):
                if ip not in net['devices'] and ip != net['own_ip']:
                    net['devices'][ip] = dict(self._blank(net, ip, '', now - MISSING_S), kind=FIXED[ip][0], name=FIXED[ip][1],
                                              status='missing', seen_at=None)

    def _ask_name(self, ip, mac):
        key = f'{ip}|{mac}'
        if key in self.hosts:
            return
        self.hosts[key] = ''

        def ask():
            self.hosts[key] = self.probe.host_name(ip) or ''
        try:
            self.namers.submit(ask)
        except RuntimeError:
            pass

    # ------------------------------------------------------------------------- what is behind one device
    @staticmethod
    def _told(app):
        """{address on the drone network: ms} from the app's own list. It comes from the network: only real addresses are taken."""
        out, listed = {}, (app or {}).get('devices')
        for entry in listed[:60] if isinstance(listed, list) else []:
            try:
                address, ms = ipaddress.ip_address(str(entry['ip'])), float(entry.get('ms') or 0)
            except (AttributeError, KeyError, TypeError, ValueError):
                continue
            if address in SIYI_NET and 0 <= ms < 60000:
                out[str(address)] = ms
        return out

    @staticmethod
    def _read_panel(device, panel):
        settings, vehicle = panel.get('settings') or {}, panel.get('vehicle') or {}
        device['drone'] = dict(drone_id=str(panel.get('drone_id') or ''), system_id=int(panel.get('system_id') or 0) or None,
                               version=str(panel.get('version') or ''), host=str(panel.get('hostname') or ''),
                               camera_ip=str(settings.get('camera_ip') or ''), addresses=[str(a) for a in panel.get('addresses') or []][:12],
                               fc=vehicle.get('connected'))

    def _look_behind(self, device, routes):
        """The parts of the drone behind an MK15, each asked itself through the app's forwarded ports."""
        ip = device['ip']
        with ThreadPoolExecutor(max_workers=4) as pool:
            app = pool.submit(self.probe.link_app, ip)
            panel, camera, ssh = pool.submit(self.probe.panel, ip), pool.submit(self.probe.camera, ip), pool.submit(self.probe.ssh, ip, 2222)
            panel, camera, ssh, app = panel.result(), camera.result(), ssh.result(), app.result()
        direct = {}
        if any(r['via'] == ip and ipaddress.ip_network(r['network'], strict=False).overlaps(SIYI_NET) for r in routes):
            direct = self._ping(list(FIXED), 1.2)      # a route leads through this MK15: ask the addresses themselves
        direct = {**self._told(app), **direct}
        if panel:
            self._read_panel(device, panel)
        drone = device.get('drone') or {}
        pi_ip = next((a for a in drone.get('addresses') or [] if a.startswith('192.168.144.')), '')
        pi_ip = pi_ip or next((a for a in direct if FIXED.get(a, OTHER)[0] == 'pi' and a not in MK15_OWN), '')
        camera_ip = drone.get('camera_ip') or next((a for a in direct if FIXED.get(a, OTHER)[0] == 'camera'), '')
        pi_on = bool(panel or ssh or (pi_ip and pi_ip in direct))
        camera_on = bool(camera or camera_ip in direct)
        heard = pi_on or camera_on
        first = not device['checked']
        waiting = 'wait' if first else 'missing'
        items = [dict(kind='air', name=NAMES['air'], ip=AIR, status='on' if heard or AIR in direct else waiting,
                      hint='' if heard else 'No answer over the radio: is the drone switched on and bound to this MK15?'),
                 dict(kind='pi', name=NAMES['pi'], ip=pi_ip, status='on' if pi_on else waiting,
                      detail=' · '.join(t for t in (drone.get('drone_id'), f"AERIXIS {drone['version']}" if drone.get('version') else '') if t) if panel else
                      'answers, but AERIXIS is not running on it' if pi_on else '',
                      hint='' if pi_on else 'The drone computer does not answer: check its power and network cable.',
                      open=f'http://{ip}:8090/' if panel else ''),
                 dict(kind='fc', name=NAMES['fc'], ip=FC_ADDRESS, status='unknown' if not panel else 'on' if drone.get('fc') else 'missing',
                      hint='Known once the drone computer answers.' if not panel else '' if drone.get('fc') else
                      'The drone computer has no data from the flight controller.'),
                 dict(kind='camera', name=NAMES['camera'], ip=camera_ip, status='on' if camera_on else waiting,
                      hint='' if camera_on else 'No video server answers: check the camera cable.',
                      video=f'rtsp://{ip}:8554/main.264' if camera else '')]
        extra = [a for a in drone.get('addresses') or [] if a != pi_ip and not a.startswith(('172.17.', '127.'))] if panel else []
        if extra:
            items[1]['also'] = extra
        for a in sorted(set(direct) - {i['ip'] for i in items}, key=ipaddress.ip_address):
            kind, name = FIXED.get(a, OTHER)
            items.append(dict(kind='ground' if a in MK15_OWN else kind, name=MK15_OWN.get(a, name), ip=a, status='on', hint=''))
        for item in items:
            item.setdefault('detail', '')
        device.update(behind=items, checked=True, app='AERIXIS Link', app_version=str((app or {}).get('version') or ''))
        return heard

    def _check(self, net, device, routes, now):
        """A light look at one device that matters, between two sweeps."""
        ip, kind = device['ip'], device['kind']
        if kind == 'mk15' and net['kind'] != 'siyi':      # on its own LAN cable an MK15 needs no app: the drone answers itself
            with ThreadPoolExecutor(max_workers=3) as pool:
                ssh, video = pool.submit(self.probe.port_open, ip, 2222), pool.submit(self.probe.port_open, ip, 8554)
                alive = pool.submit(self._ping, [ip])
                app, ms = ssh.result() and video.result(), alive.result().get(ip)
            work = copy.deepcopy(device)
            if app:
                heard = self._look_behind(work, routes)
                work.update(status='on' if heard else 'wait', hint='' if heard else 'The MK15 is ready. Waiting for the drone: switch it on.')
            elif ms is not None:
                work.update(status='wait', app='', behind=[], hint='Open the AERIXIS Link app on this MK15 and press Start.')
            else:
                work = dict(device, ms=None)
                if now - device['seen'] > MISSING_S:
                    work.update(status='missing', hint='Does not answer: is it switched on and on this Wi-Fi?', behind=[
                        dict(b, status='unknown', hint='') for b in device['behind']])
                return work
            work.update(ms=ms, seen=now, seen_at=round(self.wall()))
            return work
        work = copy.deepcopy(device)
        ms = self._ping([ip]).get(ip)
        panel = self.probe.panel(ip) if kind == 'pi' else None
        here = ms is not None or bool(panel) or (kind == 'camera' and self.probe.port_open(ip, 8554)) or \
            (kind == 'router' and any(self.probe.port_open(ip, p) for p in (53, 80, 443))) or (kind == 'router' and bool(self.probe.neighbours().get(ip)))
        if panel:
            self._read_panel(work, panel)
        if here:
            work.update(status='on', ms=ms, seen=now, seen_at=round(self.wall()), checked=True, hint='')
            if kind == 'pi' and not panel:
                work['hint'] = 'Answers, but the AERIXIS onboard panel does not.'
                work['status'] = 'wait'
        elif now - device['seen'] > MISSING_S:
            work.update(status='missing', ms=None, hint='Does not answer.')
        return work

    def _check_all(self):
        now, routes = self.clock(), self.probe.routes()
        with self.lock:
            work = [(net, d) for net in self.nets.values() for d in net['devices'].values()
                    if d['kind'] in REMEMBERED + ('router',) or d['status'] == 'missing']
        if not work:
            return
        with ThreadPoolExecutor(max_workers=12) as pool:
            results = list(pool.map(lambda w: self._check(w[0], w[1], routes, now), work))
        with self.lock:
            for (net, old), new in zip(work, results):
                current = net['devices'].get(old['ip'])
                if current is None or current['id'] != old['id']:
                    continue                  # forgotten or replaced meanwhile
                new.update(label=current['label'], kind=current['kind'], name=current['name'])
                net['devices'][old['ip']] = new
                if new['status'] != 'missing':
                    self._remember(net, new)
            targets = [d['ip'] for n in self.nets.values() for d in n['devices'].values()
                       if d['status'] != 'missing' and (d['kind'] == 'pi' or d['kind'] == 'mk15' and d['app'])]
        self.on_found(targets)

    # -------------------------------------------------------------------------------------------- running
    def _ours(self, net, neighbours):
        """A network where drone equipment was seen before. Any other network (an office, a cafe) is scanned only
        while someone looks at the page."""
        sites = {net['site'], net['network'], neighbours.get(net['gateway'])}
        return net['kind'] == 'siyi' or any(m.get('site') in sites and m['kind'] in REMEMBERED for m in self.memory.values())

    def tick(self, now=None):
        """One round of the background thread; True when something was sent."""
        now = self.clock() if now is None else now
        with self.lock:
            forced, self.wanted = self.wanted, False
            watched = now - self.asked < WATCHED_S
        if self.busy() and not forced:
            return False
        self._sync_networks()
        near = {} if watched or forced else self.probe.neighbours()
        with self.lock:
            due = [n for n in self.nets.values() if forced or watched and now - n['swept'] > SWEEP_S or
                   now - n['swept'] > SWEEP_IDLE_S and self._ours(n, near)]
            for n in due:
                n['scanning'] = True
            self.scanning = bool(due)
        try:
            for net in due:
                self._sweep(net)
                net['scanning'] = False
            if not self.busy():
                self._check_all()
        finally:
            with self.lock:
                for n in self.nets.values():
                    n['scanning'] = False
                self.scanning = False
        return True

    def _loop(self):
        while self.running:
            try:
                self.tick()
                self.errors = 0
            except Exception as exc:          # one odd device must never end the scan
                self.errors += 1
                if self.errors < 4:
                    print(f'network scan: {exc!r}', flush=True)
            self.wake.wait(CHECK_S if self.clock() - self.asked < WATCHED_S else CHECK_IDLE_S)
            self.wake.clear()

    def start(self):
        if not self.running:
            self.running = True
            self.thread = threading.Thread(target=self._loop, name='net-scan', daemon=True)
            self.thread.start()
        return self

    def close(self):
        self.running = False
        self.wake.set()
        self.namers.shutdown(wait=False)

    def scan_now(self):
        with self.lock:
            self.wanted, self.asked = True, self.clock()
        self.wake.set()
        return dict(ok=True)

    # ----------------------------------------------------------------------------------------- the page
    def _badges(self, device, known):
        """What telemetry and pairing know about the drone at this address."""
        drone = dict(device['drone'] or {})
        match = next((k for k in known if k.get('host') == device['ip']), None) or \
            next((k for k in known if drone.get('drone_id') and k.get('drone_id') == drone['drone_id'] and
                  (not drone.get('system_id') or k.get('system_id') == drone['system_id'])), None)
        if match:
            drone.update({k: v for k, v in match.items() if k != 'host' and v not in (None, '')})
        return drone or None

    def snapshot(self):
        now = self.clock()
        first = now - self.asked >= WATCHED_S
        self.asked = now
        if first:
            self.wake.set()
        known, paused = list(self.drones() or []), self.busy()
        order = {k: i for i, k in enumerate(('ground', 'mk15', 'pi', 'camera', 'air', 'fc', 'router', 'computer', 'phone', 'device'))}
        out = []
        with self.lock:
            for net in self.nets.values():
                devices = []
                for d in net['devices'].values():
                    item = {k: copy.deepcopy(v) for k, v in d.items() if k not in ('seen', 'first', 'checked')}
                    item.update(host=self.hosts.get(f"{d['ip']}|{d['mac']}", ''), age_s=round(now - d['seen'], 1),
                                services=[SERVICE_NAMES[p] for p in d['ports'] if p in SERVICE_NAMES], drone=self._badges(d, known),
                                chosen=bool((self.memory.get(d['id']) or {}).get('chosen')))
                    devices.append(item)
                devices.sort(key=lambda d: (order.get(d['kind'], 99), ipaddress.ip_address(d['ip'])))
                router = next((d for d in devices if d['ip'] == net['gateway'] and d['kind'] != 'mk15'), None)
                if net['kind'] == 'siyi':     # the cable goes to the HM30 (or an MK15): everything else on it is on the drone
                    hub = next((d for kind in ('ground', 'mk15') for d in devices if d['kind'] == kind), None)
                    if hub is not None:
                        hub['behind'] = [dict(kind=d['kind'], name=d['label'] or d['name'], ip=d['ip'], status=d['status'], hint=d['hint'], ms=d['ms'],
                                              detail=(d['drone'] or {}).get('drone_id') or '',
                                              open=f"http://{d['ip']}:8090/" if d['kind'] == 'pi' and d['status'] == 'on' else '',
                                              video=f"rtsp://{d['ip']}:8554/main.264" if d['kind'] == 'camera' and d['status'] == 'on' else '')
                                         for d in devices if d is not hub and d['kind'] in ('air', 'pi', 'camera')]
                        pi = next((d for d in devices if d['kind'] == 'pi' and d['drone']), None)
                        if pi is not None:
                            hub['drone'] = pi['drone']
                            fc = pi['drone'].get('fc')
                            if fc is not None:
                                hub['behind'].append(dict(kind='fc', ms=None, name=NAMES['fc'], ip=FC_ADDRESS, status='on' if fc else 'missing', detail='',
                                                          hint='' if fc else 'The drone computer has no data from the flight controller.'))
                        hub['behind'].sort(key=lambda b: ('air', 'pi', 'fc', 'camera').index(b['kind']))      # the way the data travels
                out.append(dict({k: v for k, v in net.items() if k not in ('devices', 'swept', 'site')}, router=router, devices=devices,
                                next_scan_s=max(0, round(SWEEP_S - (now - net['swept']))) if net['scanned_at'] else 0))
            idle, scanning = list(self.idle), self.scanning
        return dict(networks=out, idle=idle, scanning=scanning, paused=paused, time=self.wall())

    def device(self, ip):
        """One device with everything behind it, or None."""
        return next((d for n in self.snapshot()['networks'] for d in n['devices'] if d['ip'] == ip), None)
