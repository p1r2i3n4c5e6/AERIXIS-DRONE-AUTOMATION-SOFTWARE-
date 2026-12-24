"""Networks on this laptop and the devices on the drone's network, with plain names (2026-11-20).

For the Connect page (Field link): which connection is which, which one carries the drone telemetry, and
which drone-side devices answer. Read-only: lists this computer's networks and pings known addresses.
Linux and Windows: every question to the operating system goes through as2_link/osnet.py (2026-12-24).
"""
import ipaddress
import socket
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import netscan
import osnet

# Known addresses on the SIYI network (192.168.144.x is SIYI's default band).
DEVICES = [
    ('192.168.144.20', 'Drone computer (Raspberry Pi 5)', 'AERIXIS core: telemetry, mission manager, onboard panel :8090'),
    ('192.168.144.25', 'A8 mini camera', 'video rtsp://192.168.144.25:8554/main.264 and gimbal'),
    ('192.168.144.11', 'SIYI air unit (MK15, on the drone)', 'SIYI default address of the air unit'),
    ('192.168.144.12', 'SIYI ground unit (HM30)', 'SIYI default address of the ground unit'),
]
SIYI_NET = ipaddress.ip_network('192.168.144.0/24')
# Other addresses with a known meaning in an AERIXIS set-up (names for the Ethernet scan below).
KNOWN = {ip: (name, detail) for ip, name, detail in DEVICES}
KNOWN.update({
    '192.168.1.10': ('Flight controller (PX4, Ethernet)', 'PX4 uXRCE-DDS to the drone computer 192.168.1.50:8888'),
    '192.168.1.50': ('Drone computer (Pi 5) on the FC network', 'receives PX4 uXRCE-DDS on UDP 8888'),
    '192.168.10.14': ('Flight controller (PX4, Ethernet, old address)', 'PX4 uXRCE-DDS to 192.168.10.20:8888'),
    '192.168.10.20': ('Drone computer (Pi 5) on the old FC network', 'receives PX4 uXRCE-DDS on UDP 8888'),
})
# Ethernet scan (2026-12-09, user: "when I connect to a network, fetch all IP addresses on the laptop's Ethernet
# port, with names"): every address of each wired network with a link is pinged in the background (at most
# SCAN_MAX_HOSTS per network), the laptop's neighbour table adds devices that do not answer ping, and each device is
# named from KNOWN, what it serves (onboard panel 8090, RTSP 8554, SSH, web), its host name and its network card's
# maker (offline OUI lists). Rescanned when the wired networks change and every SCAN_EVERY_S.
SCAN_MAX_HOSTS = 1022
SCAN_EVERY_S = 30.0
SERVICES = [(8090, 'AERIXIS drone computer (onboard panel :8090)', 'AERIXIS core: open http://{ip}:8090'),
            (8554, 'Camera (RTSP video :8554)', 'video rtsp://{ip}:8554'),
            (22, 'Computer (SSH)', 'SSH on port 22'),
            (80, 'Device with a web page', 'open http://{ip}'),
            (443, 'Device with a web page (HTTPS)', 'open https://{ip}')]
_scan = {'key': None, 't': 0.0, 'running': False, 'networks': []}
_cache = {'t': 0.0, 'value': None}
_lock = threading.Lock()


def _open(ip, port, timeout=0.5):
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False


def _hostname(ip):
    return netscan.Probe.host_name(ip)


def _describe(ip, mac, ms):
    vendor = netscan.maker(mac or '')
    if ip in KNOWN:
        name, detail = KNOWN[ip]
    else:
        name = detail = ''
        for port, n, d in SERVICES:
            if _open(ip, port):
                name, detail = n, d.format(ip=ip)
                break
        host = _hostname(ip)
        if not name:
            name = host or (f'{vendor.split(",")[0].split(" ")[0]} device' if vendor else 'Unknown device')
        elif host:
            detail = f'{detail} · {host}'
    return dict(ip=ip, name=name, detail=detail, mac=mac or '', vendor=vendor, ms=ms, known=ip in KNOWN)


def _scan_networks(ifaces):
    """One entry per wired port with a link (2026-12-10, user: "same network shown several times"): all the
    address ranges on that cable are scanned and merged, each device once. Known AERIXIS devices on those ranges are
    always listed (marked missing when they do not answer)."""
    ports = []
    for iface in ifaces:
        if iface['type'] != 'ethernet' or not iface['up']:
            continue
        own = {a.split('/')[0] for a in iface['addresses']}
        nets, notes, times, neigh = [], [], {}, osnet.neighbours()
        for a in iface['addresses']:
            try:
                net = ipaddress.ip_interface(a).network
            except ValueError:
                continue
            if net.num_addresses - 2 > SCAN_MAX_HOSTS:
                notes.append(f'{net} too large to scan')
                continue
            nets.append(net)
            hosts = [str(h) for h in net.hosts() if str(h) not in own]
            times.update(osnet.ping_many(hosts))
        neigh = {**neigh, **osnet.neighbours(fresh=True)}
        found = sorted(set(times) |
                       {ip for ip in neigh if any(ipaddress.ip_address(ip) in n for n in nets)})
        with ThreadPoolExecutor(max_workers=16) as pool:
            devices = {d['ip']: d for d in pool.map(lambda ip: _describe(ip, neigh.get(ip), times.get(ip)), found)}
        for ip, (name, detail) in KNOWN.items():
            if ip not in devices and ip not in own and any(ipaddress.ip_address(ip) in n for n in nets):
                devices[ip] = dict(ip=ip, name=name, detail=detail, mac='', vendor='', ms=None, known=True, missing=True)
        ordered = sorted(devices.values(), key=lambda d: (not d['known'], ipaddress.ip_address(d['ip'])))
        ports.append(dict(device=iface['device'], label=label(iface), network=', '.join(str(n) for n in nets),
                          devices=ordered, note='; '.join(notes)))
    return ports


def _scan_key(ifaces):
    return tuple(sorted((i['device'], tuple(i['addresses'])) for i in ifaces if i['type'] == 'ethernet' and i['up']))


def ethernet_scan(ifaces):
    """Latest scan of the wired networks; starts a new one in the background when they changed or it is old."""
    key = _scan_key(ifaces)
    with _lock:
        due = key != _scan['key'] or time.monotonic() - _scan['t'] > SCAN_EVERY_S
        if due and not _scan['running']:
            _scan['running'] = True

            def run():
                try:
                    nets = _scan_networks(ifaces)
                finally:
                    with _lock:
                        _scan['running'] = False
                with _lock:
                    _scan.update(key=key, t=time.monotonic(), networks=nets, at=time.time())
            threading.Thread(target=run, daemon=True).start()
        fresh = _scan['key'] == key
        return dict(networks=_scan['networks'] if fresh else [], scanning=_scan['running'], at=_scan.get('at') if fresh else None)


def interfaces():
    """[{device, type, connection, addresses, up, speed_mbps, ssid}] for real interfaces."""
    return [{k: a[k] for k in ('device', 'type', 'connection', 'addresses', 'up', 'speed_mbps', 'ssid', 'gateway')} for a in osnet.adapters()]


def _nets(iface):
    out = []
    for a in iface['addresses']:
        try:
            out.append(ipaddress.ip_interface(a).network)
        except ValueError:
            pass
    return out


def on_router(iface):
    """Is the HM30 on a router that this adapter leads to (and not on its own cable)? 2026-12-24"""
    return bool(iface.get('gateway')) and ipaddress.ip_address(iface['gateway']) not in SIYI_NET and any(n.overlaps(SIYI_NET) for n in _nets(iface))


def label(iface):
    """Plain name for one interface: what it is for in AERIXIS."""
    nets = _nets(iface)
    if on_router(iface):
        return (f'Wi-Fi "{iface["ssid"]}"' if iface['type'] == 'wifi' else 'Ethernet to the router') + ' with the HM30 on its LAN port'
    if any(n.subnet_of(SIYI_NET) or n == SIYI_NET for n in nets):
        return 'Drone link: SIYI HM30 ground unit (telemetry + video)'
    if iface['type'] == 'wifi':
        return f'Wi-Fi "{iface["ssid"]}" (internet / hotspot)' if iface['ssid'] else 'Wi-Fi (not connected)'
    if any(str(n) == '192.168.1.0/24' for n in nets):
        return 'Ethernet on the flight-controller network (192.168.1.x, bench)'
    return f'Ethernet ({iface["connection"] or "no profile"})' if iface['addresses'] else 'Ethernet (no cable / no address)'


def snapshot(telemetry=None):
    """{interfaces, devices, telemetry}; telemetry = the GCS link ({type, target}) to mark which network carries it."""
    now = time.monotonic()
    with _lock:
        if _cache['value'] and now - _cache['t'] < 4 and _cache['telemetry'] == telemetry:
            return _cache['value']
    ifaces = interfaces()
    host = None
    if telemetry and telemetry.get('type') == 'udp' and telemetry.get('target'):
        host = str(telemetry['target']).split(':')[0]
    for iface in ifaces:
        iface['label'] = label(iface)
        iface['telemetry'] = False
        if host:
            for a in iface['addresses']:
                try:
                    if ipaddress.ip_address(host) in ipaddress.ip_interface(a).network:
                        iface['telemetry'] = True
                except ValueError:
                    pass
    siyi_up = any(i['up'] and any(n.overlaps(SIYI_NET) for n in _nets(i)) for i in ifaces)
    answers = osnet.ping_many([d[0] for d in DEVICES]) if siyi_up else {}
    times = [answers.get(d[0]) for d in DEVICES]
    devices = [dict(ip=ip, name=name, detail=detail, ms=ms, telemetry=(ip == host)) for (ip, name, detail), ms in zip(DEVICES, times)]
    serial = telemetry.get('target') if telemetry and telemetry.get('type') == 'serial' else None
    value = dict(interfaces=ifaces, devices=devices, siyi_up=siyi_up, ethernet=ethernet_scan(ifaces),
                 telemetry=dict(type=(telemetry or {}).get('type'), target=(telemetry or {}).get('target'),
                                via=('915 MHz radio on USB: ' + serial) if serial else None))
    with _lock:
        _cache.update(t=now, value=value, telemetry=telemetry)
    return value


def find_drones(fresh=True, hints=()):
    """Drones (their onboard panels) on any network of this laptop, with the laptop connection each one was
    found on (2026-11-20, Connect page "Find drone"). The HM30 cable comes first: its addresses never change,
    unlike a hotspot's Wi-Fi addresses, and it is the link that flies."""
    import onboard_discovery
    panels = onboard_discovery.discover(fresh=fresh, hints=hints)
    ifaces = interfaces()
    out = []
    for p in panels:
        try:
            ip = ipaddress.ip_address(p['address'])
        except ValueError:
            continue
        via = next((i for i in ifaces for a in i['addresses'] if ip in ipaddress.ip_interface(a).network), None)
        wired = bool(via and via['type'] == 'ethernet')
        routed = bool(via and on_router(via))
        out.append(dict(p, via_device=via['device'] if via else '', via_label=label(via) if via else 'unknown network',
                        wired=wired, siyi=ip in SIYI_NET and not routed, routed=routed, port=14550, listen_port=14551))
    # On a router every MK15 answers for its own 192.168.144.20 as well: the drone's address in the router's range is the sure one.
    out.sort(key=lambda d: (not d['siyi'], not d['wired'], d['routed'] and ipaddress.ip_address(d['address']) in SIYI_NET, d['drone_id'], d['address']))
    # One entry per drone (2026-12-09, user: "drone0 twice"): a Pi has several addresses on one cable (HM30
    # 192.168.144.20, FC network 192.168.1.50, ...); the same drone ID + system ID + host name is one drone. The
    # best address (HM30, then wired) is kept; the others are listed as "also reachable at".
    merged = {}
    for d in out:
        key = (d['drone_id'], d.get('system_id'), d.get('hostname') or d['address'])
        if key in merged:
            merged[key].setdefault('also', []).append(d['address'])
        else:
            merged[key] = dict(d, also=[])
    return list(merged.values())
