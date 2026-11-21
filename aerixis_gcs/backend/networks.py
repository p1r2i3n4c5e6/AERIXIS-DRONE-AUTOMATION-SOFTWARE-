"""Networks on this laptop and the devices on the drone's network, with plain names (2026-11-20).

For the Connect page (Field link): which connection is which, which one carries the drone telemetry, and
which drone-side devices answer. Read-only: lists interfaces (ip / nmcli) and pings known addresses.
"""
import ipaddress
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor

SKIP = ('lo', 'docker', 'veth', 'br-', 'virbr', 'p2p', 'tun', 'tailscale')
# Known addresses on the SIYI network (192.168.144.x is SIYI's default band).
DEVICES = [
    ('192.168.144.20', 'Drone computer (Raspberry Pi 5)', 'AERIXIS core: telemetry, mission manager, onboard panel :8090'),
    ('192.168.144.25', 'A8 mini camera', 'video rtsp://192.168.144.25:8554/main.264 and gimbal'),
    ('192.168.144.11', 'SIYI air unit (MK15, on the drone)', 'SIYI default address of the air unit'),
    ('192.168.144.12', 'SIYI ground unit (HM30)', 'SIYI default address of the ground unit'),
]
SIYI_NET = ipaddress.ip_network('192.168.144.0/24')
_cache = {'t': 0.0, 'value': None}
_lock = threading.Lock()


def _run(cmd, timeout=3):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout
    except (OSError, subprocess.SubprocessError):
        return ''


def _ping(ip):
    out = _run(['ping', '-c1', '-W1', ip], timeout=3)
    for part in out.split():
        if part.startswith('time='):
            try:
                return round(float(part[5:]), 1)
            except ValueError:
                return 0.0
    return None


def interfaces():
    """[{device, type, connection, addresses, up, speed_mbps, ssid}] for real interfaces."""
    addrs = {}
    for line in _run(['ip', '-o', '-4', 'addr', 'show']).splitlines():
        p = line.split()
        if len(p) >= 4 and p[2] == 'inet':
            addrs.setdefault(p[1], []).append(p[3])
    nm = {}
    for line in _run(['nmcli', '-t', '-f', 'DEVICE,TYPE,STATE,CONNECTION', 'dev']).splitlines():
        p = line.split(':')
        if len(p) >= 4:
            nm[p[0]] = dict(type=p[1], state=p[2], connection=':'.join(p[3:]))
    ssid = ''
    for line in _run(['nmcli', '-t', '-f', 'ACTIVE,SSID', 'dev', 'wifi']).splitlines():
        if line.startswith('yes:'):
            ssid = line[4:]
    out = []
    names = set(addrs) | {d for d, v in nm.items() if v['type'] in ('ethernet', 'wifi')}
    for dev in sorted(names):
        if dev.startswith(SKIP):
            continue
        info = nm.get(dev, {})

        def read(entry):
            try:
                with open(f'/sys/class/net/{dev}/{entry}') as handle:
                    return handle.read().strip()
            except OSError:
                return ''
        speed = read('speed')
        out.append(dict(device=dev, type=info.get('type') or ('wifi' if dev.startswith('wl') else 'ethernet'),
                        connection=info.get('connection') or '', addresses=addrs.get(dev, []),
                        up=read('carrier') == '1', speed_mbps=int(speed) if speed.isdigit() and int(speed) > 0 else None,
                        ssid=(ssid or (info.get('connection') or '').strip()) if dev.startswith('wl') and addrs.get(dev) else ''))
    return out


def label(iface):
    """Plain name for one interface: what it is for in AERIXIS."""
    nets = []
    for a in iface['addresses']:
        try:
            nets.append(ipaddress.ip_interface(a).network)
        except ValueError:
            pass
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
    siyi_up = any(i['up'] and i['label'].startswith('Drone link') for i in ifaces)
    with ThreadPoolExecutor(max_workers=len(DEVICES)) as pool:
        times = list(pool.map(_ping, [d[0] for d in DEVICES])) if siyi_up else [None] * len(DEVICES)
    devices = [dict(ip=ip, name=name, detail=detail, ms=ms, telemetry=(ip == host)) for (ip, name, detail), ms in zip(DEVICES, times)]
    serial = telemetry.get('target') if telemetry and telemetry.get('type') == 'serial' else None
    value = dict(interfaces=ifaces, devices=devices, siyi_up=siyi_up,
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
        out.append(dict(p, via_device=via['device'] if via else '', via_label=label(via) if via else 'unknown network',
                        wired=wired, siyi=ip in SIYI_NET, port=14550, listen_port=14551))
    out.sort(key=lambda d: (not d['siyi'], not d['wired'], d['drone_id'], d['address']))
    return out
