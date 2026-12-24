"""Find AERIXIS onboard panels (http://<onboard-computer>:8090) on this computer's networks.

Used by the GCS "Onboard calibration" page so it opens the drone's panel without typing an IP:
the onboard computer's address changes with every hotspot / Wi-Fi it joins. Only a network probe,
no file link with the onboard software: each /24 this computer is on is tried on port 8090, and a
host counts as a panel when its /api/state answers with the panel's own fields (drone_id, web_port).
"""
import ipaddress
import json
import socket
import threading
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor

import osnet

PORT = 8090
CACHE_S = 15.0
_lock = threading.Lock()
_cache = {'at': 0.0, 'panels': []}


def local_networks():
    """The /24 around each IPv4 address of a real interface (no loopback / docker bridges)."""
    return [(net, ip) for net, ip, _ in osnet.local_networks()]


def _port_open(ip, timeout=0.5):
    try:
        with socket.create_connection((str(ip), PORT), timeout=timeout):
            return True
    except OSError:
        return False


def _panel(ip):
    try:
        with urllib.request.urlopen('http://{}:{}/api/state'.format(ip, PORT), timeout=2.5) as r:
            data = json.loads(r.read(200000).decode('utf-8', 'replace'))
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict) or 'drone_id' not in data or 'web_port' not in data:
        return None
    vehicle = data.get('vehicle') or {}
    return {'address': str(ip), 'drone_id': str(data.get('drone_id') or ''), 'system_id': data.get('system_id'),
            'hostname': str(data.get('hostname') or ''), 'fc_connected': bool(vehicle.get('connected')),
            'addresses': sorted(str(a) for a in data.get('addresses') or [])[:20]}


def one_each(panels):
    """One entry per drone computer. With an HM30 on a router the same one answers at 192.168.144.20 and at its address in the
    router's range: the best way to it stays. A panel that an MK15 passes on is never dropped, it may be a copy of another drone."""
    best, out = {}, []
    for panel in panels:
        own = tuple(panel.get('addresses') or ())
        if panel['address'] not in own:
            out.append(panel)
            continue
        key = (panel['drone_id'], own)
        if key not in best or osnet.path_rank(panel['address']) < osnet.path_rank(best[key]['address']):
            best[key] = panel
    return sorted([*out, *best.values()], key=lambda p: panels.index(p))


def scan(hints=()):
    """Probe hint addresses first (last known), then every host of the local /24s."""
    own = set()
    candidates = []
    for net, ip in local_networks():
        own.add(ip)
        candidates += [h for h in net.hosts()]
    ordered, seen = [], set()
    for host in [h for h in hints if h] + candidates:
        try:
            ip = ipaddress.ip_address(str(host).split(':')[0])
        except ValueError:
            continue
        if ip in seen or ip in own:
            continue
        seen.add(ip)
        ordered.append(ip)
    panels = []
    # Second pass with a longer timeout: the first connects to a cold network can be lost while
    # ARP resolves (seen on a phone hotspot, 2026-10-25).
    for timeout in (0.5, 1.2):
        with ThreadPoolExecutor(max_workers=128) as pool:
            open_hosts = [ip for ip, ok in zip(ordered, pool.map(lambda h: _port_open(h, timeout), ordered)) if ok]
            panels = [p for p in pool.map(_panel, open_hosts) if p]
        if panels:
            break
    return panels


def discover(fresh=False, hints=()):
    with _lock:
        if not fresh and time.monotonic() - _cache['at'] < CACHE_S:
            return list(_cache['panels'])
        panels = scan(hints)
        _cache.update(at=time.monotonic(), panels=panels)
        return list(panels)
