"""What the operating system must allow, and one-click repair (2026-12-24).

Windows drops incoming drone data unless a firewall rule allows the program; Linux needs the "dialout" group for USB radios
and, when ufw is switched on, one rule. The state is read without administrator rights; a repair starts the system's own
administrator question (Windows UAC, Linux polkit) and does nothing if that is refused.
"""
import ipaddress
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import osnet

ROOT = Path(__file__).resolve().parents[1]
RULE = 'AERIXIS Mission Control data'
DRONE_NET = '192.168.144.0/24'
_cache = {'at': -1e9, 'value': None}
_lock = threading.Lock()


def _windows_tool():
    """installer/windows/windows_setup.py, in an installed copy next to the program."""
    return next((p for p in (ROOT.parent / 'installer' / 'windows_setup.py', ROOT / 'installer' / 'windows' / 'windows_setup.py') if p.is_file()), None)


def _rule_there():
    exe = os.path.join(os.environ.get('SystemRoot', r'C:\Windows'), r'System32\netsh.exe')
    try:      # one written-out line: netsh wants name="..." quoted exactly so
        return subprocess.run(f'"{exe}" advfirewall firewall show rule name="{RULE}"', capture_output=True, timeout=8, creationflags=osnet.NO_WINDOW,
                              stdin=subprocess.DEVNULL).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return None


def _read():
    if osnet.WINDOWS:
        there = _rule_there()
        return dict(system='windows', firewall='unknown' if there is None else 'allowed' if there else 'missing', serial='allowed',
                    can_repair=_windows_tool() is not None,
                    text='Windows Firewall stays on. Only this program may receive data, and only from private networks.')
    firewall = 'allowed'
    try:
        with open('/etc/ufw/ufw.conf') as conf:
            if any(line.strip().lower() == 'enabled=yes' for line in conf):
                firewall = 'check'
    except OSError:
        pass
    serial = 'allowed'
    try:
        import grp
        if grp.getgrnam('dialout').gr_gid not in os.getgroups() and os.geteuid() != 0:
            serial = 'missing'
    except (ImportError, KeyError, AttributeError):
        pass
    return dict(system='linux', firewall=firewall, serial=serial, can_repair=bool(shutil.which('pkexec')),
                text='Ubuntu\'s firewall (ufw) is switched on: allow the drone data once.' if firewall == 'check' else 'Nothing blocks the drone data.')


def status(max_age_s=20.0):
    with _lock:
        if _cache['value'] is None or time.monotonic() - _cache['at'] > max_age_s:
            _cache.update(value=_read(), at=time.monotonic())
        return dict(_cache['value'])


def _as_admin_windows(arguments):
    import ctypes
    if ctypes.windll.shell32.ShellExecuteW(None, 'runas', sys.executable, f'"{_windows_tool()}" {arguments}', None, 0) <= 32:
        raise ValueError('The administrator question was answered with No, so nothing was changed')


def _as_admin_linux(*command):
    try:
        done = subprocess.run(['pkexec', *command], capture_output=True, text=True, timeout=120)
    except (OSError, subprocess.SubprocessError) as exc:
        raise ValueError(f'The administrator question could not be shown ({exc}). Run in a terminal: sudo ' + ' '.join(command))
    if done.returncode in (126, 127):
        raise ValueError('The administrator question was answered with No, so nothing was changed')
    if done.returncode:
        raise ValueError((done.stderr or 'The command failed').strip()[:300])


def repair(what='firewall'):
    """Asks for administrator rights and lets the drone data through."""
    now = status(0)
    if not now['can_repair']:
        raise ValueError('This copy cannot do it by itself: see Help desk -> Firewall')
    if what == 'firewall':
        if osnet.WINDOWS:
            _as_admin_windows('allow')
            for _ in range(20):                      # it runs on its own: say "allowed" once the rule is really there
                if _rule_there():
                    break
                time.sleep(0.5)
        else:
            _as_admin_linux('ufw', 'allow', 'proto', 'udp', 'from', '192.168.0.0/16', 'to', 'any', 'port', '14550:14600', 'comment', 'AERIXIS')
    elif what == 'serial' and not osnet.WINDOWS:
        import getpass
        _as_admin_linux('usermod', '-aG', 'dialout', getpass.getuser())
    else:
        raise ValueError('Unknown repair')
    _cache['value'] = None
    return dict(ok=True, text='Log out and in again once, so Linux applies it.' if what == 'serial' else 'Allowed.')


def add_address(device, address):
    """One more address for an adapter, on the drone's network: an HM30 is plugged into the router this computer is on."""
    if ipaddress.ip_address(str(address)) not in ipaddress.ip_network(DRONE_NET):
        raise ValueError('That is not an address of the drone network')
    if not any(a['device'] == device for a in osnet.adapters(max_age_s=0)):
        raise ValueError('That network adapter is gone')
    if osnet.WINDOWS:
        if '"' in device:
            raise ValueError('Rename this network adapter first: its name contains a quotation mark')
        _as_admin_windows(f'address "{device}" {address}')
        for _ in range(20):                          # it runs on its own, and Windows first checks that nobody has the address
            if osnet.holds(address):
                return
            time.sleep(0.5)
        raise ValueError('Windows did not take the address')
    _as_admin_linux('ip', 'address', 'replace', f'{address}/24', 'dev', device)


def add_route(via):
    """Reach the drone's own addresses through an MK15 hotspot that this computer is on right now."""
    gateways = {a['gateway'] for a in osnet.adapters(max_age_s=0) if a['gateway']}
    if str(via) not in gateways or not ipaddress.ip_address(str(via)).is_private:
        raise ValueError('That is not the hotspot this computer is connected to')
    if any(ipaddress.ip_network(DRONE_NET).overlaps(net) for net, _, _ in osnet.local_networks()):
        raise ValueError('This computer already has a network 192.168.144.x (HM30 cable): the route would get in its way')
    if osnet.WINDOWS:
        _as_admin_windows(f'route {ipaddress.ip_address(str(via))}')
    else:
        _as_admin_linux('ip', 'route', 'replace', DRONE_NET, 'via', str(via))
    return dict(ok=True, text=f'The drone network is now reached through {via}, until the Wi-Fi reconnects.')
