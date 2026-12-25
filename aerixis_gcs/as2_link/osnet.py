"""This computer's networks, the same answers on Linux and Windows (2026-12-24).

Everything the GCS asks the operating system about networks is here, so no other file needs a Linux command:
adapters with their addresses, router (gateway), Wi-Fi name and kind; the neighbour (ARP) table; routes; pings; and
receiving a datagram without waiting.

Before this file the Windows GCS could not work: it listed no networks (it ran `ip` and `nmcli`), and it never read a
single UDP packet, because `socket.MSG_DONTWAIT` does not exist on Windows (HM30 and MK15 are both UDP links).

Windows answers come from PowerShell objects as JSON, never from translated text such as `ipconfig`. The parsers are
plain functions of that text, so tests/test_osnet.py checks them on any computer.
"""
import ipaddress
import json
import os
import re
import select
import socket
import struct
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

WINDOWS = sys.platform == 'win32'
NO_WINDOW = getattr(subprocess, 'CREATE_NO_WINDOW', 0)      # no black console flashing up on Windows
VIRTUAL_LINUX = ('lo', 'docker', 'veth', 'br-', 'virbr', 'p2p', 'tun', 'tap', 'tailscale', 'wg', 'zt', 'vmnet', 'vboxnet')
VIRTUAL_WINDOWS = re.compile(r'hyper-v|vmware|virtualbox|loopback|npcap|tap-windows|wintun|wireguard|tailscale|zerotier|'
                             r'vethernet|bluetooth|wan miniport|teredo|isatap|openvpn', re.I)
# The network card of a Windows that runs inside a virtual machine. The host's own switches are called "Hyper-V Virtual Ethernet Adapter".
REAL_WINDOWS = re.compile(r'microsoft hyper-v network adapter', re.I)
HOTSPOT_NETS = (ipaddress.ip_network('192.168.137.0/24'),   # Windows "Mobile hotspot"
                ipaddress.ip_network('10.42.0.0/16'))       # NetworkManager "Shared to other computers"
CACHE_S = 4.0 if not WINDOWS else 12.0                      # PowerShell needs a second or two: ask it seldom
SIYI_NET = ipaddress.ip_network('192.168.144.0/24')         # every SIYI radio, and the drone behind it

_lock = threading.Lock()
_cache = {'at': -1e9, 'value': None, 'key': None}


def run(command, timeout=4.0):
    """Output text of a command, '' when it is missing, fails to start or takes too long."""
    try:
        done = subprocess.run(command, capture_output=True, timeout=timeout, creationflags=NO_WINDOW, stdin=subprocess.DEVNULL)
        return done.stdout.decode('utf-8', 'replace')
    except (OSError, subprocess.SubprocessError, ValueError):
        return ''


def recv_nowait(sock, size=65535):
    """(datagram, sender) already waiting on a UDP socket, or BlockingIOError.

    Windows has no MSG_DONTWAIT. It also reports "the other side has no such port" on the next receive
    (ConnectionResetError, 10054): that is an answer to something sent earlier, not a broken socket."""
    flag = getattr(socket, 'MSG_DONTWAIT', None)
    if flag is not None:
        return sock.recvfrom(size, flag)
    for _ in range(50):
        if not select.select([sock], [], [], 0)[0]:
            break
        try:
            return sock.recvfrom(size)
        except ConnectionResetError:
            continue
    raise BlockingIOError('nothing to read')


def claim_port(sock):
    """Before bind(): a restarted GCS may reuse its port at once; a second program may not share it.
    On Windows SO_REUSEADDR lets two programs take the same port and split its packets, so ask for it alone."""
    exclusive = getattr(socket, 'SO_EXCLUSIVEADDRUSE', None)
    if exclusive is not None:
        sock.setsockopt(socket.SOL_SOCKET, exclusive, 1)
    else:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)


def serial_present(port):
    """Is this serial port plugged in? A COM port is no file: only Windows' own port list knows it (2026-12-24: a
    radio on COM10 or higher was never reopened after a replug)."""
    if not WINDOWS:
        return os.path.exists(port)
    try:
        from serial.tools import list_ports
        return str(port).upper() in {p.device.upper() for p in list_ports.comports()}
    except Exception:
        return True                                          # cannot tell: let the open itself decide


def clean_mac(mac):
    """'88-A2-9E-00-00-6D' -> '88:a2:9e:00:00:6d'; '' for none, multicast and all-zero addresses."""
    digits = re.sub(r'[^0-9a-f]', '', str(mac or '').lower())
    if len(digits) != 12 or digits == '0' * 12 or digits == 'f' * 12 or int(digits[1], 16) & 1:
        return ''
    return ':'.join(digits[i:i + 2] for i in range(0, 12, 2))


def _adapter(**values):
    entry = dict(device='', name='', type='ethernet', connection='', ssid='', up=False, addresses=[], gateway='', mac='',
                 speed_mbps=None, virtual=False, category='', dhcp=None, hotspot=False)
    entry.update(values)
    entry['hotspot'] = any(ipaddress.ip_interface(a).ip in net for a in entry['addresses'] for net in HOTSPOT_NETS
                           if ipaddress.ip_interface(a).ip == next(iter(net.hosts())))
    if entry['hotspot']:
        entry['virtual'] = False      # Windows shows its own hotspot as a "virtual" adapter; drones do join it
    return entry


# ------------------------------------------------------------------------------------------------ Linux
def parse_linux(addr_json, route_json, neigh_json, nm_devices='', nm_wifi='', sysfs=None):
    """(adapters, routes, neighbours) from `ip -j addr|route|neigh` and nmcli's terse output."""
    def load(text):
        try:
            data = json.loads(text or '[]')
            return data if isinstance(data, list) else []
        except ValueError:
            return []
    nm = {}
    for line in nm_devices.splitlines():
        part = line.replace('\\:', '\x00').split(':')
        if len(part) >= 4:
            nm[part[0]] = dict(type=part[1], state=part[2], connection=':'.join(part[3:]).replace('\x00', ':'))
    ssids = {}
    for line in nm_wifi.splitlines():                         # ACTIVE,DEVICE,SSID
        part = line.replace('\\:', '\x00').split(':')
        if len(part) >= 3 and part[0] == 'yes':
            ssids[part[1]] = ':'.join(part[2:]).replace('\x00', ':')
    routes, gateways = [], {}
    for r in load(route_json):
        if not isinstance(r, dict) or not r.get('gateway'):
            continue
        if r.get('dst') == 'default':
            gateways.setdefault(r.get('dev'), r['gateway'])
        else:
            routes.append(dict(network=r['dst'] if '/' in r['dst'] else r['dst'] + '/32', via=r['gateway'], device=r.get('dev') or ''))
    adapters = []
    for link in load(addr_json):
        name = link.get('ifname') or ''
        if not name or name == 'lo':
            continue
        info = nm.get(name, {})
        wifi = info.get('type') == 'wifi' or name.startswith(('wl', 'wifi'))
        read = sysfs or (lambda device, entry: _sysfs(device, entry))
        speed = read(name, 'speed')
        addresses = [f"{a['local']}/{a.get('prefixlen', 24)}" for a in link.get('addr_info') or [] if a.get('local')]
        connection = info.get('connection') or ''
        adapters.append(_adapter(
            device=name, name=name, type='wifi' if wifi else 'cellular' if name.startswith(('ww', 'usb')) else 'ethernet',
            connection=connection, ssid=(ssids.get(name) or connection) if wifi and addresses else '',
            up='LOWER_UP' in (link.get('flags') or []) or read(name, 'carrier') == '1', addresses=addresses,
            gateway=gateways.get(name, ''), mac=clean_mac(link.get('address')),
            speed_mbps=int(speed) if speed.isdigit() and int(speed) > 0 else None,
            virtual=name.startswith(VIRTUAL_LINUX), dhcp=any(a.get('dynamic') for a in link.get('addr_info') or [])))
    neighbours = {}
    for n in load(neigh_json):
        state = n.get('state') or []
        mac = clean_mac(n.get('lladdr'))
        if mac and n.get('dst') and not set(state) & {'FAILED', 'INCOMPLETE'}:
            neighbours[n['dst']] = dict(mac=mac, device=n.get('dev') or '', state=(state or [''])[0].lower())
    return adapters, routes, neighbours


def _sysfs(device, entry):
    try:
        with open(f'/sys/class/net/{device}/{entry}') as handle:
            return handle.read().strip()
    except OSError:
        return ''


def _read_linux():
    return parse_linux(run(['ip', '-j', '-4', 'addr', 'show']), run(['ip', '-j', '-4', 'route', 'show']),
                       run(['ip', '-j', '-4', 'neigh', 'show']),
                       run(['nmcli', '-t', '-f', 'DEVICE,TYPE,STATE,CONNECTION', 'dev']),
                       run(['nmcli', '-t', '-f', 'ACTIVE,DEVICE,SSID', 'dev', 'wifi', 'list', '--rescan', 'no']))


# ---------------------------------------------------------------------------------------------- Windows
WINDOWS_SCRIPT = r"""
$ErrorActionPreference='SilentlyContinue';$ProgressPreference='SilentlyContinue'
[Console]::OutputEncoding=[Text.Encoding]::UTF8
$a=@(Get-NetAdapter|%{@{i=$_.ifIndex;n=$_.Name;d=$_.InterfaceDescription;s="$($_.Status)";m=$_.MacAddress;v=[bool]$_.Virtual;p="$($_.PhysicalMediaType)";b=[double]$_.ReceiveLinkSpeed}})
$x=@(Get-NetIPAddress -AddressFamily IPv4|%{@{i=$_.InterfaceIndex;a=$_.IPAddress;l=[int]$_.PrefixLength;o="$($_.PrefixOrigin)"}})
$r=@(Get-NetRoute -AddressFamily IPv4|?{$_.NextHop -ne '0.0.0.0'}|%{@{i=$_.InterfaceIndex;d=$_.DestinationPrefix;g=$_.NextHop;m=[int]$_.RouteMetric}})
$c=@(Get-NetConnectionProfile|%{@{i=$_.InterfaceIndex;n=$_.Name;k="$($_.NetworkCategory)"}})
$n=@(Get-NetNeighbor -AddressFamily IPv4|?{$_.LinkLayerAddress}|%{@{i=$_.InterfaceIndex;a=$_.IPAddress;m=$_.LinkLayerAddress;s="$($_.State)"}})
@{adapters=$a;addresses=$x;routes=$r;profiles=$c;neighbours=$n}|ConvertTo-Json -Depth 3 -Compress
"""


def _really_there(adapters):
    """Two cases in which a "virtual" adapter is this computer's real network (first one: GitHub's Windows, 2026-12-24)."""
    cards = {a['mac']: a for a in adapters if a['mac'] and not a['virtual']}
    for a in adapters:
        card = cards.get(a['mac'])
        if a['virtual'] and a['addresses'] and card and not card['addresses']:      # a Hyper-V switch took the network card over: the
            a.update(virtual=False, type=card['type'], name=card['name'])           # address moved to its adapter, with the card's own MAC
    if not any(a['addresses'] and not a['virtual'] for a in adapters):              # this computer is itself a virtual one
        for a in adapters:
            a['virtual'] = a['virtual'] and not (a['addresses'] and a['gateway'])


def parse_windows(text):
    """(adapters, routes, neighbours) from WINDOWS_SCRIPT's JSON."""
    try:
        data = json.loads(text[text.index('{'):])
    except ValueError:
        return [], [], {}

    def rows(key):
        value = data.get(key) or []
        return [v for v in (value if isinstance(value, list) else [value]) if isinstance(v, dict)]
    addresses, origin = {}, {}
    for a in rows('addresses'):
        if a.get('a') and not str(a['a']).startswith(('127.', '169.254.')):
            addresses.setdefault(a.get('i'), []).append(f"{a['a']}/{int(a.get('l') or 24)}")
            origin[a.get('i')] = str(a.get('o') or '')
    profiles = {p.get('i'): p for p in rows('profiles')}
    names, gateways, routes = {a.get('i'): str(a.get('n') or '') for a in rows('adapters')}, {}, []
    for r in sorted(rows('routes'), key=lambda r: r.get('m') or 0):
        if r.get('d') == '0.0.0.0/0':
            gateways.setdefault(r.get('i'), str(r.get('g') or ''))
        elif r.get('d') and r.get('g'):
            routes.append(dict(network=str(r['d']), via=str(r['g']), device=names.get(r.get('i'), '')))
    adapters = []
    for a in rows('adapters'):
        index, name, about = a.get('i'), str(a.get('n') or ''), str(a.get('d') or '')
        media = str(a.get('p') or '').lower()
        wifi = '802.11' in media or bool(re.search(r'wi-?fi|wireless(?! wan)|802\.11|wlan', f'{name} {about}', re.I))
        kind = 'wifi' if wifi else 'cellular' if 'wireless wan' in media else 'ethernet'
        profile = profiles.get(index) or {}
        speed = float(a.get('b') or 0)
        up = str(a.get('s') or '').lower() == 'up'
        adapters.append(_adapter(
            device=name, name=about or name, type=kind, connection=str(profile.get('n') or ''),
            ssid=str(profile.get('n') or '') if wifi and up else '', up=up, addresses=addresses.get(index, []),
            gateway=gateways.get(index, ''), mac=clean_mac(a.get('m')),
            speed_mbps=round(speed / 1e6) if 0 < speed < 1e12 else None,
            virtual=not REAL_WINDOWS.match(about) and (bool(a.get('v')) or bool(VIRTUAL_WINDOWS.search(f'{name} {about}'))),
            category=str(profile.get('k') or '').lower(), dhcp=origin.get(index, '').lower() == 'dhcp'))
    _really_there(adapters)
    neighbours = {}
    for n in rows('neighbours'):
        mac = clean_mac(n.get('m'))
        if mac and n.get('a') and str(n.get('s') or '').lower() not in ('unreachable', 'incomplete', '0', '1'):
            neighbours[str(n['a'])] = dict(mac=mac, device=names.get(n.get('i'), ''), state=str(n.get('s') or '').lower())
    return adapters, routes, neighbours


def parse_arp(text):
    """{ip: mac} from `arp -a` in any Windows language: only the numbers are read."""
    out = {}
    for line in text.splitlines():
        found = re.search(r'(\d{1,3}(?:\.\d{1,3}){3})\s+((?:[0-9a-f]{2}[-:]){5}[0-9a-f]{2})', line, re.I)
        if found and clean_mac(found.group(2)):
            out[found.group(1)] = clean_mac(found.group(2))
    return out


def _read_windows():
    shell = os.path.join(os.environ.get('SystemRoot', r'C:\Windows'), r'System32\WindowsPowerShell\v1.0\powershell.exe')
    out = run([shell, '-NoProfile', '-NonInteractive', '-Command', WINDOWS_SCRIPT], timeout=20)
    return parse_windows(out) if '{' in out else ([], [], {})


# ------------------------------------------------------------------------------------------- both systems
def _names_only():
    """No system tool answered: the addresses of this computer's own name, each taken as a /24."""
    try:
        found = {a for a in socket.gethostbyname_ex(socket.gethostname())[2] if not a.startswith(('127.', '169.254.'))}
    except OSError:
        found = set()
    try:                                       # the address the default route would use (sends nothing)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.connect(('192.0.2.1', 9))
            found.add(probe.getsockname()[0])
    except OSError:
        pass
    return [_adapter(device=f'net{i}', name='Network', type='ethernet', up=True, addresses=[a + '/24'])
            for i, a in enumerate(sorted(a for a in found if not a.startswith('127.')))], [], {}


def _quick_key():
    """Changes when an address of this computer changes; cheap enough to ask every time."""
    if not WINDOWS:
        return None
    try:
        return tuple(sorted(socket.gethostbyname_ex(socket.gethostname())[2]))
    except OSError:
        return ()


def read(max_age_s=None):
    """{'adapters', 'routes', 'neighbours'}, at most a few seconds old."""
    key = _quick_key()
    with _lock:
        age = time.monotonic() - _cache['at']
        if _cache['value'] is not None and _cache['key'] == key and age < (CACHE_S if max_age_s is None else max_age_s):
            return _cache['value']
    adapters, routes, neighbours = _read_windows() if WINDOWS else _read_linux()
    if not adapters:
        adapters, routes, neighbours = _names_only()
    value = dict(adapters=adapters, routes=routes, neighbours=neighbours)
    with _lock:
        _cache.update(at=time.monotonic(), value=value, key=key)
    return value


def adapters(virtual=False, max_age_s=None):
    """Real network adapters (Ethernet, Wi-Fi, this computer's own hotspot); virtual=True adds VPN / VM ones."""
    return [a for a in read(max_age_s)['adapters'] if virtual or not a['virtual']]


def own_addresses():
    """Every IPv4 address of this computer, without loopback."""
    return {a.split('/')[0] for entry in read()['adapters'] for a in entry['addresses']} - {'127.0.0.1'}


def neighbours(fresh=False):
    """{ip: mac} this computer has heard on its networks, whether or not they answer a ping."""
    if WINDOWS and fresh:
        table = parse_arp(run([os.path.join(os.environ.get('SystemRoot', r'C:\Windows'), r'System32\arp.exe'), '-a']))
        if table:
            return table
    elif fresh:
        _, _, table = parse_linux('[]', '[]', run(['ip', '-j', '-4', 'neigh', 'show']))
        return {ip: n['mac'] for ip, n in table.items()}
    return {ip: n['mac'] for ip, n in read()['neighbours'].items()}


def local_networks(wide=False):
    """[(network, own ip, adapter)] of every address of this computer's real adapters that are up. Bounded: a network
    larger than a /24 is taken as the /24 around the own address (wide=True keeps it whole)."""
    out, seen = [], set()
    for entry in adapters():
        if not entry['up']:
            continue
        for text in entry['addresses']:
            try:
                iface = ipaddress.ip_interface(text)
            except ValueError:
                continue
            if iface.ip.is_loopback or iface.ip.is_link_local:
                continue
            net = iface.network
            if net.prefixlen < 24 and not wide:
                net = ipaddress.ip_network(f'{iface.ip}/24', strict=False)
            if (net, iface.ip) not in seen:
                seen.add((net, iface.ip))
                out.append((net, iface.ip, entry))
    return out


def path_rank(ip):
    """How good the way to this address is, lowest first: the HM30 cable, then Ethernet, then Wi-Fi. A drone address (192.168.144.x)
    behind a router comes last: every MK15 on that router's Wi-Fi answers for its own 192.168.144.20 as well."""
    address = ipaddress.ip_address(str(ip))
    for net, _, adapter in local_networks():
        if address in net:
            if net.overlaps(SIYI_NET):
                return 3 if adapter['gateway'] else 0
            return 1 if adapter['type'] == 'ethernet' else 2
    return 4


# -------------------------------------------------------------------------- a second address on an adapter
def holds(ip):
    """Does this computer have this address right now? Asks the system for a socket on it, starts no program."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.bind((str(ip), 0))
            return True
        except OSError:
            return False


def who_has(device, ips, wait_s=0.6):
    """{ip: mac} of those addresses that something on this adapter's cable or Wi-Fi owns, although this computer has no address in
    their network. Changes nothing and needs no rights. Linux only, {} elsewhere.

    An empty datagram that is forbidden to use a router makes the system ask "who has this address?" (ARP) on the adapter itself."""
    if WINDOWS or not hasattr(socket, 'SO_BINDTODEVICE'):
        return {}
    ips = list(dict.fromkeys(str(ip) for ip in ips))
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_DONTROUTE, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, device.encode() + b'\0')
            for ip in ips:
                try:
                    sock.sendto(b'', (ip, 9))
                except OSError:
                    pass
    except OSError:
        return {}
    end = time.monotonic() + wait_s
    while True:
        time.sleep(0.15)
        _, _, table = parse_linux('[]', '[]', run(['ip', '-j', '-4', 'neigh', 'show', 'dev', device]))
        found = {ip: table[ip]['mac'] for ip in ips if ip in table}
        if len(found) == len(ips) or time.monotonic() > end:
            return found


def second_address(device, address, on=True):
    """Gives an adapter one more address ('192.168.144.30/24') or takes it away; its first address, router and internet stay. It
    lasts until the adapter reconnects. '' = done, else why not. Never asks for a password: system_access.py does that."""
    if WINDOWS:
        return 'Windows asks an administrator for that'
    try:
        done = subprocess.run(['nmcli', 'device', 'modify', device, ('+' if on else '-') + 'ipv4.addresses', address], capture_output=True,
                              text=True, timeout=15, stdin=subprocess.DEVNULL)
    except (OSError, subprocess.SubprocessError) as exc:
        return f'NetworkManager did not answer ({type(exc).__name__})'
    with _lock:
        _cache['at'] = -1e9                                  # the next question must see it
    return '' if done.returncode == 0 else ((done.stderr or done.stdout).strip().splitlines() or ['NetworkManager refused it'])[0][:200]


# ------------------------------------------------------------------------------------------------- ping
def _checksum(data):
    data += b'\x00' * (len(data) % 2)
    total = sum(struct.unpack(f'!{len(data) // 2}H', data))
    total = (total >> 16) + (total & 0xffff)
    return ~(total + (total >> 16)) & 0xffff


def _ping_socket(ips, timeout_s, per_second=None):
    """Pings many addresses through one unprivileged ICMP socket (Linux, macOS). None = not allowed here."""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_ICMP)
    except (OSError, AttributeError):
        return None
    sent, out = {}, {}
    try:
        sock.setblocking(False)

        def collect(wait):
            while select.select([sock], [], [], wait)[0]:
                wait = 0
                try:
                    packet, sender = sock.recvfrom(2048)
                except OSError:
                    return
                if packet[:1] == b'\x45':
                    packet = packet[20:]                     # macOS hands over the IP header too
                if packet[:1] == b'\x00' and sender[0] in sent:
                    out.setdefault(sender[0], round((time.monotonic() - sent[sender[0]]) * 1000, 1))
        for repeat in range(1 if per_second else 2):         # a sleeping Wi-Fi device often misses the first one
            for n, ip in enumerate(ips):
                if ip in out:
                    continue
                body = struct.pack('!HH', os.getpid() & 0xffff, (n + repeat * 1000) & 0xffff) + b'AERIXIS network check'
                head = b'\x08\x00'
                packet = head + struct.pack('!H', _checksum(head + b'\x00\x00' + body)) + body
                try:
                    sock.sendto(packet, (ip, 0))
                    sent[ip] = time.monotonic()
                except OSError:
                    pass
                if per_second and n % 8 == 7:
                    time.sleep(8 / per_second)
                    collect(0)
                elif n % 32 == 31:
                    collect(0.01)
            end = time.monotonic() + timeout_s / 2
            while time.monotonic() < end and len(out) < len(ips):
                collect(max(0.0, end - time.monotonic()))
    finally:
        sock.close()
    return out


def _ping_windows(ip, timeout_ms):
    """One ping through IcmpSendEcho: no administrator rights, no console window."""
    import ctypes
    from ctypes import wintypes

    class Reply(ctypes.Structure):
        _fields_ = [('address', wintypes.DWORD), ('status', wintypes.DWORD), ('ms', wintypes.DWORD),
                    ('size', wintypes.WORD), ('reserved', wintypes.WORD), ('data', ctypes.c_void_p),
                    ('ttl', ctypes.c_ubyte), ('tos', ctypes.c_ubyte), ('flags', ctypes.c_ubyte),
                    ('options_size', ctypes.c_ubyte), ('options', ctypes.c_void_p)]
    api = ctypes.WinDLL('iphlpapi')
    api.IcmpCreateFile.restype = wintypes.HANDLE
    api.IcmpCloseHandle.argtypes = [wintypes.HANDLE]
    api.IcmpSendEcho.argtypes = [wintypes.HANDLE, wintypes.DWORD, ctypes.c_char_p, wintypes.WORD, ctypes.c_void_p,
                                 ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD]
    api.IcmpSendEcho.restype = wintypes.DWORD
    handle = api.IcmpCreateFile()
    if not handle or handle == ctypes.c_void_p(-1).value:
        return None
    try:
        data = b'AERIXIS network check'
        size = ctypes.sizeof(Reply) + len(data) + 8 + 64
        buffer = ctypes.create_string_buffer(size)
        address = struct.unpack('<I', socket.inet_aton(ip))[0]
        if not api.IcmpSendEcho(handle, address, data, len(data), None, buffer, size, int(timeout_ms)):
            return None
        reply = Reply.from_buffer(buffer)
        return float(reply.ms) if reply.status == 0 else None
    finally:
        api.IcmpCloseHandle(handle)


def _ping_command(ip, timeout_s):
    command = (['ping', '-n', '1', '-w', str(int(timeout_s * 1000)), ip] if WINDOWS
               else ['ping', '-c1', '-W', str(max(1, round(timeout_s))), ip])
    started = time.monotonic()
    text = run(command, timeout=timeout_s + 2)
    if 'ttl=' not in text.lower():                           # the one word every language keeps
        return None
    ms = re.search(r'[=<]\s*([\d.]+)\s*ms', text)
    return float(ms.group(1)) if ms else round((time.monotonic() - started) * 1000, 1)


def ping_many(ips, timeout_s=1.0, per_second=None):
    """{ip: milliseconds} of the addresses that answered. per_second: so many questions each second and not all in one burst, for
    a search in the background (behind an HM30 every question for an unknown address goes over the radio, next to the video)."""
    ips = list(dict.fromkeys(str(ip) for ip in ips))
    if not ips:
        return {}
    if not WINDOWS:
        found = _ping_socket(ips, timeout_s, per_second)
        if found is not None:
            return found

    def one(ip):
        try:
            if WINDOWS:
                return _ping_windows(ip, timeout_s * 1000)
        except (OSError, AttributeError, ValueError):
            pass
        return _ping_command(ip, timeout_s)
    with ThreadPoolExecutor(max_workers=min(per_second or 96, 96, len(ips))) as pool:
        return {ip: ms for ip, ms in zip(ips, pool.map(one, ips)) if ms is not None}


def ping(ip, timeout_s=1.0):
    return ping_many([ip], timeout_s).get(str(ip))
