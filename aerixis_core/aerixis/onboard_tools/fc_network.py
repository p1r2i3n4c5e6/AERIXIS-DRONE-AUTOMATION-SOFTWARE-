"""Which network addresses the Pi has, and which flight controllers it sees on Ethernet (2026-11-16).

Used by the onboard panel's Flight controller card. Read-only: it only lists the Pi's interfaces and
listens to the wire for a moment (raw socket, needs root / CAP_NET_RAW: the Pi container has it):

* PX4 MAVLink over Ethernet (MAV_2_CONFIG 1000) broadcasts heartbeats: the FC's IP and system ID;
* PX4 uXRCE-DDS over Ethernet (UXRCE_DDS_CFG 1000) sends to UXRCE_DDS_AG_IP:UXRCE_DDS_PRT: the address
  the FC wants the agent on (seen as UDP to the agent port, or as ARP "who has <agent IP>" while no
  host owns that address yet).

The panel then shows, per FC, whether this Pi owns the address the FC sends its DDS data to. Found on
the Aeromind6X 2026-11-16: FC 192.168.1.10 sending to 192.168.1.50:8888 while the Pi had no
192.168.1.50 -> no data although the cable and switch were fine.
"""
import ipaddress
import os
import socket
import struct
import subprocess
import time

SKIP_PREFIXES = ('lo', 'docker', 'veth', 'br-', 'virbr')


def interfaces():
    """[{name, up, speed_mbps, mac, addresses: ['192.168.1.50/24', ...]}] for every non-virtual interface."""
    out = []
    try:
        text = subprocess.run(['ip', '-o', '-4', 'addr', 'show'], capture_output=True, text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        text = ''
    addrs = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[2] == 'inet':
            addrs.setdefault(parts[1], []).append(parts[3])
    for name in sorted(os.listdir('/sys/class/net')) if os.path.isdir('/sys/class/net') else []:
        if name.startswith(SKIP_PREFIXES):
            continue
        base = '/sys/class/net/' + name

        def read(entry, default=''):
            try:
                with open(base + '/' + entry) as handle:
                    return handle.read().strip()
            except OSError:
                return default
        speed = read('speed')
        out.append(dict(name=name, up=read('carrier', '0') == '1', mac=read('address'),
                        speed_mbps=int(speed) if speed.lstrip('-').isdigit() and int(speed) > 0 else None,
                        addresses=addrs.get(name, [])))
    return out


def own_ips(ifaces):
    return {a.split('/')[0] for i in ifaces for a in i['addresses']}


def _mavlink_sysid(payload):
    """(system id, message id) of the first MAVLink frame in a UDP payload, or None."""
    if len(payload) >= 10 and payload[0] == 0xFD:
        return payload[5], payload[7] | payload[8] << 8 | payload[9] << 16
    if len(payload) >= 6 and payload[0] == 0xFE:
        return payload[3], payload[5]
    return None


def parse_frame(frame, own_macs, agent_port, seen):
    """Fold one Ethernet frame into ``seen`` {ip: {...}} (pure function of the bytes, for tests)."""
    if len(frame) < 14:
        return
    src_mac = frame[6:12].hex(':')
    if src_mac in own_macs:
        return
    ethertype = struct.unpack('!H', frame[12:14])[0]
    if ethertype == 0x0806 and len(frame) >= 42:                      # ARP
        op = struct.unpack('!H', frame[20:22])[0]
        sender = socket.inet_ntoa(frame[28:32])
        target = socket.inet_ntoa(frame[38:42])
        entry = seen.setdefault(sender, dict(mac=src_mac, mavlink=None, dds_to=set(), asks_for=set()))
        if op == 1 and target != sender:
            entry['asks_for'].add(target)
        return
    if ethertype != 0x0800 or len(frame) < 34:
        return
    ihl = (frame[14] & 0x0F) * 4
    if frame[23] != 17 or len(frame) < 14 + ihl + 8:                  # UDP only
        return
    src = socket.inet_ntoa(frame[26:30])
    dst = socket.inet_ntoa(frame[30:34])
    sport, dport = struct.unpack('!HH', frame[14 + ihl:18 + ihl])
    payload = frame[14 + ihl + 8:]
    entry = seen.setdefault(src, dict(mac=src_mac, mavlink=None, dds_to=set(), asks_for=set()))
    if dport == agent_port:
        entry['dds_to'].add('%s:%d' % (dst, dport))
    mav = _mavlink_sysid(payload) if 14550 in (sport, dport) or dport == 14540 else None
    if mav and entry['mavlink'] is None:
        entry['mavlink'] = dict(system_id=mav[0], port=sport)


def scan(seconds=2.5, agent_port=8888, ifaces=None):
    """Listen on every up wired interface for ``seconds``; report flight controllers and DDS targets."""
    ifaces = interfaces() if ifaces is None else ifaces
    wired = [i for i in ifaces if i['up'] and not i['name'].startswith(('wl', 'ww'))]
    own = own_ips(ifaces)
    own_macs = {i['mac'] for i in ifaces}
    seen = {}
    socks = []
    try:
        for iface in wired:
            sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.ntohs(3))
            sock.bind((iface['name'], 0))
            sock.setblocking(False)
            socks.append((iface['name'], sock))
    except PermissionError:
        for _, sock in socks:
            sock.close()
        return dict(error='Listening to Ethernet needs root (the Pi container has it).', interfaces=ifaces, devices=[])
    import select
    end = time.monotonic() + seconds
    where = {}
    while socks and time.monotonic() < end:
        ready, _, _ = select.select([s for _, s in socks], [], [], 0.2)
        for name, sock in socks:
            if sock in ready:
                try:
                    frame = sock.recv(2048)
                except OSError:
                    continue
                before = set(seen)
                parse_frame(frame, own_macs, agent_port, seen)
                for ip in set(seen) - before:
                    where[ip] = name
    for _, sock in socks:
        sock.close()
    devices = []
    for ip, entry in sorted(seen.items()):
        dds = sorted(entry['dds_to'])
        # A PX4 with uXRCE-DDS on Ethernet keeps asking for its agent: with no owner of that address the
        # only trace is ARP "who has <agent IP>". Report it as the probable DDS target.
        wanted = sorted({d.split(':')[0] for d in dds} | ({a for a in entry['asks_for'] if a not in own} if not dds else set()))
        if not entry['mavlink'] and not dds:
            continue  # not a flight controller (camera, laptop, switch ...)
        devices.append(dict(ip=ip, mac=entry['mac'], interface=where.get(ip, ''), mavlink=entry['mavlink'],
                            dds_to=dds, dds_target_ips=wanted,
                            dds_target_on_this_pi=bool(wanted) and all(w in own for w in wanted),
                            missing_on_this_pi=[w for w in wanted if w not in own],
                            same_subnet=any(_same_subnet(ip, a) for i in ifaces for a in i['addresses'])))
    return dict(interfaces=ifaces, devices=devices, agent_port=agent_port, seconds=seconds, time=time.time())


def _same_subnet(ip, cidr):
    try:
        return ipaddress.ip_address(ip) in ipaddress.ip_interface(cidr).network
    except ValueError:
        return False
