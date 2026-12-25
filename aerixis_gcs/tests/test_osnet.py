"""This computer's networks on Linux and Windows (2026-12-24): parsers fed with real command output, and the fault that
kept every Windows GCS from connecting (no socket.MSG_DONTWAIT -> not one UDP packet was read)."""
import json
import socket
import time

import pytest
from pymavlink.dialects.v20 import common as mavlink

import mavlink_bridge
import osnet

ADDR = json.dumps([
    dict(ifname='lo', flags=['LOOPBACK', 'UP', 'LOWER_UP'], addr_info=[dict(local='127.0.0.1', prefixlen=8)]),
    dict(ifname='enp7s0', flags=['BROADCAST', 'UP', 'LOWER_UP'], address='d8:43:ae:01:02:03',
         addr_info=[dict(local='192.168.144.30', prefixlen=24)]),
    dict(ifname='wlp8s0', flags=['BROADCAST', 'UP', 'LOWER_UP'], address='4c:44:5b:aa:bb:cc',
         addr_info=[dict(local='192.168.1.36', prefixlen=24, dynamic=True)]),
    dict(ifname='docker0', flags=['BROADCAST', 'UP'], addr_info=[dict(local='172.17.0.1', prefixlen=16)])])
ROUTE = json.dumps([dict(dst='default', gateway='192.168.1.1', dev='wlp8s0'), dict(dst='192.168.1.0/24', dev='wlp8s0'),
                    dict(dst='192.168.144.0/24', gateway='192.168.43.1', dev='wlp8s0')])
NEIGH = json.dumps([dict(dst='192.168.1.1', dev='wlp8s0', lladdr='00:1e:a6:11:22:33', state=['REACHABLE']),
                    dict(dst='192.168.1.33', dev='wlp8s0', lladdr='00:0a:f5:00:00:30', state=['STALE']),
                    dict(dst='192.168.1.77', dev='wlp8s0', state=['FAILED'])])

# What Windows 11 answers: Ethernet on the HM30, Wi-Fi with a router, its own hotspot, a VM adapter.
WINDOWS = json.dumps(dict(
    adapters=[dict(i=7, n='Ethernet', d='Realtek PCIe GbE Family Controller', s='Up', m='D8-43-AE-01-02-03', v=False, p='802.3', b=1e9),
              dict(i=12, n='WLAN', d='Intel(R) Wi-Fi 6 AX201 160MHz', s='Up', m='4C-44-5B-AA-BB-CC', v=False, p='Native 802.11', b=866e6),
              dict(i=21, n='LAN-Verbindung* 2', d='Microsoft Wi-Fi Direct Virtual Adapter #2', s='Up', m='4E-44-5B-AA-BB-CC', v=True, p='Native 802.11', b=0),
              dict(i=30, n='vEthernet (WSL)', d='Hyper-V Virtual Ethernet Adapter', s='Up', m='00-15-5D-01-02-03', v=True, p='Unspecified', b=1e10),
              dict(i=9, n='Ethernet 2', d='ASIX USB to Gigabit Ethernet', s='Disconnected', m='F8-E4-3B-01-02-03', v=False, p='802.3', b=1.8e19)],
    addresses=[dict(i=7, a='192.168.144.30', l=24, o='Manual'), dict(i=12, a='192.168.1.36', l=24, o='Dhcp'),
               dict(i=21, a='192.168.137.1', l=24, o='Manual'), dict(i=30, a='172.20.0.1', l=20, o='Manual'),
               dict(i=1, a='127.0.0.1', l=8, o='WellKnown'), dict(i=9, a='169.254.10.2', l=16, o='WellKnown')],
    routes=[dict(i=12, d='0.0.0.0/0', g='192.168.1.1', m=0)],
    profiles=[dict(i=7, n='Unbekanntes Netzwerk', k='Public'), dict(i=12, n='Office_5G', k='Private')],
    neighbours=[dict(i=12, a='192.168.1.33', m='00-0A-F5-00-00-30', s='Stale'), dict(i=12, a='192.168.1.255', m='FF-FF-FF-FF-FF-FF', s='Permanent'),
                dict(i=12, a='224.0.0.22', m='01-00-5E-00-00-16', s='Permanent')]))


def test_linux_adapters_routes_and_neighbours():
    adapters, routes, neigh = osnet.parse_linux(ADDR, ROUTE, NEIGH, 'enp7s0:ethernet:connected:SIYI link\nwlp8s0:wifi:connected:Office_5G',
                                                'yes:wlp8s0:Office\\:5G\nno:wlp8s0:Other', sysfs=lambda d, e: '1000' if e == 'speed' else '')
    by = {a['device']: a for a in adapters}
    assert set(by) == {'enp7s0', 'wlp8s0', 'docker0'} and by['docker0']['virtual'] and not by['docker0']['up']
    assert by['enp7s0']['up'] and by['enp7s0']['speed_mbps'] == 1000 and by['enp7s0']['connection'] == 'SIYI link'
    assert by['wlp8s0']['type'] == 'wifi' and by['wlp8s0']['ssid'] == 'Office:5G' and by['wlp8s0']['gateway'] == '192.168.1.1'
    assert routes == [dict(network='192.168.144.0/24', via='192.168.43.1', device='wlp8s0')]
    assert neigh['192.168.1.33']['mac'] == '00:0a:f5:00:00:30' and '192.168.1.77' not in neigh


def test_windows_adapters_on_a_german_windows():
    adapters, routes, neigh = osnet.parse_windows('\ufeff' + WINDOWS)
    by = {a['device']: a for a in adapters}
    assert by['Ethernet']['addresses'] == ['192.168.144.30/24'] and by['Ethernet']['category'] == 'public'
    assert by['WLAN']['type'] == 'wifi' and by['WLAN']['ssid'] == 'Office_5G' and by['WLAN']['gateway'] == '192.168.1.1'
    assert by['LAN-Verbindung* 2']['hotspot'] and not by['LAN-Verbindung* 2']['virtual']      # drones join this one
    assert by['vEthernet (WSL)']['virtual'] and not by['Ethernet 2']['up'] and by['Ethernet 2']['addresses'] == []
    assert by['Ethernet 2']['speed_mbps'] is None and by['WLAN']['speed_mbps'] == 866
    assert neigh == {'192.168.1.33': dict(mac='00:0a:f5:00:00:30', device='WLAN', state='stale')} and routes == []


def windows(adapters, addresses, routes):
    keys = 'i n d s m v'.split()
    return osnet.parse_windows(json.dumps(dict(adapters=[dict(zip(keys, a), p='802.3', b=1e9) for a in adapters], addresses=[dict(i=i, a=a, l=l, o='Dhcp') for i, a, l in addresses],
                                               routes=[dict(i=i, d='0.0.0.0/0', g=g, m=0) for i, g in routes], profiles=[], neighbours=[])))[0]


def test_the_network_of_a_virtual_computer_counts():
    """GitHub's Windows, 2026-12-24: its only card is called "Microsoft Hyper-V Network Adapter", and the scanner showed no network."""
    card = (5, 'Ethernet', 'Microsoft Hyper-V Network Adapter', 'Up', '00-22-48-01-02-03', False)
    found = windows([card], [(5, '10.1.0.105', 20)], [(5, '10.1.0.1')])
    assert [a['device'] for a in found if not a['virtual']] == ['Ethernet']


def test_the_card_of_a_virtual_computer_always_counts():
    """GitHub's Windows, 2026-12-25: two entries for one card. Once Windows gave the second one an address of another adapter, and the
    computer's real network was missing in the list."""
    main = (14, 'Ethernet 3', 'Microsoft Hyper-V Network Adapter #3', 'Up', '7C-ED-8D-53-F7-87', False)
    twin = (5, 'Ethernet 4', 'Mellanox ConnectX-5 Ex Virtual Adapter', 'Up', '7C-ED-8D-53-F7-87', False)
    switch = (11, 'vEthernet (nat)', 'Hyper-V Virtual Ethernet Adapter', 'Up', '00-15-5D-D8-DE-0C', True)
    for odd in (11, 5):
        found = windows([switch, twin, main], [(odd, '172.21.64.1', 20), (14, '10.1.0.50', 20)], [(14, '10.1.0.1')])
        shown = [a['device'] for a in found if not a['virtual'] and a['addresses']]
        assert 'Ethernet 3' in shown and 'vEthernet (nat)' not in shown, odd


def test_a_network_card_that_hyper_v_shares_is_still_found():
    """The switch takes the card over: the address moves to "vEthernet", with the MAC of the card. Other virtual ones stay hidden."""
    found = windows([(3, 'Ethernet', 'Realtek PCIe GbE Family Controller', 'Up', '00-E0-4C-00-00-01', False), (9, 'vEthernet (LAN)', 'Hyper-V Virtual Ethernet Adapter', 'Up', '00-E0-4C-00-00-01', True),
                     (11, 'vEthernet (Default Switch)', 'Hyper-V Virtual Ethernet Adapter #2', 'Up', '00-15-5D-00-00-02', True), (12, 'Office VPN', 'TAP-Windows Adapter V9', 'Up', '00-FF-00-00-00-03', True)],
                    [(9, '192.168.1.50', 24), (11, '172.20.0.1', 20), (12, '10.8.0.6', 24)], [(9, '192.168.1.1'), (12, '10.8.0.1')])
    assert [(a['device'], a['name']) for a in found if not a['virtual'] and a['addresses']] == [('vEthernet (LAN)', 'Realtek PCIe GbE Family Controller')]


def test_windows_with_one_adapter_or_nothing():
    one = json.dumps(dict(adapters=dict(i=3, n='Wi-Fi', d='Qualcomm', s='Up', m='', v=False, p='Native 802.11', b=1e8),
                          addresses=dict(i=3, a='192.168.43.20', l=24, o='Dhcp'), routes=None, profiles=None, neighbours=None))
    adapters, _, _ = osnet.parse_windows(one)          # PowerShell writes one item without its list
    assert adapters[0]['addresses'] == ['192.168.43.20/24'] and adapters[0]['mac'] == ''
    for bad in ('', 'Access denied', '{broken'):
        assert osnet.parse_windows(bad) == ([], [], {})


def test_arp_table_in_any_language():
    text = ('Schnittstelle: 192.168.1.36 --- 0xc\n  Internetadresse       Physische Adresse     Typ\n'
            '  192.168.1.33          00-0a-f5-00-00-30     dynamisch\n  192.168.1.255         ff-ff-ff-ff-ff-ff     statisch\n')
    assert osnet.parse_arp(text) == {'192.168.1.33': '00:0a:f5:00:00:30'}


def test_large_networks_are_scanned_around_the_own_address(monkeypatch):
    entry = osnet._adapter(device='wlan0', up=True, addresses=['10.42.7.9/16', '169.254.3.4/16'])
    monkeypatch.setattr(osnet, 'adapters', lambda **k: [entry, osnet._adapter(device='off', addresses=['192.168.1.2/24'])])
    assert [(str(n), str(ip)) for n, ip, _ in osnet.local_networks()] == [('10.42.7.0/24', '10.42.7.9')]


def test_ping_reads_every_language(monkeypatch):
    for text, ms in (('Antwort von 192.168.1.1: Bytes=32 Zeit<1ms TTL=64', 1.0), ('64 bytes from 1.1.1.1: icmp_seq=1 ttl=58 time=12.4 ms', 12.4),
                     ('Zielhost nicht erreichbar.', None), ('', None)):
        monkeypatch.setattr(osnet, 'run', lambda *a, **k: text)
        assert osnet._ping_command('192.168.1.1', 0.5) == ms


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


@pytest.mark.parametrize('windows', [False, True])
def test_the_link_hears_a_drone_over_udp(monkeypatch, windows):
    """With Windows' socket module (no MSG_DONTWAIT) the GCS up to 1.4.5 read nothing: "no heartbeat" for ever."""
    if windows:
        monkeypatch.delattr(socket, 'MSG_DONTWAIT', raising=False)
    listen = free_port()
    bridge = mavlink_bridge.MavlinkBridge('127.0.0.1', free_port(), '127.0.0.1', listen, 47, 8, 488, diagnostics_port=0)
    drone, mav = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), mavlink.MAVLink(None, srcSystem=2, srcComponent=1)
    try:
        end = time.monotonic() + 5
        while time.monotonic() < end and not bridge.state_snapshot()['connected']:
            drone.sendto(mav.heartbeat_encode(2, 12, 0, 0, 4).pack(mav), ('127.0.0.1', listen))
            time.sleep(0.1)
        assert bridge.state_snapshot()['connected'] and bridge.rx_packets > 0
    finally:
        bridge.close(); drone.close()


def test_receive_without_waiting_skips_windows_port_errors(monkeypatch):
    monkeypatch.delattr(socket, 'MSG_DONTWAIT', raising=False)
    monkeypatch.setattr(osnet.select, 'select', lambda r, w, x, t: (r, [], []))

    class Sock:
        answers = [ConnectionResetError(10054, 'port unreachable'), (b'data', ('10.0.0.1', 1))]
        def recvfrom(self, size):
            item = self.answers.pop(0)
            if isinstance(item, Exception): raise item
            return item
    assert osnet.recv_nowait(Sock()) == (b'data', ('10.0.0.1', 1))
    monkeypatch.setattr(osnet.select, 'select', lambda r, w, x, t: ([], [], []))
    with pytest.raises(BlockingIOError):
        osnet.recv_nowait(Sock())


def test_windows_asks_for_a_port_of_its_own(monkeypatch):
    calls = []

    class Sock:
        def setsockopt(self, *a): calls.append(a[1:])
    monkeypatch.setattr(socket, 'SO_EXCLUSIVEADDRUSE', -5, raising=False)
    osnet.claim_port(Sock())
    assert calls == [(-5, 1)]
