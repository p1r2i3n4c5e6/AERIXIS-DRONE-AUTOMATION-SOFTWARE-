"""Networks page (2026-12-24): a router with three MK15s (one with its drone off, one without the app), an HM30 cable, an
MK15 hotspot. The network is played by FakeNet; nothing leaves this computer."""
import ipaddress
import json

import pytest

import netscan
import osnet
from swarm_facts import SwarmFacts

PANEL = dict(drone_id='drone1', system_id='2', web_port=8090, version='1.4.19', hostname='drone-pi',
             addresses=['192.168.144.21', '192.168.1.50', '172.17.0.1'], settings=dict(camera_ip='192.168.144.25'), vehicle=dict(connected=True))
MK15 = {2222, 8554, 8090, 8080}


class FakeNet:
    def __init__(self, adapter=None, net='192.168.1.0/24', own='192.168.1.36'):
        self.adapter = adapter or osnet._adapter(device='wlan0', name='Wi-Fi', type='wifi', ssid='Office_5G', up=True, addresses=[own + '/24'], gateway='192.168.1.1')
        self.nets = [(ipaddress.ip_network(net), ipaddress.ip_address(own), self.adapter)]
        self.alive = {'192.168.1.1': 2.0, '192.168.1.33': 8.0, '192.168.1.34': 9.0, '192.168.1.35': 7.0, '192.168.1.50': 3.0}
        self.macs = {'192.168.1.1': '00:1e:a6:01:02:03', '192.168.1.33': '00:0a:f5:00:00:30', '192.168.1.34': '00:0a:f5:00:00:31',
                     '192.168.1.35': '00:0a:f5:00:00:32', '192.168.1.50': '5a:11:22:33:44:55', '192.168.1.60': '88:a2:9e:00:00:6d'}
        self.ports = {'192.168.1.33': set(MK15), '192.168.1.34': set(MK15), '192.168.1.1': {80, 53}}
        self.panels, self.cameras, self.ssh_on, self.sent, self.route = {'192.168.1.33': PANEL}, {'192.168.1.33'}, {'192.168.1.33'}, 0, []

    def networks(self): return self.nets
    def idle_adapters(self): return [osnet._adapter(device='eth0', name='Ethernet', up=False)]
    def neighbours(self): return dict(self.macs)
    def routes(self): return self.route
    def ping_many(self, ips, timeout_s=1.0, per_second=None): self.sent += len(ips); return {ip: self.alive[ip] for ip in ips if ip in self.alive}
    def port_open(self, ip, port, timeout=0.6): self.sent += 1; return port in self.ports.get(ip, ())
    def panel(self, ip, port=8090, timeout=2.5): return self.panels.get(ip)
    def camera(self, ip, port=8554, timeout=2.0): return ip in self.cameras
    def ssh(self, ip, port, timeout=2.0): return ip in self.ssh_on
    def link_app(self, ip, timeout=1.5): return None
    def host_name(self, ip): return {'192.168.1.50': 'Pixel'}.get(ip, '')
    def camera_address(self, ip, port=8554, timeout=2.0): return '192.168.144.25' if ip in self.cameras else ''
    def flight_controllers(self, ip, port=8090, timeout=7.0): return getattr(self, 'fcs', {}).get(ip, {})


class Clock:
    now = 1000.0
    def __call__(self): return self.now


@pytest.fixture
def lab(tmp_path):
    net, clock, found = FakeNet(), Clock(), []
    scanner = netscan.Scanner(tmp_path, probe=net, clock=clock, wall=clock, on_found=found.append)
    scanner.snapshot()
    yield net, clock, scanner, found
    scanner.close()


def devices(scanner):
    return {d['ip']: d for d in scanner.snapshot()['networks'][0]['devices']}


def test_a_sleeping_mk15_is_yellow_and_one_that_left_is_red(lab):
    """A real MK15 on 2026-12-24: its Wi-Fi card still answered, Android did not. The page said "missing" and "seen now" at once."""
    net, clock, scanner, _ = lab

    def later():
        for _ in range(4):
            clock.now += 5; scanner.tick()
        return devices(scanner)['192.168.1.33']
    scanner.tick()
    for part in (net.alive, net.ports, net.panels):
        part.pop('192.168.1.33')
    asleep = later()
    assert asleep['status'] == 'wait' and 'sleeps' in asleep['hint'] and {b['status'] for b in asleep['behind']} == {'unknown'}
    card = net.macs.pop('192.168.1.33')
    assert later()['status'] == 'missing'
    net.macs['192.168.1.33'] = card
    assert later()['status'] == 'wait'


def test_router_then_mk15s_then_what_is_behind(lab):
    net, clock, scanner, found = lab
    scanner.tick()
    page = scanner.snapshot()['networks'][0]
    assert page['kind'] == 'router' and page['ssid'] == 'Office_5G' and page['router']['ip'] == '192.168.1.1'
    d = devices(scanner)
    assert [ip for ip, x in d.items() if x['kind'] == 'mk15'] == ['192.168.1.33', '192.168.1.34', '192.168.1.35']
    good, off, closed = d['192.168.1.33'], d['192.168.1.34'], d['192.168.1.35']
    assert good['status'] == 'on' and good['app'] == 'AERIXIS Link' and good['drone']['drone_id'] == 'drone1'
    behind = {b['kind']: b for b in good['behind']}
    assert {k: b['status'] for k, b in behind.items()} == dict(ground='on', air='on', pi='on', fc='on', camera='on')
    assert behind['pi']['ip'] == '192.168.144.21' and behind['pi']['also'] == ['192.168.1.50'] and behind['camera']['video'] == 'rtsp://192.168.1.33:8554/main.264'
    # The app accepts connections although the drone is off: that must never show as connected.
    assert off['status'] == 'wait' and 'Waiting for the drone' in off['hint']
    clock.now += 5; scanner.tick(); off = devices(scanner)['192.168.1.34']
    assert {b['kind']: b['status'] for b in off['behind']} == dict(ground='unknown', air='missing', pi='missing', fc='unknown', camera='missing')
    assert closed['status'] == 'wait' and 'AERIXIS Link' in closed['hint'] and closed['behind'] == []
    assert found[-1] == ['192.168.1.33', '192.168.1.34']          # automatic pairing asks the MK15s that run the app
    assert d['192.168.1.50']['kind'] == 'phone' and d['192.168.1.60']['name'] == 'Raspberry Pi'


def test_a_switched_off_mk15_turns_red_and_comes_back(lab):
    net, clock, scanner, _ = lab
    scanner.tick()
    ports, alive = net.ports.pop('192.168.1.33'), net.alive.pop('192.168.1.33'); net.macs.pop('192.168.1.33')
    clock.now += 4; scanner.snapshot(); scanner.tick()
    assert devices(scanner)['192.168.1.33']['status'] == 'on'     # one missed answer is no alarm
    clock.now += 11; scanner.snapshot(); scanner.tick()
    gone = devices(scanner)['192.168.1.33']
    assert gone['status'] == 'missing' and gone['behind'] and all(b['status'] == 'unknown' for b in gone['behind'])
    clock.now += 200; scanner.snapshot(); scanner.tick()
    assert devices(scanner)['192.168.1.33']['status'] == 'missing'         # remembered, not dropped
    net.ports['192.168.1.33'], net.alive['192.168.1.33'], net.macs['192.168.1.33'] = ports, alive, '00:0a:f5:00:00:30'
    clock.now += 40; scanner.snapshot(); scanner.tick()
    assert devices(scanner)['192.168.1.33']['status'] == 'on'


def test_mk15_gets_a_new_address_from_the_router(lab):
    net, clock, scanner, _ = lab
    scanner.tick(); scanner.name('00:0a:f5:00:00:30', label='MK15 drone 1')
    for table in (net.ports, net.alive, net.macs, net.panels): table['192.168.1.77'] = table.pop('192.168.1.33')
    net.cameras, net.ssh_on = {'192.168.1.77'}, {'192.168.1.77'}
    clock.now += 40; scanner.snapshot(); scanner.tick()
    d = devices(scanner)
    assert '192.168.1.33' not in d and d['192.168.1.77']['label'] == 'MK15 drone 1' and d['192.168.1.77']['status'] == 'on'


def test_names_survive_a_restart_and_can_be_forgotten(lab, tmp_path):
    net, clock, scanner, _ = lab
    scanner.tick(); scanner.name('5a:11:22:33:44:55', label='Tablet', kind='mk15')
    again = netscan.Scanner(tmp_path, probe=net, clock=clock, wall=clock); again.snapshot(); net.alive.pop('192.168.1.50'); net.macs.pop('192.168.1.50')
    again.tick(); d = {x['ip']: x for x in again.snapshot()['networks'][0]['devices']}
    assert d['192.168.1.50']['label'] == 'Tablet' and d['192.168.1.50']['kind'] == 'mk15' and d['192.168.1.50']['status'] == 'missing'
    again.forget('5a:11:22:33:44:55')
    assert '192.168.1.50' not in {x['ip'] for x in again.snapshot()['networks'][0]['devices']}
    with pytest.raises(ValueError): again.name('nobody', label='x')
    with pytest.raises(ValueError): again.name('00:0a:f5:00:00:31', kind='rocket')
    again.close()


def test_nothing_is_sent_while_a_drone_is_armed(tmp_path):
    net, text = FakeNet(), ['']
    scanner = netscan.Scanner(tmp_path, probe=net, busy=lambda: text[0], clock=Clock()); scanner.snapshot(); scanner.tick()
    text[0], net.sent = 'drone1 is armed', 0
    assert scanner.tick() is False and net.sent == 0 and scanner.snapshot()['paused'] == 'drone1 is armed'
    assert {d['status'] for d in scanner.snapshot()['networks'][0]['devices']} >= {'on', 'wait'}     # the last states stay
    scanner.close()


def test_hm30_cable_lists_the_drone_and_what_is_missing(tmp_path):
    cable = osnet._adapter(device='enp7s0', name='Ethernet', type='ethernet', up=True, addresses=['192.168.144.30/24'])
    net = FakeNet(cable, '192.168.144.0/24', '192.168.144.30')
    net.alive = {'192.168.144.12': 1.0, '192.168.144.11': 12.0, '192.168.144.20': 14.0}
    net.macs, net.ports, net.panels = {}, {'192.168.144.20': {8090, 22}}, {'192.168.144.20': dict(PANEL, drone_id='drone0', vehicle=dict(connected=False))}
    scanner = netscan.Scanner(tmp_path, probe=net, clock=Clock()); scanner.snapshot(); scanner.tick()
    page = scanner.snapshot()['networks'][0]
    hub = next(d for d in page['devices'] if d['kind'] == 'ground')
    assert page['kind'] == 'siyi' and page['router'] is None and hub['drone']['drone_id'] == 'drone0'
    assert {b['kind']: b['status'] for b in hub['behind']} == dict(air='on', pi='on', camera='missing', fc='missing')
    scanner.close()


def test_the_end_of_the_cable_may_be_an_mk15(tmp_path):
    """Marked as an MK15 by hand (plugged in with its own LAN cable): it needs no app, and the drone stays visible behind it."""
    cable = osnet._adapter(device='enp7s0', name='Ethernet', type='ethernet', up=True, addresses=['192.168.144.30/24'])
    net, clock = FakeNet(cable, '192.168.144.0/24', '192.168.144.30'), Clock()
    net.alive, net.macs, net.ports, net.panels = {'192.168.144.12': 1.0, '192.168.144.21': 14.0}, {}, {'192.168.144.21': {8090, 22}}, {'192.168.144.21': PANEL}
    scanner = netscan.Scanner(tmp_path, probe=net, clock=clock); scanner.snapshot(); scanner.tick()
    scanner.name(devices(scanner)['192.168.144.12']['id'], kind='mk15')
    for _ in range(3):
        clock.now += 40; scanner.snapshot(); scanner.tick()
    end = devices(scanner)['192.168.144.12']
    assert (end['kind'], end['status'], end['hint'], end['drone']['drone_id']) == ('mk15', 'on', '', 'drone1')
    assert {b['ip']: b['status'] for b in end['behind'] if b['kind'] == 'pi'}['192.168.144.21'] == 'on'
    assert end['chosen']
    scanner.name(end['id'], kind='auto')                      # and the choice can be taken back
    clock.now += 40; scanner.snapshot(); scanner.tick()
    end = devices(scanner)['192.168.144.12']
    assert (end['kind'], end['name'], end['chosen']) == ('ground', 'HM30 ground unit', False)
    scanner.close()


def test_on_the_mk15s_own_hotspot(tmp_path):
    wifi = osnet._adapter(device='wlan0', type='wifi', ssid='MK15-4F', up=True, addresses=['192.168.43.20/24'], gateway='192.168.43.1')
    net = FakeNet(wifi, '192.168.43.0/24', '192.168.43.20')
    net.alive, net.macs, net.ports, net.panels, net.cameras = {'192.168.43.1': 2.0}, {'192.168.43.1': '02:0a:f5:00:00:30'}, {}, {}, set()
    scanner = netscan.Scanner(tmp_path, probe=net, clock=Clock()); scanner.snapshot(); scanner.tick()
    page = scanner.snapshot()['networks'][0]
    assert page['router'] is None and page['devices'][0]['kind'] == 'mk15' and 'AERIXIS Link' in page['devices'][0]['hint']
    scanner.close()


def test_a_route_through_the_mk15_asks_the_drones_own_addresses(lab):
    net, clock, scanner, _ = lab
    net.route = [dict(network='192.168.144.0/24', via='192.168.1.34', device='wlan0')]
    net.alive.update({'192.168.144.22': 20.0, '192.168.144.20': 3.0, '192.168.144.27': 21.0})
    scanner.tick()
    behind = {b['ip']: b for b in devices(scanner)['192.168.1.34']['behind']}
    pi = behind['192.168.144.22']
    assert pi['kind'] == 'pi' and pi['status'] == 'on' and 'AERIXIS is not running' in pi['detail']
    assert behind['192.168.144.20']['name'] == 'This MK15 (Android)' and behind['192.168.144.27']['kind'] == 'camera'


def test_the_app_lists_everything_it_sees_behind_its_mk15(lab):
    net, clock, scanner, _ = lab
    seen = [dict(ip='192.168.144.21', ms=11), dict(ip='192.168.144.25', ms=9), dict(ip='192.168.144.11', ms=4), dict(ip='192.168.144.20', ms=0), dict(ip='192.168.144.60', ms=14),
            dict(ip='192.168.144.7'), dict(ip='<b>x</b>'), dict(ip='8.8.8.8', ms=1), dict(ip='192.168.144.9', ms='soon'), 'nonsense', None]
    net.link_app = lambda ip, timeout=1.5: dict(app='AERIXIS Link', version='1.1.0', devices=seen) if ip == '192.168.1.33' else dict(app='AERIXIS Link', devices='all of them')
    scanner.tick()
    d = devices(scanner); behind = d['192.168.1.33']['behind']
    assert [b['ip'] for b in behind] == ['192.168.144.12', '192.168.144.11', '192.168.144.21', '192.168.1.10', '192.168.144.25', '192.168.144.7', '192.168.144.20', '192.168.144.60']
    names = {b['ip']: (b['kind'], b['name'], b['status']) for b in behind}
    assert names['192.168.144.60'] == ('device', 'Another device', 'on') and names['192.168.144.20'][1] == 'This MK15 (Android)'
    assert d['192.168.1.33']['app_version'] == '1.1.0' and d['192.168.1.34']['status'] == 'wait', 'a list that makes no sense changes nothing'


def test_a_damaged_memory_file_never_stops_the_scan(tmp_path):
    for text in ('{broken', '[1, 2]', '{"a": 3, "b": {"kind": "rocket"}}'):
        (tmp_path / 'net_devices.json').write_text(text)
        scanner = netscan.Scanner(tmp_path, probe=FakeNet(), clock=Clock()); assert scanner.memory == {}; scanner.close()


def test_badges_from_telemetry_and_who_is_flying():
    class Fleet:
        rows = [dict(drone_id='drone1', label='One', system_id=2, fresh=True, data=dict(active=True, ros=dict(platform=dict(armed=True)))),
                dict(drone_id='drone2', label='Two', system_id=3, fresh=True, data=dict(active=False, ros=dict(platform=dict(armed=False))))]
        def snapshot(self): return dict(drones=self.rows)

    class Pairing:
        def snapshot(self): return dict(drones=[dict(drone_id='drone1', system_id=2, host='192.168.1.33', status='connected', key='drone1#2')])
    clock = Clock(); facts = SwarmFacts(None, Fleet(), Pairing(), clock=clock)
    assert facts.flying() == ['drone1'] and 'drone1 is armed' in facts.busy()
    one = next(d for d in facts.drones() if d['drone_id'] == 'drone1')
    assert one['host'] == '192.168.1.33' and one['mission'] and one['heard']
    Fleet.rows[0] = dict(Fleet.rows[0], fresh=False)               # link lost in flight: still counts as flying ...
    clock.now += 300; assert facts.flying() == ['drone1']
    clock.now += 700; assert facts.flying() == []                  # ... for a quarter of an hour
    Fleet.rows[0] = dict(Fleet.rows[0], fresh=True, data=dict(active=False, ros=dict(platform=dict(armed=False))))
    assert facts.flying() == [] and facts.busy() == ''


def test_makers_list_is_bundled():
    assert 'Airgo' in netscan.maker('00:0a:f5:00:00:30') and 'Raspberry' in netscan.maker('88:a2:9e:00:00:6d') and netscan.maker('') == ''
