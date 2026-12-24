"""An HM30 plugged into a LAN port of the router (2026-12-24): one entry beside the MK15s, its whole drone behind it, and the
second address this computer needs for that. FakeNet plays the network; nothing leaves this computer and no address changes."""
import ipaddress
import json

import pytest

import drone_net
import netscan
import onboard_discovery
import osnet
from test_netscan import MK15, Clock, FakeNet

PI = dict(drone_id='drone0', system_id='1', web_port=8090, version='1.4.19', hostname='pi', settings=dict(camera_ip='192.168.144.25'),
          addresses=['192.168.144.20', '192.168.10.20', '192.168.1.50', '10.0.5.84', '172.17.0.1'], vehicle=dict(connected=True))
PI_MAC, FC_MAC, MK15_MAC = '88:a2:9e:00:00:6d', 'd2:02:98:00:00:31', '00:0a:f5:00:00:30'
HM30, AIR, CAM = '60:63:b4:00:00:c8', '60:bc:d2:00:00:61', '7c:10:f0:00:00:68'


class Lab(FakeNet):
    """This computer and an MK15 on the router's Wi-Fi, the HM30 on its LAN port, the drone behind the HM30."""
    def __init__(self, second=True):
        super().__init__(own='192.168.1.35')
        self.alive = {'192.168.1.1': 2.0, '192.168.1.33': 8.0, '192.168.1.50': 3.0, '192.168.1.10': 2.0, '192.168.144.11': 3.0, '192.168.144.12': 2.0,
                      '192.168.144.20': 4.0, '192.168.144.25': 6.0}
        self.macs = {'192.168.1.1': '00:1e:a6:01:02:03', '192.168.1.33': MK15_MAC, '192.168.1.50': PI_MAC, '192.168.1.10': FC_MAC,
                     '192.168.144.11': AIR, '192.168.144.12': HM30, '192.168.144.20': PI_MAC, '192.168.144.25': CAM}
        self.ports = {'192.168.1.1': {80, 53}, '192.168.1.33': {2222, 8554, 8090, 8080}, '192.168.1.50': {22, 8090, 8080}, '192.168.144.11': {22, 80},
                      '192.168.144.12': {22, 80, 53}, '192.168.144.20': {22, 8090, 8080}, '192.168.144.25': {8554}}
        self.panels, self.cameras, self.ssh_on = {'192.168.1.50': PI, '192.168.144.20': PI}, {'192.168.1.33'}, set()
        self.fcs = {'192.168.1.50': {FC_MAC: '192.168.1.10'}, '192.168.144.20': {FC_MAC: '192.168.1.10'}}
        if second:
            self.second()

    def second(self, on=True):
        self.nets = self.nets[:1] + ([(ipaddress.ip_network('192.168.144.0/24'), ipaddress.ip_address('192.168.144.30'), self.adapter)] if on else [])

    def switch_off(self, *ips):
        for ip in ips or [i for i in self.alive if i.startswith('192.168.144.') or i in ('192.168.1.50', '192.168.1.10')]:
            self.alive.pop(ip, None); self.macs.pop(ip, None); self.panels.pop(ip, None); self.ports.pop(ip, None)


def scan(net, folder, clock=None, rounds=3, **more):
    clock = clock or Clock()
    scanner = netscan.Scanner(folder, probe=net, clock=clock, wall=clock, **more)
    scanner.namers.submit = lambda run, *a: run(*a)                    # background questions are answered at once
    for _ in range(rounds):
        scanner.snapshot(); scanner.tick(); clock.now += 31
    scanner.snapshot()
    return scanner, clock


def page(scanner):
    nets = scanner.snapshot()['networks']
    assert len(nets) == 1, 'the drone network behind the router is not a network of its own'
    return nets[0], {d['kind']: d for d in nets[0]['devices']}


def test_the_hm30_is_on_the_router_with_its_drone_behind_it(tmp_path):
    asked = []
    scanner, _ = scan(Lab(), tmp_path, on_found=asked.append)
    net, d = page(scanner)
    assert net['kind'] == 'router' and net['own_ip'] == '192.168.1.35' and net['drone_ip'] == '192.168.144.30'
    assert [x['kind'] for x in net['devices']] == ['mk15', 'ground', 'router'], 'nothing of the drone lies loose on the router'
    hm30 = d['ground']
    assert (hm30['ip'], hm30['port'], hm30['status'], hm30['drone']['drone_id']) == ('192.168.144.12', 'lan', 'on', 'drone0')
    assert [(b['kind'], b['ip'], b['status']) for b in hm30['behind']] == [('air', '192.168.144.11', 'on'), ('pi', '192.168.144.20', 'on'),
                                                                         ('fc', '192.168.1.10', 'on'), ('camera', '192.168.144.25', 'on')]
    pi = hm30['behind'][1]
    assert pi['also'] == ['192.168.10.20', '192.168.1.50', '10.0.5.84'] and pi['open'] == 'http://192.168.1.50:8090/'
    # The MK15 shows its camera's own address, although the app passes the video on under the MK15's address.
    mk15 = {b['kind']: b for b in d['mk15']['behind']}
    assert mk15['camera']['ip'] == '192.168.144.25' and mk15['camera']['reach'] == '192.168.1.33:8554' and d['mk15']['name'] == 'MK15 1'
    assert mk15['pi']['status'] == 'unknown', 'no drone computer was ever seen behind it: not known, not red'
    # Pairing asks the drone computer once, at its address in the router's range: it must not jump between two addresses.
    assert asked[-1] == ['192.168.1.33', '192.168.1.50']


def test_all_cameras_for_the_raw_feed_come_straight_from_the_cameras(tmp_path):
    scanner, _ = scan(Lab(), tmp_path)
    assert [(c['radio'], c['drone'], c['address'], c['url']) for c in scanner.cameras()] == [
        ('MK15 1', '', '192.168.144.25', 'rtsp://192.168.1.33:8554/main.264'), ('HM30 ground unit', 'drone0', '192.168.144.25', 'rtsp://192.168.144.25:8554/main.264')]


def test_the_search_that_repeats_by_itself_is_gentle(tmp_path):
    """A burst of 250 questions goes over the HM30's radio too, and its camera stopped the video."""
    net, clock, pace = Lab(), Clock(), []
    ping = net.ping_many

    def asked(ips, timeout_s=1.0, per_second=None):
        if len(ips) > 200:
            pace.append(per_second)
        return ping(ips)
    net.ping_many = asked
    scanner = netscan.Scanner(tmp_path, probe=net, clock=clock, wall=clock)
    scanner.snapshot(); scanner.tick()
    assert pace == [None, None], 'the first look is fast'
    pace.clear(); clock.now += 40; scanner.snapshot(); scanner.tick()
    assert pace == [netscan.GENTLE] * 2
    pace.clear(); scanner.scan_now(); scanner.tick()
    assert pace == [None, None], '"Scan now" too'


def test_the_raw_feed_keeps_the_known_cameras_in_view_and_searches_little(tmp_path):
    net, clock = Lab(), Clock()
    scanner = netscan.Scanner(tmp_path, probe=net, clock=clock, wall=clock)
    assert scanner.cameras() == []
    scanner.tick()
    assert len(scanner.cameras()) == 2, 'nothing known yet: it searches like the page'
    swept = [n['swept'] for n in scanner.nets.values()]
    for _ in range(4):
        clock.now += 20; scanner.cameras(); scanner.tick()
    assert [n['swept'] for n in scanner.nets.values()] == swept, 'no search over the radio while the cameras are there'
    net.switch_off('192.168.144.25'); clock.now += 20; scanner.cameras(); scanner.tick()
    assert [c['radio'] for c in scanner.cameras()] == ['MK15 1'], 'but one that goes is noticed'


def test_without_a_second_address_the_drone_is_still_one_entry(tmp_path):
    scanner, _ = scan(Lab(second=False), tmp_path)
    net, d = page(scanner)
    assert [x['kind'] for x in net['devices']] == ['mk15', 'drone', 'router'] and net['drone_ip'] == ''
    assert [(b['kind'], b['ip'], b['status']) for b in d['drone']['behind']] == [('pi', '192.168.144.20', 'on'), ('fc', '192.168.1.10', 'on')]


def test_a_switched_off_hm30_stays_in_red_on_its_own_router_only(tmp_path):
    net = Lab()
    scanner, clock = scan(net, tmp_path)
    net.switch_off(); clock.now += 60
    for _ in range(2):
        scanner.snapshot(); scanner.tick(); clock.now += 31
    _, d = page(scanner)
    assert d['ground']['status'] == 'missing' and {b['kind'] for b in d['ground']['behind']} >= {'air', 'pi', 'camera'}
    assert all(b['status'] == 'missing' for b in d['ground']['behind']) and scanner.cameras()[0]['radio'] == 'MK15 1' and len(scanner.cameras()) == 1
    scanner.close()
    # Started again without the second address: still known from the memory.
    net.second(False)
    again, _ = scan(net, tmp_path, clock)
    assert page(again)[1]['ground']['status'] == 'missing'
    again.close()
    # On another router it is not expected.
    other = FakeNet(); other.macs['192.168.1.1'] = '00:1e:a6:99:99:99'
    third, _ = scan(other, tmp_path, clock)
    assert 'ground' not in page(third)[1]


def test_forgetting_the_hm30_takes_its_drone_along(tmp_path):
    net = Lab()
    scanner, clock = scan(net, tmp_path)
    net.switch_off(); clock.now += 60; scanner.snapshot(); scanner.tick()
    scanner.forget(page(scanner)[1]['ground']['id'])
    net.second(False); scanner.tick()
    assert [d['kind'] for d in page(scanner)[0]['devices']] == ['mk15', 'router']


def test_the_drone_computer_corrects_a_wrong_choice_for_the_flight_controller(tmp_path):
    (tmp_path / 'net_devices.json').write_text(json.dumps({FC_MAC: dict(kind='camera', name='A8 mini camera', chosen=True, ip='192.168.1.10', mac=FC_MAC, site='00:1e:a6:01:02:03')}))
    scanner, _ = scan(Lab(), tmp_path)
    fc = next(b for b in page(scanner)[1]['ground']['behind'] if b['kind'] == 'fc')
    assert fc['ip'] == '192.168.1.10' and fc['name'] == 'Flight controller' and fc['mac'] == FC_MAC
    assert all(c['address'] != '192.168.1.10' for c in scanner.cameras())
    assert scanner.memory[FC_MAC]['kind'] == 'fc' and not scanner.memory[FC_MAC]['chosen']


def test_every_mk15_keeps_its_number(tmp_path):
    net = Lab()
    for n, ip in ((31, '192.168.1.34'), (32, '192.168.1.36')):
        net.alive[ip], net.macs[ip], net.ports[ip] = 9.0, f'00:0a:f5:00:00:{n}', set(MK15); net.cameras.add(ip)
    scanner, clock = scan(net, tmp_path)
    names = {d['mac']: d['name'] for d in page(scanner)[0]['devices'] if d['kind'] == 'mk15'}
    assert sorted(names.values()) == ['MK15 1', 'MK15 2', 'MK15 3']
    scanner.close()
    # Another day the router gives them other addresses.
    a, b = '192.168.1.33', '192.168.1.36'
    for table in (net.alive, net.macs, net.ports):
        table[a], table[b] = table[b], table[a]
    again, _ = scan(net, tmp_path, clock)
    assert {d['mac']: d['name'] for d in page(again)[0]['devices'] if d['kind'] == 'mk15'} == names


def test_a_camera_keeps_its_identity_when_its_own_address_becomes_known(tmp_path):
    net = Lab()
    told = {'address': ''}
    net.camera_address = lambda ip, port=8554, timeout=2.0: told['address']
    scanner, clock = scan(net, tmp_path)
    before = [c for c in scanner.cameras() if c['radio'] == 'MK15 1']
    told['address'] = '192.168.144.25'; clock.now += 400
    for _ in range(2):
        scanner.snapshot(); scanner.tick(); clock.now += 31
    after = [c for c in scanner.cameras() if c['radio'] == 'MK15 1']
    assert [c['address'] for c in before + after] == ['', '192.168.144.25'] and before[0]['id'] == after[0]['id'], 'the Raw feed must not show it twice'


def test_the_page_is_told_when_an_mk15_uses_the_drone_computers_address(tmp_path):
    scanner, _ = scan(Lab(), tmp_path)
    assert page(scanner)[0]['clash'] is False
    scanner.close()
    net = Lab(); net.macs['192.168.144.20'] = MK15_MAC
    scanner, _ = scan(net, tmp_path / 'b')
    at, d = page(scanner)
    assert at['clash'] is True and next(b for b in d['ground']['behind'] if b['kind'] == 'pi')['reach'] == '192.168.1.50'


def test_an_mk15_that_answers_for_192_168_144_20_is_not_the_drone(tmp_path):
    net = Lab()
    net.switch_off(); net.alive['192.168.144.20'], net.macs['192.168.144.20'], net.ports['192.168.144.20'] = 8.0, MK15_MAC, {2222, 8554, 8090, 8080}
    scanner, _ = scan(net, tmp_path)
    assert [d['kind'] for d in page(scanner)[0]['devices']] == ['mk15', 'router']


# ------------------------------------------------------------------------------------------- the second address
class System:
    """The network settings of a computer, played."""
    WINDOWS = False

    def __init__(self, answers=None, why=''):
        self.answers, self.why, self.calls = answers if answers is not None else {'192.168.144.12': HM30, '192.168.144.20': PI_MAC}, why, []

    def who_has(self, device, ips, wait_s=0.6): return {ip: m for ip, m in self.answers.items() if ip in ips}
    def second_address(self, device, address, on=True): self.calls.append(('+' if on else '-') + address); return self.why


def router(**more):
    return dict(dict(device='wlan0', own_ip='192.168.1.35', kind='router', gateway='192.168.1.1', router='00:1e:a6:01:02:03', known=True, mk15={MK15_MAC}, hint=False), **more)


SECOND = router(own_ip='192.168.144.30', kind='siyi', gateway='')


@pytest.fixture
def way(tmp_path, monkeypatch):
    monkeypatch.setenv('AERIXIS_NETWORK_CHANGES', '1')
    clock = Clock()
    return lambda system: (drone_net.DroneNet(tmp_path, system, clock), clock)


def test_the_address_is_added_once_and_only_where_a_drone_answers(way):
    system = System()
    net, clock = way(system)
    assert net.tend([router(known=False)]) is False and system.calls == [], 'a strange network is left alone'
    assert net.tend([router()]) is True and system.calls == ['+192.168.144.30/24']
    clock.now += 60
    assert net.tend([router(), SECOND]) is False and len(system.calls) == 1
    quiet, clock = way(System(answers={'192.168.144.20': MK15_MAC}))              # only an MK15 answers for its own .20
    quiet.mine = None
    assert quiet.tend([router()]) is False and quiet.system.calls == []


def test_another_ground_station_keeps_its_address(way):
    net, _ = way(System({'192.168.144.12': HM30, '192.168.144.30': 'aa:bb:cc:00:00:01', '192.168.144.31': 'aa:bb:cc:00:00:02'}))
    assert net.tend([router()]) and net.system.calls == ['+192.168.144.32/24']


def test_nothing_changes_while_armed_but_a_lost_address_comes_back(way):
    net, clock = way(System())
    assert net.tend([router()], armed=True) is False and net.system.calls == []
    assert net.tend([router()]) is True
    clock.now += 1                                                                # the Wi-Fi reconnected in flight: the address is gone
    assert net.tend([router()], armed=True) is True and net.system.calls == ['+192.168.144.30/24'] * 2


def test_the_hm30_cable_comes_first(way):
    net, _ = way(System())
    net.tend([router()])
    cable = router(device='eth0', own_ip='192.168.144.40', kind='siyi', gateway='', router='192.168.144.0/24')
    assert net.tend([router(), SECOND, cable]) is True and net.system.calls[-1] == '-192.168.144.30/24' and net.state()['mine'] is None
    assert net.tend([router(), cable]) is False and len(net.system.calls) == 2
    routed, _ = way(System())
    assert routed.tend([router()], routes=[dict(network='192.168.144.0/24', via='192.168.43.1')]) is False and routed.system.calls == []


def test_the_operator_can_switch_it_off_for_a_router_and_on_again(way, tmp_path):
    net, clock = way(System())
    net.tend([router()]); net.switch_off(); clock.now += 60
    assert net.system.calls[-1] == '-192.168.144.30/24' and net.tend([router()]) is False
    again, _ = way(System())                                                      # also after a restart
    assert again.tend([router()]) is False and again.state()['declined'] == dict(device='wlan0', router='00:1e:a6:01:02:03')
    assert again.tend([router(router='00:1e:a6:77:77:77')]) is True and again.state()['declined'] is None
    back, _ = way(System())
    back.tend([router()]); assert back.wanted(back.state()['declined']['router'])['ok']
    back.mine = None
    assert back.tend([router()]) is True and back.state()['declined'] is None and back.system.calls == ['+192.168.144.30/24']


def test_when_every_ground_station_address_is_taken_it_says_so(way):
    net, _ = way(System({**{a: f'aa:bb:cc:00:00:{i:02x}' for i, a in enumerate(drone_net.OWN)}, '192.168.144.12': HM30}))
    assert net.tend([router()]) is False and net.system.calls == [] and net.state()['error'] == drone_net.TAKEN and net.state()['offer']


def test_a_refused_address_becomes_a_button_and_closing_tidies_up(way):
    net, _ = way(System(why='Not authorized'))
    assert net.tend([router()]) is False and net.state()['offer'] == dict(device='wlan0', router='00:1e:a6:01:02:03') and net.state()['error'] == 'Not authorized'
    net.done_by_admin('wlan0', '192.168.144.30', '00:1e:a6:01:02:03')
    assert net.state()['offer'] is None and net.state()['mine']['address'] == '192.168.144.30'
    net.close()
    assert net.system.calls[-1] == '-192.168.144.30/24'


def test_the_tests_and_trial_copies_never_change_the_network(way, monkeypatch):
    monkeypatch.setenv('AERIXIS_NETWORK_CHANGES', '0')
    net, _ = way(System())
    assert net.tend([router()]) is False and net.system.calls == []


def test_the_scanner_brings_the_drone_within_reach_by_itself(tmp_path, monkeypatch):
    monkeypatch.setenv('AERIXIS_NETWORK_CHANGES', '1')
    net, clock = Lab(second=False), Clock()

    class Real(System):
        def second_address(self, device, address, on=True): net.second(on); return super().second_address(device, address, on)
    way = drone_net.DroneNet(tmp_path, Real(), clock)
    scanner = netscan.Scanner(tmp_path, probe=net, clock=clock, wall=clock, way=way)
    scanner.snapshot(); scanner.tick()                                            # one round is enough: found, added, searched
    _, d = page(scanner)
    assert way.system.calls == ['+192.168.144.30/24'] and d['ground']['status'] == 'on' and scanner.snapshot()['way']['mine']['address'] == '192.168.144.30'


# --------------------------------------------------------------------------------------- one drone, two addresses
def test_live_detection_shows_a_drone_once(monkeypatch):
    monkeypatch.setattr(osnet, 'path_rank', lambda ip: 3 if ip.startswith('192.168.144.') else 2)
    both = sorted(a for a in PI['addresses'])
    panel = lambda address, addresses, drone='drone0': dict(address=address, drone_id=drone, addresses=addresses)
    found = [panel('192.168.144.20', both), panel('192.168.1.33', ['192.168.144.21'], 'drone1'), panel('192.168.1.50', both), panel('192.168.1.34', ['192.168.144.21'], 'drone1')]
    assert [p['address'] for p in onboard_discovery.one_each(found)] == ['192.168.1.33', '192.168.1.50', '192.168.1.34']
    assert onboard_discovery.one_each([dict(address='10.0.0.5', drone_id='x', addresses=[])])[0]['address'] == '10.0.0.5'


def test_the_connect_page_names_the_way_and_prefers_the_routers_address(monkeypatch):
    import networks
    wifi = dict(device='wlan0', type='wifi', connection='home', addresses=['192.168.1.35/24', '192.168.144.30/24'], up=True, speed_mbps=None, ssid='Office', gateway='192.168.1.1')
    cable = dict(wifi, device='eth0', type='ethernet', addresses=['192.168.144.30/24', '192.168.1.30/24'], gateway='')
    assert networks.label(wifi) == 'Wi-Fi "Office" with the HM30 on its LAN port' and networks.label(cable).startswith('Drone link: SIYI HM30')
    panels = [dict(address=a, drone_id='drone0', system_id='1', hostname='pi', fc_connected=True, addresses=[]) for a in ('192.168.144.20', '192.168.1.50')]
    monkeypatch.setattr(onboard_discovery, 'discover', lambda fresh=False, hints=(): panels)
    monkeypatch.setattr(networks, 'interfaces', lambda: [wifi])
    found = networks.find_drones()
    assert [(d['address'], d['also'], d['siyi'], d['routed']) for d in found] == [('192.168.1.50', ['192.168.144.20'], False, True)]
