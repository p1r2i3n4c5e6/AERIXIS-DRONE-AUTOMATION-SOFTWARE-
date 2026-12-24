"""Four drones on four separate links at once (2026-12-23): one on UDP (HM30 LAN), three on serial cables (MK15
upgrade ports, here pseudo-terminals). Every drone is a real RadioRelay with its own token behind real MAVLink."""
import json
import os
import pty
import select
import shutil
import socket
import sys
import tempfile
import threading
import time
import tty
import types
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest
from pymavlink.dialects.v20 import common as mavlink

import extra_links
from fleet import Fleet
from mavlink_bridge import MavlinkBridge
from radio_rpc import MESSAGE_TYPE, RadioRelay

HOST = '127.0.0.2'      # "a drone on the network": loopback, but not the simulation's 127.0.0.1


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def wait_for(fn, timeout=6.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if fn():
            return True
        time.sleep(0.02)
    return bool(fn())


class Drone:
    def __init__(self, n, sysid=None, udp=None, noise=False):
        self.id, self.sys, self.token = f'drone{n}', sysid or n + 1, chr(97 + n) * 48
        self.commands, self.others, self.running, self.answering, self.noise = [], 0, True, True, noise
        drone = self

        class Manager(BaseHTTPRequestHandler):
            def log_message(self, *a): pass
            def do_GET(self):
                body = json.dumps(dict(drone_id=drone.id, active=False)).encode()
                self.send_response(200); self.send_header('Content-Length', str(len(body))); self.end_headers()
                self.wfile.write(body)
        self.http = ThreadingHTTPServer(('127.0.0.1', 0), Manager)
        threading.Thread(target=self.http.serve_forever, daemon=True).start()
        self.mav = mavlink.MAVLink(None, srcSystem=self.sys, srcComponent=190); self.mav.robust_parsing = True
        self.lock = threading.Lock()
        if udp is None:
            self.fd, slave = pty.openpty(); tty.setraw(self.fd); tty.setraw(slave)
            # A name of its own: the bare /dev/pts/N of an unplugged cable may already belong to another test process.
            self.port = os.path.join(tempfile.mkdtemp(prefix='aerixis-radio-'), 'radio'); os.symlink(os.ttyname(slave), self.port)
            self.slave = slave; self.sock = None
        else:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.sock.bind((HOST, 0))
            self.port, self.peer, self.fd = self.sock.getsockname()[1], ('127.0.0.1', udp), None
        self.relay = RadioRelay(self.id, self.token.encode(), self.reply, f'http://127.0.0.1:{self.http.server_port}')
        self.thread = threading.Thread(target=self.loop, daemon=True); self.thread.start()

    def write(self, msg):
        with self.lock:
            data = msg.pack(self.mav); self.mav.seq = (self.mav.seq + 0) % 256
            try:
                if self.sock: self.sock.sendto(data, self.peer)
                elif self.fd is not None: os.write(self.fd, (b'\xfd\x00junk' if self.noise else b'') + data)
            except OSError: pass

    def reply(self, frame):
        self.write(self.mav.v2_extension_encode(0, 255, 190, MESSAGE_TYPE, list(frame) + [0] * (249 - len(frame))))

    def loop(self):
        beat = 0.0
        while self.running:
            if time.monotonic() - beat > 0.25:
                beat = time.monotonic(); self.write(self.mav.heartbeat_encode(2, 12, 0, 0, 4))
            try:
                source = self.sock or self.fd
                if not select.select([source], [], [], 0.02)[0]: continue
                if self.sock: data, self.peer = self.sock.recvfrom(65535)
                else: data = os.read(self.fd, 4096)
            except (OSError, ValueError, TypeError):
                time.sleep(0.02); continue
            for m in self.mav.parse_buffer(data) or []:
                if m.get_type() == 'HEARTBEAT': continue
                if getattr(m, 'target_system', self.sys) not in (0, self.sys): self.others += 1; continue
                if m.get_type() == 'COMMAND_LONG': self.commands.append(m.command)
                if m.get_type() == 'V2_EXTENSION' and m.message_type == MESSAGE_TYPE and self.answering:
                    self.relay.receive(bytes(m.payload))

    def profile(self):
        return dict(drone_id=self.id, system_id=self.sys, token=self.token, transport='mavlink')

    def unplug(self):
        fd, self.fd = self.fd, None
        shutil.rmtree(os.path.dirname(self.port), ignore_errors=True); os.close(self.slave); os.close(fd)

    def close(self):
        self.running = False; self.thread.join(1); self.relay.close(); self.http.shutdown(); self.http.server_close()
        if self.sock: self.sock.close()
        elif self.fd is not None: self.unplug()


@pytest.fixture
def rig(tmp_path):
    listen = free_port()
    bridge = MavlinkBridge('127.0.0.1', free_port(), '127.0.0.1', listen, 47, 8, 488, diagnostics_port=0)
    made = []
    def drone(*a, **k): made.append(Drone(*a, **k)); return made[-1]
    links = bridge.start_extra_links(tmp_path / 'extra_links.json')
    bridge.set_mode('real')
    yield types.SimpleNamespace(bridge=bridge, links=links, drone=drone, listen=listen, path=tmp_path)
    bridge.close()
    for d in made: d.close()


def four(rig):
    hm30 = rig.drone(0, udp=rig.listen)
    rig.bridge.connect(dict(type='udp', host=HOST, port=hm30.port, listen_port=rig.listen))
    mk15 = [rig.drone(n) for n in (1, 2, 3)]
    for d in mk15: rig.links.add(dict(type='serial', port=d.port, baud=230400, label=f'MK15 {d.id}'))
    drones = [hm30, *mk15]
    assert wait_for(lambda: {1, 2, 3, 4} <= set(rig.bridge.routes)), rig.bridge.routes
    return drones


def ask(rig, drone):
    t = time.monotonic()
    data = rig.bridge.fleet_radio.request(drone.profile(), '/api/status?lite=1', timeout=9)
    assert data['drone_id'] == drone.id
    return time.monotonic() - t


def test_four_drones_answer_on_their_own_links(rig):
    drones = four(rig)
    for d in drones: ask(rig, d)
    state = rig.bridge.state_snapshot()
    assert [state['systems'][str(n)]['link'] for n in (1, 2, 3, 4)] == ['main link', 'MK15 drone1', 'MK15 drone2', 'MK15 drone3']
    assert [l['systems'] for l in state['links']] == [[2], [3], [4]] and all(l['alive'] for l in state['links'])
    assert state['link_conflicts'] == {} and state['connected']
    assert all(state['systems'][str(n)]['reply_ms'] is not None for n in (1, 2, 3, 4))
    # A command reaches its own drone and is not even sent to the others.
    for d in drones: d.others = 0
    rig.bridge.emergency([3], 'LAND')
    assert wait_for(lambda: drones[2].commands)
    assert drones[2].commands[0] == 21 and not any(d.commands or d.others for d in drones if d is not drones[2])


def test_a_silent_drone_does_not_delay_the_others(rig):
    drones = four(rig)
    drones[1].answering = False
    slow = threading.Thread(target=lambda: pytest.raises(ValueError, rig.bridge.fleet_radio.request, drones[1].profile(), '/api/status', None, 9))
    slow.start(); time.sleep(0.2)
    times = [ask(rig, d) for d in (drones[0], drones[2], drones[3]) for _ in range(3)]
    assert slow.is_alive(), 'the silent drone was meant to be waiting still'
    assert max(times) < 1.0, times
    slow.join()


def test_fleet_polls_every_drone_while_one_is_silent(rig):
    drones = four(rig)
    drones[3].answering = False
    fleet = Fleet(rig.path / 'fleet.json', rig.bridge.fleet_radio)
    try:
        for d in drones: fleet.configure(d.profile())
        def fresh(): return {r['drone_id'] for r in fleet.snapshot()['drones'] if r['fresh']}
        assert wait_for(lambda: fresh() == {'drone0', 'drone1', 'drone2'})
        worst, end = 0, time.monotonic() + 6
        while time.monotonic() < end:
            worst = max([worst, *(r['age_s'] for r in fleet.snapshot()['drones'] if r['drone_id'] != 'drone3')]); time.sleep(0.05)
        assert worst < 4.0, f'status got {worst:.1f} s old behind a silent drone'
    finally:
        fleet.close()


def test_unplugged_cable_leaves_the_others_working(rig):
    drones = four(rig)
    drones[1].unplug()
    assert wait_for(lambda: not rig.bridge.state_snapshot()['links'][0]['open'])
    for d in (drones[0], drones[2], drones[3]): assert ask(rig, d) < 1.0


def test_emergency_works_with_the_main_link_closed(rig):
    rig.bridge.disconnect()
    with pytest.raises(ValueError, match='closed'): rig.bridge.emergency([2], 'RTL')
    d = rig.drone(1); rig.links.add(dict(port=d.port))
    assert wait_for(lambda: 2 in rig.bridge.routes)
    rig.bridge.emergency([2], 'RTL')
    assert wait_for(lambda: 20 in d.commands) and ask(rig, d) < 1.0


def test_same_system_id_twice_is_reported_and_never_commanded(rig):
    a, b = rig.drone(1, sysid=2), rig.drone(2, sysid=2)
    rig.links.add(dict(port=a.port, label='A'))
    assert wait_for(lambda: 2 in rig.bridge.routes)
    rig.links.add(dict(port=b.port, label='B'))
    assert wait_for(lambda: rig.bridge.state_snapshot()['link_conflicts'] == {'2': ['A', 'B']})
    a.unplug(); time.sleep(3.5)          # A is gone: commands for system 2 must not move over to B
    b.commands.clear(); b.others = 0
    rig.bridge.emergency([2], 'RTL'); time.sleep(0.6)
    assert not b.commands and rig.bridge.routes[2][0].label == 'A'
    rig.links.remove(rig.bridge.routes[2][0].id)    # the operator decides
    assert wait_for(lambda: 2 in rig.bridge.routes and rig.bridge.routes[2][0].label == 'B')


def test_drone_moved_to_another_cable_is_followed(rig):
    a, b = rig.drone(1, sysid=2), None
    rig.links.add(dict(port=a.port, label='A'))
    assert wait_for(lambda: 2 in rig.bridge.routes)
    a.running = False; a.thread.join(); time.sleep(3.1)
    b = rig.drone(1, sysid=2); rig.links.add(dict(port=b.port, label='B'))
    assert wait_for(lambda: rig.bridge.routes[2][0].label == 'B') and not rig.bridge.link_conflicts
    assert ask(rig, b) < 1.0


def test_damaged_bytes_and_udp_extra_link(rig):
    noisy, wifi = rig.drone(1, noise=True), rig.drone(2, udp=free_port())
    rig.links.add(dict(port=noisy.port)); rig.links.add(dict(type='udp', host=HOST, port=wifi.port))
    assert wait_for(lambda: {2, 3} <= set(rig.bridge.routes))
    assert ask(rig, noisy) < 1.5 and ask(rig, wifi) < 1.0
    assert rig.bridge.state_snapshot()['links'][0]['damaged'] > 0


def test_saved_reopened_and_closed_in_simulation(rig):
    a = rig.drone(1); rig.links.add(dict(port=a.port, label='MK15 no. 2'))
    assert wait_for(lambda: rig.links.open_links())
    rig.bridge.set_mode('sim')
    assert not rig.links.open_links() and rig.bridge.state_snapshot()['links'][0]['error'].startswith('closed')
    with pytest.raises(ValueError, match='Field'): rig.links.add(dict(port='/dev/x'))
    saved = json.loads((rig.path / 'extra_links.json').read_text())
    assert saved[0]['label'] == 'MK15 no. 2' and saved[0]['baud'] == 230400
    rig.bridge.set_mode('real')
    assert wait_for(lambda: rig.links.open_links())


def test_link_closed_while_its_port_is_opening_hands_the_port_back(rig, monkeypatch):
    """Remove / Simulation mode in the moment the reader thread is inside open(): nothing may stay open."""
    entered, go, made = threading.Event(), threading.Event(), []

    class SlowPort:
        closed = False
        def close(self): self.closed = True

    def slow_open(link):
        entered.set(); go.wait(3); made.append(SlowPort()); return made[-1]
    monkeypatch.setattr(extra_links.ExtraLink, '_open', slow_open)
    rig.links.add(dict(port='/dev/not-there', label='slow')); link = next(iter(rig.links.links.values()))
    assert entered.wait(2)
    closer = threading.Thread(target=link.close); closer.start()
    assert wait_for(lambda: not link.running); go.set(); closer.join(3)
    assert wait_for(lambda: made and made[0].closed) and link.conn is None


def test_refusals(rig):
    a = rig.drone(1); rig.links.add(dict(port=a.port))
    for bad, text in ((dict(port=a.port), 'already'), (dict(port=''), 'USB port'), (dict(port='/dev/x', baud=1234), 'Baud'),
                      (dict(type='udp', host='127.0.0.1'), 'simulation'), (dict(type='udp', host='a b'), 'IP address'), (dict(type='x'), 'serial or udp')):
        with pytest.raises(ValueError, match=text): rig.links.add(bad)
    with pytest.raises(ValueError, match='already used'): rig.bridge.connect(dict(type='serial', port=a.port))
    (rig.path / 'bad.json').write_text('[1, {"type": "x"}, null]')
    assert extra_links.ExtraLinks(rig.bridge, rig.path / 'bad.json', None).configs == {}
