"""AERIXIS ground station - web server and API (backend).

Serves the two GUIs (frontend/) and the API they call. The link to the drones lives in as2_link/
(MAVLink radio, onboard API over the radio); planning, missions, the Copilot and the simulator
control are the other modules of this folder.
"""
import argparse
import os
import signal
import sys
from pathlib import Path

# Folders of the ground station (2026-11-13): backend/ (this server) and as2_link/ (drone link).
ROOT = Path(__file__).resolve().parents[1]
for _part in ('backend', 'as2_link'):
    if str(ROOT / _part) not in sys.path:
        sys.path.insert(0, str(ROOT / _part))

from fleet import Fleet
import planner_bridge
import studio_plan
import tree_shell
from tree_store import TreeStore
import onboard_discovery
from pairing_discovery import Discovery
from sim_control import SimControl
from field_camera import FieldCamera
import networks
from mission_archive import MissionArchive
from llm_planner import LocalPlanner
import llm_planner
import components
from mission_store import MissionStore
from radio_rpc import RadioClient, MESSAGE_TYPE as FLEET_MESSAGE_TYPE
from gatekeeper import Refused, security_headers
from lan_door import Server
from services import Reply, Services, open_folder
from mesh_relay import MeshRelay, DEFAULT_PORT as MESH_RELAY_PORT
import glob
import json
from concurrent.futures import ThreadPoolExecutor
import re
import math
import os
import sys
import select
import socket
import subprocess
import threading
import time
import traceback
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler
from pathlib import Path

# Packaged GCS (2026-11-12): pymavlink (MAVLink v2 subset) and pyserial bundled in AERIXIS_PYLIB.
# Appended, never via PYTHONPATH: the simulated drones started from here need the FULL pymavlink of
# the system and inherited the subset through PYTHONPATH ("pymavlink is missing" in their gateway).
if os.environ.get('AERIXIS_PYLIB'):
    sys.path.append(os.environ.pop('AERIXIS_PYLIB'))

from mavlink_bridge import MavlinkBridge, list_available_ports, HAS_SERIAL, HOME_LATITUDE, HOME_LONGITUDE, HOME_ALTITUDE

# Web pages: frontend/gui1 (menu on the left), frontend/gui2 (tabs on top), frontend/shared (the
# pages, styles and icons both use). URLs: / and /gui1/ -> GUI 1; /gui2/ (and the old /next.html) -> GUI 2.
FRONTEND = ROOT / 'frontend'
GUI_PAGES = {'': 'gui1/index.html', 'index.html': 'gui1/index.html', 'gui1': 'gui1/index.html', 'gui1/': 'gui1/index.html',
             'gui2': 'gui2/index.html', 'gui2/': 'gui2/index.html', 'next.html': 'gui2/index.html',
             'gui2/layout.css': 'gui2/layout.css'}
VERSION = (ROOT / 'VERSION').read_text(encoding='utf-8').strip() if (ROOT / 'VERSION').is_file() else '0.0.0'


sim = SimControl()   # PX4 SITL rescue arena (Simulation mode, this laptop only)
archive = MissionArchive()   # mission_records/{Simulation,Real_Hardware}/Mission_N (mission time + logs)
planner_ai = LocalPlanner()  # offline chat mission planner (llama.cpp on this laptop's GPU)
field_camera = FieldCamera()  # drone camera window over an IP radio link (Field mode, this laptop only)
# Drone-to-drone mesh relay over an IP radio link such as HM30 (2026-12-05): forwards the drones' signed
# swarm frames between drones that list this GCS as a mesh peer. Off with AERIXIS_MESH_RELAY=0.
mesh_relay = MeshRelay(port=int(os.environ.get('AERIXIS_MESH_RELAY_PORT', MESH_RELAY_PORT)),
                       fixed=[a for a in os.environ.get('AERIXIS_MESH_RELAY_PEERS', '').split(',') if a.strip()])
if os.environ.get('AERIXIS_MESH_RELAY', '1') != '0':
    mesh_relay.start()
pairing = None                # Nearby drones: automatic discovery + pairing (pairing_discovery.Discovery, set in main)


def start_sim_auto_stop(fleet, period_s=2.0):
    """Simulation only: stop PX4 SITL + Gazebo once every mission has ended and every drone is
    landed and disarmed (SimControl.auto_stop_tick). Runs without any browser open."""
    def loop():
        while True:
            time.sleep(period_s)
            sim_mode = Path(fleet.path).name == 'fleet_sim.json'
            for name, check in (('mission archive', lambda: archive.tick(fleet.snapshot()['drones'], sim_mode)),
                                ('sim auto-stop', lambda: sim.auto_stop_tick(fleet.snapshot()['drones'] if sim_mode else [], sim_mode))):
                try:
                    check()
                except Exception as exc:   # never let the watcher die silently
                    print(f'{name} check failed: {exc!r}', flush=True)
    threading.Thread(target=loop, name='sim-auto-stop', daemon=True).start()
FLEET_CONFIG = str(components.CONFIG_DIR / 'fleet.json')


LAST_FIELD_LINK = components.CONFIG_DIR / 'last_field_link.json'


def save_field_link(config):
    keep = {k: config[k] for k in ('type', 'host', 'port', 'listen_port', 'baud') if k in config}
    try:
        LAST_FIELD_LINK.write_text(json.dumps(keep))
    except OSError:
        pass


def reopen_field_link(bridge):
    """After a GCS restart the link used to stay closed until someone pressed Open link (2026-11-20): reopen
    the last field link that worked. Errors (radio unplugged ...) only leave it closed, as before."""
    try:
        config = json.loads(LAST_FIELD_LINK.read_text())
    except (OSError, ValueError):
        return None
    try:
        bridge.set_mode('real')
        bridge.connect(config)
        return config
    except Exception as exc:
        print(f'Last field link not reopened ({exc}); press Open link on the Connect page.')
        return None


def chosen_drones(request, fleet):
    """The drones a request is for. No list means every drone; an empty list is a mistake, it meant every drone too (2026-12-24)."""
    wanted = request.get('drone_ids')
    wanted = list(fleet.profiles) if wanted is None or wanted == 'all' else wanted
    if not isinstance(wanted, list) or not wanted:
        raise ValueError('Choose at least one drone')
    return list(dict.fromkeys(map(str, wanted)))


def connect_found(bridge, fleet, entry, label=None):
    """Connect one drone from Nearby drones: aircraft list entry (ID, system ID, token from its offer) and, when
    it was found on an IP network, its MAVLink address on that link (or the link itself when none is open)."""
    if fleet is None:
        raise ValueError('Fleet service is unavailable')
    host, port = entry.get('host'), int(entry.get('gateway_port') or 14550)
    opened = None
    if host and entry.get('via') == 'udp':
        if entry['system_id'] in bridge.routes:
            pass                                   # already heard on one of the links
        elif bridge.extra is not None and getattr(bridge, 'mode', None) == 'real' and bridge.state_snapshot()['connected']:
            # Its own saved link, so it is still there after a GCS restart (2026-12-23).
            try:
                bridge.extra.add(dict(type='udp', host=host, port=port, label=entry['drone_id']))
            except ValueError:
                bridge.add_udp_peer(entry['system_id'], host, port)
        elif bridge.conn_type == 'udp' and bridge.socket is not None and bridge.state_snapshot()['connected']:
            bridge.add_udp_peer(entry['system_id'], host, port)
        elif bridge.conn_type == 'udp':
            listen = (bridge.state.get('connection') or {}).get('listen_port') or 14551
            config = dict(type='udp', host=host, port=port, listen_port=listen)
            bridge.connect(config)
            bridge.add_udp_peer(entry['system_id'], host, port)
            if getattr(bridge, 'mode', None) == 'real':
                save_field_link(config)
            opened = f'{host}:{port}'
    fleet.configure(dict(drone_id=entry['drone_id'], label=str(label or entry['drone_id'])[:60], transport='mavlink',
                         system_id=entry['system_id'], token=entry['token']))
    return {'ok': True, 'drone_id': entry['drone_id'], 'system_id': entry['system_id'], 'link_opened': opened}


def make_handler(bridge, fleet=None, missions=None, trees=None, office=None):
    missions = missions or MissionStore(components.CONFIG_DIR / 'missions')
    trees = trees or TreeStore(components.CONFIG_DIR / 'trees')   # BT Studio trees (2026-12-03)
    # Accounts, security, network scan, hardware profile, updates, help desk (2026-12-24, services.py).
    office = office or Services(components.CONFIG_DIR, bridge, fleet, pairing, VERSION, list_available_ports)

    class Handler(BaseHTTPRequestHandler):
        server_version, sys_version = 'AERIXIS', ''
        timeout = 60                  # a silent connection must not hold a thread for ever
        note = None                   # the command of this request for the activity list (Services.note)

        def log_message(self, fmt, *args):
            pass  # suppress clutter in terminal

        def _json(self, value, status=200, headers=()):
            note, self.note = self.note, None
            if note:
                failed = isinstance(value, dict) and (value.get('error') or ('not accepted' if value.get('ok') is False else ''))
                office.noted(note, str(failed or ('' if status < 400 else status)))
            self._send(json.dumps(value).encode('utf-8'), 'application/json', status, headers)

        def _send(self, body, kind, status=200, headers=(), page=False, cache='no-store'):
            self.send_response(status)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', cache)
            for name, value in [*security_headers(page).items(), *headers]:
                self.send_header(name, value)
            self.end_headers()
            self.wfile.write(body)

        def _reply(self, answer):
            if not isinstance(answer, Reply):
                self._json(answer)
            elif answer.data is not None:
                self._send(answer.data, answer.kind, answer.status, answer.headers)
            else:
                self._json(answer.value, answer.status, answer.headers)

        def do_GET(self):
            try:
                who = office.admit(self)
                answer = office.get(self, who)
            except Refused as exc:
                self._json({'error': str(exc), 'code': exc.code}, exc.status)
                return
            except (ValueError, OSError, RuntimeError) as exc:
                self._json({'error': str(exc)}, 400)
                return
            except Exception as exc:                          # say so on the page instead of hanging up on it
                traceback.print_exc()
                self._json({'error': f'This went wrong inside the ground station ({type(exc).__name__}). Its log has the details.'}, 500)
                return
            if answer is not None:
                self._reply(answer)
                return
            if self.path == '/api/pairing':
                self._json(pairing.snapshot() if pairing else {'drones': [], 'targets': [], 'enabled': False})
                return
            if self.path == '/api/fleet':
                self._json(fleet.snapshot() if fleet else {'drones': []})
                return
            if self.path == '/api/positions':
                self._json(bridge.positions())
                return
            if self.path == '/api/mesh_relay':
                self._json(mesh_relay.status())
                return
            if self.path.startswith('/api/raw/stream'):
                # Raw feed: every drone camera in one stream, straight from the cameras (raw_video.py).
                from urllib.parse import urlparse, parse_qs
                office.raw.serve(self, (parse_qs(urlparse(self.path).query).get('camera') or [''])[0])
                return
            if self.path == '/api/state':
                state = bridge.state_snapshot()
                state['camera_window'] = field_camera.status()
                self._json(state)
                return
            if self.path.startswith('/api/drones/find'):
                # Find drones on every network of this laptop (no typing an IP), HM30 cable first.
                with bridge.state_lock:
                    link = dict(bridge.state.get('connection') or {})
                hint = str(link.get('target') or '').split(':')[0]
                self._json({'drones': networks.find_drones(fresh='cached' not in self.path, hints=[hint, '192.168.144.20'])})
                return
            if self.path == '/api/networks':
                # Laptop networks with plain names + drone-side devices (Connect page, 2026-11-20).
                with bridge.state_lock:
                    link = dict(bridge.state.get('connection') or {})
                self._json(networks.snapshot(link))
                return
            if self.path == '/api/ports':
                ports = list_available_ports()
                self._json({
                    'serial_ports': ports,
                    'current_connection': bridge.state['connection'],
                    'has_serial': HAS_SERIAL
                })
                return
            if self.path == '/api/missions':
                self._json(missions.catalog())
                return
            if self.path == '/api/trees':
                self._json(trees.catalog())
                return
            if self.path.startswith('/api/onboard/discover'):
                # Onboard panels (port 8090) on this computer's networks, for "Onboard calibration".
                from urllib.parse import urlparse, parse_qs
                query = parse_qs(urlparse(self.path).query)
                hints = [h for h in (query.get('hint') or [''])[0].split(',') if h]
                self._json({'panels': onboard_discovery.one_each(onboard_discovery.discover(fresh='fresh' in query, hints=hints))})
                return
            if self.path == '/api/features':
                # Optional parts (2026-11-12): installed / switched on (components.py).
                self._json(components.status(sim, llm_planner))
                return
            if self.path.startswith('/api/sim/'):
                # Simulation control: this laptop only (the GCS also listens on Wi-Fi for phones).
                if self.client_address[0] not in ('127.0.0.1', '::1'):
                    self._json({'error': 'Simulation control is available on the GCS computer only'}, 403)
                    return
                parts = components.status(sim, llm_planner)
                if self.path == '/api/sim/status':
                    st = sim.status()
                    # Only the engines whose component is installed and switched on.
                    st['engines'] = dict(sih=parts['components']['sim_light']['active'], gazebo=parts['components']['sim_3d']['active'])
                    st['available'] = parts['simulation']
                    self._json(st)
                    return
                if not parts['simulation']:
                    self._json({'error': 'No simulator is installed or switched on (Settings -> Components).'}, 404)
                    return
                if self.path == '/api/sim/arena':
                    self._json({'arena': sim.arena()})
                    return
            if self.path == '/api/llm/status':
                active = components.active('copilot', sim, llm_planner)
                self._json(dict(planner_ai.status(), active=active, **({} if active else {'installed': False})))
                return
            if self.path == '/api/archive':
                # Mission time (running mission) and the saved missions.
                self._json({'current': archive.status(), 'history': archive.history()})
                return
            if self.path == '/api/plan/status':
                # Report planner availability so the UI can disable the KML
                # workflow honestly instead of failing at upload time.
                ok, reason = planner_bridge.available()
                self._json({'available': ok, 'reason': reason})
                return

            # Generic static file serving
            rel_path = self.path.split('?')[0].lstrip('/')
            if rel_path in GUI_PAGES:
                base, rel_path = FRONTEND, GUI_PAGES[rel_path]
            else:
                base = FRONTEND / 'shared'
            fpath = (base / rel_path).resolve()
            if fpath.is_file() and base.resolve() in fpath.parents:
                mimes = {
                    '.html': 'text/html; charset=utf-8',
                    '.css': 'text/css; charset=utf-8',
                    '.js': 'application/javascript; charset=utf-8',
                    '.json': 'application/json; charset=utf-8',
                    '.png': 'image/png',
                    '.svg': 'image/svg+xml',
                    '.webp': 'image/webp',
                    '.ico': 'image/x-icon',
                    '.woff2': 'font/woff2',
                    '.woff': 'font/woff',
                }
                ctype = mimes.get(fpath.suffix.lower(), 'application/octet-stream')
                page = fpath.suffix.lower() == '.html'
                self._send(fpath.read_bytes(), ctype, page=page, cache='no-cache')
                return

            self._json({'error': 'Not found'}, 404)

        def do_POST(self):
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 <= length <= 1_100_000:
                    raise ValueError('Request too large')
                request = json.loads(self.rfile.read(length) or b'{}')
                if not isinstance(request, dict):
                    raise ValueError('Expected a JSON object')
                who = office.admit(self, request)              # who is asking, and may they (gatekeeper.py)
                self.note = office.note(self, who, request)
                answer = office.post(self, who, request)
                if answer is not None:
                    self._reply(answer)
                    return

                if self.path == '/api/camera/window':
                    # Field camera window (2026-11-19): it starts a program on THIS laptop, so loopback + GCS header
                    # only (the GCS also listens on the drone network for the Pi's boot clock).
                    if self.headers.get('X-AS2-GCS') != '1' or self.client_address[0] not in ('127.0.0.1', '::1'):
                        self._json({'error': 'The camera window opens on the GCS computer only'}, 403)
                        return
                    result = field_camera.close() if request.get('action') == 'close' else field_camera.open(request.get('url'))
                    self._json({'ok': True, 'result': result, **field_camera.status()})
                    return
                if self.path.startswith('/api/sim/'):
                    if self.client_address[0] not in ('127.0.0.1', '::1'):
                        self._json({'error': 'Simulation control is available on the GCS computer only'}, 403)
                        return
                    engine = request.get('engine') or 'gazebo'
                    parts = components.status(sim, llm_planner)['components']
                    if not (parts['sim_light']['active'] or parts['sim_3d']['active']):
                        raise ValueError('No simulator is installed or switched on (Settings -> Components).')
                    if self.path == '/api/sim/start' and not parts['sim_light' if engine == 'sih' else 'sim_3d']['active']:
                        raise ValueError(components.refusal('sim_light' if engine == 'sih' else 'sim_3d'))
                    if self.path == '/api/sim/gui' or (self.path == '/api/sim/start' and engine == 'gazebo'):
                        planner_ai.release_gpu()     # Gazebo first; the chat model reloads on demand (SIH needs no GPU)
                    if self.path == '/api/sim/start':
                        sim.start(request.get('drones', 1), request.get('home') or [], request.get('show3d', True),
                                  request.get('cameras', True), engine=engine,
                                  people=request.get('people'))
                        self._json({'ok': True})
                    elif self.path == '/api/sim/stop':
                        sim.stop(); self._json({'ok': True})
                    elif self.path == '/api/sim/cameras':
                        self._json({'ok': True, 'result': sim.cameras()})
                    elif self.path == '/api/sim/add':
                        if Path(fleet.path).name != 'fleet_sim.json':
                            raise ValueError('Switch to Simulation mode first')
                        if any((st.get('data') or {}).get('active') for st in fleet.states.values()):
                            raise ValueError('A drone is flying a mission: add drones on the ground only')
                        self._json({'ok': True, 'drones': sim.add()})
                    elif self.path == '/api/sim/gui':
                        sim.gui(); self._json({'ok': True})
                    elif self.path == '/api/sim/auto_stop':
                        # Stop PX4 SITL + Gazebo once all missions ended and all drones are down.
                        if 'enabled' in request:
                            sim.set_auto_stop(bool(request['enabled']))
                        if request.get('keep_running'):
                            sim.keep_running()
                        self._json({'ok': True, 'auto_stop': sim.auto_status()})
                    elif self.path == '/api/sim/pair':
                        # Add the simulated drones to the SIMULATION aircraft list only (never the field list).
                        if Path(fleet.path).name != 'fleet_sim.json':
                            raise ValueError('Switch to Simulation mode first (simulation aircraft list)')
                        added = []
                        for drone_id, system_id, token in sim.pairing():
                            fleet.configure({'drone_id': drone_id, 'label': f'Sim {system_id}', 'transport': 'mavlink',
                                             'system_id': system_id, 'token': token})
                            added.append(drone_id)
                        if not added:
                            raise ValueError('No simulated drones found: start the simulation first')
                        # Drop simulated drones from an earlier, larger run (simulation list only).
                        removed = []
                        for drone_id in [k for k in list(fleet.profiles) if k not in added]:
                            try:
                                fleet.remove(drone_id); removed.append(drone_id)
                            except ValueError:
                                pass        # executing: leave it
                        self._json({'ok': True, 'added': added, 'removed': removed})
                    else:
                        self._json({'error': 'Not found'}, 404)
                    return
                if self.path == '/api/components':
                    # Settings -> Components: switch an installed part on or off (this laptop only).
                    if self.headers.get('X-AS2-GCS') != '1' or self.client_address[0] not in ('127.0.0.1', '::1'):
                        raise ValueError('Components are changed on the GCS computer only')
                    name = str(request.get('name') or '')
                    components.set_enabled(name, bool(request.get('enabled')))
                    if name == 'copilot' and not request.get('enabled'):
                        planner_ai.stop()        # free the GPU / memory at once
                    if name.startswith('sim_') and not components.status(sim, llm_planner)['simulation']:
                        sim.stop('simulation switched off')
                    self._json(components.status(sim, llm_planner, max_age_s=0))
                    return
                if self.path == '/api/fleet/use':
                    # Simulation and Field keep separate aircraft lists. Only this laptop may switch
                    # to the simulation list: a phone browser left in Simulation mode must never hide
                    # the real aircraft during field operation.
                    mode = request.get('mode')
                    if mode not in ('sim', 'real'):
                        raise ValueError('mode must be sim or real')
                    if mode == 'sim' and not components.status(sim, llm_planner)['simulation']:
                        raise ValueError('No simulator is installed or switched on (Settings -> Components).')
                    if mode == 'sim' and self.client_address[0] not in ('127.0.0.1', '::1'):
                        self._json({'ok': False, 'changed': False, 'list': Path(fleet.path).name, 'note': 'simulation list on the GCS computer only'})
                        return
                    base = Path(FLEET_CONFIG).parent
                    result = fleet.use(base / ('fleet_sim.json' if mode == 'sim' else Path(FLEET_CONFIG).name))
                    result['link_closed'] = bridge.set_mode(mode)
                    if result.get('note'):
                        bridge._append_log('ERROR', result['note'])
                    self._json(result)
                    return
                if self.path.startswith('/api/pairing/'):
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    if pairing is None:
                        raise ValueError('Drone discovery is unavailable')
                    if self.path == '/api/pairing/targets':
                        self._json(pairing.set_targets(request.get('targets') or [], request.get('enabled')))
                    elif self.path == '/api/pairing/discover':
                        self._json({'ok': True, 'sent': pairing.discover_now()})
                    elif self.path == '/api/pairing/pin':
                        self._json(pairing.pair_pin(request.get('pin')))
                    elif self.path == '/api/pairing/connect':
                        self._json(connect_found(bridge, fleet, pairing.offer(request.get('key')), request.get('label')))
                    else:
                        self._json({'error': 'Not found'}, 404)
                    return
                if self.path == '/api/fleet/remove':
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    if fleet is None:
                        raise ValueError('Fleet service is unavailable')
                    self._json(fleet.remove(str(request.get('drone_id', ''))))
                    return
                if self.path in ('/api/fleet/profile', '/api/fleet/command'):
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    if fleet is None:
                        raise ValueError('Fleet service is unavailable')
                    if self.path.endswith('/command') and request.get('action') == 'start' and bridge.safety_safe:
                        raise ValueError('Safety switch is SAFE: switch it to READY in the menu before Start')
                    if self.path.endswith('/command'):
                        archive.note_stage(request)          # kept for the mission archive
                        request.pop('gcs_label', None)       # GCS-only: never sent to the drone
                    result = fleet.configure(request) if self.path.endswith('/profile') else fleet.command(request)
                    if self.path.endswith('/profile') and pairing is not None and request.get('transport') == 'mavlink':
                        # Added by hand with its token: that drone now stores this GCS and is found by itself next time.
                        result['pairing_sent'] = pairing.pair_token(request.get('token'))
                    self._json(result)
                    return
                if self.path in ('/api/llm/start', '/api/llm/chat'):
                    # Offline AI planner: fills the Plan form; it never makes trees or commands drones.
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    if not components.active('copilot', sim, llm_planner):
                        raise ValueError(components.refusal('copilot'))
                    if self.path.endswith('/start'):
                        planner_ai.ensure_running()
                        self._json({'ok': True, **planner_ai.status()})
                    else:
                        messages = request.get('messages')
                        if not isinstance(messages, list) or not messages:
                            raise ValueError('Nothing to answer')
                        self._json(planner_ai.chat(messages, request.get('context') or {}))
                    return
                if self.path == '/api/archive/open':
                    # Open a saved mission folder in the file manager (this computer only).
                    if self.client_address[0] not in ('127.0.0.1', '::1'):
                        raise ValueError('Opening folders is available on the GCS computer only')
                    folder = Path(str(request.get('folder') or archive.root)).resolve()
                    if folder != archive.root.resolve() and archive.root.resolve() not in folder.parents:
                        raise ValueError('Not a mission archive folder')
                    folder.mkdir(parents=True, exist_ok=True)
                    open_folder(folder)
                    self._json({'ok': True, 'folder': str(folder)})
                    return
                if self.path in ('/api/missions/save', '/api/missions/delete', '/api/missions/describe'):
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    action = self.path.rsplit('/', 1)[1]
                    self._json(getattr(missions, action)(request))
                    return
                if self.path == '/api/avoidance':
                    # AI avoidance for the whole fleet (or the listed drones), each over its signed link.
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    if fleet is None:
                        raise ValueError('Fleet service is unavailable')
                    enabled = request.get('enabled')
                    if not isinstance(enabled, bool):
                        raise ValueError('enabled must be true or false')
                    wanted = chosen_drones(request, fleet)
                    results = {}
                    for drone_id in wanted:
                        try:
                            fleet.command(dict(drone_id=drone_id, action='avoidance', enabled=enabled))
                            results[drone_id] = 'ok'
                        except (ValueError, OSError, RuntimeError) as exc:
                            results[drone_id] = str(exc)
                    with bridge.state_lock:
                        bridge._append_log('WARN' if enabled else 'INFO', 'AI avoidance ' + ('ON' if enabled else 'off') +
                                           ': ' + ', '.join(f'{k} {v}' for k, v in results.items()))
                    self._json({'ok': all(v == 'ok' for v in results.values()), 'results': results})
                    return
                if self.path == '/api/tuning':
                    # Live speed/altitude from the Operations sliders, each drone over its signed link. The
                    # drone acknowledges every request; a lost one is sent again (latest value wins onboard).
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    if fleet is None:
                        raise ValueError('Fleet service is unavailable')
                    body = {k: request[k] for k in ('speed_mps', 'altitude_m') if k in request}
                    if not body:
                        raise ValueError('Give speed_mps and/or altitude_m (null = as planned)')
                    for k, (low, high) in (('speed_mps', (1.0, 8.0)), ('altitude_m', (5.0, 50.0))):
                        v = body.get(k)
                        if v is not None and (isinstance(v, bool) or not isinstance(v, (int, float)) or not low <= v <= high):
                            raise ValueError(f'{k} must be {low:g}-{high:g} or null')
                    wanted = chosen_drones(request, fleet)

                    def send(drone_id):
                        error = ''
                        for _ in range(3):
                            try:
                                return drone_id, fleet.command(dict(drone_id=drone_id, action='tuning', **body))
                            except (ValueError, OSError, RuntimeError) as exc:
                                error = str(exc)
                                if 'must be' in error or 'Add and connect' in error:
                                    break
                        return drone_id, {'error': error}
                    with ThreadPoolExecutor(max_workers=min(32, len(wanted))) as pool:
                        results = dict(pool.map(send, wanted))
                    ok = {k: v for k, v in results.items() if 'error' not in v}
                    text = ', '.join(f'{k} ' + ('ok' if k in ok else v['error'][:60]) for k, v in results.items())
                    parts = []
                    if 'speed_mps' in body:
                        parts.append('speed ' + ('as planned' if body['speed_mps'] is None else f"{body['speed_mps']:.1f} m/s"))
                    if 'altitude_m' in body:
                        parts.append('altitude ' + ('as planned' if body['altitude_m'] is None else f"{body['altitude_m']:.1f} m"))
                    with bridge.state_lock:
                        bridge._append_log('INFO' if len(ok) == len(results) else 'WARN', 'Operator ' + ', '.join(parts) + ': ' + text)
                    self._json({'ok': len(ok) == len(results), 'results': results})
                    return
                if self.path == '/api/safety':
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    with bridge.state_lock:
                        bridge.safety_safe = bool(request.get('safe', True))
                        bridge._append_log('WARN' if not bridge.safety_safe else 'INFO',
                                           'Safety switch ' + ('SAFE: mission start blocked' if bridge.safety_safe
                                                               else 'READY: mission start allowed'))
                    self._json({'ok': True, 'safe': bridge.safety_safe})
                    return
                if self.path == '/api/emergency':
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    # Drone IDs -> MAVLink system IDs from the fleet profiles (radio aircraft only).
                    profiles = dict(fleet.profiles) if fleet else {}
                    wanted = request.get('drone_ids')
                    if wanted == 'all':
                        wanted = list(profiles)
                    if not isinstance(wanted, list) or not wanted:
                        raise ValueError('Choose the aircraft for the emergency command')
                    if str(request.get('action', '')).upper() == 'KILL' and request.get('confirm') != 'KILL':
                        # The kill switch crashes flying drones: only the GCS kill dialog (which asks twice) sends it.
                        raise ValueError('KILL needs the kill-switch confirmation')
                    unknown = [d for d in wanted if d not in profiles or profiles[d].get('transport') != 'mavlink']
                    if unknown:
                        raise ValueError('No telemetry-radio aircraft: ' + ', '.join(map(str, unknown)))
                    self._json(bridge.emergency([profiles[d]['system_id'] for d in wanted],
                                                str(request.get('action', '')), request.get('reason', '')))
                    return
                if self.path == '/api/arm':
                    # Arm all / Disarm all (2026-11-12): radio aircraft get the command; the others are
                    # listed back so the GCS can say why they were not armed.
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    profiles = dict(fleet.profiles) if fleet else {}
                    wanted = request.get('drone_ids')
                    if wanted == 'all':
                        wanted = list(profiles)
                    if not isinstance(wanted, list) or not wanted:
                        raise ValueError('Choose the aircraft to arm or disarm')
                    radio = {d: profiles[d]['system_id'] for d in wanted
                             if d in profiles and profiles[d].get('transport') == 'mavlink'}
                    skipped = [d for d in wanted if d not in radio]
                    result = bridge.arm(list(radio.values()), bool(request.get('arm'))) if radio else {'ok': False}
                    self._json(dict(result, drones=radio, skipped=skipped))
                    return
                if self.path in ('/api/trees/save', '/api/trees/delete'):
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    self._json(getattr(trees, self.path.rsplit('/', 1)[1])(request))
                    return
                if self.path == '/api/tree/check':
                    # Behaviour-tree studio (2026-12-03): the drone's safety-shell rule on the GCS, so a
                    # problem shows while editing (the drone checks again on upload). Read-only.
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    self._json(tree_shell.check_xml(request.get('xml')))
                    return
                if self.path == '/api/plan/kml':
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    # Planning validates, partitions and produces preview XML.
                    # It never uploads or starts anything: upload stays a
                    # separate, individually acknowledged step per aircraft.
                    # BT Studio trees (2026-12-04): the same planner, then each drone's own studio tree.
                    result = studio_plan.plan(request, trees) if request.get('template') == 'studio' else planner_bridge.plan_mission(request)
                    self._json(result)
                    return
                if self.path == '/api/mode' and request.get('drone_ids'):
                    # Per-aircraft flight mode (Flight mode dialog): drone IDs -> MAVLink system IDs.
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    profiles = dict(fleet.profiles) if fleet else {}
                    wanted = request.get('drone_ids')
                    if wanted == 'all':
                        wanted = list(profiles)
                    unknown = [d for d in wanted if d not in profiles or profiles[d].get('transport') != 'mavlink']
                    if unknown:
                        raise ValueError('No telemetry-radio aircraft: ' + ', '.join(map(str, unknown)))
                    self._json(bridge.set_modes([profiles[d]['system_id'] for d in wanted], request.get('mode', '')))
                    return
                if self.path == '/api/mode':
                    res = bridge.set_flight_mode(request.get('mode', 'offboard'))
                    self._json(res)
                elif self.path == '/api/connect':
                    res = bridge.connect(request)
                    if getattr(bridge, 'mode', None) == 'real':
                        save_field_link(request)   # reopened at the next GCS start (2026-11-20)
                    if fleet is not None:
                        fleet.kick()   # poll the mission managers now, not after a back-off
                    self._json(res)
                elif self.path in ('/api/links/add', '/api/links/remove'):
                    # More drone links beside the main one (one MK15 per drone).
                    if self.headers.get('X-AS2-GCS') != '1':
                        raise ValueError('Missing GCS request header')
                    if bridge.extra is None:
                        raise ValueError('Extra links are unavailable')
                    res = (bridge.extra.add(request) if self.path.endswith('/add')
                           else bridge.extra.remove(str(request.get('id') or '')))
                    if fleet is not None:
                        fleet.kick()
                    self._json(res)
                elif self.path == '/api/disconnect':
                    res = bridge.disconnect()
                    self._json(res)
                else:
                    self._json({'error': 'Not found'}, 404)
            except Refused as exc:
                self._json({'error': str(exc), 'code': exc.code}, exc.status)
            except (ValueError, TypeError, KeyError, OSError, RuntimeError) as exc:
                self._json({'error': str(exc)}, 400)
            except Exception as exc:
                self._json({'error': f'Internal Server Error: {exc}'}, 500)

    return Handler


def main():
    parser = argparse.ArgumentParser(description='AERIXIS GCS Server')
    parser.add_argument('--gateway-host', default='127.0.0.1')
    parser.add_argument('--gateway-port', type=int, default=14550)
    parser.add_argument('--listen-host', default='0.0.0.0')
    parser.add_argument('--listen-port', type=int, default=14551)
    parser.add_argument('--diagnostics-host', default='127.0.0.1')
    parser.add_argument('--diagnostics-port', type=int, default=14552)
    parser.add_argument('--web-host', default='127.0.0.1')
    parser.add_argument('--fleet-config', default=str(components.CONFIG_DIR / 'fleet.json'))
    parser.add_argument('--web-port', type=int, default=8765)
    parser.add_argument('--home-latitude', type=float, default=HOME_LATITUDE)
    parser.add_argument('--home-longitude', type=float, default=HOME_LONGITUDE)
    parser.add_argument('--home-altitude', type=float, default=HOME_ALTITUDE)
    args = parser.parse_args()

    bridge = MavlinkBridge(
        args.gateway_host, args.gateway_port, args.listen_host, args.listen_port,
        args.home_latitude, args.home_longitude, args.home_altitude,
        args.diagnostics_host, args.diagnostics_port)

    global FLEET_CONFIG
    FLEET_CONFIG = args.fleet_config      # field list; the simulation list sits next to it (fleet_sim.json)
    fleet = Fleet(args.fleet_config, bridge.fleet_radio)
    if fleet.note:
        bridge._append_log('ERROR', fleet.note)
    bridge.on_link_back = lambda system_id: fleet.kick()   # link back after a drop: ask at once
    def follow(host, port):   # the link followed the drone's heartbeats: remember it, ask the drone at once
        save_field_link(dict(type='udp', host=host, port=port, listen_port=(bridge.state.get('connection') or {}).get('listen_port') or 14551))
        fleet.kick()
    bridge.on_retarget = follow
    missions = MissionStore(Path(args.fleet_config).parent / 'missions')
    trees = TreeStore(Path(args.fleet_config).parent / 'trees')
    global pairing
    pairing = Discovery(Path(args.fleet_config).parent, bridge, fleet)
    bridge.start_extra_links(Path(args.fleet_config).parent / 'extra_links.json')
    start_sim_auto_stop(fleet)
    reopened = reopen_field_link(bridge)
    if reopened:
        print(f'Field link reopened: {reopened}')
    office = Services(Path(args.fleet_config).parent, bridge, fleet, pairing, VERSION, list_available_ports)
    handler = make_handler(bridge, fleet, missions, trees, office)
    try:
        server = Server((args.web_host, args.web_port), handler)
    except OSError as exc:
        fleet.close()
        bridge.close()
        sys.exit(f'Port {args.web_port} is used by another program (is another ground station running?): {exc}')
    office.start(handler)
    print(f'AERIXIS Mission Control {VERSION} · GCS server running at http://{args.web_host}:{args.web_port}', flush=True)

    def stop(signum, frame):                 # "kill", the launcher, logging out: the same tidy end as Ctrl+C
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGTERM, signal.SIG_IGN); signal.signal(signal.SIGINT, signal.SIG_IGN)      # asked twice: still tidy
        field_camera.close()                 # it tried again every 2 s for ever, a second viewer on the radio link (2026-12-24)
        archive.close()                      # closed right after landing: the mission's summary and map were never written (2026-12-24)
        office.close()
        planner_ai.stop()
        fleet.close()
        bridge.close()


if __name__ == '__main__':
    main()
