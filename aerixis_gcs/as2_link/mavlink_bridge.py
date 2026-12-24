"""AERIXIS ground station - link to the drones (2026-11-13: split out of the web server).

MavlinkBridge owns the telemetry radio (serial) or UDP link: MAVLink heartbeats, telemetry,
flight modes, Arm / Disarm, emergency RTL / LAND, and the fleet frames that carry the onboard
mission-manager API over the radio (radio_rpc). The web server (backend/server.py) only calls it.
"""
import glob
import json
import math
import os
import re
import select
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import osnet
from radio_rpc import RadioClient, MESSAGE_TYPE as FLEET_MESSAGE_TYPE
from extra_links import ExtraLinks, scan_frames
PAIRING_MESSAGE_TYPE = 42002     # aerixis_pairing.MAVLINK_MESSAGE_TYPE

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

try:
    from pymavlink.dialects.v20 import common as mavlink
except ImportError as exc:
    raise SystemExit(
        'PyMAVLink is missing. Install python3-pip, then run '
        'python3 -m pip install --user -r as2_ground_control/requirements.txt') from exc

HOME_LATITUDE = 47.397742
# 2026-11-18: a write with no time limit blocked forever when the radio stopped taking data (unplugged,
# stuck in command mode): the link thread froze with the lock held and the GCS showed "link lost" for good.
SERIAL_WRITE_TIMEOUT_S = 0.3
HOME_LONGITUDE = 8.545594
HOME_ALTITUDE = 488.0
EARTH_RADIUS_M = 6378137.0

def offset_meters(latitude, longitude, home_latitude, home_longitude):
    """Return east/north offsets in the local tangent plane at home."""
    east = math.radians(longitude - home_longitude) * EARTH_RADIUS_M * math.cos(
        math.radians(home_latitude))
    north = math.radians(latitude - home_latitude) * EARTH_RADIUS_M
    return east, north


def point_in_polygon(point, polygon):
    """Ray-casting test for a (latitude, longitude) point in a KML ring."""
    latitude, longitude = point
    inside = False
    for index, (lat1, lon1) in enumerate(polygon):
        lat2, lon2 = polygon[(index + 1) % len(polygon)]
        if (lon1 > longitude) != (lon2 > longitude):
            crossing_lat = (lat2 - lat1) * (longitude - lon1) / (lon2 - lon1) + lat1
            if latitude < crossing_lat:
                inside = not inside
    return inside


def list_available_ports():
    """Scan and list available serial ports (USB, ACM, COM), prioritizing telemetry devices."""
    results = []
    seen = set()

    # 1. Pyserial detection
    if HAS_SERIAL:
        try:
            for p in serial.tools.list_ports.comports():
                dev = p.device
                seen.add(dev)
                desc = p.description or 'Serial Port'
                is_usb = any(k in dev.lower() for k in ('usb', 'acm')) or 'usb' in desc.lower()
                results.append({
                    'device': dev,
                    'description': desc,
                    'hwid': p.hwid or '',
                    'is_usb': is_usb
                })
        except Exception:
            pass

    # 2. Linux /dev search fallback
    for dev in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*') + glob.glob('/dev/serial/by-id/*')):
        if dev not in seen:
            seen.add(dev)
            results.append({
                'device': dev,
                'description': 'USB Telemetry / Flight Controller',
                'hwid': '',
                'is_usb': True
            })

    # Sort USB/telemetry ports first
    results.sort(key=lambda x: (not x['is_usb'], x['device']))
    return results


def stable_serial_path(port):
    """/dev/ttyUSB0 -> its /dev/serial/by-id/... name, which stays the same when the radio is replugged
    (ttyUSB0 becomes ttyUSB1 while an old handle is still open)."""
    try:
        real = os.path.realpath(port)
        for link in sorted(glob.glob('/dev/serial/by-id/*')):
            if os.path.realpath(link) == real:
                return link
    except OSError:
        pass
    return port

class MavlinkBridge:
    """Translates GCS browser requests into MAVLink packets over UDP or Serial Telemetry."""

    def __init__(self, gateway_host, gateway_port, listen_host, listen_port,
                 home_latitude, home_longitude, home_altitude,
                 diagnostics_host='127.0.0.1', diagnostics_port=14552):
        self.home = (home_latitude, home_longitude, home_altitude)
        self.lock = threading.RLock()
        self.state_lock = threading.RLock()
        self.bt_run_lock = threading.Lock()
        self.bt_active_run = None
        self.bt_cancel_pending = False

        # Connection config
        self.conn_type = 'udp'  # 'udp' | 'serial'
        self.udp_gateway = (gateway_host, gateway_port)
        self.listen_host = listen_host
        self.listen_port = listen_port
        self.serial_port = '/dev/ttyUSB0'
        self.serial_baud = 57600

        self.socket = None
        self.serial_conn = None
        # 2026-11-18: the radio came back after a USB drop (as ttyUSB1) but the link stayed dead on the old
        # handle until "Open link" was clicked again. Now the link is kept "wanted" and reopened by itself.
        self.serial_wanted = False
        self.serial_retry_t = 0.0
        self.serial_failed = None      # write error seen by _send; the link loop drops the handle
        self.tx_dropped = 0
        self.tx_blocked_until = 0.0    # after a write timeout, drop writes at once for a moment

        # Diagnostics socket for local ROS logs relay
        self.diagnostics_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        osnet.claim_port(self.diagnostics_socket)
        self.diagnostics_socket.bind((diagnostics_host, diagnostics_port))

        # Data Transfer / Telemetry Traffic Tracking
        self.tx_bytes = 0
        self.rx_bytes = 0
        self.tx_packets = 0
        self.rx_packets = 0
        self.bt_xml_upload_bytes = 0
        self.last_traffic_calc = time.monotonic()
        self.last_tx_bytes = 0
        self.last_rx_bytes = 0
        self.tx_rate = 0.0
        self.rx_rate = 0.0

        self.encoder = mavlink.MAVLink(None, srcSystem=255, srcComponent=190)
        # 2026-11-18: robust parsing. Strict pymavlink raises on every damaged byte and then skips only ONE
        # byte per read: on a radio that loses a few bytes the junk piled up faster than it was cleared and
        # the link stayed "lost" for good although ~75 % of the frames were intact (Pi 5 + CP2102 radio).
        # Robust mode drops the damaged bytes and keeps decoding the good frames.
        self.encoder.robust_parsing = True
        self.rx_bad = 0
        self.rx_buf = b''
        self.fleet_radio = RadioClient(self._send_fleet_frame)
        # Per-aircraft link accounting, keyed by MAVLink system ID (every aircraft shares one radio).
        self.systems = {}
        # Emergency RTL/LAND commands per MAVLink system ID (see emergency()).
        self.emergency_cmds = {}
        self.mode_cmds = {}     # system id -> last flight-mode request and PX4's answer
        self.arm_cmds = {}      # system id -> last Arm all / Disarm all request and its answer (2026-11-12)
        # GCS safety switch: SAFE (default at every GCS start) refuses mission Start from every
        # browser window. RTL / LAND / DISARM are never blocked by it.
        self.safety_safe = True
        # FC guardian as reported by each gateway over STATUSTEXT (works with AERIXIS down):
        # 'LINK|GUARDIAN|UP|<state> action=<A>[ emergency=<A> <state>]' / 'LINK|GUARDIAN|DOWN|...'.
        self.guardian_links = {}

        self.state = {
            'connected': False,
            'armed': False,
            'mode': 'Waiting for AERIXIS gateway',
            'flight_mode': 'OFFBOARD',
            'is_offboard': True,
            'as2_active': True,
            'latitude': home_latitude,
            'longitude': home_longitude,
            'altitude': 0.0,
            'absolute_altitude': home_altitude,
            'mission_sequence': 0,
            'mission_total': 0,
            'mission_active': False,
            'mission_message': 'No mission uploaded',
            'trajectory': [],
            'mission_steps': [],
            'active_step_index': -1,
            'last_command': '',
            'last_seen': 0.0,
            'gateway_heartbeat': 0.0,
            'connection': {
                'type': 'udp',
                'target': f'{gateway_host}:{gateway_port}',
                'baud': None,
                'listen_port': listen_port
            },
            'as2_link': {'connected': None, 'detail': 'Waiting for gateway diagnostics', 'updated': 0.0},
            'px4_link': {'connected': None, 'detail': 'Waiting for PX4 DDS diagnostics', 'updated': 0.0},
            'logs': [{
                'time': datetime.now().astimezone().strftime('%H:%M:%S'),
                'severity': 'INFO',
                'message': 'GCS started. No flight mode is sent until you choose one.',
            }],
            'home_latitude': home_latitude,
            'home_longitude': home_longitude,
            'home_altitude': home_altitude,
        }

        self.upload = None
        self.stop_pending = False
        self.text_chunks = {}
        self.gateway_was_online = False
        self.on_link_back = None   # called with the system ID when its packets resume after > 5 s (fleet.kick)
        self.on_retarget = None    # called with the new UDP target when the link follows the drone (save + kick)
        # Drone pairing (2026-12-03): AXP1 replies (V2_EXTENSION 42002) go to pairing_discovery.Discovery.
        self.on_pairing = None
        # Several drones on one IP network, each at its own address (HM30 links, 2026-12-03): system ID ->
        # (ip, port) learned from its packets or given by Connect. Requests for a drone go to its address;
        # heartbeats go to every known address. Without an entry everything goes to the link's target.
        self.udp_peers = {}
        # More links beside the main one, e.g. one MK15 per drone (extra_links.py, 2026-12-23).
        self.extra = None
        self.routes = {}           # system ID -> [link that hears it (None = main link), last packet time]
        self.link_conflicts = {}   # system ID heard on two links at once -> {'links', 't'}
        self.fleet_radio.bus_key = self._bus_key       # requests on separate links run at the same time
        self.fleet_radio.gap_for = self._gap_for
        self._target_heard = 0.0; self._new_sender = None; self._new_sender_hb = 0
        self.station_heard = False
        self.running = True
        self.heartbeat_timestamp = 0.0
        self.heartbeat_times = deque(maxlen=10)

        # Initialize UDP socket by default
        self._init_udp(gateway_host, gateway_port, listen_host, listen_port)

        self.worker = threading.Thread(target=self._loop, name='mavlink-transport', daemon=True)
        self.worker.start()

    def _init_udp(self, host, port, l_host, l_port):
        self.fleet_radio.frame_gap = 0.04         # UDP is not paced
        with self.lock:
            if self.socket:
                try:
                    self.socket.close()
                except Exception:
                    pass
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            osnet.claim_port(self.socket)
            self.socket.bind((l_host, l_port))
            self.udp_gateway = (host, port)
            self.udp_peers = {}       # a new link: learn the drones' addresses again
            self.forget_link(None)
            self.conn_type = 'udp'
            # One main link at a time (2026-12-24): the radio's port stayed open and taken, also for QGroundControl.
            self.serial_wanted = False
            conn, self.serial_conn = self.serial_conn, None
            if conn is not None:
                try:
                    conn.close()
                except Exception:
                    pass
            with self.state_lock:
                self.state['connection'] = {
                    'type': 'udp',
                    'target': f'{host}:{port}',
                    'baud': None,
                    'listen_port': l_port
                }
            self._append_log('INFO', f'MAVLink transport: UDP listening on {l_host}:{l_port}, targeting {host}:{port}')

    def _init_serial(self, port, baud):
        if not HAS_SERIAL:
            raise RuntimeError('pyserial is not installed on this system')
        with self.lock:
            if self.serial_conn:
                try:
                    self.serial_conn.close()
                except Exception:
                    pass
            port = stable_serial_path(port)
            self.serial_conn = serial.Serial(port, baudrate=baud, timeout=0.05, write_timeout=SERIAL_WRITE_TIMEOUT_S)
            self.serial_failed = None
            self.forget_link(None)
            self.rx_buf = b''
            self.fleet_radio.frame_gap = 0.1      # paced on a radio (2026-11-18: 25 frames/s overflowed it)
            self.serial_wanted = True
            self.conn_type = 'serial'
            # One main link at a time (2026-12-24): with the old network socket still there, any_link_open() said yes after the radio
            # was unplugged, and an emergency command was "sent" to nobody instead of refused at once.
            old, self.socket = self.socket, None
            if old is not None:
                old.close()
            self.serial_port = port
            self.serial_baud = baud
            with self.state_lock:
                self.state['connection'] = {
                    'type': 'serial',
                    'target': port,
                    'baud': baud,
                    'listen_port': None
                }
            self._append_log('INFO', f'MAVLink transport: Serial Telemetry connected on {port} @ {baud} baud')

    LOOPBACK = ('127.0.0.1', 'localhost', '::1', '0.0.0.0')

    def set_mode(self, mode):
        """Simulation and Field never share a link (2026-10-31: in Field mode the GCS still showed the
        simulated drone's heartbeat on UDP 127.0.0.1:14555 as "Telemetry radio connected").
        Field: close a link to this laptop's simulation and ignore its local diagnostics.
        Simulation: close the serial radio."""
        if mode not in ('sim', 'real'):
            raise ValueError('mode must be sim or real')
        self.mode = mode
        with self.state_lock:
            self.state['link_mode'] = mode      # the GCS pages follow it (one server, several windows)
            conn = dict(self.state.get('connection') or {})
        host = str(conn.get('target') or '').rsplit(':', 1)[0]
        closed = None
        if mode == 'real' and self.conn_type == 'udp' and self.socket and host in self.LOOPBACK:
            closed = 'simulation link (UDP ' + str(conn.get('target')) + ')'
        elif mode == 'sim' and self.conn_type == 'serial' and self.serial_conn:
            closed = 'telemetry radio (' + str(conn.get('target')) + ')'
        if closed:
            self.disconnect()
            with self.state_lock:
                self.state['gateway_heartbeat'] = 0.0
                self.state['as2_link'] = {'connected': None, 'detail': 'Waiting for gateway diagnostics', 'updated': 0.0}
                self.state['px4_link'] = {'connected': None, 'detail': 'Waiting for PX4 DDS diagnostics', 'updated': 0.0}
            self._append_log('INFO', f'{"Field" if mode == "real" else "Simulation"} mode: closed the {closed}')
        if self.extra is not None:
            self.extra.set_active(mode == 'real')
        return closed

    @staticmethod
    def _own_addresses():
        """IPv4 addresses of this laptop's interfaces (to refuse connecting the GCS to itself)."""
        return osnet.own_addresses()

    def connect(self, config):
        """Switch transport dynamically between UDP and Serial Telemetry."""
        target_type = config.get('type', 'udp').lower()
        mode = getattr(self, 'mode', None)
        if mode == 'real' and target_type != 'serial' and str(config.get('host', '127.0.0.1')) in self.LOOPBACK:
            raise ValueError('Field mode: a link to the simulation on this laptop is not allowed. Switch to Simulation mode for SITL.')
        if mode == 'real' and target_type != 'serial' and str(config.get('host', '')).strip() in self._own_addresses():
            # 2026-11-20: the browser kept 192.168.144.30 (this laptop) as "Drone IP", so Open link connected the GCS
            # to itself and no drone ever answered.
            raise ValueError(f"{config.get('host')} is THIS laptop's own address, not the drone's. "
                             "With the SIYI link the drone is 192.168.144.20 (the laptop is 192.168.144.30).")
        if mode == 'sim' and target_type == 'serial':
            raise ValueError('Simulation mode: the telemetry radio is not used. Switch to Field radio to fly real aircraft.')
        if target_type == 'serial':
            port = config.get('port', '/dev/ttyUSB0')
            baud = int(config.get('baud', 57600))
            if self.extra is not None and self.extra.uses_port(port):
                raise ValueError(f'{port} is already used by one of the extra drone links')
            self._init_serial(port, baud)
            return {'ok': True, 'type': 'serial', 'port': port, 'baud': baud}
        else:
            host = config.get('host', '127.0.0.1')
            port = int(config.get('port', 14550))
            l_port = int(config.get('listen_port', 14551))
            # The diagnostics relay owns 127.0.0.1:<diagnostics port>; a link bound to the same
            # port silently loses every packet to it ("waiting for heartbeat" forever).
            diag_port = self.diagnostics_socket.getsockname()[1]
            if not (1024 <= port <= 65535 and 1024 <= l_port <= 65535):
                raise ValueError('UDP ports must be between 1024 and 65535')
            if l_port == diag_port:
                raise ValueError(f'Listen port {l_port} is reserved for GCS diagnostics; use 14551')
            if l_port == port and host in ('127.0.0.1', 'localhost', '0.0.0.0'):
                raise ValueError('Listen port and aircraft port must differ on the same computer')
            self._init_udp(host, port, '0.0.0.0', l_port)
            return {'ok': True, 'type': 'udp', 'host': host, 'port': port, 'listen_port': l_port}

    def disconnect(self):
        """Disconnect current link."""
        with self.lock:
            self.serial_wanted = False
            if self.serial_conn:
                try:
                    self.serial_conn.close()
                except Exception:
                    pass
                self.serial_conn = None
            if self.socket:
                try:
                    self.socket.close()
                except Exception:
                    pass
                self.socket = None
            with self.state_lock:
                self.state['connected'] = False
                self.state['connection']['target'] = 'Disconnected'
            self._append_log('WARN', 'MAVLink transport disconnected by user')
            return {'ok': True}

    def state_snapshot(self):
        now = time.monotonic()
        with self.state_lock:
            # 7.0s window prevents transient packet drops from flagging false offline
            gateway_online = (now - self.state['gateway_heartbeat'] < 7.0) and (self.state['gateway_heartbeat'] > 0.0)
            hb_age = round(now - self.state['gateway_heartbeat'], 1) if self.state['gateway_heartbeat'] > 0.0 else 999.0

            # Traffic rate calculation
            dt = now - self.last_traffic_calc
            if dt >= 1.0:
                self.tx_rate = max(0.0, (self.tx_bytes - self.last_tx_bytes) / 1024.0 / dt)
                self.rx_rate = max(0.0, (self.rx_bytes - self.last_rx_bytes) / 1024.0 / dt)
                self.last_tx_bytes = self.tx_bytes
                self.last_rx_bytes = self.rx_bytes
                self.last_traffic_calc = now

            traffic_stats = {
                'tx_bytes': self.tx_bytes,
                'rx_bytes': self.rx_bytes,
                'rx_bad': self.rx_bad,
                'fleet_transfers': self.fleet_radio.transfer_stats(),
                'fleet_outcomes': list(self.fleet_radio.outcomes),
                'fleet_progress': self.fleet_radio.progress(),
                'tx_dropped': self.tx_dropped,
                'tx_kb': round(self.tx_bytes / 1024.0, 1),
                'rx_kb': round(self.rx_bytes / 1024.0, 1),
                'tx_packets': self.tx_packets,
                'rx_packets': self.rx_packets,
                'tx_rate': round(self.tx_rate, 2),
                'rx_rate': round(self.rx_rate, 2),
                'bt_xml_bytes': self.bt_xml_upload_bytes,
            }

            # Calculate real-time heartbeat Hz
            if len(self.heartbeat_times) >= 2 and (now - self.heartbeat_times[-1] < 4.0):
                span = self.heartbeat_times[-1] - self.heartbeat_times[0]
                hb_hz = round((len(self.heartbeat_times) - 1) / span, 1) if span > 0.1 else 1.0
            else:
                hb_hz = 0.0 if not gateway_online else 1.0

            if gateway_online != self.gateway_was_online:
                message = ('MAVLink link active (Telemetry received from AERIXIS)' if gateway_online
                           else 'AERIXIS Gateway offline — listening for heartbeat...')
                self._append_log('INFO' if gateway_online else 'WARN', message)
                self.gateway_was_online = gateway_online
            state = dict(self.state)
            state['logs'] = list(state['logs'])
            state['as2_link'] = dict(state['as2_link'])
            state['px4_link'] = dict(state['px4_link'])
            state['connection'] = dict(state['connection'])

        systems = {}
        for sid, e in list(self.systems.items()):
            dt = now - e['last_calc']
            if dt >= 1.0:
                e['rx_rate'] = (e['rx_bytes'] - e['last_rxb']) / 1024.0 / dt
                e['tx_rate'] = (e['tx_bytes'] - e['last_txb']) / 1024.0 / dt
                e['last_rxb'], e['last_txb'], e['last_calc'] = e['rx_bytes'], e['tx_bytes'], now
            hb = list(e['hb'])
            hz = round((len(hb) - 1) / (hb[-1] - hb[0]), 1) if len(hb) >= 2 and hb[-1] - hb[0] > 0.1 and now - hb[-1] < 4 else 0.0
            pct, got, lost = self._link_quality(e, now)
            systems[str(sid)] = dict(rx_kb=round(e['rx_bytes'] / 1024.0, 1), tx_kb=round(e['tx_bytes'] / 1024.0, 1),
                                     link_pct=pct, link_rx=got, link_lost=lost,
                                     rx_packets=e['rx_packets'], tx_packets=e['tx_packets'],
                                     rx_rate=round(e['rx_rate'], 2), tx_rate=round(e['tx_rate'], 2), heartbeat_hz=hz,
                                     heartbeat_age=round(now - hb[-1], 1) if hb else None,
                                     last_rx_age=round(now - e['last_rx'], 1) if e['last_rx'] else None,
                                     link=self._link_name(self.routes[sid][0]) if sid in self.routes else None,
                                     reply_ms=self.fleet_radio.reply_ms.get(sid))
        state['systems'] = systems
        for sid in [s for s, c in list(self.link_conflicts.items()) if now - c['t'] > self.CONFLICT_S]:
            self.link_conflicts.pop(sid, None)
        state['link_conflicts'] = {str(k): list(c['links']) for k, c in list(self.link_conflicts.items())}
        state['links'] = self.extra.snapshot(lambda link: sorted(s for s, r in list(self.routes.items()) if r[0] is link)) if self.extra else []
        # The weakest aircraft link (what the operator must watch); None until packets arrive.
        quality = [v['link_pct'] for v in systems.values() if v['link_pct'] is not None]
        state['link_quality'] = min(quality) if quality else None
        with self.state_lock:
            state['emergency'] = {str(k): dict(v) for k, v in self.emergency_cmds.items()}
            state['mode_cmds'] = {str(k): dict(v) for k, v in self.mode_cmds.items()}
            state['arm_cmds'] = {str(k): dict(v) for k, v in self.arm_cmds.items()}
            state['safety_safe'] = self.safety_safe
            state['guardian'] = {str(k): dict(v) for k, v in self.guardian_links.items()}
        state['connected'] = gateway_online
        state['heartbeat_age'] = hb_age
        state['traffic'] = traffic_stats
        state['heartbeat_hz'] = hb_hz
        conn_desc = (f"Serial {self.serial_port} ({self.serial_baud} baud)" if self.conn_type == 'serial'
                     else f"UDP {self.udp_gateway[0]}:{self.udp_gateway[1]}")
        state['gateway_detail'] = (f'MAVLink active via {conn_desc}' if state['connected']
                                   else f'Waiting for AERIXIS heartbeat via {conn_desc}')

        for link_key in ('as2_link', 'px4_link'):
            link = state[link_key]
            fresh = (now - link['updated'] < 5.5) and (link['updated'] > 0.0)
            if not state['connected']:
                link['connected'] = False
                link['detail'] = 'AERIXIS Gateway is offline'
            elif not fresh:
                link['connected'] = False
                link['detail'] = 'No recent link diagnostic from gateway'
            elif link['connected'] is None:
                link['connected'] = False

        # Build Decoupled 3-Tier Pipeline Architecture
        as2_conn = bool(state['connected'] and state['as2_link']['connected'])
        px4_conn = bool(as2_conn and state['px4_link']['connected'])

        state['pipeline'] = {
            'gcs': {
                'status': 'online',
                'label': 'GCS Studio (Laptop)',
                'listen': f"{self.listen_host}:{self.listen_port}" if self.conn_type == 'udp' else self.serial_port,
            },
            'link1_mavlink': {
                'status': 'connected' if state['connected'] else 'searching',
                'proto': 'MAVLink Telemetry',
                'target': f"{self.udp_gateway[0]}:{self.udp_gateway[1]}" if self.conn_type == 'udp' else self.serial_port,
                'heartbeat_hz': hb_hz,
                'heartbeat_age': hb_age,
                'detail': f'Heartbeat {hb_hz} Hz · Telemetry Active' if state['connected'] else f'Scanning for the AERIXIS core on port {self.udp_gateway[1]}...',
            },
            'as2_core': {
                'status': 'connected' if as2_conn else ('gateway_only' if state['connected'] else 'offline'),
                'label': 'AERIXIS Core',
                'sublabel': 'Platform / Estimator / Behaviors / Trajectory',
                'detail': state['as2_link'].get('detail', 'Waiting for AERIXIS nodes'),
            },
            'link2_dds': {
                'status': 'connected' if px4_conn else ('waiting' if as2_conn else 'offline'),
                'proto': 'Micro-XRCE-DDS Bridge',
                'channel': 'UDP 8888 (AERIXIS Middleware ➔ Autopilot)' if self.conn_type == 'udp' else 'Serial @ 921600 baud',
                'detail': state['px4_link'].get('detail', 'No odometry from PX4 DDS'),
            },
            'px4_autopilot': {
                'status': 'connected' if px4_conn else ('waiting' if as2_conn else 'offline'),
                'label': 'PX4 Flight Controller',
                'sublabel': 'Gazebo SITL / Pixhawk Hardware',
                'detail': 'Synchronized via Micro-XRCE-DDS only' if px4_conn else 'Waiting for PX4 client connection',
            }
        }

        state.pop('last_seen', None)
        state.pop('gateway_heartbeat', None)
        state['logs'] = state['logs'][-100:]
        return state

    def _append_log(self, severity, message, drone=None):
        """drone (2026-12-06): system ID when the line is the DRONE's own message (guardian, link health, onboard
        log); the GCS shows those per drone, never as a "GCS error" toast."""
        msg_str = str(message)
        msg_lower = msg_str.lower()
        # Strictly ignore non-drone external logs (e.g. robot arm / CNC machine)
        if any(ign in msg_lower for ign in ('cnc_', 'nextup_', 'arm_controller', 'adjustor', 'move_group', 'robot_state', 'joint_state')):
            return
        with self.state_lock:      # several threads write here: a line could get lost
            if self.state['logs'] and self.state['logs'][-1]['message'] == msg_str:
                return
            entry = {'time': datetime.now().astimezone().strftime('%H:%M:%S'), 'severity': severity, 'message': msg_str}
            if drone is not None:
                entry['drone'] = drone
            self.state['logs'].append(entry)
            self.state['logs'] = self.state['logs'][-100:]

    def _handle_external_log(self, packet):
        try:
            severity, source, message = packet.decode('utf-8', errors='replace').split('|', 2)
        except ValueError:
            return
        if severity not in ('ERROR', 'WARN', 'INFO'):
            return
        with self.state_lock:
            self._append_log(severity, f'{source}: {message}')

    TEXT_PARTS_S = 5.0

    @staticmethod
    def _message_text(message):
        value = message.text
        if isinstance(value, bytes):
            return value.decode('utf-8', errors='replace').rstrip(chr(0))
        return str(value).rstrip(chr(0))

    def _handle_status_text(self, message):
        text = self._message_text(message)
        text_id = int(getattr(message, 'id', 0))
        chunk_sequence = int(getattr(message, 'chunk_seq', 0))
        if text_id:
            # Every drone numbers its long texts from 1 (2026-12-24): kept per drone, and only for seconds. Two drones started
            # together used the same numbers, and one could be shown with the guardian state of the other.
            now, key = time.monotonic(), (int(message.get_srcSystem() or 0), int(message.get_srcComponent() or 0), text_id)
            self.text_chunks = {k: v for k, v in self.text_chunks.items() if now - v[0] < self.TEXT_PARTS_S}
            parts = self.text_chunks.setdefault(key, [now, {}])[1]
            parts[chunk_sequence] = text
            if len(text.encode('utf-8', errors='replace')) >= 50:
                return
            self.text_chunks.pop(key, None)
            if len(parts) <= max(parts):      # a part was lost on the radio
                if 0 not in parts and int(getattr(message, 'severity', 6)) > 4:
                    return
                text = ' … '.join([''] * (0 not in parts) + [parts[index] for index in sorted(parts)])
            else:
                text = ''.join(parts[index] for index in sorted(parts))

        with self.state_lock:
            source = int(message.get_srcSystem() or 0)
            if text.startswith('LINK|GUARDIAN|'):
                parts = text.split('|', 3)
                if len(parts) == 4:
                    words = parts[3].split()
                    fields = dict(w.split('=', 1) for w in words if '=' in w)
                    up = parts[2] == 'UP'
                    entry = dict(up=up, state=words[0] if up and words else None, action=fields.get('action'),
                                 emergency=None, detail=parts[3][:120], t=time.time())
                    if 'emergency' in fields:
                        rest = parts[3].split('emergency=', 1)[1].split()
                        entry['emergency'] = dict(action=rest[0], state=rest[1] if len(rest) > 1 else None)
                    previous = self.guardian_links.get(source)
                    self.guardian_links[source] = entry
                    if previous is None or previous['up'] != up or previous['state'] != entry['state']:
                        self._append_log('INFO' if up and entry['state'] not in ('NO_FC', 'PX4_FAILSAFE', 'COMMANDING', 'EMERGENCY_ACTIVE') else 'ERROR',
                                         f'System {source} FC guardian: {parts[2]} {parts[3]}', drone=source)
                return
            if text.startswith('EMERGENCY|'):
                parts = text.split('|', 2)
                if len(parts) == 3:
                    entry = self.guardian_links.setdefault(source, dict(up=None, state=None, action=None, emergency=None, detail='', t=time.time()))
                    entry['reply'] = dict(action=parts[1], text=parts[2][:120], t=time.time())
                    self._append_log('INFO', f'System {source} emergency {parts[1]}: {parts[2]}', drone=source)
                return
            if text.startswith('LINK|'):
                parts = text.split('|', 3)
                if len(parts) == 4:
                    _, link_name, status, detail = parts
                    key = {'AS2': 'as2_link', 'PX4_DDS': 'px4_link'}.get(link_name)
                    if key:
                        link = self.state[key]
                        connected = status == 'UP'
                        previous = link['connected']
                        link.update({'connected': connected, 'detail': detail, 'updated': time.monotonic()})
                        if previous is not connected:
                            severity = 'INFO' if connected else 'ERROR'
                            label = 'AERIXIS core' if key == 'as2_link' else 'PX4 uXRCE-DDS'
                            self._append_log(severity, f'{label}: {"connected" if connected else "disconnected"} — {detail}', drone=source)
                    return
            if text.startswith('ROSLOG|'):
                parts = text.split('|', 3)
                if len(parts) == 4:
                    _, severity, name, detail = parts
                    self._append_log(severity, f'{name}: {detail}', drone=source)
                    return
            severity_value = int(getattr(message, 'severity', 6))
            severity = 'ERROR' if severity_value <= 3 else ('WARN' if severity_value == 4 else 'INFO')
            if text:
                self._append_log(severity, text, drone=source)

    def _send(self, message, system=None):
        with self.lock:
            packed = message.pack(self.encoder)
            self.tx_bytes += len(packed)
            self.tx_packets += 1
            if system:
                entry = self._system(int(system))
                entry['tx_bytes'] += len(packed); entry['tx_packets'] += 1
            # A drone heard on an extra link is answered only there. Heartbeats, broadcasts and a drone not heard
            # anywhere yet go to every link (all targeted by system ID).
            route = self.routes.get(int(system)) if system else None
            if route and route[0] is not None and (route[0].is_open or int(system) in self.link_conflicts):
                route[0].send(packed)
                return
            if self.extra is not None and (route is None or route[0] is not None):
                for link in self.extra.open_links():
                    link.send(packed)
            if self.conn_type == 'serial' and self.serial_conn and self.serial_conn.is_open:
                if time.monotonic() < self.tx_blocked_until:
                    self.tx_dropped += 1
                    return
                try:
                    self.serial_conn.write(packed)
                except serial.SerialTimeoutException:
                    self.tx_dropped += 1           # radio not taking data right now: drop, never block
                    self.tx_blocked_until = time.monotonic() + 1.0
                except Exception as e:
                    self.serial_failed = e         # gone (unplugged): the loop reopens it when it is back
                    self._append_log('ERROR', f'Serial write error: {e}')
            elif self.conn_type == 'udp' and self.socket:
                if system and int(system) in self.udp_peers:
                    targets = [self.udp_peers[int(system)]]
                elif system:
                    targets = [self.udp_gateway]
                else:   # heartbeat / broadcast: the link's target and every drone heard at another address
                    targets = [self.udp_gateway] + [a for a in set(self.udp_peers.values()) if a != self.udp_gateway]
                for target in targets:
                    try:
                        self.socket.sendto(packed, target)
                    except Exception as e:
                        self._append_log('ERROR', f'UDP send error to {target[0]}:{target[1]}: {e}')

    # ---------------------------------------------------------------- several links (2026-12-23)
    TAKEOVER_S = 3.0      # a drone silent this long on its link may move to another one
    CONFLICT_S = 10.0

    def start_extra_links(self, path):
        """Open the saved extra links (Field mode only) and allow adding more."""
        self.extra = ExtraLinks(self, path, lambda: mavlink.MAVLink(None))
        self.extra.set_active(getattr(self, 'mode', None) == 'real')
        return self.extra

    def any_link_open(self):
        """The main link or any extra one: emergency commands must work over an MK15 with the main link closed."""
        return bool(self.socket or (self.serial_conn and self.serial_conn.is_open)
                    or (self.extra is not None and self.extra.open_links()))

    def _link_name(self, link):
        return 'main link' if link is None else link.label

    def _same_drone(self, system, link):
        """Main UDP link and an extra UDP link to the same address: one drone answering on both, not two drones."""
        peer = self.udp_peers.get(system)
        return link is not None and link.type == 'udp' and peer is not None and peer[0] == link.host

    def _claim(self, system, link):
        """Is this packet from the link that owns this drone? One system ID on two links at once is two drones with
        the same ID (or one drone connected twice): the second is ignored and reported, and commands never move
        over to it by themselves, so no command can reach the wrong aircraft."""
        now = time.monotonic()
        route = self.routes.get(system)
        if route is None or route[0] is link:
            self.routes[system] = [link, now]
            return True
        same = self._same_drone(system, link or route[0])
        if now - route[1] >= self.TAKEOVER_S and (same or system not in self.link_conflicts):
            self._append_log('INFO', f'System {system} is now on {self._link_name(link)} (was {self._link_name(route[0])})')
            self.routes[system] = [link, now]
            return True
        if not same:
            if system not in self.link_conflicts:
                self._append_log('ERROR', f'System ID {system} is on two links: {self._link_name(route[0])} and '
                                          f'{self._link_name(link)}. The second is ignored. Give each drone its own system ID.')
            self.link_conflicts[system] = dict(links=[self._link_name(route[0]), self._link_name(link)], t=now)
        return False

    def _ground_station(self, msg):
        """Another ground station on this link (QGroundControl on this laptop, a second AERIXIS) is not a drone. Its
        heartbeat carries the armed flag: taken for a drone's, the page showed a connected, armed aircraft with no
        drone there, and the network scan and updates waited for it to land (2026-12-24)."""
        kind = msg.get_type()
        if kind == 'BAD_DATA' or not (int(msg.get_srcSystem()) == 255
                                      or kind == 'HEARTBEAT' and msg.type == mavlink.MAV_TYPE_GCS):
            return False
        if not self.station_heard:
            self.station_heard = True
            self._append_log('INFO', 'Another ground station program is on this link, for example QGroundControl. '
                                     'It is not counted as a drone.')
        return True

    def _deliver(self, messages, link=None):
        """Packets from one link, in order; those of a drone owned by another link are dropped."""
        with self.lock:
            for msg in messages:
                if self._ground_station(msg):
                    continue
                src = 0 if msg.get_type() == 'BAD_DATA' else int(msg.get_srcSystem())
                if not 0 < src < 255 or self._claim(src, link):
                    if link is not None:
                        self.rx_bytes += len(msg.get_msgbuf()); self.rx_packets += 1
                    self._handled(msg)

    def _handled(self, msg):
        """One unexpected message must not end the link it came on (2026-12-24: the reader of an extra link stopped for good)."""
        try:
            self._handle(msg)
        except Exception as exc:
            self._append_log('ERROR', f'{msg.get_type()} from system {msg.get_srcSystem()} was not understood: {exc!r}')

    def forget_link(self, link):
        """A link was closed or changed: its drones may be heard elsewhere now."""
        with self.lock:
            for system in [s for s, r in self.routes.items() if r[0] is link]:
                self.routes.pop(system)
            self.link_conflicts.clear()          # still there = reported again with the next packet

    def check_extra_link(self, config):
        """Refuse an extra link that is the main link, this laptop, or the simulation."""
        if config['type'] == 'serial':
            if self.conn_type == 'serial' and self.serial_wanted and os.path.realpath(self.serial_port) == os.path.realpath(config['port']):
                raise ValueError(f"{config['port']} is already the main link")
            return
        if config['host'] in self.LOOPBACK:
            raise ValueError('Extra links are for real drones, not the simulation on this laptop')
        if config['host'] in self._own_addresses():
            raise ValueError(f"{config['host']} is THIS laptop's own address, not the drone's")
        if self.conn_type == 'udp' and self.socket is not None and self.udp_gateway[0] == config['host']:
            raise ValueError(f"{config['host']} is already the main link")

    def _bus_key(self, system):
        """Requests with the same key wait for each other (one shared radio); different links do not."""
        route = self.routes.get(int(system))
        if route and route[0] is not None:
            return route[0].id
        return str(self.udp_peers.get(int(system), self.udp_gateway)) if self.conn_type == 'udp' else 'main'

    def _gap_for(self, system):
        route = self.routes.get(int(system))
        return route[0].frame_gap if route and route[0] is not None else None

    def send_pairing(self, packet):
        """AXP1 pairing / discovery request to every drone on the link (V2_EXTENSION 42002, target 0)."""
        packet = bytes(packet)[:249]
        self._send(self.encoder.v2_extension_encode(0, 0, 0, PAIRING_MESSAGE_TYPE, list(packet) + [0] * (249 - len(packet))))

    def add_udp_peer(self, system, host, port):
        """Connect from Nearby drones: this drone's MAVLink gateway is at host:port on the IP link."""
        with self.lock:
            self.udp_peers[int(system)] = (str(host), int(port))

    def _send_fleet_frame(self, system, frame):
        self._send(self.encoder.v2_extension_encode(0,system,190,FLEET_MESSAGE_TYPE,list(frame)+[0]*(249-len(frame))),system)

    def _send_heartbeat(self):
        self._send(self.encoder.heartbeat_encode(
            mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0,
            mavlink.MAV_STATE_ACTIVE))

    # MAV_CMD_NAV_RETURN_TO_LAUNCH / MAV_CMD_NAV_LAND (FC guardian -> PX4) and
    # MAV_CMD_COMPONENT_ARM_DISARM with param1 0 = disarm (AERIXIS core -> PX4; PX4 refuses in flight).
    EMERGENCY_COMMANDS = {'RTL': 20, 'LAND': 21, 'DISARM': 400, 'KILL': 400}
    # KILL (2026-12-06): PX4 force disarm, motors stop in flight. param2 21196 is PX4's force value; the onboard gateway
    # routes exactly this (to component 1, naming the system) to the FC guardian.
    EMERGENCY_PARAMS = {'KILL': (0.0, 21196.0)}
    EMERGENCY_TRIES = 5

    def emergency(self, systems, action, reason=''):
        """Operator emergency: COMMAND_LONG RTL or LAND to each aircraft over the telemetry link.

        One command per MAVLink system ID (never broadcast), target component 1 (autopilot): the
        onboard gateway hands these to the FC guardian, which commands PX4 directly and works with
        AERIXIS down (NAV_LAND to component 190 would be an ordinary AERIXIS land). Re-sent every second
        with an increasing confirmation count until that system answers COMMAND_ACK, at most
        EMERGENCY_TRIES times."""
        command = self.EMERGENCY_COMMANDS.get(action)
        if command is None:
            raise ValueError('Emergency action must be RTL, LAND, DISARM or KILL')
        ids = sorted({int(s) for s in systems})
        if not ids or any(not 1 <= s <= 254 for s in ids):
            raise ValueError('Choose at least one aircraft with a MAVLink system ID')
        if not self.any_link_open():
            raise ValueError('Telemetry link is closed; open it in Connect first')
        now = time.time()
        with self.state_lock:
            for sid in ids:
                self.emergency_cmds[sid] = dict(action=action, command=command, state='sending', attempts=0,
                                                result=None, reason=str(reason)[:120], t=now, acked=None)
            self._append_log('ERROR', f"EMERGENCY {action} sent to system(s) {', '.join(map(str, ids))}"
                                      + (f' — {reason}' if reason else ''))
        threading.Thread(target=self._emergency_sender, args=(ids, command, self.EMERGENCY_PARAMS.get(action, (0.0, 0.0)),
                                                              0.3 if action == 'KILL' else 1.0), daemon=True).start()
        return {'ok': True, 'systems': ids, 'action': action}

    FLIGHT_MODES = {'OFFBOARD': 6, 'POSCTL': 3, 'ALTCTL': 2}
    MODE_TRIES = 3

    def set_modes(self, systems, mode):
        """Flight mode for each chosen aircraft (2026-10-25): DO_SET_MODE to its MAVLink system ID.

        OFFBOARD: the onboard gateway asks the AERIXIS core (it streams PX4's setpoints).
        POSCTL / ALTCTL: the gateway commands PX4 directly and forwards PX4's own COMMAND_ACK.
        RTL / LAND use emergency() (FC guardian). Re-sent each second until the aircraft answers."""
        mode = str(mode).upper().strip()
        mode = {'POSITION': 'POSCTL', 'ALTITUDE': 'ALTCTL'}.get(mode, mode)
        main = self.FLIGHT_MODES.get(mode)
        if main is None:
            raise ValueError('Mode must be OFFBOARD, POSCTL or ALTCTL (RTL / LAND use the emergency path)')
        ids = sorted({int(s) for s in systems})
        if not ids or any(not 1 <= s <= 254 for s in ids):
            raise ValueError('Choose at least one aircraft with a MAVLink system ID')
        if not self.any_link_open():
            raise ValueError('Telemetry link is closed; open it in Connect first')
        now = time.time()
        with self.state_lock:
            for sid in ids:
                self.mode_cmds[sid] = dict(mode=mode, state='sending', attempts=0, result=None, t=now, acked=None)
            self._append_log('INFO', f"Flight mode {mode} sent to system(s) {', '.join(map(str, ids))}")
        threading.Thread(target=self._mode_sender, args=(ids, mode, main), daemon=True).start()
        return {'ok': True, 'systems': ids, 'mode': mode}

    # The gateway answers an arm only after its Offboard + Arm service calls (SITL 2026-11-12: ~11 s),
    # so one resend after 8 s and late answers are still taken (a resend repeats the whole arm).
    ARM_TRIES = 2
    ARM_RESEND_S = 8.0
    ARM_RESULTS = {0: 'accepted', 1: 'temporarily rejected', 2: 'denied', 3: 'unsupported', 4: 'failed',
                   5: 'in progress', 6: 'cancelled'}

    def arm(self, systems, on):
        """Arm all / Disarm all (2026-11-12): MAV_CMD_COMPONENT_ARM_DISARM to each aircraft's AERIXIS
        core (component 190), the same path a mission takes (Offboard, then Arm). The onboard gateway
        refuses a disarm in the air. Re-sent each second until the aircraft answers; the answer and
        the armed flag from its heartbeat are in state['arm_cmds']."""
        ids = sorted({int(s) for s in systems})
        if not ids or any(not 1 <= s <= 254 for s in ids):
            raise ValueError('Choose at least one aircraft with a MAVLink system ID')
        if not self.any_link_open():
            raise ValueError('Telemetry link is closed; open it in Connect first')
        action = 'ARM' if on else 'DISARM'
        now = time.time()
        with self.state_lock:
            for sid in ids:
                self.arm_cmds[sid] = dict(action=action, state='sending', attempts=0, result=None, t=now, acked=None)
            self._append_log('WARN' if on else 'INFO', f"{'Arm' if on else 'Disarm'} sent to system(s) {', '.join(map(str, ids))}")
        threading.Thread(target=self._arm_sender, args=(ids, action), daemon=True).start()
        return {'ok': True, 'systems': ids, 'action': action, 't': now}

    def _arm_sender(self, ids, action):
        param1 = 1.0 if action == 'ARM' else 0.0
        for attempt in range(self.ARM_TRIES):
            with self.state_lock:
                pending = [sid for sid in ids if (self.arm_cmds.get(sid) or {}).get('action') == action
                           and self.arm_cmds[sid]['state'] == 'sending']
                for sid in pending:
                    self.arm_cmds[sid]['attempts'] = attempt + 1
            if not pending:
                return
            for sid in pending:
                try:
                    self._send(self.encoder.command_long_encode(
                        sid, 190, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, attempt, param1, 0, 0, 0, 0, 0, 0), sid)
                except Exception as exc:
                    self._append_log('ERROR', f'{action} send to system {sid} failed: {exc}')
            time.sleep(self.ARM_RESEND_S)
        with self.state_lock:
            for sid in ids:
                entry = self.arm_cmds.get(sid)
                if entry and entry['action'] == action and entry['state'] == 'sending':
                    entry['state'] = 'no-answer'
                    self._append_log('ERROR', f'{action} system {sid}: no answer from the aircraft')

    def _mode_sender(self, ids, mode, main):
        for attempt in range(self.MODE_TRIES):
            with self.state_lock:
                pending = [sid for sid in ids if (self.mode_cmds.get(sid) or {}).get('mode') == mode
                           and self.mode_cmds[sid]['state'] == 'sending']
                for sid in pending:
                    self.mode_cmds[sid]['attempts'] = attempt + 1
            if not pending:
                return
            for sid in pending:
                try:
                    self._send(self.encoder.command_long_encode(
                        sid, 190, mavlink.MAV_CMD_DO_SET_MODE, attempt, 1.0, float(main), 0.0, 0, 0, 0, 0), sid)
                except Exception as exc:
                    self._append_log('ERROR', f'Mode send to system {sid} failed: {exc}')
            time.sleep(1.0)
        with self.state_lock:
            for sid in ids:
                entry = self.mode_cmds.get(sid)
                if entry and entry['mode'] == mode and entry['state'] == 'sending':
                    entry['state'] = 'no-answer'
                    self._append_log('ERROR', f'Flight mode {mode} to system {sid}: no answer from the aircraft')

    def _emergency_sender(self, ids, command, params=(0.0, 0.0), period=1.0):
        for attempt in range(self.EMERGENCY_TRIES if period >= 1.0 else int(self.EMERGENCY_TRIES / period)):
            pending = []
            with self.state_lock:
                for sid in ids:
                    entry = self.emergency_cmds.get(sid)
                    # A newer command for this aircraft replaces this one; an ACK ends the retries.
                    if entry and entry['command'] == command and entry['state'] == 'sending':
                        entry['attempts'] = attempt + 1
                        pending.append(sid)
            if not pending:
                return
            for sid in pending:
                try:
                    self._send(self.encoder.command_long_encode(sid, 1, command, attempt, params[0], params[1], 0, 0, 0, 0, 0), sid)
                except Exception as exc:
                    self._append_log('ERROR', f'Emergency send to system {sid} failed: {exc}')
            time.sleep(period)
        with self.state_lock:
            for sid in ids:
                entry = self.emergency_cmds.get(sid)
                if entry and entry['command'] == command and entry['state'] == 'sending':
                    entry['state'] = 'no-ack'
                    self._append_log('ERROR', f'Emergency command {command} to system {sid}: no acknowledgement')

    def set_flight_mode(self, mode_name):
        """Command drone to switch flight mode (OFFBOARD, POSCTL, ALTCTL, MANUAL, RTL)."""
        mode_upper = mode_name.upper().strip()
        custom_main_mode = 6  # default OFFBOARD
        custom_sub_mode = 0

        if mode_upper in ('OFFBOARD', 'OFF_BOARD'):
            custom_main_mode = 6
        elif mode_upper in ('POSCTL', 'POSITION', 'POS'):
            custom_main_mode = 3
        elif mode_upper in ('ALTCTL', 'ALTITUDE', 'ALT'):
            custom_main_mode = 2
        elif mode_upper in ('MANUAL', 'STABILIZED'):
            custom_main_mode = 1
        elif mode_upper in ('RTL', 'RETURN'):
            custom_main_mode = 4
            custom_sub_mode = 5  # AUTO_RTL
        elif mode_upper == 'LAND':
            custom_main_mode = 4
            custom_sub_mode = 6  # AUTO_LAND
        else:
            raise ValueError(f'Unsupported flight mode: {mode_name}')

        # Send MAV_CMD_DO_SET_MODE
        self._send(self.encoder.command_long_encode(
            1, 190, mavlink.MAV_CMD_DO_SET_MODE, 0,
            1.0,  # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            float(custom_main_mode),
            float(custom_sub_mode),
            0.0, 0.0, 0.0, 0.0
        ))

        is_offboard = (custom_main_mode == 6)
        with self.state_lock:
            self.state['flight_mode'] = mode_upper
            self.state['is_offboard'] = is_offboard
            self.state['as2_active'] = is_offboard
            status_msg = (f'Switched to OFFBOARD mode. AERIXIS Autonomous behaviors active.' if is_offboard
                          else f'Switched to {mode_upper} mode. AERIXIS Autonomous behaviors INACTIVE.')
            self._append_log('INFO', f'Flight Mode: {status_msg}')
            self.state['last_command'] = f'Mode -> {mode_upper}'

        return {'ok': True, 'mode': mode_upper, 'is_offboard': is_offboard}

    def _send_mission_item(self, sequence):
        with self.state_lock:
            if self.upload is None or not 0 <= sequence < len(self.upload):
                return
            command, latitude, longitude, altitude = self.upload[sequence]
            total = len(self.upload)
        self._send(self.encoder.mission_item_int_encode(
            1, 190, sequence, mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            command, int(sequence == 0), 1, 0, 0, 0, 0,
            int(latitude * 1e7), int(longitude * 1e7), altitude))
        with self.state_lock:
            self.state['mission_message'] = f'Sending item {sequence + 1}/{total}'

    def positions(self):
        """Latest GLOBAL_POSITION_INT of every aircraft: {sid: {lat, lon, alt, vn, ve, vd, hdg, age_s}}."""
        now = time.time()
        out = {}
        for sid, e in list(self.systems.items()):
            pos = e.get('pos')
            if pos and now - pos[7] < 10:
                lat, lon, alt, vn, ve, vd, hdg, t = pos
                out[str(sid)] = dict(lat=lat, lon=lon, alt=round(alt, 2), vn=vn, ve=ve, vd=vd, hdg=hdg, age_s=round(now - t, 2), t=t)
        return {'positions': out, 'server_time': now}

    def _system(self, sid):
        entry = self.systems.get(sid)
        if entry is None:
            entry = self.systems[sid] = dict(rx_bytes=0, rx_packets=0, tx_bytes=0, tx_packets=0, last_rx=0.0,
                                             hb=deque(maxlen=10), last_calc=time.monotonic(), last_rxb=0, last_txb=0,
                                             rx_rate=0.0, tx_rate=0.0,
                                             # link quality (2026-11-19): MAVLink sequence numbers per component;
                                             # a gap = packets lost on the way from this aircraft
                                             seq={}, rx_times=deque(maxlen=4000), lost=deque(maxlen=4000))
        return entry

    LINK_WINDOW_S = 10.0

    def _link_quality(self, e, now):
        """(percent, received, lost) of this aircraft's packets over the last LINK_WINDOW_S (2026-11-19).
        0 % when nothing arrived for 3 s; None before any packet."""
        if not e['last_rx']:
            return None, 0, 0
        cutoff = now - self.LINK_WINDOW_S
        got = sum(1 for t in e['rx_times'] if t >= cutoff)
        lost = sum(n for t, n in e['lost'] if t >= cutoff)
        if now - e['last_rx'] > 3.0:
            return 0, got, lost
        return (round(100.0 * got / (got + lost)) if got + lost else None), got, lost

    def _follow_drone(self, sender, message):
        """Field UDP link: send to where the drone's heartbeats come from (2026-11-20). A wrong saved "Drone IP"
        (or a changed address) left the GCS sending requests nowhere while telemetry still arrived - "link 100 %"
        but mission manager ERROR. Moves only after 3 heartbeats from one new address while the configured one
        has been silent for 5 s, so several drones on one network never make it jump back and forth."""
        if getattr(self, 'mode', None) != 'real' or self.conn_type != 'udp' or not self.udp_gateway:
            return
        now = time.monotonic()
        if sender[0] == self.udp_gateway[0]:
            self._target_heard = now; self._new_sender = None; self._new_sender_hb = 0
            return
        if message.get_type() != 'HEARTBEAT' or sender[0] in self.LOOPBACK or now - self._target_heard < 5.0:
            return
        if self._new_sender != sender:
            self._new_sender, self._new_sender_hb = sender, 0
        self._new_sender_hb += 1
        if self._new_sender_hb < 3:
            return
        old = self.udp_gateway
        self.udp_gateway = (sender[0], int(sender[1]))
        self._target_heard = now; self._new_sender = None; self._new_sender_hb = 0
        with self.state_lock:
            self.state['connection'] = dict(self.state['connection'], target=f'{sender[0]}:{sender[1]}')
        self._append_log('INFO', f'Drone heard at {sender[0]}:{sender[1]}; link moved there from {old[0]}:{old[1]} '
                                 '(nothing answered at the old address)')
        if self.on_retarget is not None:
            try:
                self.on_retarget(sender[0], int(sender[1]))
            except Exception:
                pass

    def _handle(self, message):
        message_type = message.get_type()
        if message_type == 'BAD_DATA':        # damaged radio bytes (robust parsing): count, never handle
            self.rx_bad += 1
            return
        try:
            entry = self._system(int(message.get_srcSystem()))
            entry['rx_bytes'] += len(message.get_msgbuf()); entry['rx_packets'] += 1
            now = time.monotonic(); comp = int(message.get_srcComponent()); seq = int(message.get_seq())
            if entry['last_rx'] and now - entry['last_rx'] > 5.0 and self.on_link_back is not None:
                try:
                    self.on_link_back(int(message.get_srcSystem()))
                except Exception:
                    pass
            last = entry['seq'].get(comp)
            # A gap in the sequence = lost packets. Not after a silence (link restarted) and not a huge gap
            # (duplicate / restarted sender).
            if last is not None and entry['last_rx'] and now - entry['last_rx'] < 5.0:
                gap = (seq - last - 1) & 0xFF
                if 0 < gap < 128:
                    entry['lost'].append((now, gap))
            entry['seq'][comp] = seq
            entry['rx_times'].append(now)
            entry['last_rx'] = now
            if message_type == 'HEARTBEAT':
                entry['hb'].append(entry['last_rx'])
        except Exception:
            pass
        if message_type == 'V2_EXTENSION' and message.message_type == PAIRING_MESSAGE_TYPE:
            if message.target_system == 255 and self.on_pairing is not None:
                try:
                    self.on_pairing(bytes(message.payload))
                except Exception:
                    pass
            return
        if message_type == 'V2_EXTENSION' and message.message_type == FLEET_MESSAGE_TYPE:
            if message.target_system == 255 and message.target_component == 190:
                self.fleet_radio.receive(message.get_srcSystem(),bytes(message.payload))
            return
        with self.state_lock:
            self.state['last_seen'] = time.monotonic()
            if message_type == 'HEARTBEAT':
                now_hb = time.monotonic()
                self.state['gateway_heartbeat'] = now_hb
                self.heartbeat_times.append(now_hb)
                armed = bool(message.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if self.state.get('armed') is not None and armed != self.state.get('armed'):
                    status_str = 'ARMED (Motors Live)' if armed else 'DISARMED'
                    self._append_log('INFO', f'Vehicle telemetry: Status changed to {status_str}')
                    if not armed and self.state.get('mission_active'):
                        self.state['mission_active'] = False
                        self.state['mission_message'] = 'Mission complete (Landed)'
                self.state['armed'] = armed

                # Parse PX4 / AERIXIS flight mode from heartbeat custom_mode
                custom_main = (message.custom_mode >> 16) & 0xFF
                if custom_main == 6:
                    detected_mode = 'OFFBOARD'
                elif custom_main == 3:
                    detected_mode = 'POSCTL'
                elif custom_main == 2:
                    detected_mode = 'ALTCTL'
                elif custom_main == 1:
                    detected_mode = 'MANUAL'
                elif custom_main == 4:
                    sub = (message.custom_mode >> 24) & 0xFF
                    sub_names = {1: 'READY', 2: 'TAKEOFF', 3: 'LOITER', 4: 'MISSION', 5: 'RTL', 6: 'LAND'}
                    detected_mode = f'AUTO_{sub_names.get(sub, "AUTO")}'
                elif bool(message.base_mode & mavlink.MAV_MODE_FLAG_GUIDED_ENABLED):
                    detected_mode = 'OFFBOARD'
                else:
                    detected_mode = self.state.get('flight_mode', 'OFFBOARD')

                if detected_mode != self.state.get('flight_mode'):
                    is_off = (detected_mode == 'OFFBOARD')
                    self.state['flight_mode'] = detected_mode
                    self.state['is_offboard'] = is_off
                    self.state['as2_active'] = is_off
                    self._append_log('INFO', f'Autopilot telemetry: Active flight mode is {detected_mode}')

                self.state['mode'] = f'AERIXIS / {detected_mode}'

            elif message_type == 'STATUSTEXT':
                self._handle_status_text(message)
            elif message_type == 'GLOBAL_POSITION_INT':
                # Per aircraft (2026-12-05): the gateway sends this at 2 Hz with velocity; the Operations map
                # glides each drone between fixes instead of jumping every ~2.5 s with the full status.
                entry = self._system(int(message.get_srcSystem()))
                entry['pos'] = (message.lat / 1e7, message.lon / 1e7, message.relative_alt / 1000.0,
                                message.vx / 100.0, message.vy / 100.0, message.vz / 100.0,
                                None if message.hdg == 65535 else message.hdg / 100.0, time.time())
                self.state.update({
                    'latitude': message.lat / 1e7,
                    'longitude': message.lon / 1e7,
                    'altitude': message.relative_alt / 1000.0,
                    'absolute_altitude': message.alt / 1000.0,
                })
            elif message_type == 'MISSION_CURRENT':
                self.state['mission_sequence'] = int(message.seq)
                total = getattr(message, 'total', 0) or self.state.get('mission_total', 0)
                if total:
                    self.state['mission_total'] = total
                    complete = int(message.seq) >= total or (not self.state.get('armed', False) and int(message.seq) > 0)
                    self.state['mission_active'] = not complete
                    self.state['mission_message'] = ('Mission complete (Landed)' if complete
                                                     else f'AERIXIS executing item {message.seq + 1}/{total}')
            elif message_type in ('MISSION_REQUEST_INT', 'MISSION_REQUEST'):
                requested = int(message.seq)
                if self.upload is not None:
                    self._send_mission_item(requested)
            elif message_type == 'MISSION_ACK':
                was_uploading = self.upload is not None
                self.upload = None
                if int(message.type) == mavlink.MAV_MISSION_ACCEPTED:
                    if was_uploading:
                        self.state['mission_message'] = 'Mission submitted to AERIXIS'
                    elif self.stop_pending:
                        self.state['mission_message'] = 'Mission stop accepted by AERIXIS'
                    self.state['mission_active'] = was_uploading
                    self.stop_pending = False
                else:
                    self.state['mission_message'] = f'Mission rejected (MAVLink result {message.type})'
                    if was_uploading:
                        self.state['mission_active'] = False
            elif message_type == 'COMMAND_ACK':
                result = ('accepted' if message.result == mavlink.MAV_RESULT_ACCEPTED
                          else f'result {message.result}')
                self.state['last_command'] = f'Command {message.command}: {result}'
                mode_entry = self.mode_cmds.get(int(message.get_srcSystem()))
                if int(message.command) == mavlink.MAV_CMD_DO_SET_MODE and mode_entry and mode_entry['state'] in ('sending', 'sent'):
                    # IN_PROGRESS = handed to PX4 (its own answer follows); then PX4's result.
                    mode_entry['result'] = int(message.result)
                    mode_entry['acked'] = time.time()
                    names = {0: 'accepted', 1: 'temporarily rejected', 2: 'denied', 3: 'unsupported', 4: 'failed', 6: 'cancelled'}
                    if message.result == 5:
                        mode_entry['state'] = 'sent'
                    else:
                        mode_entry['state'] = 'accepted' if message.result == 0 else 'refused'
                        self._append_log('INFO' if message.result == 0 else 'ERROR',
                                         f"Flight mode {mode_entry['mode']} system {message.get_srcSystem()}: "
                                         f"{names.get(int(message.result), 'result %d' % message.result)}"
                                         + ('' if message.result == 0 else ' (PX4 needs RC sticks/joystick for POSCTL/ALTCTL, a valid position for POSCTL)'))
                arm_entry = self.arm_cmds.get(int(message.get_srcSystem()))
                if (int(message.command) == mavlink.MAV_CMD_COMPONENT_ARM_DISARM and arm_entry
                        and arm_entry['state'] in ('sending', 'no-answer') and message.get_srcComponent() == 190
                        and time.time() - arm_entry['t'] < 60):
                    arm_entry['result'] = int(message.result)
                    arm_entry['acked'] = time.time()
                    # IN_PROGRESS: the drone is still arming (a resend reached it): keep waiting.
                    arm_entry['state'] = ('accepted' if message.result == 0 else 'sending' if message.result == 5
                                          else 'refused')
                    arm_entry['reason'] = self.ARM_RESULTS.get(int(message.result), 'result %d' % message.result)
                    self._append_log('INFO' if message.result == 0 else 'ERROR',
                                     f"{arm_entry['action']} system {message.get_srcSystem()}: {arm_entry['reason']}")
                entry = self.emergency_cmds.get(int(message.get_srcSystem()))
                if entry and entry['command'] == int(message.command) and entry['state'] == 'sending':
                    # ACCEPTED / IN_PROGRESS = handed to the FC guardian; DENIED = not airborne (nothing to
                    # do); FAILED / other = refused (guardian not running, no PX4 link) — operator must see it.
                    entry['result'] = int(message.result)
                    entry['state'] = ('accepted' if message.result in (0, 5) else
                                      'on-ground' if message.result == 2 and entry['action'] != 'DISARM' else 'refused')
                    entry['acked'] = time.time()
                    self._append_log('INFO' if entry['state'] == 'accepted' else 'ERROR',
                                     f"Emergency {entry['action']} system {message.get_srcSystem()}: {entry['state']} (MAV_RESULT {message.result})")

    def _loop(self):
        # 2026-11-18: one unexpected exception (a read racing "Close") killed this thread and the GCS
        # never read the radio again although the radio delivered data. The loop must never die.
        while self.running:
            try:
                self._loop_once()
            except Exception as exc:
                self._append_log('ERROR', f'MAVLink link loop error (continuing): {exc!r}')
                time.sleep(0.2)

    def _loop_once(self):
        now = time.monotonic()
        if now - self.heartbeat_timestamp >= 1.0:
            try:
                self._send_heartbeat()
                self.heartbeat_timestamp = now
            except Exception:
                pass

        # 1. Check local diagnostics socket
        try:
            for _ in range(200):
                try:
                    packet, _ = osnet.recv_nowait(self.diagnostics_socket, 4096)
                    if getattr(self, 'mode', None) == 'real':
                        continue    # local diagnostics come from the simulation only
                except (BlockingIOError, InterruptedError):
                    break
                self.rx_bytes += len(packet)
                self.rx_packets += 1
                self._handle_external_log(packet)
        except Exception:
            pass

        # 2. Check main MAVLink transport (Serial or UDP)
        if self.conn_type == 'serial' and self.serial_wanted and self.serial_conn is None:
            self._reopen_serial(now)
            time.sleep(0.05)
        elif self.conn_type == 'serial' and self.serial_conn and self.serial_failed is not None:
            self._serial_lost(self.serial_failed)
        elif self.conn_type == 'serial' and self.serial_conn and self.serial_conn.is_open:
            conn = self.serial_conn
            try:
                raw = conn.read(conn.in_waiting or 1)
            except Exception as exc:
                raw = b''
                # Closed by the operator meanwhile (Close / reconnect: fd is None -> TypeError): not a loss.
                if conn is self.serial_conn and self.serial_wanted and conn.is_open:
                    self._serial_lost(exc)
            try:
                if raw:
                    self.rx_bytes += len(raw)      # radio RX was never counted: Links showed 0 KB/s
                    frames = self._radio_frames(raw)
                    self.rx_packets += len(frames)
                    self._deliver(frames)
            except Exception:
                time.sleep(0.02)
        elif self.conn_type == 'udp' and self.socket:
            try:
                readable, _, _ = select.select([self.socket], [], [], 0.05)
                # Drain every queued datagram: reading one per loop pass fell behind the
                # gateway's telemetry rate, and fleet replies then arrived seconds late.
                for _ in range(500 if readable else 0):
                    try:
                        datagram, sender = osnet.recv_nowait(self.socket)     # also on Windows (2026-12-24)
                    except (BlockingIOError, InterruptedError):
                        break
                    self.rx_bytes += len(datagram)
                    self.rx_packets += 1
                    with self.lock:
                        for msg in self.encoder.parse_buffer(datagram) or []:
                            if self._ground_station(msg):
                                continue
                            source = 0 if msg.get_type() == 'BAD_DATA' else int(msg.get_srcSystem())
                            if 0 < source < 255 and not self._claim(source, None):
                                continue          # this drone is on an extra link
                            self._handled(msg)
                            self._follow_drone(sender, msg)
                            src = msg.get_srcSystem() if msg.get_type() != 'BAD_DATA' else 0
                            if 0 < src < 255 and self.udp_peers.get(src) != sender and msg.get_type() == 'HEARTBEAT':
                                self.udp_peers[src] = sender      # where this drone talks from
            except Exception:
                time.sleep(0.02)
        else:
            time.sleep(0.05)

    def _radio_frames(self, raw):
        """MAVLink messages from radio bytes, resynchronising after damage (2026-11-18).

        A radio drops bytes now and then. pymavlink, even in robust mode, then reads a cut-short frame
        to its announced length, swallowing the start of the next good frame (22 of 33 intact frames
        recovered on a real capture). Here a frame with a bad checksum costs one byte: the scan moves
        one byte on and finds the next frame start, so every intact frame is decoded."""
        out, self.rx_buf, bad = scan_frames(self.encoder.decode, self.rx_buf + raw)
        self.rx_bad += bad
        return out

    def _serial_lost(self, exc):
        """The radio vanished from USB (unplugged, cable, brown-out): drop the dead handle; the loop
        reopens the radio when it is back."""
        with self.lock:
            conn, self.serial_conn = self.serial_conn, None
            self.serial_failed = None
            try:
                conn.close()
            except Exception:
                pass
            with self.state_lock:
                self.state['connected'] = False
        self._append_log('WARN', f'Telemetry radio lost on {self.serial_port} ({exc}); reopening when it is back')

    def _reopen_serial(self, now):
        if now < self.serial_retry_t:
            return
        self.serial_retry_t = now + 1.0
        # Only the SAME radio: _init_serial stored its /dev/serial/by-id name, which survives a replug
        # (ttyUSB0 -> ttyUSB1). Never another device (an FC plugged in for QGC must not get GCS traffic).
        port = self.serial_port
        if not osnet.serial_present(port):
            return
        try:
            conn = serial.Serial(port, baudrate=self.serial_baud, timeout=0.05, write_timeout=SERIAL_WRITE_TIMEOUT_S)
        except (OSError, serial.SerialException):
            return
        with self.lock:
            if not self.serial_wanted or self.serial_conn is not None:
                conn.close()
                return
            self.serial_conn, self.serial_port = conn, port
            self.rx_buf = b''
            self.serial_failed = None
            with self.state_lock:
                self.state['connection'] = {'type': 'serial', 'target': port,
                                            'baud': self.serial_baud, 'listen_port': None}
        self._append_log('INFO', f'Telemetry radio back: reopened {port} @ {self.serial_baud} baud')

    def close(self):
        self.running = False
        if self.extra is not None:
            self.extra.close()
        self.worker.join(timeout=1.0)
        with self.lock:
            if self.serial_conn:
                try: self.serial_conn.close()
                except Exception: pass
            if self.socket:
                try: self.socket.close()
                except Exception: pass
            try: self.diagnostics_socket.close()
            except Exception: pass
