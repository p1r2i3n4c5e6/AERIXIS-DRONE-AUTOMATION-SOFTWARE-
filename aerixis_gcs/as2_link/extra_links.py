"""More drone links beside the main one (2026-12-23): one HM30 on the LAN plus one SIYI MK15 per other drone.

Each MK15 controller is its own radio with its own cable (upgrade port = serial) or its own network (Wi-Fi
hotspot = UDP to that drone's Pi). MavlinkBridge keeps its main link; every link here has its own reader,
writer and frame buffer, so a stuck or unplugged one never delays the others. Which drone is on which link is
learned from the MAVLink system ID it talks with (MavlinkBridge._claim), so USB cables may be swapped freely.

Field mode only: the simulation never opens these. Saved in <config>/extra_links.json, reopened at GCS start.
"""
import glob
import json
import os
import queue
import socket
import threading
import time

import osnet

try:
    import serial
except ImportError:
    serial = None

BAUDS = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)
MAX_LINKS = 8
WRITE_TIMEOUT_S = 0.3
RETRY_S = 1.0


def scan_frames(decode, buf):
    """(messages, rest, damaged) from a byte stream, resynchronising after damage (2026-11-18).

    A radio drops bytes now and then. pymavlink, even in robust mode, then reads a cut-short frame to its
    announced length, swallowing the start of the next good frame (22 of 33 intact frames recovered on a real
    capture). Here a frame with a bad checksum costs one byte: the scan moves one byte on and finds the next
    frame start, so every intact frame is decoded."""
    out, bad, i, n = [], 0, 0, len(buf)
    while i < n:
        j1, j2 = buf.find(b'\xfd', i), buf.find(b'\xfe', i)
        j = min(x for x in (j1, j2, n) if x >= 0)
        if j >= n:
            i = n
            break
        if buf[j] == 0xfd:
            if n - j < 10:
                i = j
                break
            flags = buf[j + 2]
            if flags & ~1 or buf[j + 3] & ~1:       # unknown incompat/compat flags: not a frame start
                bad += 1
                i = j + 1
                continue
            size = 12 + buf[j + 1] + (13 if flags & 1 else 0)
        else:
            if n - j < 6:
                i = j
                break
            size = 8 + buf[j + 1]
        if n - j < size:
            i = j                                   # wait for the rest of this frame
            break
        try:
            msg = decode(bytearray(buf[j:j + size]))
        except Exception:
            bad += 1
            i = j + 1                               # damaged: resync one byte later
            continue
        if msg.get_type().startswith('UNKNOWN_'):   # no checksum possible: junk, not a frame
            bad += 1
            i = j + 1
            continue
        out.append(msg)
        i = j + size
    return out, buf[i:][-4096:], bad


def socket_path(port):
    """The name of the USB socket a serial port is plugged into (/dev/serial/by-path/...). Several MK15s can
    report the same USB serial number, and then /dev/serial/by-id points to only one of them."""
    try:
        real = os.path.realpath(port)
        for folder in ('by-path', 'by-id'):
            for link in sorted(glob.glob(f'/dev/serial/{folder}/*')):
                if os.path.realpath(link) == real:
                    return link
    except OSError:
        pass
    return port


class ExtraLink:
    """One more link: a serial port or a UDP address, with its own reader and writer threads."""

    def __init__(self, bridge, config, new_parser):
        self.bridge, self.config = bridge, config
        self.type = config['type']
        self.id, self.label = config['id'], config['label']
        self.host = config.get('host')
        self.decode = new_parser().decode
        self.conn = None
        self.error = 'opening'
        self.rx_bytes = self.tx_bytes = self.dropped = self.bad = 0
        self.last_rx = 0.0
        self._rate = (time.monotonic(), 0, 0, 0.0, 0.0)
        self.queue = queue.Queue(maxsize=400)
        self.running = True
        self.lock = threading.Lock()          # guards conn against closing while the reader opens it
        self.threads = [threading.Thread(target=self._read_loop, name='link-rx ' + self.label, daemon=True),
                        threading.Thread(target=self._write_loop, name='link-tx ' + self.label, daemon=True)]
        for thread in self.threads:
            thread.start()

    @property
    def is_open(self):
        return self.conn is not None

    @property
    def frame_gap(self):
        """Pause between request frames: a slow radio's buffer overflows without it."""
        return 0.1 if self.type == 'serial' and self.config['baud'] <= 57600 else 0.04

    def send(self, packed):
        """Never blocks: the writer thread does the write. False = not sent (link down or its queue full)."""
        if self.conn is None:
            return False
        try:
            self.queue.put_nowait(packed)
            return True
        except queue.Full:
            self.dropped += 1
            return False

    def _open(self):
        if self.type == 'serial':
            # exclusive: two links must never read the same port and steal each other's bytes.
            return serial.Serial(self.config['port'], baudrate=self.config['baud'], timeout=0.05,
                                 write_timeout=WRITE_TIMEOUT_S, exclusive=True)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('0.0.0.0', 0))
        sock.settimeout(0.2)
        return sock

    def _lost(self, conn, exc):
        if self.conn is conn:
            self.conn = None
            self.error = str(exc)[:200] or exc.__class__.__name__
            self.bridge._append_log('WARN', f'{self.label}: link lost ({self.error}); reopening when it is back')
        try:
            conn.close()
        except Exception:
            pass

    def _read_loop(self):
        rest = b''
        while self.running:
            conn = self.conn
            if conn is None:
                try:
                    conn = self._open()
                except Exception as exc:
                    self.error = ('not plugged in' if self.type == 'serial' and not osnet.serial_present(self.config['port'])
                                  else str(exc)[:200])
                    time.sleep(RETRY_S)
                    continue
                rest = b''
                while not self.queue.empty():        # nothing old after a reconnect
                    try:
                        self.queue.get_nowait()
                    except queue.Empty:
                        break
                # Closed (Simulation mode, Remove) while this thread was opening the port: hand it straight back
                # instead of keeping it open and locked until the link object is garbage collected (2026-12-24).
                with self.lock:
                    if not self.running:
                        conn.close()
                        break
                    self.conn, self.error = conn, ''
                self.bridge._append_log('INFO', f'{self.label}: link open ({self.target})')
            try:
                if self.type == 'serial':
                    raw = conn.read(conn.in_waiting or 1)
                else:
                    try:
                        raw = conn.recv(65535)
                    except socket.timeout:
                        continue
            except Exception as exc:
                if not self.running:
                    break
                if self.type == 'udp' and isinstance(exc, ConnectionError):
                    continue
                self._lost(conn, exc)
                continue
            if not raw:
                continue
            self.rx_bytes += len(raw)
            frames, rest, bad = scan_frames(self.decode, rest + raw)
            self.bad += bad
            if frames:
                self.last_rx = time.monotonic()
                self.bridge._deliver(frames, self)

    def _write_loop(self):
        while self.running:
            try:
                packed = self.queue.get(timeout=0.3)
            except queue.Empty:
                continue
            conn = self.conn
            if conn is None:
                continue
            try:
                if self.type == 'serial':
                    conn.write(packed)
                else:
                    conn.sendto(packed, (self.config['host'], self.config['port']))
                    self.error = ''
                self.tx_bytes += len(packed)
            except Exception as exc:
                self.dropped += 1
                if self.type == 'udp':
                    self.error = str(exc)[:200]      # network not there yet: keep trying
                elif not isinstance(exc, serial.SerialTimeoutException):
                    self._lost(conn, exc)

    @property
    def target(self):
        return (f"{self.config['port']} @ {self.config['baud']}" if self.type == 'serial'
                else f"{self.config['host']}:{self.config['port']}")

    def snapshot(self, now, systems):
        at, rx, tx, rx_rate, tx_rate = self._rate
        if now - at >= 1.0:
            rx_rate, tx_rate = ((self.rx_bytes - rx) / 1024 / (now - at), (self.tx_bytes - tx) / 1024 / (now - at))
            self._rate = (now, self.rx_bytes, self.tx_bytes, rx_rate, tx_rate)
        age = now - self.last_rx if self.last_rx else None
        return dict(id=self.id, label=self.label, type=self.type, target=self.target, open=self.is_open,
                    error=self.error, alive=age is not None and age < 3.0, age_s=None if age is None else round(age, 1),
                    systems=systems, rx_rate=round(rx_rate, 2), tx_rate=round(tx_rate, 2),
                    dropped=self.dropped, damaged=self.bad)

    def close(self):
        with self.lock:
            self.running = False
            conn, self.conn = self.conn, None
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass
        for thread in self.threads:
            if thread is not threading.current_thread():
                thread.join(timeout=1.0)


class ExtraLinks:
    """The saved list of extra links and the open ones (only in Field mode)."""

    def __init__(self, bridge, path, new_parser):
        self.bridge, self.path, self.new_parser = bridge, str(path), new_parser
        self.lock = threading.RLock()
        self.active = False
        self.links = {}
        self.configs = {}
        try:
            with open(self.path) as stream:
                saved = json.load(stream)
        except (OSError, ValueError):
            saved = []
        for item in saved if isinstance(saved, list) else []:
            try:
                config = self._clean(item)
                self.configs[config['id']] = config
            except (ValueError, TypeError, AttributeError):
                pass                                  # a damaged entry never stops the GCS

    def _clean(self, data):
        kind = str(data.get('type') or 'serial')
        if kind == 'serial':
            if serial is None:
                raise ValueError('pyserial is not installed on this computer')
            port = str(data.get('port') or '').strip()
            if not port:
                raise ValueError('Choose the USB port')
            port = socket_path(port)
            baud = int(data.get('baud') or 230400)
            if baud not in BAUDS:
                raise ValueError('Baud must be one of ' + ', '.join(map(str, BAUDS)))
            config = dict(id='serial:' + port, type='serial', port=port, baud=baud)
        elif kind == 'udp':
            host = str(data.get('host') or '').strip()
            port = int(data.get('port') or 14550)
            if not host or any(c.isspace() for c in host):
                raise ValueError("Enter the drone's IP address, e.g. 192.168.144.21")
            if not 1024 <= port <= 65535:
                raise ValueError('UDP port must be between 1024 and 65535')
            config = dict(id=f'udp:{host}:{port}', type='udp', host=host, port=port)
        else:
            raise ValueError('Link type must be serial or udp')
        config['label'] = str(data.get('label') or '').strip()[:40] or (
            'MK15 USB' if kind == 'serial' else 'Drone ' + config['host'])
        return config

    def _save(self):
        tmp = self.path + '.tmp'
        with open(tmp, 'w') as stream:
            json.dump(list(self.configs.values()), stream, indent=1)
        os.replace(tmp, self.path)

    def _start(self, config):
        self.links[config['id']] = ExtraLink(self.bridge, config, self.new_parser)

    def add(self, data):
        if getattr(self.bridge, 'mode', None) == 'sim':
            raise ValueError('Extra drone links are for Field mode')
        config = self._clean(data)
        self.bridge.check_extra_link(config)
        with self.lock:
            if config['id'] in self.configs:
                raise ValueError(f"{config.get('port') if config['type'] == 'serial' else config['host']} is already in the list")
            if len(self.configs) >= MAX_LINKS:
                raise ValueError(f'Up to {MAX_LINKS} extra links')
            self.configs[config['id']] = config
            self._save()
            if self.active:
                self._start(config)
        return {'ok': True, 'id': config['id'], 'label': config['label']}

    def remove(self, link_id):
        with self.lock:
            if link_id not in self.configs:
                raise ValueError('Unknown link')
            self.configs.pop(link_id)
            self._save()
            link = self.links.pop(link_id, None)
        if link is not None:
            link.close()
            self.bridge.forget_link(link)
        return {'ok': True}

    def set_active(self, active):
        """Field mode opens the saved links, Simulation closes them."""
        with self.lock:
            if active == self.active:
                return
            self.active = active
            if active:
                for config in self.configs.values():
                    self._start(config)
                return
            closing, self.links = list(self.links.values()), {}
        for link in closing:
            link.close()
            self.bridge.forget_link(link)

    def open_links(self):
        return [link for link in list(self.links.values()) if link.is_open]

    def uses_port(self, port):
        real = os.path.realpath(port)
        return any(c['type'] == 'serial' and os.path.realpath(c['port']) == real for c in self.configs.values())

    def snapshot(self, systems_of):
        now = time.monotonic()
        with self.lock:
            return [self.links[i].snapshot(now, systems_of(self.links[i])) if i in self.links else
                    dict(id=i, label=c['label'], type=c['type'], target=c.get('host') or c['port'], open=False,
                         error='closed (Simulation mode)', alive=False, age_s=None, systems=[], rx_rate=0, tx_rate=0,
                         dropped=0, damaged=0)
                    for i, c in self.configs.items()]

    def close(self):
        with self.lock:
            closing, self.links, self.active = list(self.links.values()), {}, False
        for link in closing:
            link.close()
