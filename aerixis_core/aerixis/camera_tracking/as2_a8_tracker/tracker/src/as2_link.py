"""AERIXIS link for the A8 tracker: measured gimbal attitude and onboard mission commands.

Kept separate from hybrid_tracker.py so the tracking pipeline itself is unchanged.

* AttitudeReader asks the SIYI camera for attitude (CMD 0x0D) on its own UDP socket,
  so it never shares a socket with the rate controller. It is read-only.
* ControlPort receives JSON commands from the ROS bridge on 127.0.0.1 only:
    {"cmd": "release", "suppress_s": 8}   drop the current selection, no new lock for N s
    {"cmd": "suppress", "seconds": 5}     report detections but never lock/steer for N s
    {"cmd": "resume"}                      end suppression now (selection starts fresh)
    {"cmd": "set_attitude", "yaw": 0, "pitch": -45}
                                           absolute gimbal angle (CMD 0x0E), only while
                                           no person is locked
    {"cmd": "record", "on": true, "name": "L3"}
                                           record the camera video (MissionRecorder) while a
                                           person is tracked; "on": false stops it
* Angle commands go through AttitudeReader's socket. The rate controller is paused for
  the duration of the move so its zero-rate packets cannot cancel it.
"""
import json
import os
import re
import socket
import struct
import threading
import time

from siyi_startup import packet, replies

CONTROL_PORT = 9091
ATTITUDE_HZ = 10.0
ATTITUDE_MAX_AGE_S = 0.5


class AttitudeReader:
    """SIYI attitude (0x0D) at rate_hz, one query in flight.

    2026-11-17: the A8 mini answers to the UDP port that sent it the LATEST packet, not to the port that
    asked. With its own socket the reader lost the answer whenever the gimbal controller was sending
    speed commands (46/s from another port): live 'fresh' only 20 of 49 times, ages up to 1.6 s, and the
    controller's socket filled with unread replies. Pass the controller's socket as ``sock`` so queries
    and speed commands share one port; this thread is then the one that reads it (it drains the 0x07
    acknowledgements too). start=False delays reading until the caller's own use of the socket (the
    start-up centre check) is over."""

    def __init__(self, siyi_ip, siyi_port=37260, enabled=True, rate_hz=ATTITUDE_HZ, sock=None, start=True):
        self.address = (siyi_ip, int(siyi_port))
        self.enabled = enabled
        self.period = 1.0 / max(1.0, float(rate_hz))
        self.lock = threading.Lock()
        self.sample = None
        self.seq = 0x4000
        self.pending = None       # send time of the one attitude query in flight
        self.quiet_until = 0.0    # after a lost reply: ignore replies until then
        self.owns_sock = sock is None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if sock is None else sock
        self.sock.settimeout(0.02)
        self.running = enabled
        self.thread = threading.Thread(target=self._loop, name='a8-attitude', daemon=True)
        if enabled and start:
            self.thread.start()

    def start(self):
        """Start reading (when created with start=False)."""
        if self.running and not self.thread.is_alive():
            self.sock.settimeout(0.02)
            self.thread.start()

    def _next(self):
        self.seq = (self.seq + 1) & 0xffff
        return self.seq

    def _loop(self):
        next_query = 0.0
        while self.running:
            now = time.monotonic()
            if self.pending is not None and now - self.pending > 0.5:
                self.pending, self.quiet_until = None, now + 0.5
            if self.pending is None and now >= next_query and now >= self.quiet_until:
                seq = self._next()
                try:
                    self.sock.sendto(packet(0x0D, sequence=seq), self.address)
                    self.pending = now
                except OSError:
                    pass
                next_query = now + self.period
            try:
                data, sender = self.sock.recvfrom(4096)
            except (socket.timeout, BlockingIOError):
                continue
            except OSError:
                time.sleep(0.05)
                continue
            if sender != self.address:
                continue
            for command, seq, payload in replies(data):
                if command != 0x0D or len(payload) != 12:
                    continue
                # Not matched by sequence number: A8 mini firmware replies with its own counter
                # (2026-10-23), so a number match never produced a sample. One query in flight:
                # its reply is unambiguous; lost after 0.5 s, replies are ignored for 0.5 s more.
                if self.pending is None:
                    continue
                sent, self.pending = self.pending, None
                if time.monotonic() - sent > 0.5:
                    continue
                yaw, pitch, roll, yaw_rate, pitch_rate, roll_rate = [
                    v / 10.0 for v in struct.unpack('<6h', payload)]
                with self.lock:
                    self.sample = dict(yaw=(yaw + 180.0) % 360.0 - 180.0, pitch=pitch, roll=roll,
                                       yaw_rate=yaw_rate, pitch_rate=pitch_rate,
                                       roll_rate=roll_rate, t=time.monotonic(),
                                       round_trip_s=time.monotonic() - sent)

    def latest(self):
        with self.lock:
            sample = dict(self.sample) if self.sample else None
        if sample is None:
            return None
        sample['age_s'] = round(time.monotonic() - sample.pop('t'), 3)
        return sample

    def set_angle(self, yaw_deg, pitch_deg):
        yaw = max(-135.0, min(135.0, float(yaw_deg)))
        pitch = max(-90.0, min(25.0, float(pitch_deg)))
        data = struct.pack('<hh', int(round(yaw * 10)), int(round(pitch * 10)))
        self.sock.sendto(packet(0x0E, data, self._next()), self.address)
        return yaw, pitch

    def close(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=0.5)
        if self.owns_sock:          # a shared socket belongs to the gimbal controller
            self.sock.close()


class MotorWatchdog:
    """Gimbal answers but its motors do not move (A8 mini, gimbal firmware 0.3.7, 2026-11-04): the
    camera kept replying to attitude queries and ACKed "centre", but the angle never changed until
    a power cycle. Fault when the gimbal was told to turn (speed >= MIN_UNITS, or an absolute angle
    more than MIN_ANGLE_DEG away) for WINDOW_S and the measured angle moved less than STILL_DEG.
    Latched: reported once, then kept in the telemetry until the tracker restarts."""
    MIN_UNITS = 15
    MIN_ANGLE_DEG = 5.0
    WINDOW_S = 3.0
    STILL_DEG = 0.5

    def __init__(self):
        self.since = None          # when the current "should be moving" period started
        self.ref = None            # attitude (yaw, pitch) at that moment
        self.fault = ''
        self.reported = False

    def update(self, now, units, attitude, angle_target=None):
        """units: last speed command (yaw, pitch) or None; attitude: latest() sample or None;
        angle_target: (yaw, pitch, sent_at) of the last absolute move or None. Returns the fault
        text the first time it is detected, else ''."""
        if self.fault:
            return ''
        if attitude is None or attitude.get('age_s', 99) > 1.0:
            self.since = None                       # no fresh feedback: no verdict
            return ''
        here = (attitude['yaw'], attitude['pitch'])
        moving_cmd = units is not None and max(abs(units[0]), abs(units[1])) >= self.MIN_UNITS
        if angle_target is not None and now - angle_target[2] < 10.0:
            off = max(abs(angle_target[0] - here[0]), abs(angle_target[1] - here[1]))
            moving_cmd = moving_cmd or off > self.MIN_ANGLE_DEG
        if not moving_cmd:
            self.since = None
            return ''
        if self.since is None:
            self.since, self.ref = now, here
            return ''
        if max(abs(here[0] - self.ref[0]), abs(here[1] - self.ref[1])) >= self.STILL_DEG:
            self.since, self.ref = now, here        # it moves: fine
            return ''
        if now - self.since >= self.WINDOW_S:
            self.fault = ('gimbal motors not responding: told to move for %.0f s, angle stayed at yaw %.1f '
                          'pitch %.1f. The camera still answers; power-cycle the A8 mini (its supply) '
                          'and check the 12 V supply.' % (now - self.since, here[0], here[1]))
            return self.fault
        return ''


class ControlPort:
    def __init__(self, port=CONTROL_PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', int(port)))
        self.sock.setblocking(False)

    def poll(self, limit=8):
        commands = []
        for _ in range(limit):
            try:
                data, _ = self.sock.recvfrom(2048)
            except (BlockingIOError, OSError):
                break
            try:
                value = json.loads(data.decode('utf-8'))
            except ValueError:
                continue
            if isinstance(value, dict) and isinstance(value.get('cmd'), str):
                commands.append(value)
        return commands

    def close(self):
        self.sock.close()


RECORD_DIR = os.environ.get('A8_RECORD_DIR', '/data/recordings')


class MissionRecorder:
    """Camera video of a tracked person, started and stopped by the mission (2026-11-12).

    TrackTarget with record=1 sends {"cmd": "record", "on": true}. Frames are written as MP4 at half
    the camera rate and at most RECORD_WIDTH wide, so recording costs little on the Pi. It stops on
    {"on": false}, when nobody has been locked for LOST_STOP_S (the mission ended without saying so)
    or after MAX_S. Files: <RECORD_DIR>/track-<name>-<date>_<time>.mp4."""
    RECORD_WIDTH = 960
    EVERY = 2                 # every 2nd frame: 12.5 fps from a 25 fps camera
    LOST_STOP_S = 20.0
    MAX_S = 1800.0

    def __init__(self, folder=RECORD_DIR, clock=time.monotonic, writer_factory=None, log=None):
        self.folder, self.clock, self.log = folder, clock, log
        self.writer_factory = writer_factory or self._open
        self.wanted = False
        self.name = 'person'
        self.writer = None
        self.path = ''
        self.started = self.last_locked = 0.0
        self.frames = self.seen = 0
        self.error = ''

    @staticmethod
    def _open(path, size):
        import cv2
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), 12.5, size)
        if not writer.isOpened():
            raise OSError('video writer did not open')
        return writer

    def command(self, on, name=None):
        self.wanted = bool(on)
        if name:
            self.name = re.sub(r'[^A-Za-z0-9_-]', '', str(name))[:24] or 'person'
        if not self.wanted:
            self.stop('mission asked to stop')

    def write(self, frame, locked):
        """Call once per camera frame. Starts the file on the first frame after 'on'."""
        now = self.clock()
        if not self.wanted:
            return
        if locked or self.writer is None:
            self.last_locked = now if locked or not self.last_locked else self.last_locked
        if self.writer is not None and (now - self.last_locked > self.LOST_STOP_S or now - self.started > self.MAX_S):
            self.wanted = False
            return self.stop('nobody tracked any more' if now - self.started <= self.MAX_S else 'time limit')
        self.seen += 1
        if self.seen % self.EVERY:
            return
        h, w = frame.shape[:2]
        scale = min(1.0, self.RECORD_WIDTH / float(w))
        size = (int(w * scale) // 2 * 2, int(h * scale) // 2 * 2)
        if self.writer is None:
            try:
                os.makedirs(self.folder, exist_ok=True)
                self.path = os.path.join(self.folder, 'track-%s-%s.mp4' % (self.name, time.strftime('%Y%m%d_%H%M%S')))
                self.writer = self.writer_factory(self.path, size)
                self.started = self.last_locked = now
                self.frames, self.error = 0, ''
                if self.log:
                    self.log.info('Recording started: %s', self.path)
            except OSError as exc:
                self.wanted, self.error = False, 'recording not started: %s' % exc
                if self.log:
                    self.log.warning(self.error)
                return
        if scale < 1.0:
            import cv2
            frame = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
        self.writer.write(frame)
        self.frames += 1

    def stop(self, why=''):
        if self.writer is not None:
            try:
                self.writer.release()
            finally:
                self.writer = None
            if self.log:
                self.log.info('Recording saved: %s (%d frames%s)', self.path, self.frames, ', ' + why if why else '')

    def telemetry(self):
        return dict(recording=self.writer is not None, record_file=self.path if self.writer is not None else '',
                    record_s=round(self.clock() - self.started, 1) if self.writer is not None else 0.0,
                    record_error=self.error)


class MissionLink:
    """Selection suppression and angle moves requested by the onboard mission."""

    def __init__(self, siyi_ip, siyi_port, attitude_enabled, control_port=CONTROL_PORT,
                 log=None, sock=None, start_attitude=True):
        self.attitude = AttitudeReader(siyi_ip, siyi_port, enabled=attitude_enabled, sock=sock,
                                       start=start_attitude)
        self.motors = MotorWatchdog()
        self.angle_target = None   # (yaw, pitch, sent_at) of the last absolute gimbal move
        self.control = ControlPort(control_port)
        self.suppressed_until = 0.0
        self.reset_pending = False
        self.releases = 0
        self.last_command = None
        self.log = log
        self.recorder = MissionRecorder(log=log)

    def _info(self, text, *args):
        if self.log:
            self.log.info(text, *args)

    def handle(self, gimbal_controller, locked_track):
        """Apply queued commands. Returns True when the selection must be reset now."""
        now = time.monotonic()
        reset = False
        for command in self.control.poll():
            name = command['cmd']
            self.last_command = dict(cmd=name, t=round(time.time(), 3))
            if name == 'release':
                seconds = float(command.get('suppress_s', 8.0))
                self.suppressed_until = now + max(0.0, min(60.0, seconds))
                self.releases += 1
                reset = True
                self._info('AERIXIS release: selection dropped, locking suppressed %.1fs', seconds)
            elif name == 'suppress':
                seconds = float(command.get('seconds', 5.0))
                self.suppressed_until = now + max(0.0, min(60.0, seconds))
                self._info('AERIXIS suppress: locking suppressed %.1fs', seconds)
            elif name == 'resume':
                if self.suppressed_until > now:
                    self.suppressed_until = now
                    self.reset_pending = True
            elif name == 'record':
                self.recorder.command(command.get('on'), command.get('name'))
                self._info('AERIXIS record: %s', 'on' if command.get('on') else 'off')
            elif name == 'set_attitude':
                if locked_track is not None and now >= self.suppressed_until:
                    self._info('AERIXIS set_attitude ignored: a person is locked')
                    continue
                if gimbal_controller.preview_only:
                    self._info('AERIXIS set_attitude ignored in preview mode')
                    continue
                seconds = float(command.get('settle_s', 2.5))
                gimbal_controller.rate_pause_until = now + max(0.2, min(6.0, seconds))
                try:
                    yaw, pitch = self.attitude.set_angle(command.get('yaw', 0.0),
                                                         command.get('pitch', 0.0))
                    self._info('AERIXIS set_attitude yaw=%.1f pitch=%.1f', yaw, pitch)
                    self.angle_target = (yaw, pitch, time.monotonic())
                except OSError as exc:
                    self._info('AERIXIS set_attitude send failed: %s', exc)
        if self.suppressed_until and now >= self.suppressed_until:
            self.suppressed_until = 0.0
            self.reset_pending = True
        if self.reset_pending:
            self.reset_pending = False
            reset = True
        return reset

    @property
    def suppressed(self):
        return time.monotonic() < self.suppressed_until

    def telemetry(self):
        return dict(gimbal_attitude=self.attitude.latest(), gimbal_fault=self.motors.fault,
                    suppressed=self.suppressed,
                    suppressed_remaining_s=round(max(0.0, self.suppressed_until - time.monotonic()), 2),
                    releases=self.releases,
                    last_command=self.last_command,
                    attitude_max_age_s=ATTITUDE_MAX_AGE_S, **self.recorder.telemetry())

    def watch_motors(self, gimbal_controller):
        """Motor watchdog (MotorWatchdog): '' or the fault text once."""
        units = getattr(gimbal_controller, 'last_units', None)
        if units is not None and time.monotonic() - getattr(gimbal_controller, 'last_units_t', 0.0) > 1.0:
            units = None
        return self.motors.update(time.monotonic(), units, self.attitude.latest(), self.angle_target)

    def close(self):
        self.recorder.stop('tracker stopping')
        self.attitude.close()
        self.control.close()
