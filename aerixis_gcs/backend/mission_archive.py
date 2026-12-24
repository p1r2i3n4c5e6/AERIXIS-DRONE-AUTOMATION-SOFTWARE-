"""Mission archive and mission time (2026-11-01).

Every mission run is saved on the GCS computer:

    <gcs>/mission_records/Simulation/Mission_1/   (Simulation mode, fleet_sim.json; installed: ~/AERIXIS_Missions)
    <gcs>/mission_records/Real_Hardware/Mission_1/  (Field mode, real drones)
        summary.txt / summary.json      mission time, per-drone result, geotags, deliveries
        geotags.csv / geotags.json      every person the fleet geotagged: tagged by which drone,
                                        package dropped by which drone, when, package ID (fleet_board.py)
        geotags.kml                     the same for Google Earth: search area, pins (green = package
                                        dropped, red = none), each drone's flown track
        fleet_events.csv                every geotag and package drop in time order
        drone0/ drone1/ ...
            status.json                 last onboard execution record, times, counts
            track.csv                   1 row every 2 s: position, altitude, speed, battery, operation
            events.jsonl                every change of operation / execution state (GCS view)
            geotags.json / geotags.csv  every person geotagged by this drone
            tree.xml, route_bundle.json, payload_load.json   what the GCS uploaded
            onboard/                    Simulation only: the drone's own files from this laptop
                                        (BT event journal gzip, onboard logs of the mission window,
                                        rescue journal, payload journal, PX4 flight logs .ulg)

A mission opens when the first drone starts and closes once no drone has been running for
CLOSE_AFTER_S. Drones started in between belong to the same mission. Only data the GCS receives
anyway is used (fleet status over the link); on real hardware the full onboard logs stay on the
aircraft. Times: each drone's start/end are the onboard execution times; the mission time is
first start -> last end.
"""
import csv
import json
import math
import os
import re
import shutil
import subprocess
import threading
import time
from pathlib import Path

import fleet_board

# Mission records live in the GCS folder (mission_records/, 2026-11-13); an installed (read-only)
# GCS keeps them in ~/AERIXIS_Missions.
_GCS_RECORDS = Path(__file__).resolve().parents[1] / 'mission_records'
ROOT = Path(os.environ.get('AERIXIS_MISSIONS_DIR') or (_GCS_RECORDS if _GCS_RECORDS.is_dir() else Path.home() / 'AERIXIS_Missions'))
FOLDERS = {True: 'Simulation', False: 'Real_Hardware'}
CLOSE_AFTER_S = 30.0
TRACK_PERIOD_S = 1.0
SIM_STATE = Path.home() / '.local/share/as2-sitl'
PX4_TMP = Path('/tmp')
TERMINAL = ('SUCCESS', 'FAILURE', 'CANCELLED', 'ABORTED')
TRACK_FIELDS = ['time', 'elapsed_s', 'latitude', 'longitude', 'altitude_m', 'x_m', 'y_m', 'z_m',
                'speed_mps', 'battery', 'operation', 'armed', 'payload_remaining']


def duration_text(seconds):
    if seconds is None or not math.isfinite(seconds):
        return '—'
    seconds = int(round(max(0.0, seconds)))
    h, rest = divmod(seconds, 3600)
    m, s = divmod(rest, 60)
    return f'{h}:{m:02d}:{s:02d}' if h else f'{m}:{s:02d}'


def clock(t):
    return time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(t)) if t else '—'


def next_number(folder):
    numbers = [int(m.group(1)) for p in folder.glob('Mission_*') if (m := re.fullmatch(r'Mission_(\d+)', p.name))]
    return max(numbers, default=0) + 1


def _num(value):
    return value if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) else None


class DroneRecord:
    CLOCK_OFF_S = 5.0         # below this it is only the age of the status

    def __init__(self, folder, drone_id, label):
        self.drone_id, self.label = drone_id, label
        self.shift = 0.0      # add this to the drone's times: its clock can be minutes or days off (no battery for it on a Pi)
        self.folder = folder / drone_id
        self.folder.mkdir(parents=True, exist_ok=True)
        self.mission_id = None
        self.mission_name = ''
        self.execution = {}
        self.started_at = self.finished_at = None
        self.geotags = {}
        self.payload = {}
        self.served = []
        self.deliveries = {}      # every package drop the drone reported (fleet board, 2026-12-03)
        self.track_ll = []        # [lat, lon, alt] every TRACK_PERIOD_S, for the mission KML
        self.last_track = 0.0
        self.last_xy = None
        self.distance_m = 0.0
        self.last_event = None
        self.staged = None
        self.track_file = open(self.folder / 'track.csv', 'w', newline='')
        self.track = csv.writer(self.track_file)
        self.track.writerow(TRACK_FIELDS)
        self.events_file = open(self.folder / 'events.jsonl', 'w')

    def close_files(self):
        for f in (self.track_file, self.events_file):
            try:
                f.close()
            except OSError:
                pass

    def here(self, value):
        """A time of the drone's clock on this computer's clock."""
        value = _num(value)
        return value + self.shift if value else None

    def in_our_time(self, record, *names):
        return dict(record, **{n: self.here(record[n]) for n in names if _num(record.get(n))}) if self.shift else record

    def update(self, data, now, age=0.0):
        drone_clock = _num(data.get('server_time'))
        if drone_clock is not None:
            shift = now - (age or 0.0) - drone_clock
            if abs(shift - self.shift) > self.CLOCK_OFF_S:
                self.shift = shift if abs(shift) > self.CLOCK_OFF_S else 0.0
        execution = data.get('execution') or {}
        if execution.get('mission_id'):
            self.mission_id = execution['mission_id']
            self.execution = execution
            self.started_at = self.here(execution.get('started_at')) or self.started_at
            if execution.get('state') in TERMINAL:
                self.finished_at = self.here(execution.get('finished_at')) or self.finished_at or now
            else:
                self.finished_at = None
        ros = data.get('ros') or {}
        rescue = (ros.get('rescue') or {}).get('data') or {}
        for tag in rescue.get('geotags') or []:
            key = tag.get('id') or '%s:%s' % (tag.get('latitude'), tag.get('longitude'))
            if key not in self.geotags:
                self.geotags[key] = self.in_our_time(tag, 'wall_time', 'stamp')
                # On the disk at once: where people are must not be lost when this computer stops before the mission ends.
                (self.folder / 'geotags.json').write_text(json.dumps(list(self.geotags.values()), indent=2))
        payload = (ros.get('links') or {}).get('payload')
        if isinstance(payload, dict) and payload:
            self.payload = payload
            # The drone resets its counts when the mission ends: keep the most seen during it.
            loaded, remaining = _num(payload.get('loaded')), _num(payload.get('remaining'))
            if loaded:
                self.max_loaded = max(getattr(self, 'max_loaded', 0), int(loaded))
                if remaining is not None:
                    self.max_delivered = max(getattr(self, 'max_delivered', 0), int(loaded - remaining))
        if rescue.get('served'):
            for xy in rescue['served']:
                if xy not in self.served:
                    self.served.append(xy)
        for delivery in rescue.get('deliveries') or []:
            if isinstance(delivery, dict):
                key = json.dumps([delivery.get('t'), delivery.get('package'), delivery.get('tag'), delivery.get('own_tag')])
                if key not in self.deliveries:
                    self.deliveries[key] = self.in_our_time(delivery, 't')
        operation = rescue.get('active_operation') or ''
        event = (execution.get('state'), operation)
        if event != self.last_event:
            self.last_event = event
            self.events_file.write(json.dumps(dict(time=now, local_time=clock(now), execution=execution.get('state'),
                                                   detail=execution.get('detail'), operation=operation)) + '\n')
            self.events_file.flush()
        if now - self.last_track >= TRACK_PERIOD_S:
            self.last_track = now
            vehicle = rescue.get('vehicle') or {}
            gps = rescue.get('gps') or {}
            pos = vehicle.get('position') or [None, None, None]
            if pos[0] is not None and pos[1] is not None:
                if self.last_xy is not None:
                    step = math.hypot(pos[0] - self.last_xy[0], pos[1] - self.last_xy[1])
                    if step < 50.0:   # a jump (origin change) is not flown distance
                        self.distance_m += step
                self.last_xy = pos[:2]
            if _num(gps.get('latitude')) is not None and _num(gps.get('longitude')) is not None:
                self.track_ll.append([gps['latitude'], gps['longitude'], _num(gps.get('altitude'))])
            self.track.writerow([round(now, 2), round(now - (self.started_at or now), 1), gps.get('latitude'),
                                 gps.get('longitude'), gps.get('altitude'), *pos[:3], vehicle.get('speed'),
                                 vehicle.get('battery'), operation, vehicle.get('armed'), self.payload.get('remaining')])
            self.track_file.flush()

    def duration(self, now):
        if not self.started_at:
            return None
        return (self.finished_at or now) - self.started_at

    def delivered(self):
        # The drone resets its counts when the mission ends, so a drop just before the end can fall between two
        # status samples (2026-12-05: 12 released, 8 recorded): also count the drone's own delivery records.
        if getattr(self, 'max_loaded', 0):
            return max(getattr(self, 'max_delivered', 0), len(self.deliveries))
        loaded, remaining = _num(self.payload.get('loaded')), _num(self.payload.get('remaining'))
        return None if loaded is None or remaining is None else max(0, int(loaded - remaining))

    def summary(self, now):
        return dict(drone_id=self.drone_id, label=self.label, mission_id=self.mission_id, mission_name=self.mission_name,
                    result=self.execution.get('state'), detail=self.execution.get('detail'),
                    started_at=self.started_at, finished_at=self.finished_at,
                    started=clock(self.started_at), finished=clock(self.finished_at),
                    duration_s=None if self.duration(now) is None else round(self.duration(now), 1),
                    duration=duration_text(self.duration(now)), geotags=len(self.geotags),
                    packages_loaded=getattr(self, 'max_loaded', 0) or _num(self.payload.get('loaded')), packages_delivered=self.delivered(),
                    distance_flown_m=round(self.distance_m))


class MissionArchive:
    def __init__(self, root=ROOT, sim_state=SIM_STATE, px4_tmp=PX4_TMP, close_after_s=CLOSE_AFTER_S):
        self.root, self.sim_state, self.px4_tmp, self.close_after_s = Path(root), Path(sim_state), Path(px4_tmp), close_after_s
        self.lock = threading.Lock()
        self.current = None
        self.staged = {}
        self.copying = 0

    # ---------- inputs ----------
    def note_stage(self, request):
        """What the GCS uploaded to a drone (Upload & validate): saved with the next mission."""
        drone_id = str(request.get('drone_id') or '')
        if request.get('action') != 'stage' or not drone_id:
            return
        with self.lock:
            self.staged[drone_id] = dict(label=str(request.get('gcs_label') or '')[:200],
                                         xml=request.get('xml'), route_bundle=request.get('route_bundle'),
                                         operator_payload=request.get('operator_payload'),
                                         emergency_action=request.get('emergency_action'), at=time.time())

    def tick(self, drones, sim_mode, now=None):
        now = time.time() if now is None else now
        with self.lock:
            active = {d['drone_id'] for d in drones if (d.get('data') or {}).get('active')}
            cur = self.current
            if cur is None:
                if not active:
                    return None
                cur = self._open(sim_mode, now)
            elif cur['sim'] != bool(sim_mode):
                self._close(now)
                return None
            for d in drones:
                drone_id = d['drone_id']
                if drone_id in active and drone_id not in cur['drones']:
                    record = DroneRecord(cur['folder'], drone_id, d.get('label') or drone_id)
                    record.staged = self.staged.get(drone_id)
                    record.mission_name = (record.staged or {}).get('label') or ''
                    cur['drones'][drone_id] = record
                if drone_id in cur['drones'] and d.get('data'):
                    try:
                        cur['drones'][drone_id].update(d['data'], now, _num(d.get('age_s')))
                    except (AttributeError, KeyError, TypeError, ValueError) as exc:      # this drone's words must not stop the others' records
                        print(f'mission archive: status of {drone_id} not understood: {exc!r}', flush=True)
            if active:
                cur['idle_since'] = None
                return None
            cur['idle_since'] = cur['idle_since'] or now
            if now - cur['idle_since'] >= self.close_after_s:
                return self._close(now)
        return None

    # ---------- mission folder ----------
    def _open(self, sim_mode, now):
        base = self.root / FOLDERS[bool(sim_mode)]
        base.mkdir(parents=True, exist_ok=True)
        number = next_number(base)
        folder = base / f'Mission_{number}'
        folder.mkdir()
        self.current = dict(number=number, folder=folder, sim=bool(sim_mode), opened=now, idle_since=None, drones={})
        (folder / 'summary.txt').write_text(f'Mission {number} ({FOLDERS[bool(sim_mode)]}) started {clock(now)}; '
                                            'running — the summary is written when it ends.\n')
        return self.current

    def _times(self, cur, now):
        starts = [r.started_at for r in cur['drones'].values() if r.started_at]
        ends = [r.finished_at or now for r in cur['drones'].values() if r.started_at]
        start = min(starts) if starts else cur['opened']
        end = max(ends) if ends else now
        return start, end

    def _close(self, now, copy=True):
        cur, self.current = self.current, None
        start, end = self._times(cur, now)
        drones = []
        for record in cur['drones'].values():
            record.close_files()
            summary = record.summary(now)
            drones.append(summary)
            try:
                self._drone_files(record, summary)
            except (OSError, AttributeError, KeyError, TypeError, ValueError) as exc:      # the others and the summary are still written
                summary['files_error'] = str(exc)
        people = self._fleet_files(cur)
        summary = dict(mission=cur['number'], mode=FOLDERS[cur['sim']], folder=str(cur['folder']),
                       started_at=start, finished_at=end, started=clock(start), finished=clock(end),
                       mission_time_s=round(end - start, 1), mission_time=duration_text(end - start),
                       geotags=sum(d['geotags'] for d in drones),
                       packages_delivered=sum(d['packages_delivered'] or 0 for d in drones), drones=drones, **people,
                       onboard_logs='copied into each drone folder (onboard/)' if cur['sim'] else
                       'full onboard logs stay on each aircraft (mission folder on the Pi)')
        (cur['folder'] / 'summary.json').write_text(json.dumps(summary, indent=2))
        (cur['folder'] / 'summary.txt').write_text(self._text(summary))
        if cur['sim'] and copy:
            self.copying += 1
            threading.Thread(target=self._copy_sim, args=(cur, start, end), daemon=True).start()
        return summary

    def close(self):
        """The ground station ends: a mission that runs, or ended less than CLOSE_AFTER_S ago, gets its summary now."""
        with self.lock:
            try:
                return self._close(time.time(), copy=False) if self.current else None
            except Exception as exc:
                print(f'mission archive: the last mission was not closed: {exc!r}', flush=True)

    @staticmethod
    def _drone_files(record, summary):
        (record.folder / 'status.json').write_text(json.dumps(dict(summary, execution=record.execution,
                                                                   payload=record.payload, served=record.served), indent=2))
        tags = list(record.geotags.values())
        (record.folder / 'geotags.json').write_text(json.dumps(tags, indent=2))
        with open(record.folder / 'geotags.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['id', 'label', 'latitude', 'longitude', 'altitude_msl', 'x_m', 'y_m', 'sigma_m', 'time'])
            for t in tags:
                local = t.get('local') or [None, None]
                w.writerow([t.get('id'), t.get('label'), t.get('latitude'), t.get('longitude'), t.get('altitude_msl'),
                            local[0], local[1], t.get('sigma_m'), clock(t.get('wall_time') or t.get('stamp'))])
        if record.staged:
            if record.staged.get('xml'):
                (record.folder / 'tree.xml').write_text(record.staged['xml'])
            for key, name in (('route_bundle', 'route_bundle.json'), ('operator_payload', 'payload_load.json')):
                if record.staged.get(key):
                    (record.folder / name).write_text(json.dumps(record.staged[key], indent=2))

    def fleet_rows(self):
        """The running mission's fleet board (every person: tagged by, package dropped by)."""
        with self.lock:
            cur = self.current
            return fleet_board.build(self._fleet_input(cur)) if cur else []

    @staticmethod
    def _fleet_input(cur):
        return [dict(drone_id=r.drone_id, label=r.label, geotags=list(r.geotags.values()),
                     deliveries=list(r.deliveries.values())) for r in cur['drones'].values()]

    def _fleet_files(self, cur):
        """Mission-level files: every person geotagged by any drone, who tagged and who dropped a
        package (geotags.csv/.json), the same as a Google Earth file with the search area and the
        flown tracks (geotags.kml), and the time-ordered fleet_events.csv."""
        folder = cur['folder']
        try:
            rows = fleet_board.build(self._fleet_input(cur))
            (folder / 'geotags.json').write_text(json.dumps(rows, indent=2))
            with open(folder / 'geotags.csv', 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(fleet_board.CSV_FIELDS)
                w.writerows(fleet_board.csv_rows(rows))
            with open(folder / 'fleet_events.csv', 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['time', 'event', 'id', 'drone', 'drone_label', 'latitude', 'longitude', 'package'])
                for e in fleet_board.events(rows):
                    w.writerow([clock(e['time']) if e['time'] else '', e['event'], e['id'], e['drone'], e['drone_label'],
                                e['latitude'], e['longitude'], e['package']])
            area = next((fleet_board.area_latlon((r.staged or {}).get('route_bundle')) for r in cur['drones'].values()
                         if fleet_board.area_latlon((r.staged or {}).get('route_bundle'))), None)
            tracks = {r.label: r.track_ll for r in cur['drones'].values() if r.track_ll}
            (folder / 'geotags.kml').write_text(fleet_board.kml(
                rows, 'AERIXIS mission %s (%s)' % (cur['number'], FOLDERS[cur['sim']]), area, tracks))
            return fleet_board.summary(rows)
        except (OSError, ValueError, TypeError) as exc:
            (folder / 'fleet_board_error.txt').write_text(str(exc))
            return {}

    @staticmethod
    def _text(s):
        lines = [f"AERIXIS mission {s['mission']} — {s['mode']}",
                 f"Started   {s['started']}", f"Finished  {s['finished']}",
                 f"Mission time  {s['mission_time']}  (first drone start -> last drone end)",
                 f"Geotags   {s['geotags']}", f"Packages delivered  {s['packages_delivered']}",
                 *([f"People: {s['people_geotagged']} geotagged, {s['people_with_package']} with a package, "
                    f"{s['people_without_package']} without (see geotags.csv / geotags.kml)"]
                   if 'people_geotagged' in s else []), '',
                 f"{'Drone':<10}{'Result':<11}{'Time':>9}{'Geotags':>9}{'Packages':>10}{'Flown':>9}  Detail"]
        for d in s['drones']:
            pk = '—' if d['packages_delivered'] is None else f"{d['packages_delivered']}/{d['packages_loaded']}"
            lines.append(f"{d['label']:<10}{str(d['result']):<11}{d['duration']:>9}{d['geotags']:>9}{pk:>10}"
                         f"{d['distance_flown_m']:>7} m  {d['detail'] or ''}")
        lines += ['', f"Onboard logs: {s['onboard_logs']}"]
        return '\n'.join(lines) + '\n'

    # ---------- Simulation: the drones' own files from this laptop ----------
    def _copy_sim(self, cur, start, end):
        try:
            for drone_id, record in cur['drones'].items():
                out = record.folder / 'onboard'
                out.mkdir(exist_ok=True)
                missions = self.sim_state / 'missions' / drone_id
                if record.mission_id:
                    for path in missions.glob(record.mission_id + '.*'):
                        if path.name.endswith('.events.jsonl'):
                            with open(out / (path.name + '.gz'), 'wb') as f:   # often hundreds of MB
                                subprocess.run(['nice', '-n', '15', 'gzip', '-c', str(path)], stdout=f, check=False)
                        else:
                            shutil.copy2(path, out / path.name)
                for src, name in ((self.sim_state / 'rescue' / drone_id / 'rescue.json', 'rescue_journal.json'),
                                  (self.sim_state / 'payload' / drone_id / 'actuator.json', 'payload_journal.json')):
                    if src.is_file():
                        shutil.copy2(src, out / name)
                for log in (self.sim_state / 'logs').glob(f'{drone_id}_*.log'):
                    self._slice_log(log, out / log.name, start - 30, end + 30)
                index = re.sub(r'\D', '', drone_id)
                for ulog in (self.px4_tmp / f'px4_instance_{index}' / 'log').glob('*/*.ulg') if index else []:
                    mtime = ulog.stat().st_mtime
                    if start - 120 <= mtime and ulog.stat().st_ctime <= end + 600:
                        with open(out / (ulog.name + '.gz'), 'wb') as f:      # ~270 MB each uncompressed
                            subprocess.run(['nice', '-n', '15', 'gzip', '-c', str(ulog)], stdout=f, check=False)
        except OSError as exc:
            (cur['folder'] / 'copy_error.txt').write_text(str(exc) + '\n')
        finally:
            self.copying -= 1

    @staticmethod
    def _slice_log(src, dst, start, end):
        """Lines of the mission window: ROS lines carry [<epoch>] stamps; unstamped lines follow the
        last stamp seen."""
        stamp = re.compile(r'\[(\d{3,})\.\d+\]')
        ansi = re.compile(r'\x1b\[[0-9;]*m')
        keep = False
        stamped = False
        with open(src, errors='replace') as f, open(dst, 'w') as out:
            for line in f:
                m = stamp.search(line)
                if m:
                    stamped = True
                    keep = start <= int(m.group(1)) <= end
                if keep:
                    out.write(ansi.sub('', line))
        if not stamped:
            # A log without time stamps (gateway, mesh, mission manager): its last 5 MB.
            with open(src, 'rb') as f:
                f.seek(max(0, os.path.getsize(src) - 5_000_000))
                data = f.read().decode(errors='replace')
            Path(dst).write_text(ansi.sub('', data))

    # ---------- outputs ----------
    def status(self, now=None):
        now = time.time() if now is None else now
        with self.lock:
            cur = self.current
            if cur is None:
                return dict(running=False, root=str(self.root), copying=self.copying)
            start, end = self._times(cur, now)
            return dict(running=True, mission=cur['number'], mode=FOLDERS[cur['sim']], folder=str(cur['folder']),
                        started_at=start, elapsed_s=round(end - start, 1), elapsed=duration_text(end - start),
                        ending_in_s=None if cur['idle_since'] is None else max(0, round(self.close_after_s - (now - cur['idle_since']))),
                        drones=[r.summary(now) for r in cur['drones'].values()], root=str(self.root), copying=self.copying)

    def history(self, limit=50):
        rows = []
        for mode in FOLDERS.values():
            for path in (self.root / mode).glob('Mission_*/summary.json'):
                try:
                    s = json.loads(path.read_text())
                    rows.append({k: s.get(k) for k in ('mission', 'mode', 'folder', 'started', 'started_at', 'mission_time',
                                                       'mission_time_s', 'geotags', 'packages_delivered')} |
                                dict(drones=[{k: d.get(k) for k in ('drone_id', 'label', 'result', 'duration', 'geotags',
                                                                    'packages_delivered', 'packages_loaded')}
                                             for d in s.get('drones', [])]))
                except (OSError, ValueError):
                    continue
        rows.sort(key=lambda r: r.get('started_at') or 0, reverse=True)
        return rows[:limit]
