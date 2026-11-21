"""Offline AI mission planner for the GCS (2026-11-01).

The operator describes the mission in their own words (Hindi, Hinglish, English, ...) on the Plan
page. A local model (llama.cpp `llama-server`, Qwen3-4B-Instruct, on this laptop's GPU; nothing
leaves the computer) asks for what is missing and returns a filled mission FORM: mission type (or
the features of a custom mission), parameters, each drone's role, emergency action. The GCS checks
the form against the parameter limits and the drones' real abilities (camera, payload servos);
the Plan page applies it, the operator accepts the conditions, and the existing planner makes the
behaviour trees. The model never writes a tree and never commands a drone.

Files: <gcs>/copilot_model/runtime/{cuda,vulkan}/... (llama.cpp builds), <gcs>/copilot_model/models/*.gguf.
The server is started once and kept loaded (no cold start); its prompt cache makes follow-up
messages fast because the long instructions are processed only once.
"""
import glob
import http.client
import json
import math
import os
import re
import subprocess
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

# The chat model lives in the GCS folder (copilot_model/, 2026-11-13); installed copies use the
# folder the setup chose (AERIXIS_LLM_DIR); ~/aerixis_llm is the old place.
_GCS_MODEL = Path(__file__).resolve().parents[1] / 'copilot_model'
LLM_DIR = Path(os.environ.get('AERIXIS_LLM_DIR') or (_GCS_MODEL if _GCS_MODEL.is_dir() else Path.home() / 'aerixis_llm'))
PORT = int(os.environ.get('AERIXIS_LLM_PORT', '8772'))
CONTEXT_TOKENS = 8192   # 2026-11-02: 4096 overflowed (HTTP 400) after a long chat; ~3.6 GB GPU memory
CHARS_PER_TOKEN = 3.0   # conservative estimate for trimming the history (Hindi/JSON are token-dense)
MESSAGE_CHARS = 1500    # a single chat message is cut to this before it is sent
MAX_REPLY_TOKENS = 1000   # a plan with every drone's jobs needs ~500
ROLES = ('search', 'delivery')
FEATURE_TYPES = ('coverage', 'watch', 'track')
ENDINGS = ('RTL', 'LAND')

# GCS actions the Copilot may carry out (2026-11-02: "automate my GCS with the chat bot").
# name: (needs drones, operator must confirm in the chat, simulation only, what it does)
ACTIONS = {
    'open_page': (False, False, False, 'open a GCS page (value: connect|readiness|plan|upload|live|logs)'),
    'sim_start': (False, True, True, 'start the simulation (value: number of drones 1-4)'),
    'sim_stop': (False, True, True, 'stop the simulation'),
    'sim_add_drone': (False, True, True, 'add one simulated drone'),
    'sim_3d': (False, False, True, 'open the Gazebo 3D window'),
    'sim_cameras': (False, False, True, 'open the drone camera window'),
    'use_arena': (False, False, True, 'use the simulation arena as the search area'),
    # 2026-11-12: missions without a KML (orbit / track the first person seen near the drones).
    'around_drones': (False, False, False, 'make the area around the drones (no KML; value: metres each side)'),
    'apply_plan': (False, False, False, 'put the plan of this answer into the Plan form'),
    'accept_conditions': (False, True, False, 'accept the mission conditions (shown in the chat; your Confirm accepts them)'),
    'generate': (False, True, False, 'make and assign the behaviour trees (Plan page)'),
    'upload': (True, True, False, 'upload & validate the trees onboard'),
    'start': (True, True, False, 'start the missions (drones arm and take off)'),
    'cancel': (True, True, False, 'cancel the running missions'),
    'reconcile': (True, True, False, 'verify ground state after a cancel/abort'),
    'ai_on': (True, True, False, 'switch AI avoidance on'),
    'ai_off': (True, True, False, 'switch AI avoidance off'),
    'arm': (True, True, False, 'arm the motors (arming test; a drone that refuses is shown with the reason)'),
    'disarm': (True, True, False, 'disarm the motors'),
    'rtl': (True, True, False, 'return to launch now'),
    'land': (True, True, False, 'land where they are now'),
    'safety': (False, True, False, 'safety switch (value: safe|ready)'),
    'mode': (True, True, False, 'flight mode (value: POSCTL|ALTCTL|HOLD|OFFBOARD)'),
    'status': (False, False, False, 'just report the state (no change)'),
}
PAGES = ('connect', 'readiness', 'plan', 'upload', 'live', 'logs', 'diagnosis')
LOCAL_MISSIONS = ('human_orbit', 'human_track_rtl')   # need no KML: area around the drones
AREA_RADIUS_M = (50, 400)
MODES = ('POSCTL', 'ALTCTL', 'HOLD', 'OFFBOARD')

# The answer the model must give (llama-server turns it into a grammar: always valid JSON).
ANSWER_SCHEMA = {
    'type': 'object',
    'properties': {
        'reply': {'type': 'string'},
        'topic': {'type': 'string', 'enum': ['plan', 'troubleshoot', 'action', 'other']},
        'actions': {'type': 'array', 'items': {'type': 'object', 'properties': {
            'do': {'type': 'string', 'enum': list(ACTIONS)},
            'drones': {'type': 'array', 'items': {'type': 'string'}},
            'value': {'type': 'string'}}, 'required': ['do']}},
        'status': {'type': 'string', 'enum': ['need_info', 'ready']},
        'plan': {
            'type': 'object',
            'properties': {
                'mission': {'type': 'string'},
                'custom_name': {'type': 'string'},
                'features': {
                    'type': 'object',
                    'properties': {
                        'type': {'type': 'string', 'enum': list(FEATURE_TYPES)},
                        'detect': {'type': 'boolean'}, 'geotag': {'type': 'boolean'}, 'orbit': {'type': 'boolean'},
                        'drop': {'type': 'boolean'}, 'resume': {'type': 'boolean'},
                        'finish': {'type': 'string', 'enum': list(ENDINGS)},
                        'delivery_drones': {'type': 'boolean'},
                    },
                    'required': ['type', 'detect', 'geotag', 'orbit', 'drop', 'resume', 'finish', 'delivery_drones'],
                },
                'params': {'type': 'object', 'additionalProperties': {'type': 'number'}},
                'roles': {'type': 'object', 'additionalProperties': {'type': 'string', 'enum': list(ROLES)}},
                'orbit_drones': {'type': 'array', 'items': {'type': 'string'}},
                'emergency': {'type': 'string', 'enum': list(ENDINGS)},
                'ai_drones': {'type': 'array', 'items': {'type': 'string'}},
                'tasks': {'type': 'object', 'additionalProperties': {
                    'type': 'object',
                    'properties': {k: {'type': 'boolean'} for k in ('search', 'camera', 'geotag', 'drop', 'orbit', 'deliver')},
                    'required': ['search', 'geotag', 'drop', 'orbit', 'deliver']}},
            },
            'required': ['mission', 'params', 'roles', 'emergency', 'ai_drones'],
        },
    },
    'required': ['reply', 'topic', 'status', 'plan'],
}

RULES = """You are AERIXIS Copilot inside the AERIXIS flood-rescue drone ground station (GCS).
You plan missions and operate this GCS for the operator. You answer in JSON (see the schema).

SCOPE: only AERIXIS - its drones, missions, this GCS and the AERIXIS onboard software. Anything
else (general knowledge, coding, news, chit-chat beyond a greeting): one short line saying you only
handle AERIXIS drone missions and the GCS. Never answer off-topic questions, not even partly.

HOW YOU WORK - ACT, DO NOT INTERVIEW:
- Do what the operator says. Never ask questions the operator did not invite. Missing values get
  sensible defaults (below); list the values you chose in one short line so they can change them.
- Ask only when the request cannot be done at all (e.g. a drop with no drone carrying packages):
  then say in one line what is missing and what you did instead.
- Never invent abilities, drones, cameras or packages; use only FLEET.
- Reply in the SAME language and script as the operator's last message (any language: English,
  Hindi, Hinglish, Bengali, Tamil, Marathi, ...). 1-4 short lines, no markdown tables.
- Never copy wording from these instructions into the reply; speak about this operator's request.
- In the reply use mission titles and plain words ("Track & target", "follow distance 8 m"), never
  ids or parameter names (human_track_rtl, track_distance_m).
- A question about what you can or cannot do gets an answer, not a plan: you plan missions AND run
  the GCS steps (area, trees, upload, start, RTL, land, arm, disarm, pages, simulation); anything
  that moves a drone waits for the operator's Confirm.

MISSIONS (plan.mission; first match wins):
1. Orbit / circle a person, with no area or KML mentioned -> "human_orbit" and the action
   around_drones: the drones take off where they are, watch, and orbit the FIRST person they see
   (orbit_radius_m default 10, orbit_laps 2), then return. No KML is needed.
2. Track / follow / keep watching one person (continuously) -> "human_track_rtl". With no area
   loaded add around_drones (no KML needed: the drone takes off, holds over its position and tracks
   the first person it sees). track_distance_m = the distance the operator gives (else 10; 0 = hold
   position), track_record 1 when video / recording is asked for (or "record"), track_duration_s 0
   (until the person is lost), lost_timeout_s 10 for "continuously", track_wait_s 900.
3. Jobs combined on the same drone or different jobs per drone -> "my_tasks" with plan.tasks for
   EVERY drone {search, camera, geotag, drop, orbit, deliver}.
4. Some drones find people, other drones deliver packages to them -> "search_deliver" with
   plan.roles for EVERY drone ("search" has a camera, "delivery" has packages > 0).
5. Search the area and orbit each person found -> "search_orbit" (plan.orbit_drones = who orbits).
6. Geotag people and drop a package on the same drone -> "human_geotag_drop_resume".
7. Find people / record their positions -> "human_geotag_resume".
8. Fly over the area without the camera -> "swarm_coverage".
9. Nothing fits -> "custom" with plan.custom_name and plan.features.
No task named ("plan a mission", "a mission for one drone"): with an area loaded -> "human_geotag_resume"
(find people and geotag them); with no area -> "human_orbit" with around_drones. Never add packages,
drops or delivery unless the operator asks for them in so many words.
Missions 3-8 survey an AREA (KML file, area drawn on the map, or the arena in simulation). If none is
loaded: in simulation add use_arena; in real-drone mode say in one line that the area must be loaded
or drawn on the Plan page (still return the full plan).

DEFAULTS (when the operator gives no value): altitude_m 15, speed_mps 2, approach_speed 1,
rtl_speed 2, lane spacing = the CAMERA table value for the height, emergency RTL, AI avoidance
(plan.ai_drones) only on drones that drop/deliver packages. Stay inside every min..max.
Put every number the operator gave into plan.params (PARAMETERS names).

OPERATING THE GCS ("actions", in order; topic "action" when you only operate):
  {"do": name, "drones": [ids] or ["all"] or [], "value": text}
  open_page (connect|readiness|plan|upload|live|logs|diagnosis), around_drones (value = metres
  each side of the drones, default 150: an area around the drones, no KML), use_arena, apply_plan,
  accept_conditions, generate, upload, start, cancel, reconcile, arm, disarm, rtl, land,
  safety (safe|ready), mode (POSCTL|ALTCTL|HOLD|OFFBOARD), ai_on, ai_off, status,
  sim_start (value = number of drones), sim_stop, sim_add_drone, sim_3d, sim_cameras.
- "make / plan / create a mission" = the plan + apply_plan (+ around_drones or use_arena if needed).
  Add accept_conditions + generate when the operator asks for the trees, to upload, or to fly.
  Add upload, then start, only when the operator asks to upload / fly / start.
- "camera window" / "camera feed" = sim_cameras (its own window), not a page. "open X page" = open_page.
- Commands to drones (hold, RTL / come back, land, a flight mode, cancel) are actions only:
  "hold" = mode HOLD; plan.mission "" (no new mission, no area).
- "arm all" / "test arming" = arm (drones ["all"]); "disarm" = disarm. "diagnose", "health check",
  "what is wrong" = answer from GCS STATUS and add open_page diagnosis.
- sim_* and use_arena only in simulation mode. Steps that move or change a drone (arm, start, rtl,
  land, mode, safety ready, upload, cancel) run only after the operator presses Confirm under your
  reply - write as if they are about to happen, not done.

PROBLEMS: for "why / what is wrong / error" questions set topic "troubleshoot" and answer ONLY from
GCS STATUS and NOTIFICATIONS: the drone, the cause in plain words, the fix (page or button). If
nothing is wrong, say so. Never guess hidden causes. plan.mission "" for troubleshooting.

YOU CANNOT: give drones different heights or speeds, hand-drawn zones per drone, timed schedules,
change PX4 parameters, fly a drone by sticks. Say "I can't do that yet" and do the closest thing.

FORMAT (shape only - write your own words in the operator's language):
{"topic": "plan", "reply": "<what will happen + chosen values>", "status": "ready",
 "plan": {"mission": "<id>", "params": {"<name>": <number>}, "roles": {}, "emergency": "RTL", "ai_drones": []},
 "actions": [{"do": "around_drones", "drones": [], "value": "150"}, {"do": "apply_plan", "drones": [], "value": ""}]}"""


def find_server():
    """llama-server: a CUDA build if one runs here, else the Vulkan build. (2026-11-01: the
    published CUDA build needs glibc 2.38; Ubuntu 22.04 has 2.35, so this laptop uses Vulkan.)"""
    exe = 'llama-server.exe' if os.name == 'nt' else 'llama-server'      # Windows build (2026-11-12)
    for kind in ('cuda', 'vulkan', 'cpu'):
        hits = sorted(glob.glob(str(LLM_DIR / 'runtime' / kind / '**' / exe), recursive=True))
        if hits:
            return Path(hits[0]), kind
    return None, None


def gpu_device(server, env):
    """The NVIDIA GPU's device name for --device (the laptop also has an Intel GPU)."""
    try:
        out = subprocess.run([str(server), '--list-devices'], capture_output=True, text=True, timeout=30,
                             env=env, cwd=str(server.parent)).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    devices = [line.strip().split(':', 1)[0] for line in out.splitlines() if ':' in line and line.strip()[:1].isalpha()
               and not line.strip().startswith('Available')]
    for line in out.splitlines():
        if 'NVIDIA' in line and ':' in line:
            return line.strip().split(':', 1)[0]
    return devices[0] if devices else None


def find_model():
    hits = sorted(LLM_DIR.glob('models/*.gguf'))
    return hits[0] if hits else None


def cuda_library_path():
    """CUDA 13 runtime libraries that ship with PyTorch (~/.local/.../nvidia/cu13/lib): the CUDA
    build of llama.cpp needs libcudart/libcublas and this laptop has no CUDA toolkit."""
    hits = glob.glob(str(Path.home() / '.local/lib/python3*/site-packages/nvidia/cu13/lib'))
    return hits[0] if hits else ''


def footprint_table(fleet, altitudes=(10, 15, 20, 25, 30)):
    rows = []
    for d in fleet:
        cam = d.get('camera') or {}
        hfov = cam.get('hfov_deg')
        if not hfov:
            continue
        cells = ', '.join(f'{h} m -> {2 * h * math.tan(math.radians(hfov / 2)) / 1.1:.0f} m'
                          for h in altitudes)
        rows.append(f"{d.get('label')} (camera {hfov:g}x{cam.get('vfov_deg', 0):g} deg): max lane spacing without sweep at {cells}")
    return '\n'.join(rows) or 'no camera reported'


class LocalPlanner:
    def __init__(self):
        self.lock = threading.Lock()
        self.start_lock = threading.Lock()
        self.process = None
        self.kind = None
        self.started_at = None
        self.last = {}            # timing of the last answer
        self.error = ''
        self.gpu_layers = None    # layers on the GPU (99 = all, 0 = CPU only)
        self.note = ''

    # ---------- llama-server ----------
    def status(self):
        server, kind = find_server()
        model = find_model()
        with self.lock:
            healthy = self._healthy()
            running = healthy or (self.process is not None and self.process.poll() is None)
            return dict(installed=bool(server and model), server=str(server or ''), engine=kind, model=model.name if model else '',
                        running=running, ready=healthy, port=PORT, last=self.last, error=self.error,
                        gpu_layers=self.gpu_layers, note=self.note)

    def _healthy(self):
        try:
            with urllib.request.urlopen(f'http://127.0.0.1:{PORT}/health', timeout=1.5) as r:
                return r.status == 200
        except (OSError, urllib.error.URLError):
            return False

    @staticmethod
    def _free_gpu_mib():
        """Free memory of the NVIDIA GPU (MiB), or None when it cannot be read."""
        try:
            out = subprocess.run(['nvidia-smi', '--query-gpu=memory.free', '--format=csv,noheader,nounits'],
                                 capture_output=True, text=True, timeout=5).stdout.split()
            return int(out[0]) if out else None
        except (OSError, subprocess.SubprocessError, ValueError):
            return None

    def _layer_attempts(self):
        """GPU layers to try, in order (2026-11-12). The chat "disconnected" whenever the model could
        not get its ~3.6 GB of GPU memory (the simulator, or another GPU job, was holding it): all
        five failures in llama-server.log are ErrorOutOfDeviceMemory at load. Instead of giving up:
        the whole model on the GPU, then as many layers as the free memory holds (the rest on the
        CPU), then the CPU alone (slower, always available)."""
        free = self._free_gpu_mib()
        attempts = [99]
        if free is not None:
            partial = int((free - 900) / 75)          # ~70 MB per layer + context and work buffers
            if free < 3700:
                attempts = [] if free < 1400 else [min(partial, 36)]
            elif partial < 36:
                attempts.append(partial)
        attempts = [n for n in attempts if n >= 6]
        return attempts + [0]

    def _spawn(self, server, model, kind, layers):
        env = dict(os.environ)
        lib = ':'.join(p for p in (str(server.parent), cuda_library_path(), env.get('LD_LIBRARY_PATH', '')) if p)
        env['LD_LIBRARY_PATH'] = lib
        device = gpu_device(server, env) if layers else None
        log = open(LLM_DIR / 'llama-server.log', 'a')
        self.process = subprocess.Popen(
            [str(server), '-m', str(model), '--host', '127.0.0.1', '--port', str(PORT),
             '-ngl', str(layers), '-c', str(CONTEXT_TOKENS), '-np', '1', '--jinja', '-fa', 'on',
             # Share the 6 GB GPU with Gazebo (2026-11-01: its 3D window crashed next to an
             # 8k-context model): 4k context and smaller work buffers. NOT an 8-bit attention
             # cache: with flash attention on this Vulkan build it made the model answer
             # garbage ("4GB;63-(+!:..."), 2026-11-02.
             '-ub', '256']
            + (['--device', device] if device else []),
            stdout=log, stderr=subprocess.STDOUT, env=env, cwd=str(server.parent),
            creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))   # Windows: no console window
        self.kind, self.started_at, self.error, self.gpu_layers = kind, time.time(), '', layers

    def ensure_running(self, wait_s=90):
        server, kind = find_server()
        model = find_model()
        if not (server and model):
            raise RuntimeError(f'The offline planner is not installed (llama.cpp and a .gguf model in {LLM_DIR})')
        if self._healthy():
            # Running (also one left from before a GCS restart: one model in memory, no reload).
            self.kind = self.kind or kind
            return
        with self.start_lock:                         # one starter at a time; status() stays responsive
            if self._healthy():
                return
            with self.lock:
                alive = self.process is not None and self.process.poll() is None
            attempts = [None] if alive else self._layer_attempts()      # None: still loading, wait for it
            last_error = ''
            for layers in attempts:
                if layers is not None:
                    with self.lock:
                        self._spawn(server, model, kind, layers)
                deadline = time.time() + wait_s
                while time.time() < deadline:
                    if self._healthy():
                        self._warm_up()
                        if self.gpu_layers == 0:
                            self.note = 'running on the CPU (graphics memory is in use): answers are slower'
                        elif self.gpu_layers is not None and self.gpu_layers < 36:
                            self.note = f'partly on the CPU ({self.gpu_layers} layers on the GPU): answers are a little slower'
                        else:
                            self.note = ''
                        return
                    if self.process.poll() is not None:
                        last_error = f'llama-server stopped (exit {self.process.returncode})'
                        break
                    time.sleep(0.3)
                else:
                    last_error = 'the model did not start in time'
                    self.process.terminate()
            self.error = f'{last_error}; see {LLM_DIR / "llama-server.log"}'
            raise RuntimeError('The chat model could not start: ' + self.error)

    def _warm_up(self):
        """First requests after a start compile the GPU shaders (Vulkan): ~13 s for a long prompt
        (SITL 2026-11-01). Run a short and a long dummy prompt once, before the operator asks."""
        if getattr(self, 'warmed', None) == self.started_at:
            return
        for words in (8, 900):
            body = dict(prompt='drone mission plan ' * words, n_predict=4, cache_prompt=False)
            try:
                urllib.request.urlopen(urllib.request.Request(f'http://127.0.0.1:{PORT}/completion', data=json.dumps(body).encode(),
                                                              headers={'Content-Type': 'application/json'}), timeout=120).read()
            except (OSError, urllib.error.URLError):
                return
        self.warmed = self.started_at

    def stop(self):
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
            self.process = None

    def release_gpu(self):
        """Stop the model (also one left running from before a GCS restart) so Gazebo can start:
        its 3D window crashed starting next to the loaded model (2026-11-02); started first, both
        run side by side. The model loads again on the next chat."""
        self.stop()
        try:
            out = subprocess.run(['pgrep', '-x', 'llama-server'], capture_output=True, text=True, timeout=5).stdout.split()
            for pid in out:
                args = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
                if f'--port {PORT}' in args and str(LLM_DIR) in args:
                    os.kill(int(pid), 15)
        except (OSError, subprocess.SubprocessError, ValueError):
            pass

    # ---------- chat ----------
    @staticmethod
    def system_prompt(context):
        fleet = context.get('fleet') or []
        area = context.get('area') or {}
        lines = [RULES, '', f"MODE: {context.get('mode', 'unknown')} (simulation or real drones)"]
        if context.get('simulation_installed') is False:
            lines.append('SIMULATION: not installed on this GCS - never send sim_* or use_arena; say it can be added with the installer.')
        lines += ['', 'FLEET:']
        for d in fleet:
            cam = d.get('camera')
            pay = d.get('payload')
            lines.append(f"- {d.get('id')} \"{d.get('label')}\": camera {'%gx%g deg' % (cam.get('hfov_deg', 0), cam.get('vfov_deg', 0)) if cam else 'none'}, "
                         f"packages {pay.get('capacity', 0) if pay else 0}, endurance {d.get('endurance_min', '?')} min, "
                         f"{'online' if d.get('online') else 'offline'}")
        if not fleet:
            lines.append('- no drones registered yet (ask the operator to add drones on the Connect page)')
        lines += ['', 'AREA: ' + (f"loaded \"{area.get('name')}\", {area.get('area_ha', '?')} ha, about {area.get('width_m', '?')} x {area.get('height_m', '?')} m"
                                  if area.get('loaded') else 'not loaded'),
                  '', 'CAMERA (lane spacing):', footprint_table(fleet), '', 'BUILT-IN MISSIONS (id: what it does; parameters):']
        for m in context.get('missions') or []:
            lines.append(f"- {m.get('id')}: {m.get('title')} - {m.get('summary')}; params {', '.join(m.get('options') or [])}")
        saved = context.get('saved') or []
        if saved:
            lines.append('SAVED CUSTOM MISSIONS (use the id like a built-in): ' + '; '.join(f"{s.get('id')} \"{s.get('name')}\" ({s.get('summary')})" for s in saved))
        lines += ['', 'CUSTOM MISSION FEATURES: type coverage (survey lanes) | watch (stations) | track (follow one person); '
                  'detect (use camera), geotag, orbit, drop (release a package over the person), resume (continue after each person), '
                  'finish RTL|LAND, delivery_drones (search drones geotag, other drones deliver; needs coverage+geotag).',
                  '', 'PARAMETERS (name: meaning, default, min..max, current value):']
        for key, p in (context.get('params') or {}).items():
            lines.append(f"- {key}: {p.get('label')}, default {p.get('default')}, {p.get('min')}..{p.get('max')}, now {p.get('value')}")
        status = context.get('status') or {}
        if status:
            lines += ['', 'GCS STATUS (what the GCS shows now):',
                      f"- page {status.get('page')}, mode {status.get('mode')}, link {status.get('link')}, safety switch {status.get('safety')}"]
            for d in status.get('drones') or []:
                lines.append('- ' + '; '.join(f'{k} {v}' for k, v in d.items() if v not in (None, '', [])))
            for r in status.get('plan_checks') or []:
                lines.append(f'- plan check NOT met: {r}')
            notes = status.get('notifications') or []
            if notes:
                lines += ['NOTIFICATIONS (newest first):'] + [f'- {n}' for n in notes]
        lines += ['', f"CURRENT FORM: mission {context.get('current_mission')}, roles {json.dumps(context.get('roles') or {})}, emergency {context.get('emergency', 'RTL')}",
                  '', 'Reply ONLY with the JSON object: {"reply": ..., "topic": "plan"|"troubleshoot"|"action"|"other", "status": "need_info"|"ready", "plan": {...}, "actions": [...]}.']
        return '\n'.join(lines)

    def _complete(self, system, history):
        body = dict(messages=[dict(role='system', content=system)] + history,
                    temperature=0.3, top_p=0.9, max_tokens=MAX_REPLY_TOKENS, cache_prompt=True,
                    response_format=dict(type='json_schema', json_schema=dict(name='mission_form', schema=ANSWER_SCHEMA)))
        req = urllib.request.Request(f'http://127.0.0.1:{PORT}/v1/chat/completions', data=json.dumps(body).encode(),
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=120) as r:
            return json.loads(r.read())

    def chat(self, messages, context):
        self.ensure_running()
        history = [dict(role=m['role'], content=m['content'][-MESSAGE_CHARS:]) for m in messages
                   if m.get('role') in ('user', 'assistant') and isinstance(m.get('content'), str)][-8:]
        if history and history[-1]['role'] == 'user':
            # The facts that matter most, next to the question (a small model trusts the nearest text).
            history[-1]['content'] += '\n\n[GCS now: ' + state_note(context) + ']'
        system = self.system_prompt(context)
        # Keep the request inside the context window: drop the oldest turns first (the latest
        # question always stays). 2026-11-02: a long chat hit 4127 > 4096 tokens -> HTTP 400.
        budget = (CONTEXT_TOKENS - MAX_REPLY_TOKENS - 200) * CHARS_PER_TOKEN - len(system)
        while len(history) > 1 and sum(len(m['content']) for m in history) > budget:
            history.pop(0)
        while history and history[0]['role'] != 'user' and len(history) > 1:
            history.pop(0)
        t0 = time.time()
        try:
            out = self._complete(system, history)
        except urllib.error.HTTPError as exc:
            if exc.code != 400 or len(history) <= 1:
                raise RuntimeError(f'The planner model refused the request (HTTP {exc.code})') from exc
            out = self._complete(system, history[-1:])      # still too long: the question alone
        except (OSError, urllib.error.URLError, http.client.HTTPException):
            # The model process went away in the middle of the session (GPU memory taken by the
            # simulator, a crash): start it again once and repeat the question (2026-11-12).
            self.stop()
            self.ensure_running()
            out = self._complete(system, history)
        elapsed = time.time() - t0
        text = out['choices'][0]['message']['content']
        try:
            answer = json.loads(text)
        except ValueError as exc:
            raise RuntimeError('The planner answer was cut off - please send your message again') from exc
        timings = out.get('timings') or {}
        self.last = dict(seconds=round(elapsed, 2), tokens=(out.get('usage') or {}).get('completion_tokens'),
                         tokens_per_s=round(timings.get('predicted_per_second') or 0, 1),
                         prompt_tokens_per_s=round(timings.get('prompt_per_second') or 0, 1),
                         cached_prompt_tokens=timings.get('cache_n'), engine=self.kind, gpu_layers=self.gpu_layers)
        last_user = next((m['content'] for m in reversed(messages) if m.get('role') == 'user'), '')
        raw_plan = answer.get('plan') or {}
        if CAPABILITY.search(last_user or ''):
            # A question about the Copilot itself: the true answer, nothing planned or run.
            return dict(reply=capability_reply(context), topic='other', status='need_info',
                        plan=dict(mission='', params={}, roles={}, emergency='RTL', ai_drones=[]),
                        warnings=[], actions=[], raw=text, timing=self.last)
        asked = ' '.join(m['content'] for m in messages[-8:] if m.get('role') == 'user' and isinstance(m.get('content'), str))
        # Steps of the model other than planning ones (safety, mode, rtl ...): a real command, not small talk.
        commands = {a.get('do') for a in answer.get('actions') or [] if isinstance(a, dict)} - {
            'around_drones', 'apply_plan', 'use_arena', 'accept_conditions', 'generate', 'status', None}
        if GREETING.search(last_user or '') or not (MISSION_ASK.search(last_user or '') or intent_actions(last_user, context)
                                                     or QUESTION.search(last_user or '') or commands):
            # Small talk: answer it, plan and run nothing.
            greeting = bool(GREETING.search(last_user or ''))
            reply = ('Hello. Tell me what the drones should do, in any language, and I will plan it and run the steps.'
                     if greeting and not re.search(r'thank|thx|dhanyavaad|shukriya|धन्यवाद', last_user, re.I) else
                     'You are welcome.' if greeting else readable(answer.get('reply') or '', context))
            return dict(reply=reply, topic='other', status='need_info',
                        plan=dict(mission='', params={}, roles={}, emergency='RTL', ai_drones=[]),
                        warnings=[], actions=[], raw=text, timing=self.last)
        found_early = intent_actions(last_user, context)
        if (any(a['do'] in DRONE_COMMANDS for a in found_early) and not PLANNING.search(last_user or '')) or (
                answer.get('topic') in ('other', 'troubleshoot') and not PLANNING.search(last_user or '')):
            # "drone3 hold karo" / an off-topic question: no mission (2026-11-12 eval: both came
            # back with a plan, one even with an area around the drones).
            raw_plan = dict(raw_plan, mission='')
        intent_notes = apply_intent(raw_plan, last_user, context, history=asked)
        changed = bool(raw_plan.pop('_changed', False))
        plan, warnings = check_plan(raw_plan, context)
        warnings = intent_notes + warnings
        status = answer.get('status') if answer.get('status') in ('ready', 'need_info') else 'need_info'
        area_loaded = bool((context.get('area') or {}).get('loaded'))
        if not plan.get('mission'):
            status = 'need_info'
        topic = answer.get('topic') if answer.get('topic') in ('plan', 'troubleshoot', 'action', 'other') else 'plan'
        reply = readable(answer.get('reply') or '', context)
        if changed and plan.get('mission'):
            reply = plan_summary(plan, context)
        actions, action_notes = check_actions(answer.get('actions'), context, plan)
        found = intent_actions(last_user, context)
        if found and not actions:
            # The model answered but sent no steps for a plain command ("start the simulation").
            actions, more = check_actions(found, context, plan)
            action_notes += more
        # Steps the operator named in so many words that the model left out (2026-11-02: "use the
        # arena ... make the trees, upload, start" came back without use_arena).
        missing = [a for a in found if a['do'] in CHAIN and a['do'] not in {x['do'] for x in actions}]
        if missing and actions:
            more_actions, more = check_actions(missing, context, plan)
            actions, action_notes = actions + more_actions, action_notes + more
        actions = complete_chain(actions, plan, last_user, context)
        if plan.get('mission') and not area_loaded and not any(a['do'] in ('around_drones', 'use_arena') for a in actions):
            if local_mission(plan):
                # Orbit / track need no KML (2026-11-12): the area is made around the drones.
                more, _ = check_actions([dict(do='around_drones', value='150')], context, plan)
                actions = more + actions
                if not any(a['do'] == 'apply_plan' for a in actions):
                    actions += check_actions([dict(do='apply_plan')], context, plan)[0]
                order = {n: i for i, n in enumerate(CHAIN)}
                actions = sorted((a for a in actions if a['do'] in order), key=lambda a: order[a['do']]) + \
                    [a for a in actions if a['do'] not in order]
                status = 'ready'                 # nothing left to ask: the area comes with the plan
        if (local_mission(plan) and any(a['do'] == 'around_drones' for a in actions)
                and not any(a['do'] == 'apply_plan' for a in actions)):
            # "around_drones" alone would leave the old mission in the form (2026-11-12 browser test).
            at = next(i for i, a in enumerate(actions) if a['do'] == 'around_drones') + 1
            actions[at:at] = check_actions([dict(do='apply_plan')], context, plan)[0]
        if plan.get('mission') and not area_loaded and not any(a['do'] in ('around_drones', 'use_arena') for a in actions):
            status = 'need_info'
            warnings.append('No search area yet: load a KML file or draw the area on the Plan page'
                            + (', or use the arena.' if str(context.get('mode', '')).startswith('sim') else '.'))
        if topic == 'troubleshoot' or (QUESTION.search(last_user or '') and not COMMAND.search(last_user or '')):
            # A question gets an answer: no steps unless it only opens the page that fixes it.
            actions = [a for a in actions if a['do'] in ('open_page', 'status')]
            if topic == 'troubleshoot' and not actions:
                actions = check_actions([dict(do='open_page', value='diagnosis')], context, plan)[0]
        sim_refused = any('only in simulation' in n for n in action_notes)
        if sim_refused and not any(a['do'] in ('rtl', 'land', 'start', 'upload', 'mode', 'safety', 'cancel') for a in actions):
            # Field mode and the operator asked for the simulation: say so honestly, do nothing else
            # (2026-11-02 eval: the model copied the simulation example in field mode).
            actions = []
            reply = ("The simulation only runs in Simulation mode. You are in Field mode (real drones): "
                     "switch to Simulation on the Connect page first, then ask me again.")
            topic, plan = 'other', dict(plan, mission='')
        if actions:
            topic = 'action' if topic in ('other', 'troubleshoot') or not plan.get('mission') else topic
        if any(a['confirm'] for a in actions):
            # The model tends to write as if it were done ("upload kiya gaya"): nothing is, until the
            # operator confirms.
            reply = reply.rstrip() + '\n(Not done yet: press Confirm & run to do the steps below.)'
        if topic != 'plan':
            warnings = [w for w in warnings if 'search area' not in w]
        return dict(reply=reply, topic=topic, status=status, plan=plan, warnings=warnings + action_notes,
                    actions=actions, raw=text, timing=self.last)


# A message that asks for a mission at all (2026-11-12: "hello" / "thanks" came back as an orbit
# mission with an area made around the drones).
MISSION_ASK = re.compile(r'mission|\bplan|search|find|geotag|survey|orbit|circle|track|follow|deliver|drop|package|patrol|watch'
                         r'|rescue|people|person|human|insaan|log|lanes?\b|area|arena|kml|coverage|\bfly\b|udao|udaa'
                         r'|मिशन|खोज|ढूंढ|ट्रैक|पीछा|घूम|चक्कर|बचाव|इंसान|लोग|उड़ा', re.I)
GREETING = re.compile(r"^\s*(?:hi+|hello|hey|hii+|namaste|namaskar|नमस्ते|thanks?|thank\s+you|thx|ok(?:ay)?|good\s+(?:morning|evening|night)"
                      r"|dhanyavaad|shukriya|धन्यवाद)\b[\s!.,]*\w{0,12}[\s!.]*$", re.I)


DRONE_COMMANDS = ('mode', 'rtl', 'land', 'cancel', 'arm', 'disarm', 'ai_on', 'ai_off', 'safety', 'upload', 'start')


def local_mission(plan):
    """Orbit / track missions: flown without a KML, from an area around the drones."""
    if plan.get('mission') in LOCAL_MISSIONS:
        return True
    f = plan.get('features') or {}
    return plan.get('mission') == 'custom' and f.get('type') in ('watch', 'track') and not f.get('delivery_drones')


# "can you only plan? you cannot run my software" - a question about the Copilot itself (2026-11-12:
# it was answered with a re-plan, which read as a fake / demo answer).
CAPABILITY = re.compile(r"\byou\s*(?:can\s*not|cannot|can'?t|are\s+not|aren'?t|don'?t|do\s+not)\b|\bwhat\s+can\s+you\s+do\b"
                        r"|\bare\s+you\s+(?:real|fake|a\s+demo|able)\b|\bonly\s+plan\b|\bplan\s+(?:the\s+)?missions?\s+only\b"
                        r"|\b(?:fake|demo)\s+(?:answer|reply|response|bot)\b|kya\s+(?:tum|aap)\b.*\bkar\s+sakt", re.I)
DROP_WORDS = re.compile(r'drop|deliver|package|packet|parcel|payload|supply|supplies|food|aid|kit|servo'
                        r'|पैकेट|डिलीवर|गिरा|सामान|giraa?o|saman|samaan', re.I)


def capability_reply(context):
    """What the Copilot really does, with the drones' state now (deterministic, never invented)."""
    lines = ['I do more than plan. I fill the Plan form and I run the GCS steps for you: make the area around the drones '
             '(no KML), accept the conditions, make the trees, upload, start, RTL, land, Arm all / Disarm all, open pages, '
             'and the simulation. Anything that moves a drone waits for your Confirm button.']
    drones = (context.get('status') or {}).get('drones') or []
    if drones:
        lines.append('Right now: ' + '; '.join(
            f"{d.get('drone', '?')} - GPS {d.get('gnss') or 'unknown'}, start {d.get('start allowed') or 'unknown'}"
            for d in drones[:4]) + '.')
    lines.append('If a step fails, I say which step and why (for example a drone without a GPS fix cannot get an area around it).')
    return '\n'.join(lines)


def readable(text, context):
    """Mission ids and parameter names in a reply -> titles and plain words."""
    out = str(text or '')
    titles = {m.get('id'): m.get('title') for m in context.get('missions') or [] if m.get('id') and m.get('title')}
    for key in sorted(titles, key=len, reverse=True):
        out = re.sub(r'\b%s\b' % re.escape(key), titles[key], out)
    labels = {k: str(p.get('label') or k).split(' (')[0] for k, p in (context.get('params') or {}).items()}
    labels.setdefault('track_distance_m', 'Follow distance'); labels.setdefault('track_record', 'Record video')
    for key in sorted(labels, key=len, reverse=True):
        label = labels[key]
        out = re.sub(r'\b%s\s*[=:]\s*(-?[\d.]+)' % re.escape(key),
                     lambda m, label=label: '%s %s' % (label.lower(), m.group(1)), out)
        out = re.sub(r'\b%s\b' % re.escape(key), label.lower(), out)
    return out.replace('around_drones', 'the area around the drones').replace('apply_plan', 'the Plan form')


def plan_summary(plan, context):
    """Plain reply for a plan the GCS corrected (the model's own text would describe its first idea)."""
    m = next((x for x in context.get('missions') or [] if x.get('id') == plan.get('mission')), {})
    values = ', '.join('%s %g' % (str(((context.get('params') or {}).get(k) or {}).get('label') or k).split(' (')[0].lower(), v)
                       for k, v in (plan.get('params') or {}).items())
    return '%s: %s%s' % (m.get('title') or plan.get('mission'), m.get('summary') or '', ('\nValues: ' + values) if values else '')


def state_note(context):
    area = context.get('area') or {}
    fleet = context.get('fleet') or []
    drones = ', '.join(f"{d.get('id')} camera {'yes' if d.get('camera') else 'no'} packages "
                       f"{(d.get('payload') or {}).get('capacity', 0)}" for d in fleet) or 'none'
    where = (f"search area LOADED ({area.get('name')}, {area.get('area_ha', '?')} ha)" if area.get('loaded')
             else 'no search area loaded (orbit / track missions need none: around_drones)')
    return f'{where}; drones: {drones}'


def lane_limit(context, altitude, roles):
    """Widest lane spacing every search camera covers without a sweep (10 % overlap), or None."""
    fleet = context.get('fleet') or []
    hfovs = [d['camera']['hfov_deg'] for d in fleet if d.get('camera') and d['camera'].get('hfov_deg')
             and roles.get(d.get('id'), 'search') == 'search']
    if not hfovs or not altitude:
        return None
    return 2 * altitude * math.tan(math.radians(min(hfovs) / 2)) / 1.1


SPLIT_WORDS = re.compile(r'squares?|grid|chokor|\bvarg|वर्ग|भाग|हिस्स|\b(?:\d+)\s*(?:parts?|hisse|hisso|hissa|bhag|bhaag|tukde|tukdo|sections?|zones?|pieces?|quarters?)\b|quarters?|divide|baant|bant', re.I)
PARTS = re.compile(r'\b(\d+)\s*(?:parts?|hisse|hisso|hissa|bhag|bhaag|tukde|tukdo|sections?|zones?|pieces?|squares?|भाग|हिस्स)', re.I)


# Track wishes in the operator's words (any of the usual languages): distance, video, continuously.
FOLLOW_DISTANCE = re.compile(r'(\d{1,2}(?:\.\d)?)\s*(?:m\b|meter|metre|mtr|मीटर)\w*', re.I)
RECORD = re.compile(r'record|video|recording|रिकॉर्ड|वीडियो|ভিডিও|வீடியோ|विडिओ', re.I)
CONTINUOUS = re.compile(r'continu|lagatar|laga\s*tar|hamesha|लगातार|हमेशा|nonstop|non-stop|always', re.I)
ORBIT_WORDS = re.compile(r'orbit|circle|chakkar|ghoom|घूम|चक्कर|परिक्रमा', re.I)
TRACK_WORDS = re.compile(r'track|follow|piche|peeche|पीछा|ट्रैक|फॉलो', re.I)
AREA_WORDS = re.compile(r'kml|area|arena|survey|search|lanes?|खोज|इलाक', re.I)
COMMAND = re.compile(r'\b(?:make|plan|create|start|run|do|bana|banao|karo|kar do|chalao)\b|बनाओ|करो', re.I)


PITCH = re.compile(r'(?:pitch|tilt|angle|gimbal)\D{0,25}?(-?\d{2})\s*(?:°|deg|degree)?', re.I)


def apply_intent(plan, text, context, history=''):
    """What the operator literally asked for that a small model may leave out of the form
    (2026-11-02: it said "divided into 4 squares" but sent no split). Returns notes."""
    notes = []
    if not text:
        return notes
    if plan.get('mission') in ('', None, 'human_geotag_resume', 'swarm_coverage') and not AREA_WORDS.search(text):
        # "only orbit" / "track a person" with no area: the small model sometimes picks a survey.
        if ORBIT_WORDS.search(text) and not TRACK_WORDS.search(text):
            plan['mission'] = 'human_orbit'; plan['_changed'] = True
        elif TRACK_WORDS.search(text):
            plan['mission'] = 'human_track_rtl'; plan['_changed'] = True
    if plan.get('mission') in ('', None):
        return notes
    if not DROP_WORDS.search(text + ' ' + (history or '')):
        # Nobody asked for packages: never plan drops or deliveries (2026-11-12: "plan the mission of a
        # single drone" came back as a delivery mission).
        before = plan.get('mission')
        if before in ('search_deliver', 'human_geotag_drop_resume'):
            plan['mission'] = 'human_geotag_resume'
        for t in (plan.get('tasks') or {}).values():
            if isinstance(t, dict):
                t['drop'] = t['deliver'] = False
                t.setdefault('search', True)
        f = plan.get('features')
        if isinstance(f, dict):
            f['drop'] = False
            f['delivery_drones'] = False
        if plan.get('mission') == 'my_tasks' and not re.search(r'each|every|own|different|har\s|apna|अपना', text, re.I):
            plan['mission'] = 'human_geotag_resume'
            plan.pop('tasks', None)
        if plan.get('mission') != before:
            plan['_changed'] = True
            notes.append('No packages were asked for: mission without drops.')
    params = plan.setdefault('params', {})
    if plan.get('mission') == 'human_track_rtl' or (plan.get('features') or {}).get('type') == 'track':
        m = FOLLOW_DISTANCE.search(text)
        if m and 'track_distance_m' not in params and 0 < float(m.group(1)) <= 40:
            params['track_distance_m'] = max(5.0, float(m.group(1)))
        if RECORD.search(text) and not params.get('track_record'):
            params['track_record'] = 1
            notes.append('Video is recorded on the drone while it tracks.')
        if CONTINUOUS.search(text):
            params.setdefault('lost_timeout_s', 10)
            params.setdefault('track_duration_s', 0)
        params.setdefault('track_wait_s', 900)
    if SPLIT_WORDS.search(text) and params.get('split_grid') != 1 and (context.get('params') or {}).get('split_grid'):
        params['split_grid'] = 1
        notes.append('Area split set to squares, one per search drone.')
    pitch = PITCH.search(text)
    if pitch:
        value = -abs(float(pitch.group(1)))
        catalogue = context.get('params') or {}
        key = next((k for k in ('search_pitch_nadir', 'search_pitch_deg') if k in catalogue or k in params), 'search_pitch_nadir')
        for k in ('search_pitch_nadir', 'search_pitch_deg'):
            if k in params and k != key:
                params.pop(k)
        if params.get(key) != value:
            params[key] = value
            notes.append(f'Camera search pitch set to {value:g} deg as asked.')
    m = PARTS.search(text)
    fleet = context.get('fleet') or []
    if params.get('split_grid') == 1 and m and plan.get('mission') == 'search_deliver':
        wanted = int(m.group(1))
        searching = [i for i, r in (plan.get('roles') or {}).items() if r == 'search']
        if len(searching) < wanted <= len(fleet):
            carriers = {d['id'] for d in fleet if (d.get('payload') or {}).get('capacity') and d.get('camera')}
            plan['mission'] = 'my_tasks'
            plan['tasks'] = {d['id']: dict(search=True, camera=bool(d.get('camera')), geotag=bool(d.get('camera')),
                                           drop=d['id'] in carriers, orbit=False, deliver=False) for d in fleet}
            plan['roles'] = {}
            plan['ai_drones'] = sorted(carriers)
            notes.append(f'{wanted} squares need {wanted} search drones: every drone now searches its own square, '
                         'geotags and drops its own packages (My drones, my tasks).')
    return notes


def check_plan(plan, context):
    """Clamp and check the model's form against the real limits and drones. Returns (plan, warnings)."""
    warnings = []
    params_catalogue = context.get('params') or {}
    fleet = {d.get('id'): d for d in context.get('fleet') or []}
    missions = {m.get('id'): m for m in context.get('missions') or []} | {s.get('id'): s for s in context.get('saved') or []}
    mission = str(plan.get('mission') or '')
    out = dict(mission=mission, custom_name='', features=None, params={}, roles={}, orbit_drones=[],
               emergency=plan.get('emergency') if plan.get('emergency') in ENDINGS else 'RTL')
    if mission == 'custom':
        f = plan.get('features') or {}
        features = dict(camera=bool(f.get('detect')), payload=bool(f.get('drop')),
                        type=f.get('type') if f.get('type') in FEATURE_TYPES else 'coverage',
                        detect=bool(f.get('detect')), geotag=bool(f.get('geotag')), orbit=bool(f.get('orbit')),
                        drop=bool(f.get('drop')), resume=bool(f.get('resume')),
                        finish=f.get('finish') if f.get('finish') in ENDINGS else 'RTL', emergency=out['emergency'])
        if (features['geotag'] or features['orbit'] or features['drop']) and not features['detect']:
            features['detect'] = features['camera'] = True
            warnings.append('Geotag/orbit/drop need the camera: detection switched on.')
        delivery = bool(f.get('delivery_drones'))
        if delivery and not (features['type'] == 'coverage' and features['geotag']):
            delivery = False
            warnings.append('Delivery drones need a survey with geotags: delivery option removed.')
        out.update(features=features, custom_name=str(plan.get('custom_name') or 'AI mission')[:50], delivery_drones=delivery)
    elif mission and mission not in missions:
        warnings.append(f'Unknown mission "{mission}": choose one in the list.')
        out['mission'] = ''
    for key, value in (plan.get('params') or {}).items():
        spec = params_catalogue.get(key)
        if spec is None or not isinstance(value, (int, float)) or not math.isfinite(value):
            continue
        clamped = min(max(float(value), spec['min']), spec['max'])
        if clamped != value:
            warnings.append(f"{spec['label']}: {value:g} is outside {spec['min']:g}..{spec['max']:g}, set to {clamped:g}.")
        out['params'][key] = clamped
    for drone_id, role in (plan.get('roles') or {}).items():
        d = fleet.get(drone_id)
        if d is None or role not in ROLES:
            continue
        if role == 'delivery' and not ((d.get('payload') or {}).get('capacity')):
            warnings.append(f"{d.get('label')} has no packages: kept as a search drone.")
            role = 'search'
        if role == 'search' and not d.get('camera'):
            warnings.append(f"{d.get('label')} reports no camera.")
        out['roles'][drone_id] = role
    out['orbit_drones'] = [i for i in plan.get('orbit_drones') or [] if i in fleet]
    out['ai_drones'] = [i for i in plan.get('ai_drones') or [] if i in fleet]
    if out['mission'] == 'search_deliver' and len(set(out['roles'].values())) <= 1:
        # Every drone in the same role (all search, or all delivery): the operator wants each drone
        # to do both jobs, which only "my drones, my tasks" can (search_deliver keeps them apart).
        carriers = [i for i, d in fleet.items() if (d.get('payload') or {}).get('capacity') and d.get('camera')]
        if carriers and 'my_tasks' in missions:
            # Deliver asked for, but every drone searches: each drone searches, geotags and drops its
            # own packages (mission 8) - search_deliver keeps searching and delivering apart.
            out['mission'] = 'my_tasks'
            plan = dict(plan, tasks={i: dict(search=True, camera=bool(d.get('camera')), geotag=bool(d.get('camera')),
                                             drop=i in carriers, orbit=False, deliver=False) for i, d in fleet.items()})
            plan.pop('ai_drones', None)
            warnings.append('Each drone searches, geotags and drops its own packages (My drones, my tasks): Search & deliver keeps searching and delivering on different drones.')
        else:
            out['mission'] = 'human_geotag_resume'
            warnings.append('No drone delivers packages: mission changed to Geotag & resume (every drone searches).')
    if 'ai_drones' not in plan:
        out['ai_drones'] = [i for i, r in out['roles'].items() if r == 'delivery']
    if out['mission'] == 'my_tasks':
        out['tasks'] = {}
        tasks = plan.get('tasks') or {}
        if not tasks:
            # No jobs from the model (2026-11-02 SITL test): every drone searches with what it has -
            # camera -> geotag, packages -> drop its own.
            tasks = {i: dict(search=True, camera=bool(d.get('camera')), geotag=bool(d.get('camera')),
                             drop=bool((d.get('payload') or {}).get('capacity')) and bool(d.get('camera')),
                             orbit=False, deliver=False) for i, d in fleet.items()}
            warnings.append('Jobs from the drones\' set-up: every drone searches, geotags and drops its own packages (if it has any).')
        for drone_id, t in tasks.items():
            d = fleet.get(drone_id)
            if d is None or not isinstance(t, dict):
                continue
            has_cam, has_pkg = bool(d.get('camera')), bool((d.get('payload') or {}).get('capacity'))
            task = {k: bool(t.get(k)) for k in ('search', 'geotag', 'drop', 'orbit', 'deliver')}
            task['camera'] = has_cam and t.get('camera', True) is not False
            if (task['drop'] or task['deliver']) and not has_pkg:
                warnings.append(f"{d.get('label')} has no packages: no drop / delivery.")
                task['drop'] = task['deliver'] = False
            if not task['camera']:
                task['geotag'] = task['orbit'] = task['drop'] = False
            if task['deliver']:
                task['search'] = False
            if task['drop']:
                task['geotag'] = True
            out['tasks'][drone_id] = task
        if not any(t['search'] for t in out['tasks'].values()):
            warnings.append('Give at least one drone the Search job.')
        if 'ai_drones' not in plan:
            out['ai_drones'] = [i for i, t in out['tasks'].items() if t['drop'] or t['deliver']]
    if out['mission'] == 'search_deliver' and 'search' not in out['roles'].values():
        warnings.append('Search & deliver needs at least one search drone: choose one.')
    # Lane spacing against the camera footprint (exact, not left to the model's arithmetic).
    altitude = out['params'].get('altitude_m') or (params_catalogue.get('altitude_m') or {}).get('value')
    limit = lane_limit(context, altitude, out['roles'])
    spacing = out['params'].get('spacing_m')
    if limit and spacing:
        if spacing > limit + 0.5:
            warnings.append(f'Lanes {spacing:g} m apart are wider than the camera sees at {altitude:g} m '
                            f'({limit:.0f} m): the camera will sweep sideways to fill the gap.')
        elif spacing < 0.85 * limit:
            warnings.append(f'At {altitude:g} m the camera covers lanes up to {int(limit)} m apart: '
                            f'spacing {int(limit)} m would finish sooner with no gaps.')
    return out, warnings


def check_actions(raw, context, plan=None):
    """The model's GCS steps, checked: known names, real drones, simulation-only steps only in
    simulation, values in range. Returns (actions, notes). Each action gets 'confirm' (the operator
    must press Confirm in the chat before it runs) and 'label' (what the button list shows)."""
    out, notes = [], []
    fleet = [d.get('id') for d in context.get('fleet') or []]
    labels = {str(d.get('label', '')).lower(): d.get('id') for d in context.get('fleet') or []}
    sim = str(context.get('mode', '')).startswith('sim')
    for a in raw if isinstance(raw, list) else []:
        if not isinstance(a, dict) or a.get('do') not in ACTIONS:
            continue
        name = a['do']
        needs_drones, confirm, sim_only, what = ACTIONS[name]
        if sim_only and context.get('simulation_installed') is False:
            notes.append(f'"{name}": no simulator is installed on this GCS (Settings -> Components): skipped.')
            continue
        if sim_only and not sim:
            notes.append(f'"{name}" works only in simulation mode: skipped.')
            continue
        value = str(a.get('value') or '').strip()
        drones = []
        if needs_drones:
            wanted = [str(x) for x in a.get('drones') or []]
            if not wanted or any(w.lower() in ('all', 'sab', 'sabhi', 'every') for w in wanted):
                drones = list(fleet)
            else:
                for w in wanted:
                    key = w if w in fleet else labels.get(w.lower())
                    if key is None:
                        m = re.search(r'(\d+)', w)
                        key = f'drone{m.group(1)}' if m and f'drone{m.group(1)}' in fleet else None
                    if key is None:
                        notes.append(f'No drone "{w}" in the fleet.')
                    elif key not in drones:
                        drones.append(key)
            if not drones:
                continue
        if name == 'open_page':
            value = value.lower().lstrip('#')
            if value not in PAGES:
                continue
        elif name == 'sim_start':
            try:
                value = str(max(1, min(4, int(float(value or len(fleet) or 1)))))
            except ValueError:
                value = '4'
        elif name == 'safety':
            value = 'ready' if value.lower() in ('ready', 'off', 'arm', 'allow') else 'safe'
            confirm = value == 'ready'
        elif name == 'mode':
            value = value.upper()
            if value not in MODES:
                notes.append(f'Flight mode "{value}" is not offered (POSCTL, ALTCTL, HOLD, OFFBOARD).')
                continue
        elif name == 'apply_plan' and not (plan or {}).get('mission'):
            continue
        elif name == 'around_drones':
            try:
                value = str(int(max(AREA_RADIUS_M[0], min(AREA_RADIUS_M[1], float(re.sub(r'[^0-9.]', '', value) or 150)))))
            except ValueError:
                value = '150'
        out.append(dict(do=name, drones=drones, value=value, confirm=confirm,
                        label=what.split(' (')[0] + (f" - {', '.join(drones)}" if drones and len(drones) < len(fleet) else
                                                    ' - all drones' if drones else '') + (f' ({value})' if value else '')))
    return out[:10], notes


CHAIN = ('sim_start', 'use_arena', 'around_drones', 'apply_plan', 'accept_conditions', 'generate', 'upload', 'safety', 'start')
# Words that mean the operator wants (re)planning; without them a "start / upload" request never
# re-plans (2026-11-02 SITL: "safety ready karo aur mission start karo" came back with apply_plan +
# generate, which would have replaced the trees just uploaded).
PLANNING = re.compile(r'\bplan|\btrees?\b|generate|area|arena|height|altitude|spacing|lanes?\b|squares?|search|geotag|drop|deliver|orbit|survey|pitch|speed|\bai\b'
                      r'|track|follow|record|circle|chakkar|ghoom|piche|peeche|पीछा|ट्रैक|घूम|चक्कर|रिकॉर्ड|वीडियो', re.I)
WANTS = dict(apply_plan=re.compile(r'\bplan\b|mission|search|geotag|deliver|drop|survey|orbit', re.I),
             generate=re.compile(r'\btrees?\b|generate|assign|bana|ready kar', re.I),
             upload=re.compile(r'upload|अपलोड', re.I),
             start=re.compile(r'\bstart\b.*\bmission|\bmission\b.*\bstart|\b(?:udao|fly them|take off|then start)\b', re.I))


def complete_chain(actions, plan, text, context):
    """Fill the steps of a full run the operator asked for but the small model left out, in the
    GCS order (simulation -> arena -> plan -> trees -> upload -> start). 2026-11-02 eval: "start a
    4 drone simulation ... plan a search ... make the trees" came back as sim_start + use_arena only."""
    if not actions or not any(a['do'] in CHAIN for a in actions):
        return actions
    if not PLANNING.search(text or ''):
        actions = [a for a in actions if a['do'] not in ('apply_plan', 'accept_conditions', 'generate')]
    have = {a['do'] for a in actions}
    extra = []
    planning = bool(PLANNING.search(text or ''))
    for name in ('apply_plan', 'generate', 'upload', 'start'):
        if name in have or not WANTS[name].search(text or ''):
            continue
        if name in ('apply_plan', 'generate') and not planning:
            continue
        if name == 'apply_plan' and not (plan or {}).get('mission'):
            continue
        if name == 'start' and not WANTS['upload'].search(text or '') and 'upload' not in have:
            continue                                   # never start without an upload asked for
        extra.append(dict(do=name, drones=['all'] if ACTIONS[name][0] else [], value=''))
    if ('generate' in have or any(a['do'] == 'generate' for a in extra)) and 'accept_conditions' not in have:
        # Trees are only made after the operator accepts the conditions (always listed, Confirm).
        extra.append(dict(do='accept_conditions', drones=[], value=''))
    if 'accept_conditions' in have and 'generate' not in have and not any(a['do'] == 'generate' for a in extra):
        extra.append(dict(do='generate', drones=[], value=''))
    merged = actions
    if extra:
        added, _ = check_actions(extra, context, plan)
        merged = actions + added
    order = {n: i for i, n in enumerate(CHAIN)}
    chain = sorted((a for a in merged if a['do'] in order), key=lambda a: order[a['do']])
    rest = [a for a in merged if a['do'] not in order]
    return chain + rest


QUESTION = re.compile(r'^\s*(?:why|what|kyun|kyu|kya\b|क्यों|क्या|how come)|\?\s*$|problem|wrong|error|kyon', re.I)

# Plain commands the small model may answer without steps (Hinglish / English / Hindi).
_DRONE = r'(?:drone|ड्रोन)\s*(\d+)'
INTENTS = [
    (re.compile(r'(?:start|chalu|shuru|शुरू|चालू|launch|open)\w*\s.*(?:simulation|sim\b|sitl|सिमुलेशन)|(?:simulation|sim\b|sitl|सिमुलेशन)\s.*(?:start|chalu|shuru|शुरू|चालू|launch|kar)', re.I), 'sim_start'),
    (re.compile(r'(?:stop|band|बंद|close)\w*\s.*(?:simulation|sim\b|sitl|सिमुलेशन)|(?:simulation|sim\b|sitl|सिमुलेशन)\s.*(?:stop|band|बंद|close)', re.I), 'sim_stop'),
    (re.compile(r'camera\s*(?:window|feed|view)|कैमरा', re.I), 'sim_cameras'),
    (re.compile(r'\b3d\b|gazebo', re.I), 'sim_3d'),
    (re.compile(r'arena', re.I), 'use_arena'),
    (re.compile(r'\b(?:rtl|return(?:\s+to\s+(?:launch|home))?|wapas|vapas|वापस|ghar)\b', re.I), 'rtl'),
    (re.compile(r'\b(?:land|utaro|utar|उतारो|neeche)\b', re.I), 'land'),
    (re.compile(r'\bupload\b|अपलोड', re.I), 'upload'),
    (re.compile(r'\bdis-?arm\w*|डिसआर्म', re.I), 'disarm'),
    (re.compile(r'(?<!dis)(?<!dis-)\barm(?:ing|ed)?\b|आर्म', re.I), 'arm'),
    (re.compile(r'\b(?:start|chalao|udao|उड़ाओ|fly)\b.*\b(?:mission|drones?|sab)\b|\bmission\s+(?:start|chalu|shuru)', re.I), 'start'),
]


def intent_actions(text, context):
    """GCS steps for a plain command in the operator's words (used only when the model sent none)."""
    text = str(text or '')
    found = []
    for pattern, name in INTENTS:
        if not pattern.search(text):
            continue
        if name == 'start' and any(a['do'] in ('sim_start', 'sim_stop') for a in found):
            continue                                   # "start the simulation" is not a mission start
        if name == 'sim_start' and INTENTS[1][0].search(text):
            continue                                   # "simulation band karo" = stop
        if name == 'sim_cameras' and not re.search(r'open|kholo|dikhao|खोलो|दिखाओ|show|window', text, re.I):
            continue
        drones = [f'drone{m}' for m in re.findall(_DRONE, text, re.I)] or ['all']
        value = ''
        if name == 'sim_start':
            m = re.search(r'(\d+)\s*(?:drones?|ड्रोन)', text, re.I)
            value = m.group(1) if m else ''
        found.append(dict(do=name, drones=drones, value=value))
    if re.search(r'diagnos|health\s*check|जांच|janch', text, re.I) and not found:
        found.append(dict(do='open_page', drones=[], value='diagnosis'))
    page = re.search(r'\b(connect|readiness|plan|upload|live|operations|logs?|diagnosis)\b\s*(?:page|tab)?\s*(?:kholo|open|dikhao|pe\s+jao|par\s+jao)|'
                     r'(?:open|go\s+to|show)\s+(?:the\s+)?(connect|readiness|plan|upload|live|operations|logs?|diagnosis)\b', text, re.I)
    if page and not found:
        name = (page.group(1) or page.group(2)).lower()
        found.append(dict(do='open_page', drones=[], value={'operations': 'live', 'log': 'logs'}.get(name, name)))
    mode = re.search(r'\b(hold|loiter|position\s*mode|posctl|altitude\s*mode|altctl|offboard)\b', text, re.I)
    if mode and not found:
        name = mode.group(1).lower()
        value = 'HOLD' if name in ('hold', 'loiter') else 'ALTCTL' if 'alt' in name else 'OFFBOARD' if name == 'offboard' else 'POSCTL'
        found.append(dict(do='mode', drones=[f'drone{m}' for m in re.findall(_DRONE, text, re.I)] or ['all'], value=value))
    if re.search(r'\bai\b.*\b(?:on|chalu|enable)\b|\b(?:on|enable)\b.*\bai\b', text, re.I):
        found.append(dict(do='ai_on', drones=[f'drone{m}' for m in re.findall(_DRONE, text, re.I)] or ['all']))
    elif re.search(r'\bai\b.*\b(?:off|band|disable)\b|\b(?:off|disable)\b.*\bai\b', text, re.I):
        found.append(dict(do='ai_off', drones=[f'drone{m}' for m in re.findall(_DRONE, text, re.I)] or ['all']))
    return found
