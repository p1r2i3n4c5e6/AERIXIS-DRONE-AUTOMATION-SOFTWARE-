// Watches every poll for events an operator must not miss and raises each once as a small toast in
// the bottom-right corner (errors stay longer, nothing covers the screen); everything also lands
// in the bell's notification history. Only a failure of AERIXIS core on an aircraft in the air
// (not running on the Pi, or the FC guardian took over after losing it) also opens the full-screen
// emergency view (emergency.js); the Emergency button opens it at any time. Onboard log lines and GCS errors can be shown as toasts too (bell → setting).
import { toast, isFresh, rescueOf, linksOf, linkUp, prefs, stripAnsi } from './core.js';
import { guardianOf, guardianText } from './links.js';
import { sim } from './simarena.js';

// Simulation start-up: while the simulation starts or a drone joins, and 45 s after it is ready,
// the simulated drones log transient errors ("PX4 uXRCE-DDS disconnected", "waiting for mission
// interpreter") before every link is up. They are not faults: no pop-ups for them (2026-10-31).
let simState = null, simReadyAt = 0;
function simSettling(s) {
  if (s.mode !== 'sim') return false;
  const st = sim.status?.state;
  if (st !== simState) { if (st === 'running') simReadyAt = Date.now(); simState = st; }
  return st === 'starting' || st === 'adding' || st === 'stopping' || Date.now() - simReadyAt < 45000;
}

const seen = new Map();   // key -> last value, so each condition alerts once until it clears
const since = new Map();  // key -> first time a condition was observed (debounce)
const ERR = 20000, WARN = 10000;
// Person response operations (onboard behaviour tree) and what the pop-up says when one starts.
const RESPONSE_OPS = {
  ApproachOverhead: ['person found — mission paused', 'Flying over the person to geotag them.'],
  GeotagOverhead: ['person found — mission paused', 'Over the person: taking the geotag.'],
  TrackTarget: ['person found — mission paused', 'Tracking the person.'],
  OrbitTarget: ['person found — mission paused', 'Orbiting the person.'],
  AcquireTarget: ['delivery — mission paused', 'Looking for the person to deliver a package to.'],
  FlyToTarget: ['delivery — mission paused', 'Flying to the person to drop a package.'],
  DropAtTarget: ['delivery — mission paused', 'Flying to the person to drop a package.'],
};
const COVER_OPS = ['SurveyWaypoint', 'ResumeCoverage', 'HelpRemainingLanes'];

function edge(key, active, delayMs = 0) {
  const now = Date.now();
  if (!active) { since.delete(key); const was = seen.get(key); seen.set(key, false); return was === true ? 'cleared' : null; }
  if (!since.has(key)) since.set(key, now);
  if (now - since.get(key) < delayMs || seen.get(key) === true) return null;
  seen.set(key, true); return 'raised';
}

// Log lines as toasts: 'warnings' (errors + warnings) | 'errors' | 'off'. At most one toast per
// aircraft every 4 s; the rest are counted into the next one and kept in the bell history.
export const LOG_TOASTS = [['warnings', 'Errors + warnings'], ['errors', 'Errors only'], ['off', 'Off']];
export const logToasts = { get: () => prefs.get('logToasts', 'warnings'), set: v => prefs.set('logToasts', v) };
const logCursor = new Map(), logGate = new Map();
function logLines(id, name, lines, quiet) {
  const last = logCursor.get(id);
  if (lines.length) logCursor.set(id, Math.max(last ?? 0, ...lines.map(l => l.time)));
  if (last === undefined || quiet) return;   // first sight of this aircraft: history, not news
  const mode = logToasts.get();
  if (mode === 'off') return;
  const wanted = lines.filter(l => l.time > last && (l.level === 'ERROR' || l.level === 'FATAL' || (mode === 'warnings' && (l.level === 'WARN' || l.level === 'WARNING'))));
  if (!wanted.length) return;
  const gate = logGate.get(id) || { t: 0, skipped: 0 };
  if (Date.now() - gate.t < 4000) { gate.skipped += wanted.length; logGate.set(id, gate); return; }
  const l = wanted[wanted.length - 1], bad = l.level === 'ERROR' || l.level === 'FATAL';
  const more = wanted.length - 1 + gate.skipped;
  toast(`${name} onboard ${bad ? 'error' : 'warning'}`, stripAnsi(l.message).slice(0, 220) + (more ? `  (+${more} more)` : ''), bad ? 'bad' : 'warn', bad ? ERR : WARN);
  logGate.set(id, { t: Date.now(), skipped: 0 });
}

let primed = false, gcsLogT = null;
export function watch(s) {
  // The first poll only records the current state: no flood of toasts when the page opens.
  if (!s.stateOk && !primed) return;
  const quiet = !primed || simSettling(s);
  const raise = (fn) => { if (!quiet) fn(); };

  let e = edge('gcs-offline', !s.stateOk, 3000);
  if (e === 'raised') raise(() => toast('GCS server not responding', 'The ground station backend stopped answering. Check the "Custom GCS" terminal; nothing can be sent until it is back.', 'bad', 0));
  if (e === 'cleared') raise(() => toast('GCS server back online', '', 'ok'));

  const hadLink = seen.get('link-ever');
  if (linkUp()) seen.set('link-ever', true);
  e = edge('link-lost', hadLink && !linkUp(), 6000);
  if (e === 'raised') raise(() => toast('Telemetry link lost', 'No MAVLink heartbeat for several seconds. Aircraft keep executing their onboard tree, but you cannot see or command them. Check the radio / antenna / serial cable.', 'bad', 0));
  if (e === 'cleared') raise(() => toast('Telemetry link restored', '', 'ok'));

  // GCS server errors (e.g. an emergency command that was not acknowledged).
  if (s.stateOk) {
    // Only the GCS's OWN errors (2026-12-06): a drone's messages (guardian, PX4 link, onboard log) carry its system
    // ID and have their own per-drone alerts; they were shown as "GCS error" (31 + 26 pop-ups in one test session).
    const gcsLogs = (s.state?.logs || []).filter(l => l.severity === 'ERROR' && l.drone == null
      && !/^(System \d+ |mavlink_gateway_|PX4 uXRCE-DDS|AERIXIS core:)/.test(l.message || ''));
    const lastGcs = gcsLogs[gcsLogs.length - 1], key = lastGcs ? `${lastGcs.time}${lastGcs.message}` : '';
    if (lastGcs && gcsLogT !== null && key !== gcsLogT) raise(() => toast('GCS error', lastGcs.message, 'bad', ERR));
    gcsLogT = key;
  }

  for (const d of s.fleet) {
    const id = d.drone_id, name = d.label, data = d.data || {}, r = rescueOf(d) || {}, v = r.vehicle || {};
    const fc = linksOf(d).fc || {}, sw = linksOf(d).swarm || {}, active = !!data.active, exec = data.execution || {};
    if (isFresh(d)) seen.set(`ever:${id}`, true);
    e = edge(`lost:${id}`, seen.get(`ever:${id}`) && !isFresh(d), active ? 5000 : 12000);
    if (e === 'raised') raise(() => toast(`${name}: ${active ? 'no status while flying' : 'status lost'}`, active ? `The onboard manager has not answered (${d.error || d.connection}). The aircraft continues its mission and its own safety checks.` : (d.error || d.connection), active ? 'bad' : 'warn', active ? 0 : WARN));
    if (e === 'cleared') raise(() => toast(`${name}: status restored`, '', 'ok'));

    e = edge(`abort:${id}`, !!r.flags?.AbortRequested);
    if (e === 'raised') raise(() => toast(`${name}: ABORT`, `Onboard safety aborted the mission: ${r.flags.reason || 'reason not reported'}. It returns/lands; reconcile on the ground afterwards.`, 'bad', 0));

    const runEnd = exec.mission_id && ['FAILURE', 'ERROR', 'CANCELLED', 'INTERRUPTED', 'SUCCESS'].includes(exec.state) ? `${exec.mission_id}:${exec.state}` : null;
    const prevEnd = seen.get(`end:${id}`);
    if (runEnd && prevEnd !== runEnd) {
      // A delivery that failed (phase 2) is a warning that stays until closed: the person is still
      // open on the fleet board, so another drone with packages can serve them.
      if (prevEnd !== undefined) raise(() => exec.state === 'SUCCESS' ? (/delivery not done/.test(exec.detail || '')
        ? toast(`${name}: delivery not done`, `${exec.detail}. The person stays open on the fleet board for another drone with packages.`, 'warn', 0)
        : toast(`${name}: mission completed`, exec.detail || '', 'ok', WARN))
        : toast(`${name}: mission ${exec.state.toLowerCase()}`, exec.detail || 'The behaviour tree ended without success. See Operations → BT execution and the onboard log for the failing node.', 'bad', 0));
      seen.set(`end:${id}`, runEnd);
    } else if (!runEnd && prevEnd === undefined) seen.set(`end:${id}`, null);

    // Person response pop-ups (2026-12-10, user): person found -> mission paused, geotag made, mission resumed.
    // From the drone's active operation and its geotag list (each tag has a unique id); the first sight of an
    // aircraft is history, not news.
    const tags = r.geotags || [], knownTags = seen.get(`tags:${id}`);
    if (knownTags === undefined) seen.set(`tags:${id}`, new Set(tags.map(t => t.id)));
    else for (const t of tags) {
      if (knownTags.has(t.id)) continue;
      knownTags.add(t.id);
      if (seen.get(`resp:${id}`)) seen.get(`resp:${id}`).tagged = true;
      const at = Number.isFinite(t.latitude) ? `${t.latitude.toFixed(6)}, ${t.longitude.toFixed(6)}` : 'position recorded';
      raise(() => toast(`${name}: person geotagged ✓`, `${t.label || 'person'} at ${at}${t.sigma_m != null ? ` ±${t.sigma_m} m` : ''}`, 'ok', WARN));
    }

    const op = r.active_operation || '';
    let resp = seen.get(`resp:${id}`);
    if (active && RESPONSE_OPS[op]) {
      if (!resp && seen.has(`ops:${id}`)) {
        const [title, text] = RESPONSE_OPS[op];
        raise(() => toast(`${name}: ${title}`, text, 'info', WARN));
      }
      if (!resp) { resp = { tagged: false }; seen.set(`resp:${id}`, resp); }
    } else if (resp && (!active || COVER_OPS.includes(op))) {
      seen.delete(`resp:${id}`);
      if (active) raise(() => toast(`${name}: mission resumed`, resp.tagged ? 'Person geotagged; back on the search lanes.'
        : 'The person was not geotagged (lost from view); their rough position is kept. Back on the search lanes.',
        resp.tagged ? 'ok' : 'warn', WARN));
    }
    seen.set(`ops:${id}`, true);
    // Flight-controller faults (2026-12-06): only when they persist 5 s (PX4 reports sensors unhealthy for a few
    // seconds while it starts: 24 pop-ups per test session), and again only when a NEW fault appears.
    // Position-estimate flags (2026-12-10, user): "local/global position, velocity, home position invalid" mean PX4 has
    // no trustworthy position yet (indoors, weak GPS). On the ground disarmed that is "not ready to fly", told once
    // as a fading warning; armed or flying it stays a red fault below.
    const armed = fc.status?.arming === 'armed';
    const POSITION = /(local|global) (position|velocity) invalid|home position invalid|position invalid|velocity invalid/i;
    const allFaults = [...(fc.sensors || []).map(x => `${x} sensor unhealthy${x.startsWith('MAG') ? ' (compass calibration / interference)' : ''}`), ...(fc.faults || [])];
    const waiting = armed ? [] : allFaults.filter(f => POSITION.test(f));
    const faults = armed ? allFaults : allFaults.filter(f => !POSITION.test(f));
    e = edge(`nopos:${id}`, waiting.length > 0, 5000);
    if (e === 'raised') raise(() => toast(`${name}: not ready to fly — waiting for a position fix`,
      `PX4 has no trustworthy position yet (${waiting.join('; ')}). Normal indoors or with weak GPS; it clears with a good GPS fix outdoors.`, 'warn', WARN));
    const shown = seen.get(`faults-shown:${id}`) || [];
    const fresh = faults.filter(f => !shown.includes(f));
    e = edge(`faults:${id}`, fresh.length > 0, 5000);
    if (e === 'raised') {
      raise(() => toast(`${name}: flight controller fault`, `Do not fly until resolved: ${faults.join('; ')}`, 'bad', 0));
      seen.set(`faults-shown:${id}`, [...shown, ...fresh]);
      seen.set(`faults:${id}`, false);              // the next NEW fault raises again
    }
    if (!faults.length && shown.length) {
      seen.set(`faults-shown:${id}`, []);
      raise(() => toast(`${name}: flight controller faults cleared`, '', 'ok', WARN));
    }

    // 2026-12-04 (user request): say when PX4 switches to Offboard. On the ground after power-on it is
    // AERIXIS's standby (auto-Offboard); at a mission start it is the switch for the autonomous mission.
    const nav = fc.status?.nav, navPrev = seen.get(`nav:${id}`);
    if (nav && navPrev !== undefined && nav !== navPrev && nav === 'OFFBOARD') {
      const forMission = active || ['STARTING', 'RUNNING'].includes(exec.state);
      raise(() => toast(forMission ? `${name}: mode switched to Offboard for autonomous mission`
        : `${name}: mode switched to Offboard (standby on the ground)`,
        forMission ? `PX4 was in ${navPrev}; AERIXIS took over for the mission. The remote's mode switch takes control back.`
          : 'AERIXIS holds Offboard while disarmed, ready for a mission. The remote\'s mode switch takes control back.', 'ok', WARN));
    }
    if (nav) seen.set(`nav:${id}`, nav);

    // Phase 3 (2026-12-04): a drone that finished its lanes helps a slower one (agreed over the mesh).
    const work = sw.work || {}, ho = work.handover, hp = work.help;
    if (ho?.helper) {
      const k = `handover:${id}:${ho.helper}:${ho.from_lane}`;
      if (!seen.has(k)) { seen.set(k, true); raise(() => toast(`${name}: lanes ${ho.from_lane}+ handed to ${ho.helper}`, `${ho.helper} finished its own lanes and helps finish this drone's area (new split of the remaining lanes).`, 'ok', WARN)); }
    }
    if (hp?.done) {
      const k = `helpdone:${id}:${hp.owner}:${hp.from_lane}`;
      if (!seen.has(k)) { seen.set(k, true); raise(() => toast(`${name}: helped ${hp.owner}, lanes ${hp.from_lane}+ flown`, '', 'ok', WARN)); }
    }

    for (const m of fc.messages || []) {
      const k = `msg:${id}:${m.time}:${m.text}`;
      if (seen.has(k)) continue; seen.set(k, true);
      if (Date.now() / 1000 - m.time < 120) raise(() => toast(`${name} PX4: ${m.text}`, '', m.severity <= 3 ? 'bad' : 'warn', m.severity <= 3 ? ERR : WARN));
    }

    const bat = v.battery;
    e = edge(`bat:${id}`, bat != null && bat < 0.3, 3000);
    if (e === 'raised') raise(() => toast(`${name}: battery ${Math.round(bat * 100)} %`, bat < 0.25 ? 'Below the 25 % reserve: onboard safety returns the aircraft.' : 'Battery low. Plan to recover this aircraft.', bat < 0.25 ? 'bad' : 'warn', ERR));

    e = edge(`gnss:${id}`, active && fc.gps && fc.gps.fix_type < 3, 2000);
    if (e === 'raised') raise(() => toast(`${name}: GNSS fix lost in flight`, `Fix: ${fc.gps.fix}, ${fc.gps.sats} satellites. Position-based operations and geotags are unreliable.`, 'bad', 0));

    e = edge(`sep:${id}`, active && sw.required && sw.peers_fresh && !sw.separation_safe, 1500);
    if (e === 'raised') raise(() => toast(`${name}: too close to another aircraft`, ['TrackTarget', 'OrbitTarget', 'ApproachOverhead'].includes(r.active_operation)
      ? `Separation below 10 m plus GNSS uncertainty while ${r.active_operation}. Tracking and orbit are NOT separation-gated — watch both aircraft; use Emergency if needed.`
      : 'Separation below 10 m plus GNSS uncertainty. The search/watch gate stops this aircraft and it returns.', 'warn', ERR));

    // FC guardian warnings while airborne (an emergency after AERIXIS core loss opens the Emergency view).
    const gd = guardianOf(d), airborne = !!(v.armed || active || gd?.airborne), gs = gd?.state;
    const gwarn = { PX4_FAILSAFE: 'AERIXIS core lost — PX4 is already returning/landing by its own failsafe.', NO_FC: 'Guardian cannot see PX4: it could not act if the AERIXIS core fails.',
      WAITING_FOR_AS2: 'Airborne but the AERIXIS core has not been seen by the guardian yet.', DOWN: 'fc_guardian is not running: no RTL/LAND path without the AERIXIS core.' }[gs];
    e = edge(`guard:${id}:${gs}`, airborne && !!gwarn, 1500);
    if (e === 'raised') raise(() => toast(`${name}: FC guardian ${guardianText(gs)}`, gwarn, 'bad', 0));

    logLines(id, name, data.logs || [], quiet);
  }
  primed = true;
}
