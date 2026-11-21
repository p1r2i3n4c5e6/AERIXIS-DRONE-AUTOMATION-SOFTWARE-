// Plan: choose the mission, set the search area, read and accept its conditions, set its
// parameters, then plan: one tree per answering aircraft, assigned for Upload (GUI 1 for now).
// The mission catalogue, option ranges, KML helpers and saved settings are GUI 1's own modules
// (see gui1.js), and the request to /api/plan/kml is built exactly as GUI 1's Plan page builds it.
import { lazy, Suspense, useCallback, useEffect, useMemo, useReducer, useRef, useState } from 'react';
import { loadGui1 } from '../gui1.js';
import { usePoll, rescueOf, toEnu, tokenColor } from '../api.js';
import { Chip, Skeleton, useToast, useConfirm } from '../ui.jsx';
import Icon from '../Icon.jsx';
import PlanMap from '../plan/PlanMap.jsx';
import Builder from '../plan/Builder.jsx';

const Arena = lazy(() => import('../three/Arena.jsx'));
const SERIES = ['--color-series-1', '--color-series-2', '--color-series-3', '--color-series-4', '--color-series-5', '--color-series-6'];
const seriesColor = i => tokenColor(SERIES[i % SERIES.length]);

export default function Plan({ go, sub }) {
  const [g, setG] = useState(null), [error, setError] = useState(null);
  useEffect(() => { loadGui1().then(setG, setError); }, []);
  if (error) return (
    <div className="page"><div className="state state--bad" role="alert">
      <b>The mission catalogue did not load.</b>
      <span>GUI 3 uses GUI 1's mission files from the GCS server (/ui/js/page-plan.js). Reload the page; if it stays, use Plan in GUI 1.</span>
      <span className="measured">{String(error.message || error)}</span>
      <a className="btn" href="/#plan">Open Plan in GUI 1</a>
    </div></div>
  );
  if (!g) return <div className="page"><Skeleton rows={8} /></div>;
  return <PlanScreen g={g} go={go} sub={sub} />;
}

function PlanScreen({ g, go, sub }) {
  const { core, plan: P, missions: M, area: A, simarena: S, tree: T, mapview: MV } = g;
  const { prefs, store } = core;
  const O = P.OPTION_CATALOGUE;
  const toast = useToast();
  const [confirm, confirmDialog] = useConfirm();
  const [version, bump] = useReducer(x => x + 1, 0);       // prefs and the saved-mission catalogue live outside React

  const fleetPoll = usePoll('/api/fleet', 1500);
  const statePoll = usePoll('/api/state', 2500);
  const arenaPoll = usePoll('/api/sim/arena', 10000);
  const plannerPoll = usePoll('/api/plan/status', 15000);
  const fleet = fleetPoll.data?.drones || [];
  const mode = statePoll.data?.link_mode || store.mode;
  store.fleet = fleet; store.mode = mode;                  // GUI 1's helpers read the shared store
  const fresh = fleet.filter(core.isFresh);
  const arena = mode === 'sim' ? arenaPoll.data?.arena || null : null;

  useEffect(() => {
    const on = () => bump();
    M.catalog.listeners.add(on); M.loadMissions(); T.loadCatalog?.();
    return () => M.catalog.listeners.delete(on);
  }, []);   // eslint-disable-line

  // ---------- mission ----------
  const [missionId, setMissionId] = useState(() => {
    const id = prefs.get('mission', 'human_geotag_resume');
    return P.MISSIONS.some(m => m.id === id) || M.isCustom(id) ? id : 'human_geotag_resume';
  });
  store.missionType = missionId;
  const mission = useMemo(() => {
    if (M.isCustom(missionId)) {
      const rec = M.customById(missionId);
      if (rec) { const m = P.customMission(rec); if (rec._does) m.does = rec._does; return m; }
      return { id: missionId, n: 'C', custom: true, title: 'Saved mission (loading)', summary: '', options: ['altitude_m'], requires: [], does: [], limits: [], features: null };
    }
    return P.MISSIONS.find(m => m.id === missionId) || P.MISSIONS[2];
  }, [missionId, version]);   // eslint-disable-line

  const [accept, setAccept] = useState(false);
  const [draft, setDraft] = useState({});
  const [planned, setPlanned] = useState(null);          // {plan, preview, lanes, rows, cameras, request}
  const [busy, setBusy] = useState(false);
  const [builder, setBuilder] = useState(null);

  // A deleted saved mission falls back to the default; a saved mission's own description is asked once.
  useEffect(() => {
    if (M.isCustom(missionId) && M.catalog.loaded && !M.customById(missionId)) pick('human_geotag_resume', true);
    const rec = M.isCustom(missionId) && M.customById(missionId);
    if (rec && !rec._does) M.describeMission(rec.features, fleet.length || 1).then(r => { rec._does = r.does; bump(); }).catch(() => {});
  }, [missionId, version]);   // eslint-disable-line

  const pick = (id, silent) => {
    const changed = id !== missionId;
    setMissionId(id); prefs.set('mission', id); store.missionType = id;
    if (changed || silent) setAccept(false);
    const rec = M.isCustom(id) && M.customById(id);
    if (rec && changed) for (const [key, value] of Object.entries(rec.options || {})) prefs.set('opt.' + key, value);
    setDraft({}); store.plan = null;
    setPlanned(p => (p && area ? { ...p, preview: true, lanes: false, rows: null } : null));
    if (!silent && changed) {
      const m = rec ? P.customMission(rec) : P.MISSIONS.find(x => x.id === id);
      toast(rec ? `My mission: ${m.title}` : `Mission ${m.n}: ${m.title}`, 'Read and accept its conditions before planning.');
    }
  };

  // ---------- parameters ----------
  const optionValue = name => {
    const [, , def, , , remembered = O[name][0]] = O[name];
    return draft[name] ?? String(prefs.get('opt.' + remembered, def));
  };
  const setOption = (name, text) => {
    const [, , , , , remembered = O[name][0]] = O[name];
    setDraft(d => ({ ...d, [name]: text }));
    if (text.trim() !== '' && Number.isFinite(+text)) prefs.set('opt.' + remembered, +text);
  };
  const emergency = M.emergencyAction(missionId);
  const setEmergency = a => { M.setEmergencyAction(a, missionId); bump(); };
  const endurance = d => +prefs.get('endurance.' + d.drone_id, 20);

  // ---------- search area ----------
  const [area, setArea] = useState(null);                 // {kml, name, kb, local}
  const drawerRef = useRef(null);
  const [drawState, setDrawState] = useState({ active: false, points: [] });
  const [radius, setRadius] = useState(() => +prefs.get('localRadius', 150));
  const fileInput = useRef(null);

  const loadArea = async (file, local = null) => {
    if (!file) return;
    if (file.size > 1e6) return toast('KML too large', 'Choose a file up to 1 MB.', 'bad');
    const kml = await file.text();
    setArea({ kml, name: file.name, kb: file.size / 1024, local });
  };
  const dronesCentre = () => {
    const fixes = fresh.map(d => rescueOf(d)?.gps).filter(p => p && Number.isFinite(p.latitude) && Number.isFinite(p.longitude) && (p.latitude || p.longitude));
    if (!fixes.length) return null;
    return { latitude: fixes.reduce((a, p) => a + p.latitude, 0) / fixes.length, longitude: fixes.reduce((a, p) => a + p.longitude, 0) / fixes.length };
  };
  const aroundDrones = (r = radius) => {
    const c = dronesCentre();
    if (!c) return toast('No drone position yet', 'The drones need a GPS fix (or the simulation running) to make an area around them.', 'warn');
    const dlat = r / 110540, dlon = r / (111320 * Math.cos(c.latitude * Math.PI / 180));
    const pts = [[c.latitude - dlat, c.longitude - dlon], [c.latitude - dlat, c.longitude + dlon], [c.latitude + dlat, c.longitude + dlon], [c.latitude + dlat, c.longitude - dlon]];
    loadArea(new File([A.kmlFromPoints(pts, `Around the drones (${r} m)`)], `Around the drones, ${r} m`, { type: 'application/vnd.google-earth.kml+xml' }),
      { latitude: +c.latitude.toFixed(7), longitude: +c.longitude.toFixed(7), radius_m: r });
  };
  const useArena = () => {
    if (!arena) return toast('No arena running', 'Start the simulation on Connect first.', 'warn');
    loadArea(new File([S.arenaKml(arena)], 'rescue_arena_sim.kml', { type: 'application/vnd.google-earth.kml+xml' }));
  };
  const drawnCheck = pts => {
    if (pts.length < 3) { toast('Not an area yet', 'Place at least 3 corners.', 'warn'); return false; }
    if (A.selfIntersects(pts)) { toast('Outline crosses itself', 'Move a corner so the edges do not cross, then try again.', 'bad'); return false; }
    const st = A.polygonStats(pts);
    if (st.area_m2 < 100) { toast('Area too small', `${A.fmtArea(st.area_m2)}: draw at least 10 by 10 m.`, 'warn'); return false; }
    if (arena) {
      const o = arena.home, [[w, s], [e, n]] = arena.bounds_enu;
      const out = pts.filter(([lat, lon]) => { const [x, y] = toEnu({ lat: o.latitude_deg, lon: o.longitude_deg }, lat, lon); return x < w || x > e || y < s || y > n; }).length;
      if (out) toast('Partly outside the arena', `${out} corner(s) outside the arena outline: the simulation has no ground or people there.`, 'warn');
    }
    return true;
  };
  const useDrawn = useCallback(pts => {
    if (!drawnCheck(pts)) return;
    const st = A.polygonStats(pts);
    loadArea(new File([A.kmlFromPoints(pts, 'AERIXIS drawn search area')], `drawn_area_${pts.length}pts_${A.fmtArea(st.area_m2).replace(/[^0-9a-z.]+/gi, '')}.kml`,
      { type: 'application/vnd.google-earth.kml+xml' }));
    drawerRef.current?.markUsed();
    toast('Search area set', `${pts.length} corners, ${A.fmtArea(st.area_m2)}. Draw again to change it.`, 'ok');
  }, [arena]);   // eslint-disable-line
  const saveDrawn = () => {
    const pts = drawerRef.current?.points || [];
    if (!drawnCheck(pts)) return;
    const url = URL.createObjectURL(new Blob([A.kmlFromPoints(pts, 'AERIXIS drawn search area')], { type: 'application/vnd.google-earth.kml+xml' }));
    const a = document.createElement('a'); a.href = url; a.download = `aerixis_area_${new Date().toISOString().slice(0, 16).replace(/[-:T]/g, '')}.kml`;
    document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(url), 2000);
  };

  // ---------- requirements ----------
  const requirements = () => {
    const rows = [['Search area (file, drawn, arena or around the drones)', !!area, area ? area.name : 'none', true],
      ['At least one aircraft registered', fleet.length > 0, String(fleet.length), true]];
    for (const [, label, test, value] of [...P.COMMON_REQ, ...mission.requires]) {
      const pass = fleet.filter(test);
      rows.push([label, fleet.length > 0 && pass.length === fleet.length, fleet.length ? fleet.map(d => `${d.drone_id}: ${value(d)}`).join(', ') : 'none', false]);
    }
    if (fleet.length > 1) {
      const links = d => d?.data?.ros?.links || {};
      const meshOk = fleet.every(d => !links(d).swarm?.required || links(d).swarm?.peers_fresh);
      rows.push(['Mesh link between all aircraft', meshOk, meshOk ? 'peers fresh' : 'peer missing', false]);
      const close = fleet.filter(d => links(d).swarm?.required && !links(d).swarm?.separation_safe).map(d => d.drone_id);
      rows.push(['Aircraft at least 15 m apart (10 m plus GNSS uncertainty)', !close.length, close.length ? `too close: ${close.join(', ')}` : 'separated', false]);
    }
    return rows;
  };
  const reqs = requirements();
  const hard = reqs.filter(r => r[3] && !r[1]);
  const pending = reqs.filter(r => !r[3] && !r[1]);

  // ---------- per-drone choices (missions 6, 7, 8) ----------
  const orbiters = mission.orbitChoice ? P.page.orbitDrones(fresh) : null;
  const roles = mission.roleChoice ? P.page.droneRoles(fresh) : null;
  const tasks = mission.perDrone ? P.page.droneTasks(fresh) : null;
  const choiceProblem = mission.orbitChoice && fresh.length > 1 && !orbiters.length ? 'Tick at least one drone that may orbit.'
    : roles && !P.page.rolesValid(roles) ? (P.page.emptyDeliverers(roles).length ? `${P.page.emptyDeliverers(roles).join(', ')} carry no packages: make them search.` : 'Needs at least one search drone and one delivery drone.')
      : tasks ? P.page.tasksValid(tasks) : '';
  const setTask = (id, key, value) => {
    const all = prefs.get('droneTasks', {}) || {}, t = { ...(all[id] || {}), [key]: value };
    if (key === 'deliver' && value) t.search = false;
    if (key === 'search' && value) t.deliver = false;
    if (key === 'drop' && value) t.geotag = true;
    all[id] = t; prefs.set('droneTasks', all); bump();
  };

  // ---------- planning ----------
  const generate = async (preview, lanes = false) => {
    if (!area) return toast('Set a search area first', '', 'warn');
    const drones = fresh, offline = fleet.filter(d => !core.isFresh(d));
    if (!drones.length) return toast('No aircraft answering', 'Connect at least one aircraft before planning.', 'warn');
    if (offline.length && !preview) toast(`Planning without ${offline.map(d => d.label).join(', ')}`, 'Not answering right now, so left out of this plan.', 'warn');
    const m = mission;
    if (m.custom && !m.features) return toast('Saved missions not loaded yet', 'Wait a moment and try again.', 'warn');
    if (!preview && choiceProblem) return toast('Choose the drones\' jobs first', choiceProblem, 'warn');
    const flying = tasks ? drones.filter(d => P.page.taskEntry(tasks[d.drone_id])) : drones;
    if (!flying.length) return toast('No drone has a job', 'Tick Search or Deliver for at least one drone.', 'warn');
    const request = { mission_id: crypto.randomUUID().replaceAll('-', ''), template: m.custom || m.features ? 'custom' : m.id,
      ...(area.local ? { local_area: area.local } : { kml: area.kml }), payload_confirmation: 'operator',
      emergency_action: M.emergencyAction(m.id), ...(m.custom || m.features ? { features: m.features } : {}),
      fleet: flying.map(d => {
        // Camera field of view for the search sweep: the value typed here, else what the drone reports.
        const cam = core.cameraOf(d);
        const hfov = (m.options.includes('camera_hfov_deg') ? +optionValue('camera_hfov_deg') : 0) || cam?.hfov;
        const vfov = (m.options.includes('camera_vfov_deg') ? +optionValue('camera_vfov_deg') : 0) || cam?.vfov;
        return { drone_id: d.drone_id, endurance_s: endurance(d) * 60, reserve_fraction: 0.25, coverage: true,
          ...(orbiters?.includes(d.drone_id) ? { features: m.orbitFeatures } : {}), ...(roles ? { role: roles[d.drone_id] } : {}),
          ...(tasks ? P.page.taskEntry(tasks[d.drone_id]) : {}), ...(hfov && vfov ? { camera_hfov_deg: hfov, camera_vfov_deg: vfov } : {}) };
      }) };
    for (const name of m.options) {
      const [key, label, , min, max] = O[name], select = !!P.SELECTS[name];
      const v = +optionValue(name), lo = select ? 0 : min, hi = select ? 1 : max;
      if (!Number.isFinite(v) || v < lo || v > hi) return toast('Parameter out of range', `${label}: ${lo} to ${hi}`, 'bad');
      request[key] = v;
    }
    const drops = m.id === 'human_geotag_drop_resume' || !!m.features?.drop || !!m.delivers || !!(tasks && Object.values(tasks).some(t => t.drop || t.deliver));
    request.drop_mode = drops ? 'overhead' : 'beside'; request.overhead_authorized = drops;
    setBusy(true);
    try {
      const plan = await core.api('/api/plan/kml', request);
      store.plan = plan;
      if (preview) { setPlanned({ plan, preview: true, lanes, rows: null, request }); return plan; }
      if (!plan.complete) { setPlanned({ plan, preview: true, lanes: false, rows: null, request, reason: plan.reason }); toast('Plan needs attention', plan.reason, 'warn'); return; }
      const usesCamera = m.custom ? !!m.features?.detect : (m.requires || []).length > 0 && m.id !== 'swarm_coverage';
      const jobs = id => Object.entries(tasks?.[id] || {}).filter(([k, v]) => v === true && ['search', 'geotag', 'drop', 'orbit', 'deliver'].includes(k)).map(([k]) => k).join('+');
      for (const b of plan.bundles) store.assigned.set(b.drone_id, { xml: plan.xml[b.drone_id], bundle: b,
        label: `${m.custom ? '' : 'M' + m.n + ' '}${m.title}${orbiters?.includes(b.drone_id) ? ' (orbits)' : ''}${roles ? (roles[b.drone_id] === 'delivery' ? ' (delivery)' : ' (search)') : ''}${tasks ? ` (${jobs(b.drone_id)})` : ''} · ${area.name}`,
        source: 'plan', template: plan.template, usesCamera, emergency_action: plan.emergency_action || M.emergencyAction(m.id) });
      store.saveAssigned();
      const rows = await Promise.all(plan.bundles.map(async b => {
        const xml = plan.xml[b.drone_id];
        let nodes = 0; try { nodes = T.countNodes(T.parseXml(xml)); } catch { /* shown in Upload */ }
        return { id: b.drone_id, route: plan.stations ? 'station' : `${b.coverage.waypoints.length} waypoints`, nodes, kb: xml.length / 1024,
          frames: await core.radioFrames({ xml, route_bundle: b }), minutes: Math.round(b.assignment.estimated_duration_s / 60) };
      }));
      setPlanned({ plan, preview: false, lanes: true, rows, request });
      toast(m.auto ? 'Planned automatically' : 'Trees assigned', `${plan.bundles.length} aircraft. Review and upload them next.`, 'ok');
    } catch (e) { toast('Planning failed', e.message, 'bad'); } finally { setBusy(false); }
  };

  // Loading an area previews it (outline and geofence only); missions that plan by themselves
  // (6, 7, 8) plan as soon as everything they need is there, as in GUI 1.
  useEffect(() => { if (area) generate(true); }, [area]);   // eslint-disable-line
  useEffect(() => {
    if (!mission.auto || !area || !accept || hard.length || choiceProblem) return;
    const t = setTimeout(() => generate(false), 400);
    return () => clearTimeout(t);
  }, [mission.id, area, accept, version, choiceProblem]);   // eslint-disable-line

  // ---------- what the map and the 3D view show ----------
  const view = useMemo(() => {
    const plan = planned?.plan;
    if (!plan?.origin) return null;
    const o = plan.origin, ll = ([e, n]) => MV.enuToLatLon(o, e, n);
    const showLanes = !planned.preview || planned.lanes;
    const lanes = showLanes ? (plan.bundles || []).map((b, i) => ({ id: b.drone_id, color: seriesColor(i),
      enu: (b.coverage?.waypoints || []).map(w => w.pose), latlons: (b.coverage?.waypoints || []).map(w => ll(w.pose)) })) : [];
    return { key: `${plan.mission_id || ''}:${area?.name}`, origin: o, stations: !!plan.stations,
      shellEnu: plan.region?.shell || [], holesEnu: [...(plan.region?.holes || []), ...(plan.region?.exclusions || [])],
      shell: (plan.region?.shell || []).map(ll), holes: [...(plan.region?.holes || []), ...(plan.region?.exclusions || [])].map(h => h.map(ll)), lanes };
  }, [planned]);   // eslint-disable-line
  const dronePts = fleet.map(d => ({ id: d.drone_id, label: d.label, gps: rescueOf(d)?.gps, v: rescueOf(d)?.vehicle || {}, stale: !core.isFresh(d) }))
    .filter(d => d.gps).map(d => ({ ...d, latlon: [d.gps.latitude, d.gps.longitude] }));

  const stage = sub === '3d' ? '3d' : 'map';
  const n = drawState.points.length, st = A.polygonStats(drawState.points), crossing = n >= 4 && A.selfIntersects(drawState.points);
  const canPlan = accept && !hard.length && !busy;
  const planNote = hard.length ? hard.map(r => r[0]).join('; ') : !accept ? 'Accept the conditions first' : '';

  return (
    <div className="plan">
      <div className="plan-work">
        <header className="page-head">
          <h1>Plan mission</h1>
          <p className="muted">Choose the mission, set the search area, accept its conditions, then plan one tree per aircraft.</p>
        </header>
        {plannerPoll.data && !plannerPoll.data.available ? (
          <div className="state state--bad" role="alert"><b>The mission planner is not available.</b><span>{plannerPoll.data.reason}</span></div>
        ) : null}

        <MissionList g={g} missionId={missionId} pick={pick} openBuilder={spec => setBuilder(spec)}
          remove={async rec => {
            if (!(await confirm(`Delete "${rec.name}"?`, 'The saved mission is removed from this GCS. Built-in missions and trees already uploaded to aircraft are not affected.', 'Delete', true))) return;
            try { await M.deleteMission(rec.id); toast('Mission deleted', rec.name, 'ok'); } catch (e) { toast('Delete failed', e.message, 'bad'); }
          }} />

        <section className="panel" aria-labelledby="h-area">
          <div className="panel-head"><h2 id="h-area">Search area</h2>{area ? <Chip kind="amber">{area.name}</Chip> : <Chip>None yet</Chip>}</div>
          <div className="drop" onClick={() => fileInput.current?.click()} role="button" tabIndex={0}
            onKeyDown={e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); fileInput.current?.click(); } }}
            onDragOver={e => { e.preventDefault(); e.currentTarget.classList.add('is-over'); }} onDragLeave={e => e.currentTarget.classList.remove('is-over')}
            onDrop={e => { e.preventDefault(); e.currentTarget.classList.remove('is-over'); loadArea(e.dataTransfer.files[0]); }}>
            <b>Load a KML file</b><span>Drop it here or click. Holes and no-fly zones in the file are respected.</span>
            <input ref={fileInput} type="file" accept=".kml" hidden onChange={e => { loadArea(e.target.files[0]); e.target.value = ''; }} />
          </div>
          <div className="row">
            <button className={`btn ${drawState.active ? 'btn--on' : ''}`} aria-pressed={drawState.active} onClick={() => { if (stage !== 'map') go('plan'); drawerRef.current?.toggle(); }}>
              <Icon name="pen" size={16} />{drawState.active ? 'Stop drawing' : 'Draw on the map'}</button>
            {arena ? <button className="btn" onClick={useArena}>Use the simulator arena</button> : null}
          </div>
          <div className="row">
            <button className="btn" onClick={() => aroundDrones()}>Around the drones (no KML)</button>
            <label className="inline-field"><span className="visually-hidden">Half the side of the square</span>
              <select value={radius} onChange={e => { const r = +e.target.value; setRadius(r); prefs.set('localRadius', r); if (area?.local) aroundDrones(r); }}>
                {P.LOCAL_RADII.map(r => <option key={r} value={r}>{r} m each side</option>)}
              </select></label>
          </div>
          <p className="hint">The area is also the geofence: a drone that leaves it lands or returns. Around the drones suits Orbit person and Track and target.</p>
        </section>

        <section className="panel" aria-labelledby="h-terms">
          <div className="panel-head"><h2 id="h-terms">Conditions</h2>
            <Chip kind={hard.length ? 'bad' : pending.length ? 'warn' : 'ok'}>{hard.length ? `${hard.length} missing` : pending.length ? `${pending.length} not met yet` : 'All met'}</Chip></div>
          <table className="table table--reqs">
            <tbody>{reqs.map(([label, ok, value, isHard]) => (
              <tr key={label}><th scope="row">{label}</th>
                <td><Chip kind={ok ? 'ok' : isHard ? 'bad' : 'warn'} title={isHard ? 'Needed to plan' : 'Needed before Start (checked again onboard)'}>{ok ? 'Met' : isHard ? 'Missing' : 'Not yet'}</Chip>
                  <span className="measured sub">{value}</span></td></tr>
            ))}</tbody>
          </table>
          <h3>What the aircraft will do</h3>
          <ul className="plain-list">{mission.does.map(t => <li key={t}>{t}</li>)}</ul>
          <h3>Limits and operator duties</h3>
          <ul className="plain-list">
            {mission.limits.map(t => <li key={t}>{t}</li>)}
            <li>A geofence and RC or manual override must be configured on the flight controller.</li>
            {fleet.length > 1 ? <li>Fleet: launch points at least 15 m apart. A swarm aircraft stops its search and returns if another comes closer than 10 m plus GNSS uncertainty.</li> : null}
            <li>Low battery, lost position or an unhealthy vehicle aborts the mission: {emergency === 'LAND' ? 'land in place (your setting)' : 'return to launch and land'}.</li>
          </ul>
          <label className="accept">
            <input type="checkbox" checked={accept} onChange={e => setAccept(e.target.checked)} />
            <span>I have read the conditions of {mission.custom ? `"${mission.title}"` : `mission ${mission.n}`} and the area is clear for flight.</span>
          </label>
        </section>

        <section className="panel" aria-labelledby="h-params">
          <div className="panel-head"><h2 id="h-params">Parameters</h2>
            {mission.custom && mission.record ? <button className="btn btn--sm" onClick={async () => {
              const options = { ...mission.record.options };
              for (const name of mission.options) options[O[name][0]] = +optionValue(name);
              try { await M.saveMission({ id: mission.record.id, name: mission.record.name, features: { ...mission.record.features, emergency }, options, notes: mission.record.notes, based_on: mission.record.based_on }); toast('Values saved', mission.record.name, 'ok'); }
              catch (e) { toast('Save failed', e.message, 'bad'); }
            }}>Save values to this mission</button> : null}
          </div>
          <div className="fields fields--2">
            {mission.options.map(name => {
              const [, label, , min, max] = O[name], choices = P.SELECTS[name];
              return (
                <label key={name} className="field"><span>{label}</span>
                  {choices
                    ? <select value={+optionValue(name)} onChange={e => setOption(name, e.target.value)}>{choices.map((t, v) => <option key={t} value={v}>{t}</option>)}</select>
                    : <input inputMode="decimal" value={optionValue(name)} onChange={e => setOption(name, e.target.value)} aria-describedby={`r-${name}`} />}
                  {!choices ? <small id={`r-${name}`} className="measured">{min} to {max}</small> : null}
                </label>
              );
            })}
          </div>
          <fieldset className="field field--row">
            <legend>On an emergency</legend>
            <div className="segmented" role="radiogroup" aria-label="On an emergency">
              {[['RTL', 'Return to launch'], ['LAND', 'Land in place']].map(([a, t]) => (
                <button key={a} role="radio" aria-checked={emergency === a} className={emergency === a ? 'is-on' : ''} onClick={() => setEmergency(a)}>{t}</button>
              ))}
            </div>
          </fieldset>

          {mission.orbitChoice ? (
            <div className="sub-block">
              <h3>{fresh.length > 1 ? 'Which aircraft may orbit a person?' : 'Orbit'}</h3>
              {fresh.length > 1 ? (
                <div className="row row--tight">{fresh.map(d => {
                  const on = orbiters.includes(d.drone_id);
                  return <label key={d.drone_id} className={`pick ${on ? 'is-on' : ''}`}><input type="checkbox" checked={on} onChange={e => {
                    const set = new Set(prefs.get('orbitDrones', []) || []); e.target.checked ? set.add(d.drone_id) : set.delete(d.drone_id); prefs.set('orbitDrones', [...set]); bump();
                  }} />{d.label}</label>;
                })}</div>
              ) : <p className="muted">{fresh.length ? `${fresh[0].label} geotags and orbits each person.` : 'Connect an aircraft first.'}</p>}
              {fresh.length > 1 ? <p className="hint">{orbiters.length ? `${orbiters.length} of ${fresh.length} orbit; the others geotag and keep searching.` : 'None chosen yet: tick at least one.'}</p> : null}
            </div>
          ) : null}

          {roles ? (
            <div className="sub-block">
              <h3>Role of each aircraft</h3>
              <div className="row row--tight">{fresh.map(d => {
                const role = roles[d.drone_id], pay = core.payloadOf(d);
                return <button key={d.drone_id} className={`pick ${role === 'delivery' ? 'is-amber' : 'is-on'}`} title="Click to switch between search and delivery"
                  onClick={() => { prefs.set('droneRoles', { ...(prefs.get('droneRoles', {}) || {}), [d.drone_id]: role === 'search' ? 'delivery' : 'search' }); bump(); }}>
                  {d.label}: {role === 'search' ? 'Search' : `Delivery${pay ? `, ${pay.capacity} package${pay.capacity === 1 ? '' : 's'}` : ''}`}</button>;
              })}</div>
              <p className={choiceProblem ? 'hint is-bad' : 'hint'}>{choiceProblem || 'Click an aircraft to switch its role.'}</p>
            </div>
          ) : null}

          {tasks ? (
            <div className="sub-block">
              <h3>Each drone’s job</h3>
              <table className="table table--tasks">
                <thead><tr><th scope="col">Drone</th>{['Search', 'Camera', 'Geotag', 'Drop', 'Orbit', 'Deliver'].map(t => <th key={t} scope="col">{t}</th>)}</tr></thead>
                <tbody>{fresh.map(d => {
                  const t = tasks[d.drone_id];
                  const cell = (key, enabled, title) => <td><input type="checkbox" aria-label={`${d.label} ${key}`} title={title} checked={!!t[key]} disabled={!enabled} onChange={e => setTask(d.drone_id, key, e.target.checked)} /></td>;
                  return <tr key={d.drone_id}><td><b>{d.label}</b><span className="sub">{t.hasCam ? 'camera' : 'no camera'}, {t.packages} packages</span></td>
                    {cell('search', !t.deliver, 'Its own band of survey lanes')}
                    {cell('camera', t.hasCam && t.search, t.hasCam ? 'Switch off if the camera is removed: lanes only' : 'This drone reports no camera')}
                    {cell('geotag', t.search && t.camera, 'Fly over each person found and record the position')}
                    {cell('drop', t.search && t.camera && t.hasPkg, t.hasPkg ? 'Drop a package over each person it geotags' : 'No payload servo on this drone')}
                    {cell('orbit', t.search && t.camera, 'Circle each person found')}
                    {cell('deliver', t.hasPkg, t.hasPkg ? 'No lanes: fly to the others\' geotags and drop' : 'No payload servo on this drone')}</tr>;
                })}</tbody>
              </table>
              <p className={choiceProblem ? 'hint is-bad' : 'hint'}>{choiceProblem || 'A drone with neither Search nor Deliver stays on the ground.'}</p>
            </div>
          ) : null}

          <div className="sub-block">
            <h3>Measured endurance per aircraft</h3>
            {fleet.length ? (
              <div className="fields fields--3">{fleet.map(d => (
                <label key={d.drone_id} className="field"><span>{d.label}, minutes</span>
                  <input inputMode="decimal" defaultValue={endurance(d)} onChange={e => { const v = +e.target.value; if (v > 0) prefs.set('endurance.' + d.drone_id, v); }} /></label>
              ))}</div>
            ) : <p className="muted">Add aircraft on Connect: one tree is made per aircraft.</p>}
          </div>
        </section>

        <section className="panel" aria-labelledby="h-go">
          <div className="panel-head"><h2 id="h-go">Plan and assign</h2>
            {planned && !planned.preview ? <Chip kind="ok">Assigned</Chip> : mission.auto ? <Chip kind="cool">Plans by itself</Chip> : null}</div>
          <div className="row row--start">
            <button className="btn btn--primary" onClick={() => generate(false)} disabled={!canPlan} aria-describedby="plan-note">
              {busy ? 'Planning' : 'Plan and assign trees'}</button>
            <button className="btn" onClick={() => go('upload')} disabled={!(planned && !planned.preview)}>Review in Upload</button>
          </div>
          {planNote ? <p id="plan-note" className="hint">{planNote}</p> : null}
          {busy ? <div className="progress" aria-hidden="true"><span /></div> : null}
          {planned?.reason ? <div className="state state--warn"><b>The plan needs attention.</b><span>{planned.reason}</span></div> : null}
          {planned?.preview && !planned.reason ? <p className="hint">Search area loaded. No lanes yet: accept the conditions and plan; the lanes are drawn one band per search drone.</p> : null}
          {planned?.rows ? (
            <>
              <table className="table">
                <thead><tr>{['Aircraft', 'Route', 'Nodes', 'Tree', 'Radio upload', 'Flight'].map(t => <th key={t} scope="col" className={t === 'Aircraft' || t === 'Route' ? '' : 'num'}>{t}</th>)}</tr></thead>
                <tbody>{planned.rows.map((r, i) => (
                  <tr key={r.id}><td><span className="swatch" style={{ background: `var(${SERIES[i % SERIES.length]})` }} aria-hidden="true" /><b>{r.id}</b></td><td className="measured">{r.route}</td>
                    <td className="num measured">{r.nodes}</td><td className="num measured">{r.kb.toFixed(1)} kB</td><td className="num measured">{r.frames} frames</td><td className="num measured">{r.minutes} min</td></tr>
                ))}</tbody>
              </table>
              <p className="hint">Common origin <span className="measured">{planned.plan.origin.latitude.toFixed(7)}, {planned.plan.origin.longitude.toFixed(7)}</span>, applied onboard automatically.</p>
              {Object.entries(planned.plan.cameras || {}).map(([id, c]) => (
                <p key={id} className="hint">{id} camera <span className="measured">{c.hfov_deg}° by {c.vfov_deg}°</span>: {c.sweep_deg > 0 ? `sweeps ±${c.sweep_deg}° every ${c.period_s} s, sees ${c.swath_m} m across` : `straight down, sees ${c.nadir_swath_m} m across, no sweep needed`}.</p>
              ))}
            </>
          ) : null}
        </section>
      </div>

      <section className="plan-stage" aria-label="Area view">
        <div className="stage-bar">
          <div className="tabs tabs--bar" role="tablist" aria-label="View">
            <a role="tab" aria-selected={stage === 'map'} className={stage === 'map' ? 'is-on' : ''} href="#plan">Map</a>
            <a role="tab" aria-selected={stage === '3d'} className={stage === '3d' ? 'is-on' : ''} href="#plan/3d">3D view</a>
          </div>
          {stage === 'map' && (drawState.active || n) ? (
            <div className="draw-bar">
              <span className={`measured ${crossing ? 'is-bad' : ''}`}>{!n ? 'Click the map to place the first corner'
                : crossing ? `${n} corners: edges cross, move a corner` : `${n} corners${n >= 3 ? `, ${A.fmtArea(st.area_m2)}, perimeter ${A.fmtLen(st.perimeter_m)}` : `, ${3 - n} more to make an area`}`}</span>
              <button className="btn btn--sm" onClick={() => drawerRef.current?.undo()} disabled={!n}>Undo</button>
              <button className="btn btn--sm" onClick={() => drawerRef.current?.clear()} disabled={!n}>Clear</button>
              <button className="btn btn--sm" onClick={() => drawerRef.current?.fit()} disabled={!n}>Zoom to it</button>
              <button className="btn btn--sm" onClick={saveDrawn} disabled={n < 3 || crossing}>Save .kml</button>
              <button className="btn btn--sm btn--primary" onClick={() => useDrawn(drawerRef.current?.points || [])} disabled={n < 3 || crossing}>Use as search area</button>
            </div>
          ) : null}
        </div>
        <div className="stage-body">
          {stage === 'map' ? (
            <PlanMap g={g} view={view} arena={arena} drones={dronePts} drawerRef={drawerRef} onDraw={setDrawState} onFinish={useDrawn} />
          ) : (
            <Plan3D view={view} arena={arena} drones={dronePts} fallbackOrigin={statePoll.data ? { lat: statePoll.data.home_latitude, lon: statePoll.data.home_longitude } : null} />
          )}
          {stage === 'map' && drawState.active ? <p className="stage-help">Click to add corners, drag a corner to move it, drag a small dot to add one between two, right-click a corner to remove it. Click the first corner, double-click or press Enter to finish; Esc stops.</p> : null}
        </div>
      </section>

      {builder ? <Builder g={g} spec={builder} fleetSize={fleet.length || 1} onClose={() => setBuilder(null)} onSaved={rec => pick(rec.id)}
        values={Object.fromEntries(mission.options.map(name => [O[name][0], +optionValue(name)]))} /> : null}
      {confirmDialog}
    </div>
  );
}

function MissionList({ g, missionId, pick, openBuilder, remove }) {
  const { plan: P, missions: M } = g;
  const custom = M.catalog.custom;
  const Row = ({ m, actions }) => (
    <li className={`mission ${m.id === missionId ? 'is-on' : ''}`}>
      <button className="mission-pick" onClick={() => pick(m.id)} aria-pressed={m.id === missionId}>
        <span className="mission-n measured">{m.n}</span>
        <span><b>{m.title}</b><span>{m.summary}</span></span>
      </button>
      <span className="mission-acts">{actions}</span>
    </li>
  );
  return (
    <section className="panel" aria-labelledby="h-mission">
      <div className="panel-head"><h2 id="h-mission">Mission</h2><button className="btn btn--sm" onClick={() => openBuilder({})}>New mission</button></div>
      <h3>Built-in</h3>
      <ul className="missions">{P.MISSIONS.map(m => <Row key={m.id} m={m} actions={<button className="btn btn--sm btn--ghost" onClick={() => openBuilder({ copyOf: m })}>Edit a copy</button>} />)}</ul>
      <h3>My missions, saved on this GCS</h3>
      {custom.length ? (
        <ul className="missions">{custom.map(rec => <Row key={rec.id} m={P.customMission(rec)} actions={<>
          <button className="btn btn--sm btn--ghost" onClick={() => openBuilder({ record: rec })}>Edit</button>
          <button className="btn btn--sm btn--ghost" onClick={() => openBuilder({ record: rec, copy: true })}>Copy</button>
          <button className="btn btn--sm btn--ghost btn--text-bad" onClick={() => remove(rec)}>Delete</button></>} />)}</ul>
      ) : <p className="muted">{M.catalog.error ? `Saved missions unavailable: ${M.catalog.error}` : M.catalog.loaded ? 'None yet. Press New mission, or edit a copy of a built-in one.' : 'Loading saved missions'}</p>}
    </section>
  );
}

/** The plan in 3D: area outline, lanes drawn once, stations, the arena's people and the drones. */
function Plan3D({ view, arena, drones, fallbackOrigin }) {
  const origin = view ? { lat: view.origin.latitude, lon: view.origin.longitude }
    : arena ? { lat: arena.home.latitude_deg, lon: arena.home.longitude_deg } : drones[0] ? { lat: drones[0].gps.latitude, lon: drones[0].gps.longitude } : fallbackOrigin;
  if (!origin) return <div className="stage-empty"><b>Nothing to show yet.</b><span>Set a search area or start the simulator.</span></div>;
  const toScene = (lat, lon) => toEnu(origin, lat, lon);
  const people = (arena?.humans || []).map(p => ({ name: p.name, enu: toScene(p.latitude, p.longitude), found: false }));
  const ds = drones.map(d => ({ id: d.id, label: d.label, enu: toScene(d.gps.latitude, d.gps.longitude), alt: d.v.position?.[2] ?? 0, yawDeg: (d.v.yaw || 0) * 180 / Math.PI, armed: !!d.v.armed, stale: d.stale }));
  const plan = view ? { key: view.key, shell: view.shellEnu, holes: view.holesEnu,
    lanes: view.stations ? [] : view.lanes.map(l => ({ id: l.id, color: l.color, points: l.enu.map(p => [p[0], p[1]]), alt: l.enu[0]?.[2] ?? 15 })),
    stations: view.stations ? view.lanes.filter(l => l.enu.length).map(l => ({ id: l.id, color: l.color, e: l.enu[0][0], n: l.enu[0][1], alt: l.enu[0][2] ?? 15 })) : [] } : null;
  const extent = Math.max(60, ...(plan?.shell || []).map(([e, n]) => Math.max(Math.abs(e), Math.abs(n))), ...people.map(p => Math.max(Math.abs(p.enu[0]), Math.abs(p.enu[1]))));
  // The ground and the camera distance follow the size: 3.4 x the farthest point keeps the whole area in view.
  const size = Math.min(6000, Math.ceil(extent * 3.4));
  return (
    <Suspense fallback={<div className="stage-empty"><Skeleton rows={2} /></div>}>
      <Arena key={`${size}:${view?.key || ''}`} size={size} people={people} drones={ds} plan={plan} edge={!view && !!arena} />
    </Suspense>
  );
}
