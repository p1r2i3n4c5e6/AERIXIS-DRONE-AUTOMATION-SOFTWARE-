// AERIXIS Copilot — floating offline mission planner (2026-11-01). A robot-drone button in the
// bottom-right corner opens a chat on every page. The operator describes the mission in their own
// language; the local model (llama.cpp on this laptop) asks for what is missing and proposes a plan
// shown as an EDITABLE card (mission, parameters, each drone's role / AI avoidance / endurance).
// "Instant plan" plans at once from the KML and the drones' own set-up, without the model.
// "Apply" fills the normal Plan form; the operator still accepts the conditions and the existing
// planner makes the behaviour trees. The model never makes trees or commands a drone.
import { h, icon, badge, api, store, prefs, toast, fill, isFresh, payloadOf, cameraOf } from './core.js';
import { polygonStats } from './areadraw.js';
import { catalog, emergencyAction } from './missions.js';
import { setAiDrones, armAll } from './flightctl.js';
import { page as uploadPage } from './page-upload.js';
import { notes, rescueOf, linksOf, linkUp } from './core.js';
import { gnss } from './dronecard.js';
import { actionRunner } from './copilot-actions.js';
import { features } from './features.js';

/** Area of the first polygon of a KML text: { area_ha, width_m, height_m } (null if none). */
export function kmlArea(text) {
  const m = /<coordinates>([\s\S]*?)<\/coordinates>/i.exec(text || '');
  if (!m) return null;
  const pts = m[1].trim().split(/\s+/).map(t => t.split(',').map(Number)).filter(p => p.length >= 2 && p.every(Number.isFinite)).map(([lon, lat]) => [lat, lon]);
  if (pts.length < 3) return null;
  const st = polygonStats(pts), lat0 = pts[0][0] * Math.PI / 180;
  const xs = pts.map(p => p[1] * 111320 * Math.cos(lat0)), ys = pts.map(p => p[0] * 110540);
  return { area_ha: +(st.area_m2 / 1e4).toFixed(2), width_m: Math.round(Math.max(...xs) - Math.min(...xs)), height_m: Math.round(Math.max(...ys) - Math.min(...ys)) };
}

// A friendly robot drone: round body with eyes, four rotors, a little antenna.
const ROBOT = `<svg viewBox="0 0 64 64" class="robot" aria-hidden="true">
  <defs><linearGradient id="rb" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#7c5cff"/><stop offset="1" stop-color="#22b5c9"/></linearGradient></defs>
  <g class="rotors" fill="none" stroke="#cfe9ff" stroke-width="2" stroke-linecap="round">
    <line x1="10" y1="16" x2="22" y2="16"/><line x1="42" y1="16" x2="54" y2="16"/>
    <line x1="18" y1="22" x2="22" y2="26"/><line x1="46" y1="22" x2="42" y2="26"/></g>
  <g stroke="#cfe9ff" stroke-width="2"><line x1="16" y1="16" x2="16" y2="22"/><line x1="48" y1="16" x2="48" y2="22"/></g>
  <line x1="32" y1="14" x2="32" y2="20" stroke="#cfe9ff" stroke-width="2"/><circle cx="32" cy="12" r="2.6" fill="#ffd166"/>
  <rect x="14" y="20" width="36" height="26" rx="13" fill="url(#rb)"/>
  <rect x="19" y="26" width="26" height="13" rx="6.5" fill="#0d1530"/>
  <circle class="eye" cx="26" cy="32.5" r="3" fill="#7ef0ff"/><circle class="eye" cx="38" cy="32.5" r="3" fill="#7ef0ff"/>
  <path d="M27 42 q5 3 10 0" stroke="#e8f6ff" stroke-width="2" fill="none" stroke-linecap="round"/>
  <g stroke="#cfe9ff" stroke-width="2" stroke-linecap="round"><line x1="22" y1="46" x2="19" y2="52"/><line x1="42" y1="46" x2="45" y2="52"/></g>
</svg>`;

export function createAiPlanner(plan, { MISSIONS, O }) {
  const messages = prefs.get('aiChat', []) || [];
  for (const m of messages) if (m.ops && m.ops.state === 'running') m.ops.state = 'failed';
  let busy = false, lastPlan = prefs.get('aiPlan', null), open = prefs.get('aiOpen', false);
  // Status line (2026-11-12 redesign): a coloured dot + text (ready on GPU / CPU, loading, offline).
  const dot = h('span', { class: 'cp-dot' });
  const status = h('span', { class: 'ai-status' }, 'Offline planner');
  const setState = (kind, text) => { dot.className = 'cp-dot ' + kind; status.textContent = text; };
  const log = h('div', { class: 'ai-log', 'aria-live': 'polite' });
  const input = h('textarea', { class: 'ai-input', rows: 1, placeholder: 'Message AERIXIS Copilot — any language', 'aria-label': 'Message' });
  const send = h('button', { class: 'btn primary ai-send', title: 'Send (Enter)', 'aria-label': 'Send', onclick: () => ask() }, h('span', { html: icon('arrow') }));
  const grow = () => { input.style.height = 'auto'; input.style.height = Math.min(140, input.scrollHeight) + 'px'; };
  input.addEventListener('input', grow);
  input.addEventListener('keydown', e => { if (e.key === 'Enter' && !e.shiftKey) { e.preventDefault(); ask(); } });

  const save = () => { prefs.set('aiChat', messages.slice(-30).map(({ form, ...m }) => m)); prefs.set('aiPlan', lastPlan); };
  const say = (content, extra = {}) => { messages.push({ role: 'assistant', content, ...extra }); save(); render(); if (!open) root?.classList.add('unread'); };
  const fleet = () => store.fleet.filter(d => isFresh(d) || d.data);

  function context() {
    const drones = store.fleet.map(d => {
      const cam = cameraOf(d), pay = payloadOf(d);
      return { id: d.drone_id, label: d.label, online: isFresh(d), camera: cam ? { hfov_deg: cam.hfov, vfov_deg: cam.vfov } : null,
        payload: pay ? { capacity: pay.capacity, servos: pay.servos } : null, endurance_min: prefs.get('endurance.' + d.drone_id, 20) };
    });
    const area = plan.kmlText ? { loaded: true, name: plan.kmlName, ...(kmlArea(plan.kmlText) || {}) } : { loaded: false };
    const params = Object.fromEntries(Object.entries(O).map(([name, [key, label, def, min, max, remembered = key]]) =>
      [name, { label, default: def, min, max, value: prefs.get('opt.' + remembered, def) }]));
    return { mode: store.mode === 'sim' ? 'simulation' : 'real drones', simulation_installed: features.simulation, fleet: drones, area, params, status: gcsStatus(),
      missions: MISSIONS.map(m => ({ id: m.id, title: m.title, summary: m.summary, options: m.options })),
      saved: catalog.custom.map(r => ({ id: r.id, name: r.name })), current_mission: store.missionType,
      roles: plan.droneRoles(), emergency: emergencyAction() };
  }

  /** What the GCS shows right now, for "what is wrong / why can't it fly" questions (2026-11-02). */
  function gcsStatus() {
    const ago = t => { const s = Math.round((Date.now() - t) / 1000); return s < 90 ? `${s} s ago` : `${Math.round(s / 60)} min ago`; };
    const safe = store.state?.safety_safe !== false;
    return {
      page: (location.hash || '#connect').slice(1), mode: store.mode === 'sim' ? 'simulation' : 'field (real drones)',
      link: linkUp() ? 'up' : `down (no heartbeat${store.state?.heartbeat_age ? ' for ' + Math.round(store.state.heartbeat_age) + ' s' : ''})`,
      safety: safe ? 'SAFE (Start is blocked until it is switched to READY)' : 'READY',
      drones: store.fleet.map(d => {
        const x = d.data || {}, ex = x.execution || {}, r = rescueOf(d) || {}, f = r.flags || {}, v = r.vehicle || {}, L = linksOf(d);
        let why = ''; try { why = uploadPage.blocker?.(d) || ''; } catch { why = ''; }
        return { drone: `${d.label} (${d.drone_id})`, connection: `${d.connection}${isFresh(d) ? '' : ' (no fresh status)'}${d.error ? ': ' + d.error : ''}`,
          'start allowed': x.can_start ? 'yes' : `no - ${why || 'not ready'}`, flying: x.active ? `yes (${r.active_operation || 'running'})` : 'no',
          'last mission': ex.state ? `${ex.state}${ex.detail ? ': ' + ex.detail : ''}` : '', tree: store.assigned.has(d.drone_id) ? (x.mission?.id ? 'uploaded and validated' : 'planned, not uploaded') : 'none planned',
          health: f.VehicleHealthy === false ? (f.health || 'not healthy') : f.VehicleHealthy ? 'healthy' : '', abort: f.AbortRequested ? (f.reason || 'abort latched') : '',
          battery: Number.isFinite(v.battery) ? Math.round(v.battery * 100) + '%' : '', gnss: gnss(d)?.text || '', camera: L.vision ? (L.vision.fresh ? 'streaming' : 'offline') : '',
          'AI avoidance': r.avoidance?.enabled ? 'on' : '' };
      }),
      plan_checks: (() => { try { return (plan.requirements?.() || []).filter(q => !q[1]).map(q => `${q[0]}: ${q[2] || ''}`).slice(0, 8); } catch { return []; } })(),
      notifications: notes.list.slice(0, 12).map(n => `${ago(n.t)} ${n.kind.toUpperCase()} ${n.title}${n.text ? ': ' + n.text : ''}`.slice(0, 220)),
    };
  }

  // ---------- Instant plan: from the KML and each drone's own set-up, no model ----------
  function instantPlan() {
    const drones = store.fleet.filter(d => isFresh(d));
    if (!drones.length) return { error: 'No drone online yet: connect them first (Connect page).' };
    if (!plan.kmlText) return { error: 'Load the search area first: a KML file, a drawn area, or the arena (simulation).' };
    const withCam = drones.filter(d => cameraOf(d)), withPkg = drones.filter(d => (payloadOf(d)?.capacity || 0) > 0);
    const altitude = 15, hfov = Math.min(...withCam.map(d => cameraOf(d).hfov), 65);
    const spacing = Math.max(5, Math.floor(2 * altitude * Math.tan(hfov * Math.PI / 360) / 1.1));
    const params = { altitude_m: altitude, spacing_m: spacing, speed_mps: 2, approach_speed: 1, rtl_speed: 2, search_pitch_nadir: -90 };
    let mission = 'human_geotag_resume', roles = {};
    if (drones.length >= 2 && withPkg.length && withCam.length) {
      // Payload drones deliver; at least one camera drone searches (half the fleet, at least one).
      const deliver = withPkg.slice(-Math.max(1, Math.min(withPkg.length, Math.floor(drones.length / 2))));
      if (drones.some(d => !deliver.includes(d) && cameraOf(d))) {
        mission = 'search_deliver';
        roles = Object.fromEntries(drones.map(d => [d.drone_id, deliver.includes(d) ? 'delivery' : 'search']));
        Object.assign(params, { delivery_speed: 2, delivery_wait_s: 1500, airborne_wait_s: 600, delivery_altitude_m: 0 });
      }
    } else if (!withCam.length) mission = 'swarm_coverage';
    const ai_drones = Object.entries(roles).filter(([, r]) => r === 'delivery').map(([id]) => id);
    return { mission, params, roles, orbit_drones: [], emergency: 'RTL', ai_drones,
      endurance: Object.fromEntries(drones.map(d => [d.drone_id, prefs.get('endurance.' + d.drone_id, 20) < 30 && store.mode === 'sim' ? 60 : prefs.get('endurance.' + d.drone_id, 20)])) };
  }

  function instant() {
    const p = instantPlan();
    messages.push({ role: 'user', content: '⚡ Instant plan' });
    if (p.error) return say(p.error, { actions: actionsForMissing() });
    lastPlan = { plan: p, warnings: [], status: 'ready' };
    say(`Instant plan ready: ${MISSIONS.find(m => m.id === p.mission)?.title}. ${Object.keys(p.roles).length
      ? Object.entries(p.roles).map(([id, r]) => `${store.drone(id)?.label || id} ${r}`).join(', ') + '. ' : ''}Lanes ${p.params.spacing_m} m apart at ${p.params.altitude_m} m (the camera covers that without gaps), 2 m/s. AI avoidance on the delivery drones. Change anything below, then Apply.`, { plan: p });
  }

  function actionsForMissing() {
    const out = [];
    if (!plan.kmlText && store.mode === 'sim') out.push(['Use arena as search area', () => { plan.useArena(); say('Arena set as the search area. Now press ⚡ Instant plan or tell me the mission.'); }]);
    if (!plan.kmlText) out.push(['Open Plan to load a KML', () => { location.hash = '#plan'; }]);
    return out;
  }

  // ---------- chat with the model ----------
  async function ask(text) {
    const q = (text ?? input.value).trim();
    if (!q || busy) return;
    messages.push({ role: 'user', content: q }); input.value = ''; grow(); busy = true; save(); render();
    try {
      const r = await api('/api/llm/chat', { messages: messages.map(({ role, content }) => ({ role, content })), context: context() });
      window.__copilotLast = r;   // last raw answer, for troubleshooting from the browser console
      const ops = (r.actions || []).filter(a => runner.known(a.do));
      const isPlan = (r.topic === 'plan' || (r.topic === 'action' && ops.some(a => a.do === 'apply_plan'))) && r.plan?.mission;
      lastPlan = isPlan ? { plan: r.plan, warnings: r.warnings, status: r.status } : lastPlan;
      const msg = { role: 'assistant', content: r.reply, plan: isPlan && !ops.length ? r.plan : null, warnings: isPlan || ops.length ? r.warnings : [],
        actions: plan.kmlText || ops.length ? undefined : actionsForMissing(),
        ops: ops.length ? { list: ops, plan: r.plan?.mission ? r.plan : null, state: 'pending' } : undefined };
      messages.push(msg);
      // Page / window / planning steps run at once; anything that moves or changes a drone waits
      // for the operator's Confirm under the reply.
      if (ops.length && !ops.some(a => a.confirm)) setTimeout(() => runOps(msg), 0);
      const t = r.timing || {};
      setState('ok', `Answered in ${t.seconds} s · ${t.tokens_per_s} words/s${t.gpu_layers === 0 ? ' · on CPU' : ''}`);
    } catch (e) {
      // The question stays: Retry asks it again (the server restarts the model if it went away).
      messages.push({ role: 'assistant', content: `⚠ ${e.message}`, error: true, retry: q });
      setState('bad', 'Not answered — press Retry');
    } finally { busy = false; save(); render(); if (!open) root?.classList.add('unread'); }
  }

  // ---------- GCS actions (copilot-actions.js) ----------
  const runner = actionRunner({ plan, applyPlan: p => apply(p), say: text => say(text) });
  async function runOps(msg) {
    if (msg.ops.state !== 'pending') return;
    msg.ops.state = 'running'; save(); render();
    const ok = await runner.run(msg.ops.list, { plan: msg.ops.plan });
    msg.ops.state = ok ? 'done' : 'failed'; save(); render();
  }
  function opsCard(msg) {
    const o = msg.ops, needs = o.list.some(a => a.confirm);
    return h('div', { class: 'ai-ops' },
      h('ol', {}, ...o.list.map(a => h('li', { class: a.confirm ? 'confirm' : '' }, a.label || a.do, a.confirm ? h('small', { class: 'faint' }, ' · needs your OK') : null))),
      o.state === 'pending' ? h('div', { class: 'row', style: { gap: '6px', marginTop: '6px' } },
        h('button', { class: `btn sm ${needs ? 'go' : 'primary'}`, onclick: () => runOps(msg) }, needs ? '✔ Confirm & run' : 'Run'),
        h('button', { class: 'btn sm', onclick: () => { o.state = 'cancelled'; save(); render(); } }, 'Cancel'))
        : h('small', { class: 'faint' }, { running: 'Running…', done: 'Done ✓', failed: 'Stopped (see above)', cancelled: 'Cancelled' }[o.state] || ''));
  }

  // ---------- step by step: one question at a time, with buttons and an input ----------
  const STEPS = ['area', 'mission', 'drones', 'height', 'spacing', 'speed', 'ai', 'emergency'];
  let guideState = null;
  const ask1 = (text, options = [], inputSpec = null) => say(text, { actions: options, input: inputSpec });
  const answer = (label, apply) => { messages.push({ role: 'user', content: label }); apply(); nextStep(); };
  function guide() {
    messages.push({ role: 'user', content: '🧭 Step-by-step' });
    const drones = store.fleet.filter(d => isFresh(d));
    if (!drones.length) return say('No drone online yet: connect them on the Connect page first.');
    guideState = { i: -1, a: { params: { approach_speed: 1, rtl_speed: 2, search_pitch_nadir: -90 }, roles: {}, orbit: [] } };
    nextStep();
  }
  function nextStep() {
    const g = guideState; if (!g) return;
    g.i += 1;
    const step = STEPS[g.i], a = g.a, drones = store.fleet.filter(d => isFresh(d));
    const n = g.i + 1, of = STEPS.length;
    if (step === 'area') {
      if (plan.kmlText) { const ar = kmlArea(plan.kmlText) || {}; say(`(${n}/${of}) Area: ${plan.kmlName} · ${ar.area_ha ?? '?'} ha ✓`); return nextStep(); }
      return ask1(`(${n}/${of}) Where should the drones search? Load the area first.`, [
        ...(store.mode === 'sim' ? [['Use the arena', () => { plan.useArena(); setTimeout(() => answer('Arena', () => {}), 1500); g.i -= 1; }]] : []),
        ['Load a KML file', () => { location.hash = '#plan'; plan.fileInput?.click(); g.i -= 1; }],
        ['Draw it on the map', () => { location.hash = '#plan'; if (plan.drawToggle && !plan.drawToggle.checked) plan.drawToggle.click(); g.i -= 1; }],
        ['Done, continue', () => { g.i -= 1; nextStep(); }]]);
    }
    if (step === 'mission') return ask1(`(${n}/${of}) What should the drones do?`, [
      ['Search + geotag (all drones search)', () => answer('Search + geotag', () => { a.mission = 'human_geotag_resume'; })],
      ['Search + drop packages', () => answer('Search + deliver', () => { a.mission = 'search_deliver'; })],
      ['Search + orbit each person', () => answer('Search + orbit', () => { a.mission = 'search_orbit'; })],
      ['Survey only (no camera)', () => answer('Survey only', () => { a.mission = 'swarm_coverage'; })],
      ['My own mix: each drone its own job', () => answer('Each drone its own job', () => { a.mission = 'my_tasks'; })]]);
    if (step === 'drones') {
      if (a.mission === 'search_deliver') {
        drones.forEach((d, k) => { a.roles[d.drone_id] ??= (payloadOf(d)?.capacity || 0) > 0 && k >= Math.ceil(drones.length / 2) ? 'delivery' : 'search'; });
        const text = () => drones.map(d => `${d.label}: ${a.roles[d.drone_id]}`).join(' · ');
        return ask1(`(${n}/${of}) Which drones search and which drop packages? Click a drone to switch it. Now: ${text()}`, [
          ...drones.map(d => [`${d.label} ⇄`, () => { a.roles[d.drone_id] = a.roles[d.drone_id] === 'search' ? 'delivery' : 'search'; say(`Now: ${text()}`); }]),
          ['These roles ✓', () => {
            const v = Object.values(a.roles);
            if (!v.includes('search') || !v.includes('delivery')) return say('Choose at least one search drone and one delivery drone.');
            answer(text(), () => {});
          }]]);
      }
      if (a.mission === 'my_tasks') {
        a.tasks = JSON.parse(JSON.stringify(plan.droneTasks()));
        return say(`(${n}/${of}) Set each drone's job (only what its sensors allow), then press Next.`, { tasks: a.tasks, actions: [['Next ✓', () => {
          const v = Object.values(a.tasks);
          if (!v.some(t => t.search)) return say('Give at least one drone the Search job.');
          a.ai = Object.entries(a.tasks).filter(([, t]) => t.drop || t.deliver).map(([id]) => id);
          answer('Jobs set', () => {});
        }]] });
      }
      if (a.mission === 'search_orbit') return ask1(`(${n}/${of}) Which drones may orbit a person they find? (the others geotag and keep searching)`, [
        ...drones.map(d => [d.label, () => { a.orbit.includes(d.drone_id) ? a.orbit.splice(a.orbit.indexOf(d.drone_id), 1) : a.orbit.push(d.drone_id); say(`Orbit: ${a.orbit.map(id => store.drone(id)?.label).join(', ') || 'none'}`); }]),
        ['Done ✓', () => answer(`Orbit: ${a.orbit.join(', ') || 'none'}`, () => {})]]);
      say(`(${n}/${of}) All ${drones.length} drones search, each in its own band of lanes: ${drones.map(d => d.label).join(', ')}.`);
      return nextStep();
    }
    if (step === 'height') return ask1(`(${n}/${of}) Flying height above take-off?`,
      [10, 15, 20, 25].map(v => [`${v} m${v === 15 ? ' (default)' : ''}`, () => answer(`${v} m`, () => { a.params.altitude_m = v; })]),
      { placeholder: 'other (m)', min: 5, max: 50, onSubmit: v => answer(`${v} m`, () => { a.params.altitude_m = v; }) });
    if (step === 'spacing') {
      const cams = drones.map(d => cameraOf(d)).filter(Boolean), hfov = Math.min(65, ...cams.map(c => c.hfov));
      const auto = Math.max(5, Math.floor(2 * a.params.altitude_m * Math.tan(hfov * Math.PI / 360) / 1.1));
      return ask1(`(${n}/${of}) Lane spacing? At ${a.params.altitude_m} m the camera covers lanes up to ${auto} m apart with no gaps.`, [
        [`${auto} m (no gaps, fastest)`, () => answer(`${auto} m`, () => { a.params.spacing_m = auto; })],
        [`${Math.max(5, Math.round(auto * 0.7))} m (overlap)`, () => answer(`${Math.max(5, Math.round(auto * 0.7))} m`, () => { a.params.spacing_m = Math.max(5, Math.round(auto * 0.7)); })]],
        { placeholder: 'other (m)', min: 2, max: 200, onSubmit: v => answer(`${v} m`, () => { a.params.spacing_m = v; }) });
    }
    if (step === 'speed') return ask1(`(${n}/${of}) Survey speed?`,
      [1, 1.5, 2].map(v => [`${v} m/s${v === 2 ? ' (fastest)' : ''}`, () => answer(`${v} m/s`, () => { Object.assign(a.params, { speed_mps: v, delivery_speed: v, rtl_speed: Math.max(v, 2) }); })]),
      { placeholder: 'other (m/s)', min: 0.3, max: 2, onSubmit: v => answer(`${v} m/s`, () => { Object.assign(a.params, { speed_mps: v, delivery_speed: v }); }) });
    if (step === 'ai') {
      const payload = a.mission === 'my_tasks' ? Object.entries(a.tasks || {}).filter(([, t]) => t.drop || t.deliver).map(([id]) => id)
        : Object.entries(a.roles).filter(([, r]) => r === 'delivery').map(([id]) => id);
      return ask1(`(${n}/${of}) AI avoidance — which drones?`, [
        ...(payload.length ? [['Payload drones only (default)', () => answer('AI: payload drones', () => { a.ai = payload; })]] : []),
        ['None', () => answer('AI: none', () => { a.ai = []; })],
        ['All drones', () => answer('AI: all', () => { a.ai = drones.map(d => d.drone_id); })]]);
    }
    if (step === 'emergency') return ask1(`(${n}/${of}) On an emergency or leaving the area (geofence), the drone should…`, [
      ['Return to launch (RTL)', () => answer('RTL', () => { a.emergency = 'RTL'; })],
      ['Land where it is', () => answer('LAND', () => { a.emergency = 'LAND'; })]]);
    // finished: the editable plan card
    guideState = null;
    if (a.mission === 'search_deliver' || a.mission === 'my_tasks') Object.assign(a.params, { delivery_wait_s: 1500, airborne_wait_s: 600, delivery_altitude_m: 0 });
    const p = { mission: a.mission, params: a.params, roles: a.mission === 'search_deliver' ? a.roles : {}, orbit_drones: a.orbit, tasks: a.tasks,
      ai_drones: a.ai || [], emergency: a.emergency || 'RTL',
      endurance: Object.fromEntries(drones.map(d => [d.drone_id, prefs.get('endurance.' + d.drone_id, 20) < 30 && store.mode === 'sim' ? 60 : prefs.get('endurance.' + d.drone_id, 20)])) };
    lastPlan = { plan: p, warnings: [], status: 'ready' };
    say('Your plan — change anything below, then Apply (the lanes are drawn on the map).', { plan: p });
  }

  /** Mission 8 jobs per drone, limited by what each drone reports (camera, payload). */
  function taskTable(form) {
    const JOBS = [['search', 'Search'], ['camera', 'Cam'], ['geotag', 'Geotag'], ['drop', 'Drop'], ['orbit', 'Orbit'], ['deliver', 'Deliver']];
    const box = h('div', { class: 'ai-tasks' });
    const draw = () => fill(box, [h('div', { class: 'ai-trow head' }, h('span', {}, 'Job'), ...JOBS.map(([, l]) => h('span', {}, l))),
      ...store.fleet.map(d => {
        const id = d.drone_id, cam = !!cameraOf(d), pkg = (payloadOf(d)?.capacity || 0) > 0;
        const t = form.tasks[id] ||= { search: true, camera: cam, geotag: cam, drop: false, orbit: false, deliver: false };
        const can = { search: true, camera: cam, geotag: cam && t.camera, drop: pkg && cam && t.camera, orbit: cam && t.camera, deliver: pkg };
        return h('div', { class: 'ai-trow' }, h('b', {}, d.label), ...JOBS.map(([k]) => h('input', { type: 'checkbox', checked: !!t[k] && can[k], disabled: !can[k],
          onchange: e => { t[k] = e.target.checked;
            if (k === 'deliver' && t.deliver) t.search = false; if (k === 'search' && t.search) t.deliver = false;
            if (k === 'drop' && t.drop) t.geotag = true; if (k === 'camera' && !t.camera) t.geotag = t.drop = t.orbit = false;
            if ((t.drop || t.deliver)) form.ai.add(id); draw(); } })));
      })]);
    draw();
    return box;
  }

  // ---------- editable plan card ----------
  function planCard(p, warnings = []) {
    const m = MISSIONS.find(x => x.id === p.mission);
    const form = { mission: p.mission, params: { ...(p.params || {}) }, roles: { ...(p.roles || {}) },
      ai: new Set(p.ai_drones || Object.entries(p.roles || {}).filter(([, r]) => r === 'delivery').map(([id]) => id)),
      endurance: { ...(p.endurance || {}) }, emergency: p.emergency || 'RTL',
      tasks: JSON.parse(JSON.stringify(p.tasks || plan.droneTasks?.() || {})) };
    const missionSel = h('select', { onchange: () => { form.mission = missionSel.value; rebuild(); } },
      ...MISSIONS.map(x => h('option', { value: x.id, selected: x.id === p.mission }, `${x.n} · ${x.title}`)),
      ...(p.mission === 'custom' ? [h('option', { value: 'custom', selected: true }, `New: ${p.custom_name || 'custom mission'}`)] : []));
    const body = h('div');
    const rebuild = () => {
      const mm = MISSIONS.find(x => x.id === form.mission);
      const names = (mm?.options || Object.keys(form.params)).filter(n => O[n]);
      const roleful = form.mission === 'search_deliver';
      fill(body, [
        h('div', { class: 'ai-grid' }, ...names.map(n => {
          const [key, label, def, min, max, remembered = key] = O[n];
          const value = form.params[n] ?? prefs.get('opt.' + remembered, def);
          form.params[n] = value;
          if (n === 'split_grid') return h('label', { class: 'ai-field' }, 'Area split',
            h('select', { onchange: e => { form.params[n] = +e.target.value; } },
              h('option', { value: 0, selected: +value === 0 }, 'Strips'), h('option', { value: 1, selected: +value === 1 }, 'Squares (one per drone)')));
          return h('label', { class: 'ai-field', title: `${label} (${min} … ${max})` }, label.replace(/ \(.*$/, ''),
            h('input', { type: 'number', step: 'any', min, max, value, onchange: e => { form.params[n] = Math.min(max, Math.max(min, +e.target.value)); e.target.value = form.params[n]; } }));
        })),
        form.mission === 'my_tasks' ? taskTable(form) : null,
        h('div', { class: 'ai-drones' }, h('div', { class: 'ai-drow head' }, h('span', {}, 'Drone'), h('span', {}, roleful ? 'Role' : ''), h('span', { title: 'AI avoidance' }, 'AI'), h('span', {}, 'Endurance')),
          ...store.fleet.map(d => {
            const id = d.drone_id, pay = payloadOf(d);
            form.endurance[id] ??= prefs.get('endurance.' + id, 20);
            return h('div', { class: 'ai-drow' },
              h('span', {}, h('b', {}, d.label), h('small', { class: 'faint' }, ` ${cameraOf(d) ? 'cam' : 'no cam'} · ${pay?.capacity ?? 0} pkg`)),
              roleful ? h('select', { onchange: e => { form.roles[id] = e.target.value; } },
                ...['search', 'delivery'].map(r => h('option', { value: r, selected: (form.roles[id] || 'search') === r }, r))) : h('span'),
              h('input', { type: 'checkbox', checked: form.ai.has(id), title: 'AI avoidance for this drone', onchange: e => { e.target.checked ? form.ai.add(id) : form.ai.delete(id); } }),
              h('input', { type: 'number', min: 1, step: 1, value: form.endurance[id], title: 'Endurance (min)', onchange: e => { form.endurance[id] = +e.target.value; } }));
          })),
        ...(warnings || []).map(w => h('div', { class: 'ai-warn' }, '⚠ ' + w))]);
    };
    rebuild();
    return h('div', { class: 'ai-plan' },
      h('div', { class: 'row', style: { gap: '6px', alignItems: 'center' } }, h('b', {}, 'Plan'), missionSel),
      body,
      h('div', { class: 'row', style: { gap: '6px', marginTop: '8px', flexWrap: 'wrap' } },
        h('button', { class: 'btn sm primary', onclick: () => apply({ ...p, mission: form.mission, params: form.params, roles: form.roles,
          ai_drones: [...form.ai], endurance: form.endurance, emergency: form.emergency, tasks: form.mission === 'my_tasks' ? form.tasks : undefined }) }, h('span', { html: icon('check') }), 'Apply to plan'),
        h('small', { class: 'faint' }, m ? m.summary : '')));
  }

  async function apply(p) {
    try {
      if (location.hash !== '#plan') location.hash = '#plan';
      for (const [id, v] of Object.entries(p.endurance || {})) if (v > 0) prefs.set('endurance.' + id, v);
      await plan.applyAiPlan(p);
      plan.renderFleet?.();
      const drawn = await plan.previewLanes().catch(() => null);   // lanes on the map, one band per search drone
      if (p.ai_drones) {
        const r = await setAiDrones(p.ai_drones).catch(e => ({ error: e.message }));
        if (r.error) toast('AI avoidance not set', r.error, 'bad');
      }
      const bands = drawn?.bundles ? drawn.bundles.filter(b => (b.coverage?.waypoints || []).length).length : null;
      say(`Applied ✓ ${MISSIONS.find(m => m.id === p.mission)?.title || 'Mission'} is in the Plan form${bands != null ? `; lanes drawn for ${bands} search drone${bands === 1 ? '' : 's'}` : ''}${p.ai_drones?.length ? `; AI avoidance on ${p.ai_drones.map(id => store.drone(id)?.label || id).join(', ')}` : ''}. Read the conditions and tick "I have read…" — the trees are made, then Upload & start.`);
    } catch (e) { toast('Plan not applied', e.message, 'bad'); }
  }

  // ---------- rendering ----------
  const can = (ic, text) => h('li', {}, h('span', { html: icon(ic) }), text);
  const welcome = () => h('div', { class: 'cp-welcome' },
    h('h4', {}, 'AERIXIS Copilot'),
    h('p', {}, 'Tell me what the drones should do, in any language. I plan it and run the GCS steps; anything that moves a drone waits for your Confirm.'),
    h('ul', { class: 'cp-can' },
      can('map', 'Plan any mission — survey, geotag, drop, orbit, track. Orbit and track need no KML.'),
      can('bolt', 'Operate the GCS: trees, upload, start, RTL, land, arm and disarm all.'),
      can('shield', 'Explain what is wrong with a drone, in plain words.'),
      can('grid', 'Simulation: start drones, use the arena, open the cameras.')));
  const row = (m, el) => m.role === 'user' ? h('div', { class: 'cp-row user' }, el)
    : h('div', { class: 'cp-row' }, h('span', { class: 'cp-mini', html: ROBOT }), el);
  function render() {
    fill(log, [
      ...(messages.length ? [] : [welcome()]),
      ...messages.map(m => row(m, h('div', { class: `ai-msg ${m.role}${m.error ? ' error' : ''}` }, m.content,
        ...(m.plan ? [planCard(m.plan, m.warnings)] : []),
        ...(m.ops ? [opsCard(m), ...(!m.plan ? (m.warnings || []).map(w => h('div', { class: 'ai-warn' }, '⚠ ' + w)) : [])] : []),
        ...(m.tasks ? [taskTable({ tasks: m.tasks, ai: new Set() })] : []),
        ...(m.actions ? [h('div', { class: 'row', style: { gap: '6px', marginTop: '6px', flexWrap: 'wrap' } }, ...m.actions.map(([t, fn]) => h('button', { class: 'btn sm', onclick: fn }, t)))] : []),
        ...(m.input ? [(() => {
          const box = h('input', { type: 'number', step: 'any', min: m.input.min, max: m.input.max, placeholder: m.input.placeholder, class: 'ai-num' });
          const ok = () => { const v = +box.value; if (!box.value || !isFinite(v) || v < m.input.min || v > m.input.max) return toast('Out of range', `${m.input.min} … ${m.input.max}`, 'warn'); m.input.onSubmit(v); };
          box.addEventListener('keydown', e => { if (e.key === 'Enter') ok(); });
          return h('div', { class: 'row', style: { gap: '6px', marginTop: '6px' } }, box, h('button', { class: 'btn sm primary', onclick: ok }, 'OK'));
        })()] : []),
        ...(m.error && m.retry && m === messages[messages.length - 1] ? [h('div', { class: 'row', style: { gap: '6px', marginTop: '8px' } },
          h('button', { class: 'btn sm primary', onclick: () => { messages.pop(); const q = m.retry; if (messages[messages.length - 1]?.content === q) messages.pop(); ask(q); } }, 'Retry'))] : []))))]);
    if (busy) log.append(row({ role: 'assistant' }, h('div', { class: 'ai-msg assistant cp-typing', 'aria-label': 'Copilot is typing' }, h('i'), h('i'), h('i'))));
    log.scrollTop = log.scrollHeight;
    send.disabled = busy;
  }

  // Where the model runs (2026-11-12): all layers on the GPU, part of them, or the CPU when the
  // simulator holds the GPU memory - the chat keeps working, only slower.
  const engineText = s => s.gpu_layers === 0 ? 'on CPU (GPU busy) · slower' : s.gpu_layers != null && s.gpu_layers < 99 ? 'partly on GPU' : 'on GPU';
  async function warm() {
    try {
      const s = await api('/api/llm/status');
      if (!s.installed) { setState('bad', 'Chat model not installed · Instant plan works'); return; }
      if (s.ready) { setState('ok', `Online · offline model ${engineText(s)}`); return; }
      setState('warn', 'Starting the model…');
      await api('/api/llm/start', {});
      const t = await api('/api/llm/status').catch(() => ({}));
      setState('ok', `Online · offline model ${engineText(t)}`);
    } catch (e) { setState('bad', 'Chat unavailable · Instant plan works (' + e.message.slice(0, 80) + ')'); }
  }

  // ---------- floating shell ----------
  const chip = (ic, text, title, fn, cls = '') => h('button', { class: `cp-chip ${cls}`, title, onclick: fn }, h('span', { html: icon(ic) }), text);
  const panel = h('section', { class: 'copilot-panel', role: 'dialog', 'aria-label': 'AERIXIS Copilot' },
    h('header', {}, h('span', { class: 'copilot-avatar', html: ROBOT }),
      h('div', { class: 'copilot-title' }, h('b', {}, 'AERIXIS Copilot'), h('span', { class: 'cp-state' }, dot, status)),
      h('button', { class: 'icon-btn', title: 'New chat', 'aria-label': 'New chat', onclick: () => { messages.length = 0; lastPlan = null; save(); render(); } }, h('span', { html: icon('plus') })),
      h('button', { class: 'icon-btn', title: 'Hide (Esc)', 'aria-label': 'Hide', onclick: () => toggle(false) }, h('span', { html: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round"><path d="M6 9l6 6 6-6"/></svg>' }))),
    h('div', { class: 'copilot-quick' },
      chip('bolt', 'Instant plan', 'Plan now from the area and the drones\' own set-up', instant, 'primary'),
      chip('sitemap', 'Step-by-step', 'Answer one question at a time', guide),
      chip('shield', 'Diagnose', 'Explain the problems the GCS shows right now', () => { location.hash = '#diagnosis'; ask('What is wrong with the drones and the GCS right now? Explain each problem and how to fix it.'); }),
      chip('power', 'Arm test', 'Arm all drones to test that every one connects and arms (asks first)', () => armAll(true))),
    log, h('div', { class: 'ai-row' }, input, send),
    h('div', { class: 'cp-foot' }, 'Runs offline on this laptop · Enter to send, Shift+Enter for a new line'));
  const bubble = h('div', { class: 'copilot-bubble', onclick: () => toggle(true) }, 'Ask Copilot to plan this mission');
  const fab = h('button', { class: 'copilot-fab', title: 'AERIXIS Copilot', 'aria-label': 'AERIXIS Copilot', 'aria-expanded': 'false', onclick: () => toggle(!open) },
    h('span', { html: ROBOT, style: { display: 'block', width: '100%', height: '100%' } }), h('span', { class: 'cp-unread' }));
  const root = h('div', { class: 'copilot cp2' }, panel, bubble, fab);
  function toggle(on) {
    open = on; prefs.set('aiOpen', on);
    root.classList.toggle('open', on); bubble.classList.add('gone'); fab.setAttribute('aria-expanded', String(on));
    if (on) { root.classList.remove('unread'); warm(); render(); setTimeout(() => input.focus(), 50); }
  }
  // Professional chat behaviour (2026-11-12): a click anywhere outside the panel hides it, as does
  // Esc. Clicks inside dialogs, toasts or the Copilot's own buttons don't count.
  document.addEventListener('pointerdown', e => {
    if (!open || root.contains(e.target)) return;
    if (e.target.closest?.('dialog, .toast, .toasts, .leaflet-popup')) return;
    if (document.querySelector('dialog[open]')) return;
    toggle(false);
  }, true);
  document.addEventListener('keydown', e => {
    if (e.key === 'Escape' && open && !document.querySelector('dialog[open]')) toggle(false);
  });
  root.classList.toggle('open', open);
  setTimeout(() => bubble.classList.add('show'), 1200);
  setTimeout(() => bubble.classList.add('gone'), 12000);
  render();
  if (open) warm();
  return { root, warm, ask, instant, context };
}
