// Sidebar flight controls, always visible on every page: safety switch, AI avoidance, RTL, LAND, DISARM.
// AI avoidance: each drone bends its legs around the others (learned brain + ORCA shield onboard);
// OFF = the usual straight legs and stop rules. Every drone starts OFF after a restart.
// RTL / LAND go over the telemetry radio to each drone's FC guardian (PX4's own modes, works
// with AERIXIS core down); DISARM goes to PX4 through AERIXIS core and PX4 refuses it in flight.
// The safety switch lives in the GCS server, so SAFE blocks mission Start from every window.
import { h, icon, api, store, toast, fill, linksOf, rescueOf, isFresh, notes } from './core.js';
import { openKillSwitch } from './killswitch.js';

// Flight mode panel (2026-10-25): PX4's mode per aircraft, set from the GCS.
// Offboard -> AERIXIS core (it streams PX4's setpoints); Position / Altitude hold -> PX4 directly
// (PX4 answers; manual modes need RC sticks or a joystick); RTL / Land -> FC guardian (as below).
const MODES = [
  { id: 'OFFBOARD', label: 'Offboard', ic: 'bolt', nav: ['OFFBOARD'], hint: 'AERIXIS core flies: missions, go-to, hover.' },
  { id: 'POSCTL', label: 'Position hold', ic: 'gps', nav: ['POSCTL'], hint: 'PX4 holds position; RC sticks move it.' },
  { id: 'ALTCTL', label: 'Altitude hold', ic: 'wave', nav: ['ALTCTL'], hint: 'PX4 holds height; RC sticks fly it.' },
  { id: 'RTL', label: 'RTL', ic: 'home', nav: ['RTL'], emergency: true, hint: 'Fly home and land (FC guardian).' },
  { id: 'LAND', label: 'Land', ic: 'land', nav: ['LAND', 'DESCEND'], emergency: true, hint: 'Land where it is (FC guardian).' },
];
const radioDrones = () => (store.fleet || []).filter(d => String(d.endpoint || '').startsWith('mavlink://'));
const systemOf = d => String(d.endpoint).slice('mavlink://'.length);
const navOf = d => linksOf(d).fc?.status?.nav || null;

const ACTIONS = {
  RTL: { label: 'RTL', ic: 'home', kind: 'warn', title: 'Return to launch',
    text: 'Each selected drone flies home and lands (PX4 RTL through its FC guardian). The running mission stops.' },
  LAND: { label: 'Land', ic: 'land', kind: 'warn', title: 'Land now',
    text: 'Each selected drone lands where it is (PX4 LAND through its FC guardian). The running mission stops.' },
  DISARM: { label: 'Disarm', ic: 'power', kind: 'danger', title: 'Disarm motors',
    text: 'Only for drones on the ground: PX4 refuses to disarm a flying drone. Use Land first.' },
};

let root = null, safetyBtn = null, aiBtn = null, modeBtn = null, modeDialog = null;

export function mountFlightControls(parent) {
  safetyBtn = h('button', { class: 'fc-btn fc-safety', onclick: toggleSafety, title: 'Safety switch' });
  aiBtn = h('button', { class: 'fc-btn fc-ai', onclick: toggleAi, title: 'AI avoidance' });
  modeBtn = h('button', { class: 'fc-btn fc-mode', onclick: openModes, title: 'Flight mode' });
  const action = (id, extra = '') => { const a = ACTIONS[id];
    return h('button', { class: `fc-btn fc-${a.kind} ${extra}`, title: a.title, onclick: () => send(id) },
      h('span', { class: 'fc-ic', html: icon(a.ic) }), h('span', { class: 'fc-text' }, a.label)); };
  aiBtn.classList.add('fc-half'); modeBtn.classList.add('fc-half'); safetyBtn.classList.add('fc-wide');
  // Rows at the bottom of the menu (2026-10-30): AI + Mode, RTL + Land, Safety, Disarm;
  // 2026-11-12: Arm all + Disarm all (arming test: which drones connect and arm).
  const armBtn = (on) => h('button', { class: `fc-btn fc-half ${on ? 'fc-arm' : 'fc-disarm-all'}`,
    title: on ? 'Arm all: test that every drone connects and arms (props off / area clear)' : 'Disarm all drones on the ground',
    onclick: () => armAll(on) }, h('span', { class: 'fc-ic', html: icon(on ? 'bolt' : 'power') }), h('span', { class: 'fc-text' }, on ? 'Arm all' : 'Disarm all'));
  root = h('div', { class: 'fc-group' },
    h('div', { class: 'side-div', role: 'separator', 'aria-label': 'Flight controls' }),
    h('div', { class: 'fc-grid' }, aiBtn, modeBtn, action('RTL', 'fc-half'), action('LAND', 'fc-half'), safetyBtn,
      armBtn(true), armBtn(false), action('DISARM', 'fc-wide'),
      // KILL SWITCH (2026-12-06): always here — in the menu, and in the Operations Controls card in full window.
      h('button', { class: 'fc-btn fc-kill fc-wide', title: 'KILL SWITCH: stop the motors of the drones you choose, instantly, also in the air (asks twice)',
        onclick: () => openKillSwitch() }, h('span', { class: 'fc-ic' }, '☠'), h('span', { class: 'fc-text' }, 'KILL SWITCH'))));
  parent.append(root);
  update(store);
}

// What the drones themselves report (the runtime's switch), not what was last clicked.
function aiState(s) {
  const radio = (s.fleet || []).filter(d => String(d.endpoint || '').startsWith('mavlink://'));
  const on = radio.filter(d => d.data?.ros?.rescue?.data?.avoidance?.enabled === true).length;
  return { total: radio.length, on, state: !radio.length || on === 0 ? 'off' : on === radio.length ? 'on' : 'mixed' };
}

export function update(s) {
  if (!safetyBtn) return;
  updateModeButton();
  if (modeDialog) modeDialog.refresh();
  const ai = aiState(s);
  aiBtn.classList.toggle('is-on', ai.state === 'on'); aiBtn.classList.toggle('is-mixed', ai.state === 'mixed');
  if (ai.state === 'off') aiBtn.dataset.needs = 'ai'; else delete aiBtn.dataset.needs;      // switched on: always reachable
  aiBtn.title = ai.state === 'on' ? 'AI avoidance ON on every drone. Click to choose the drones.'
    : ai.state === 'mixed' ? `AI avoidance on ${ai.on} of ${ai.total} drones. Click to choose the drones.`
    : 'AI avoidance off: usual straight legs and stop rules. Click to choose the drones (default: payload drones).';
  fill(aiBtn, [h('span', { class: 'fc-ic', html: icon('ai') }),
    h('span', { class: 'fc-text' }, ai.state === 'on' ? 'AI: ON' : ai.state === 'mixed' ? `AI: ${ai.on}/${ai.total}` : 'AI: off')]);
  const safe = s.state?.safety_safe !== false;
  safetyBtn.classList.toggle('is-safe', safe); safetyBtn.classList.toggle('is-ready', !safe);
  safetyBtn.title = safe ? 'Safety switch SAFE: mission Start is blocked. Click to switch to READY.'
    : 'Safety switch READY: mission Start is allowed. Click to switch to SAFE.';
  fill(safetyBtn, [h('span', { class: 'fc-ic', html: icon(safe ? 'lock' : 'unlock') }),
    h('span', { class: 'fc-text' }, safe ? 'Safety: SAFE' : 'Safety: READY')]);
}

async function toggleSafety() {
  const safe = store.state?.safety_safe !== false;
  if (safe && !(await pick('Switch to READY?', 'Mission Start becomes possible from every GCS window. RTL, Land and Disarm work in both positions.', null, 'Switch to READY', 'primary'))) return;
  try { const r = await api('/api/safety', { safe: !safe }); store.state.safety_safe = r.safe; update(store);
    toast(r.safe ? 'Safety switch SAFE' : 'Safety switch READY', r.safe ? 'Mission Start is blocked.' : 'Mission Start is allowed.', r.safe ? 'ok' : 'warn'); }
  catch (e) { toast('Safety switch not changed', e.message, 'bad'); }
}

/** Drones whose assigned tree drops packages (the delivery drones of the current mission). */
export function payloadDrones() {
  return store.fleet.filter(d => /<DropAtTarget|<DropPayload|<ReleasePayload/.test(store.assigned.get(d.drone_id)?.xml || '')).map(d => d.drone_id);
}
const aiOn = d => d.data?.ros?.rescue?.data?.avoidance?.enabled === true;

/** AI avoidance ON for exactly these drones, OFF for every other radio drone (2026-11-01: the
 *  operator chooses; by default only the payload-dropping drones). Returns {drone_id: 'ok'|error}. */
export async function setAiDrones(ids) {
  const radio = store.fleet.filter(d => String(d.endpoint || '').startsWith('mavlink://')).map(d => d.drone_id);
  const on = radio.filter(id => ids.includes(id)), off = radio.filter(id => !ids.includes(id));
  const results = {};
  if (on.length) Object.assign(results, (await api('/api/avoidance', { enabled: true, drone_ids: on })).results || {});
  if (off.length) Object.assign(results, (await api('/api/avoidance', { enabled: false, drone_ids: off })).results || {});
  return results;
}

async function toggleAi() {
  const drones = store.fleet.filter(d => String(d.endpoint || '').startsWith('mavlink://'));
  if (!drones.length) return toast('No aircraft', 'Add aircraft on the Connect page first.', 'warn');
  const payload = payloadDrones();
  const anyOn = drones.some(aiOn);
  const boxes = drones.map(d => h('input', { type: 'checkbox', value: d.drone_id, checked: anyOn ? aiOn(d) : payload.includes(d.drone_id) }));
  const setAll = test => boxes.forEach(b => { b.checked = test(b.value); });
  const role = d => payload.includes(d.drone_id) ? 'payload drop' : store.assigned.get(d.drone_id) ? 'search / other' : 'no tree';
  const dialog = h('dialog', { class: 'glass-dialog ai-pick' },
    h('div', { class: 'card-head' }, h('div', { class: 'card-icon', html: icon('ai') }), h('h3', {}, 'AI avoidance — choose the drones')),
    h('p', { class: 'muted' }, 'A ticked drone flies its legs with the learned avoidance brain and the ORCA shield: near another drone it bends its path and rejoins its line. Default: only the payload-dropping drones of this mission. The separation stop, holds and return heights stay active. Takes effect from each drone\'s next leg.'),
    h('div', { class: 'row', style: { gap: '6px', flexWrap: 'wrap', margin: '6px 0' } },
      h('button', { class: 'btn sm primary', onclick: () => setAll(id => payload.includes(id)) }, 'Payload drones only'),
      h('button', { class: 'btn sm', onclick: () => setAll(() => true) }, 'All'),
      h('button', { class: 'btn sm', onclick: () => setAll(() => false) }, 'None')),
    h('div', { class: 'fc-pick' }, ...drones.map((d, i) => h('label', { class: 'check' }, boxes[i],
      h('span', {}, h('b', {}, d.label || d.drone_id), h('small', { class: 'faint' }, ` ${role(d)} · now ${aiOn(d) ? 'AI on' : 'off'}`))))),
    h('div', { class: 'row end', style: { marginTop: '16px' } },
      h('button', { class: 'btn', onclick: () => close() }, 'Cancel'),
      h('button', { class: 'btn primary', onclick: async () => {
        const ids = boxes.filter(b => b.checked).map(b => b.value); close();
        try {
          const r = await setAiDrones(ids);
          const failed = Object.entries(r).filter(([, v]) => v !== 'ok');
          toast(ids.length ? `AI avoidance ON: ${ids.map(id => store.drone(id)?.label || id).join(', ')}` : 'AI avoidance off on every drone',
            failed.length ? 'Not reached: ' + failed.map(([k, v]) => `${k} (${v})`).join(', ') : 'Each drone confirms in its status within a few seconds.',
            failed.length ? 'bad' : ids.length ? 'warn' : 'ok', 9000);
        } catch (e) { toast('AI avoidance not changed', e.message, 'bad'); }
      } }, 'Apply')));
  const close = () => { dialog.close(); dialog.remove(); };
  dialog.addEventListener('cancel', close);
  document.body.append(dialog); dialog.showModal();
}

async function send(action) {
  const a = ACTIONS[action];
  const drones = store.fleet.filter(d => String(d.endpoint || '').startsWith('mavlink://'));  // radio aircraft
  if (!drones.length) return toast('No aircraft', 'Add aircraft on the Connect page first.', 'warn');
  const chosen = await pick(a.title, a.text, drones, a.title, a.kind === 'danger' ? 'danger' : 'warn');
  if (!chosen || !chosen.length) return;
  try {
    await api('/api/emergency', { drone_ids: chosen, action, reason: 'menu button' });
    toast(`${a.title}: sent`, `${chosen.join(', ')} — acknowledgement shows in the drone cards and the log.`, 'warn');
  } catch (e) { toast(`${a.title} failed`, e.message, 'bad', 9000); }
}

// Confirm dialog; with `drones` it also asks which aircraft (all ticked by default) and resolves
// to the chosen drone IDs, otherwise to true/false.
function pick(title, text, drones, ok, kind) {
  return new Promise(resolve => {
    const boxes = (drones || []).map(d => h('input', { type: 'checkbox', checked: true, value: d.drone_id }));
    const list = drones ? h('div', { class: 'fc-pick' }, ...drones.map((d, i) =>
      h('label', { class: 'check' }, boxes[i], h('span', {}, h('b', {}, d.label || d.drone_id),
        h('small', { class: 'faint' }, ` system ${String(d.endpoint).slice('mavlink://'.length)}`))))) : null;
    const dialog = h('dialog', { class: 'glass-dialog' },
      h('div', { class: 'card-head' }, h('div', { class: 'card-icon', html: icon('warn') }), h('h3', {}, title)),
      h('p', { class: 'muted' }, text), list,
      h('div', { class: 'row end', style: { marginTop: '16px' } },
        h('button', { class: 'btn', onclick: () => done(null) }, 'Cancel'),
        h('button', { class: `btn ${kind}`, onclick: () => done(drones ? boxes.filter(b => b.checked).map(b => b.value) : true) }, ok)));
    const done = value => { dialog.close(); dialog.remove(); resolve(value); };
    dialog.addEventListener('cancel', () => done(null));
    document.body.append(dialog); dialog.showModal();
  });
}

// ---------- flight mode ----------
function updateModeButton() {
  const drones = radioDrones();
  const navs = [...new Set(drones.map(navOf).filter(Boolean))];
  // Half-width button: the mode name alone (icon says "mode"); the tooltip has the full text.
  const text = !drones.length ? 'Mode' : navs.length === 1 ? navs[0] : navs.length ? `${navs.length} modes` : 'Mode —';
  modeBtn.title = drones.length ? `Flight mode (PX4): ${navs.length ? navs.join(', ') : 'unknown'}. Click to change it.` : 'Flight mode: add aircraft on the Connect page first.';
  fill(modeBtn, [h('span', { class: 'fc-ic', html: icon('sitemap') }), h('span', { class: 'fc-text' }, text)]);
}

function requestState(d) {
  const r = (store.state?.mode_cmds || {})[systemOf(d)];
  if (!r || Date.now() / 1000 - r.t > 30) return null;
  const words = { sending: 'sending…', sent: 'sent to PX4…', accepted: 'accepted', refused: 'refused by PX4', 'no-answer': 'no answer' };
  return { text: `${r.mode} ${words[r.state] || r.state}`, kind: r.state === 'accepted' ? 'ok' : r.state === 'refused' || r.state === 'no-answer' ? 'bad' : 'warn' };
}

function openModes() {
  const drones = radioDrones();
  if (!drones.length) return toast('No aircraft', 'Add aircraft on the Connect page first.', 'warn');
  const boxes = drones.map(d => h('input', { type: 'checkbox', checked: true, value: d.drone_id, onchange: () => refresh() }));
  const rows = drones.map((d, i) => h('label', { class: 'check fm-drone' }, boxes[i],
    h('span', { class: 'fm-name' }, h('b', {}, d.label || d.drone_id), h('small', { class: 'faint' }, ` system ${systemOf(d)}`)),
    h('span', { class: 'fm-now' }), h('span', { class: 'fm-req' })));
  const buttons = MODES.map(m => h('button', { class: `fm-mode${m.emergency ? ' fm-emergency' : ''}`, title: m.hint, onclick: () => choose(m) },
    h('span', { class: 'fm-ic', html: icon(m.ic) }), h('b', {}, m.label), h('small', {}, m.hint)));
  const dialog = h('dialog', { class: 'glass-dialog fm-dialog' },
    h('div', { class: 'card-head' }, h('div', { class: 'card-icon', html: icon('sitemap') }), h('h3', {}, 'Flight mode')),
    h('p', { class: 'muted' }, 'Tick the aircraft, then pick a mode. The highlighted mode is what PX4 reports now.'),
    h('div', { class: 'fm-drones' }, ...rows),
    h('div', { class: 'fm-grid' }, ...buttons),
    h('div', { class: 'row end' }, h('button', { class: 'btn', onclick: () => close() }, 'Close')));
  const chosen = () => boxes.filter(b => b.checked).map(b => b.value);
  function refresh() {
    const live = radioDrones();
    drones.forEach((d, i) => {
      const now = live.find(x => x.drone_id === d.drone_id) || d, nav = navOf(now), req = requestState(now);
      fill(rows[i].querySelector('.fm-now'), [nav ? h('span', { class: 'badge' }, nav) : h('span', { class: 'faint' }, 'no FC data')]);
      fill(rows[i].querySelector('.fm-req'), [req ? h('span', { class: `badge ${req.kind}` }, req.text) : '']);
    });
    const picked = new Set(chosen()), navs = new Set(live.filter(d => picked.has(d.drone_id)).map(navOf).filter(Boolean));
    MODES.forEach((m, i) => buttons[i].classList.toggle('is-current', m.nav.some(n => navs.has(n))));
  }
  async function choose(m) {
    const ids = chosen();
    if (!ids.length) return toast('No aircraft ticked', 'Tick at least one aircraft.', 'warn');
    try {
      if (m.emergency) await api('/api/emergency', { drone_ids: ids, action: m.id, reason: 'flight mode panel' });
      else await api('/api/mode', { drone_ids: ids, mode: m.id });
      toast(`${m.label}: sent`, `${ids.join(', ')} — PX4's answer shows here and in the log.`, m.emergency ? 'warn' : 'ok');
    } catch (e) { toast(`${m.label} not sent`, e.message, 'bad', 9000); }
  }
  function close() { modeDialog = null; dialog.close(); dialog.remove(); }
  dialog.addEventListener('cancel', () => close());
  modeDialog = { refresh };
  document.body.append(dialog); dialog.showModal(); refresh();
}

// ---------- Arm all / Disarm all (2026-11-12) ----------
// The same arming path a mission takes (AERIXIS core: Offboard, then Arm). After the command the
// GCS watches each drone's own armed flag for a few seconds; any drone that did not follow is
// shown in a pop-up with the reason in plain words (refused, no answer, not on the radio, PX4's
// own message), with a button to the Diagnosis page.
const armedOf = d => rescueOf(d)?.vehicle?.armed === true || linksOf(d).fc?.status?.arming === 'armed';
const sleep = ms => new Promise(r => setTimeout(r, ms));

export async function armAll(on, ids = null, { confirmed = false } = {}) {
  const drones = (store.fleet || []).filter(d => !ids || ids.includes(d.drone_id));
  if (!drones.length) return toast('No aircraft', 'Add aircraft on the Connect page first.', 'warn');
  const flying = drones.filter(d => d.data?.active).map(d => d.label || d.drone_id);
  if (on && flying.length) return toast('Not while a mission runs', `${flying.join(', ')} ${flying.length > 1 ? 'are' : 'is'} flying a mission.`, 'bad', 9000);
  const ok = confirmed || await pick(on ? 'Arm all drones?' : 'Disarm all drones?', on
    ? 'Arming test: every drone switches to Offboard and arms its motors, exactly as at the start of a mission. Take the propellers off or keep everyone clear. PX4 disarms by itself after a few seconds without take-off; Disarm all stops them at once.'
    : 'Every drone on the ground disarms its motors. A flying drone refuses (land it first).', null, on ? 'Arm all' : 'Disarm all', on ? 'danger' : 'primary');
  if (!ok) return;
  let r;
  try { r = await api('/api/arm', { drone_ids: drones.map(d => d.drone_id), arm: on }); }
  catch (e) { return toast(on ? 'Arm all failed' : 'Disarm all failed', e.message, 'bad', 9000); }
  toast(on ? 'Arming…' : 'Disarming…', `${Object.keys(r.drones || {}).length} drone(s); checking each one.`, on ? 'warn' : 'ok');
  // Watch up to 20 s (the drone answers after its Offboard + Arm calls, ~10 s in SITL): armed flag
  // from the drone itself, the command answer from the GCS server.
  const t0 = Date.now(), want = on;
  const verdict = () => drones.map(d => {
    const live = store.drone(d.drone_id) || d, sid = (r.drones || {})[d.drone_id];
    // Only this request's entry (the poll may still carry the previous Arm all for a moment).
    const entry = sid != null ? (store.state?.arm_cmds || {})[String(sid)] : null, cmd = entry && entry.t >= (r.t || 0) - 0.01 ? entry : null;
    const done = armedOf(live) === want;
    return { d: live, done, cmd, skipped: (r.skipped || []).includes(d.drone_id) };
  });
  let rows = verdict();
  while (Date.now() - t0 < 20000 && (Date.now() - t0 < 1500 || rows.some(x => !x.done && !x.skipped && (!x.cmd || ['sending', 'accepted'].includes(x.cmd.state))))) {
    await sleep(500); rows = verdict();
  }
  const failed = rows.filter(x => !x.done);
  if (!failed.length) { toast(on ? 'All drones armed ✓' : 'All drones disarmed ✓', rows.map(x => x.d.label || x.d.drone_id).join(', '), 'ok', 7000); return { ok: true, failed: [] }; }
  notArmedDialog(on, failed, rows.length);
  return { ok: false, failed: failed.map(x => `${x.d.label || x.d.drone_id}: ${whyNot(on, x)[0]}`) };
}

/** Plain-language reason a drone did not arm / disarm. */
function whyNot(on, x) {
  const d = x.d, fc = linksOf(d).fc || {}, now = Date.now() / 1000;
  const px4 = (fc.messages || []).filter(m => now - m.time < 30).slice(-2).map(m => m.text);
  const out = [];
  // The drone's own answer first (most specific), then the link.
  if (x.skipped) out.push('Not on the telemetry radio, so the GCS cannot send it the command.');
  else if ((!x.cmd || x.cmd.state === 'no-answer') && !isFresh(d)) out.push('No status from this drone (link down or onboard computer off).');
  else if (!x.cmd || x.cmd.state === 'no-answer' || x.cmd.state === 'sending') out.push('No answer to the command: radio link weak, or the AERIXIS core is not running on the drone.');
  else if (x.cmd.state === 'refused') out.push(on ? `The drone refused to arm (${x.cmd.reason || 'refused'}).` : `The drone refused to disarm (${x.cmd.reason || 'refused'}) - it is probably still in the air: land it first.`);
  else if (x.cmd.state === 'accepted') out.push(on ? 'The command was accepted but PX4 did not arm (a pre-arm check failed).' : 'The command was accepted but the drone still reports armed.');
  if (on) {
    if (fc.status && !fc.status.preflight_ok) out.push('PX4 pre-flight checks are failing.');
    for (const sname of fc.sensors || []) out.push(`${sname} sensor unhealthy.`);
    for (const f of fc.faults || []) out.push(f);
    const v = rescueOf(d)?.vehicle || {};
    if (v.connected === false) out.push('The flight controller is not connected to the onboard computer.');
    if (v.battery != null && v.battery < .25) out.push(`Battery low (${Math.round(v.battery * 100)} %).`);
  }
  for (const t of px4) out.push(`PX4 says: "${t}"`);
  // The drone's own error lines of the last 40 s (ROS log forwarded over the radio), e.g. the
  // flight-controller bridge refusing Offboard (SITL 2026-11-12).
  const own = notes.list.filter(n => Date.now() - n.t < 40000 && n.text && (n.title + n.text).includes(d.drone_id + '.')).slice(0, 2);
  for (const n of own) {
    if (/leave Offboard/i.test(n.text)) out.unshift('The flight controller is still held in Offboard from the last flight. Switch it to Position or Hold (Mode button, or the RC switch), then arm again.');
    out.push(`Drone says: "${n.text.replace(/^\S+: /, '')}"`);
  }
  return out.length ? out : ['No reason reported. Open Diagnosis for the full check.'];
}

function notArmedDialog(on, failed, total) {
  const dialog = h('dialog', { class: 'glass-dialog arm-report' },
    h('div', { class: 'card-head' }, h('div', { class: 'card-icon', html: icon('warn') }),
      h('h3', {}, on ? `${failed.length} of ${total} drone${total > 1 ? 's' : ''} did not arm` : `${failed.length} of ${total} drone${total > 1 ? 's' : ''} did not disarm`)),
    h('div', { class: 'arm-list' }, ...failed.map(x => h('div', { class: 'arm-item' },
      h('b', {}, x.d.label || x.d.drone_id), h('small', { class: 'faint' }, ` ${x.d.drone_id}`),
      h('ul', {}, ...whyNot(on, x).map(t => h('li', {}, t)))))),
    h('div', { class: 'row end', style: { marginTop: '16px' } },
      h('button', { class: 'btn', onclick: () => { close(); location.hash = '#diagnosis'; } }, h('span', { html: icon('shield') }), 'Open Diagnosis'),
      h('button', { class: 'btn primary', onclick: () => close() }, 'OK')));
  const close = () => { dialog.close(); dialog.remove(); };
  dialog.addEventListener('cancel', close);
  document.body.append(dialog); dialog.showModal();
}
