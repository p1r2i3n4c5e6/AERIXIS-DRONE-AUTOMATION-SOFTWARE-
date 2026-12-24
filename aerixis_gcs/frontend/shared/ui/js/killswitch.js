// KILL SWITCH (2026-12-06, user): stop the motors of the chosen drones instantly, in the air too. For a drone that is
// out of control when RTL / Land no longer work. The drone FALLS and crashes; that is the point.
//   step 1  choose the drones: big drone buttons (colour, flying / landed, height), or "All drones";
//   step 2  critical warning naming every chosen drone; press and HOLD the red button for 2 s to kill.
// Path: GCS -> telemetry radio -> each drone's gateway -> FC guardian -> PX4 force disarm (param2 21196),
// re-sent until PX4 reports disarmed. It does not depend on the AERIXIS core. If the onboard computer or the radio
// is dead, only the RC transmitter's kill switch (PX4 RC kill switch) can stop the motors.
import { h, api, store, toast, isFresh, rescueOf } from './core.js';
import { DRONE_COLORS } from './mapview.js';

const HOLD_MS = 2000;

function droneInfo(d) {
  const r = rescueOf(d) || {}, v = r.vehicle || {};
  const alt = Array.isArray(v.position) ? v.position[2] : null;
  const flying = v.armed === true && alt != null && alt > 0.5;
  return { flying, armed: v.armed === true, alt };
}

export function openKillSwitch(preselect = []) {
  if (document.querySelector('.ks-back')) return;
  const drones = store.fleet.filter(d => String(d.endpoint || '').startsWith('mavlink://') || d.system_id != null);
  if (!drones.length) return toast('No aircraft', 'Add aircraft on the Connect page first.', 'warn');
  const chosen = new Set(preselect.filter(id => drones.some(d => d.drone_id === id)));
  let holdTimer = null, holdStart = 0, raf = 0;

  const close = () => { cancelAnimationFrame(raf); clearTimeout(holdTimer); back.remove(); document.removeEventListener('keydown', onKey, true); };
  const onKey = e => { if (e.key === 'Escape') { e.stopPropagation(); close(); } };
  document.addEventListener('keydown', onKey, true);

  const box = h('div', { class: 'ks-box', role: 'dialog', 'aria-modal': 'true', 'aria-label': 'Kill switch' });
  const back = h('div', { class: 'ks-back', onclick: e => { if (e.target === back) close(); } }, box);
  document.body.append(back);

  const tiles = () => drones.map((d, i) => {
    const x = droneInfo(d), on = chosen.has(d.drone_id);
    return h('button', { class: `ks-drone ${on ? 'on' : ''} ${isFresh(d) ? '' : 'stale'}`, style: { '--dc': DRONE_COLORS[i % DRONE_COLORS.length] },
      'aria-pressed': on ? 'true' : 'false',
      onclick: () => { on ? chosen.delete(d.drone_id) : chosen.add(d.drone_id); step1(); } },
      h('span', { class: 'ks-dot' }), h('b', {}, d.label),
      h('small', {}, !isFresh(d) ? 'no status' : x.flying ? `FLYING · ${x.alt.toFixed(1)} m` : x.armed ? 'armed on ground' : 'landed'),
      h('span', { class: 'ks-mark' }, on ? 'SELECTED' : 'tap to select'));
  });

  function step1() {
    box.replaceChildren(
      h('div', { class: 'ks-head' }, h('span', { class: 'ks-skull' }, '☠'), h('b', {}, 'KILL SWITCH'), h('span', { style: { flex: 1 } }),
        h('button', { class: 'ks-x', title: 'Close (Esc)', onclick: close }, '×')),
      h('p', { class: 'ks-lead' }, 'Which drone do you want to kill? Its motors stop at once, also in the air.'),
      h('div', { class: 'ks-grid' }, ...tiles()),
      h('div', { class: 'ks-row' },
        h('button', { class: 'ks-btn', onclick: () => { const all = chosen.size === drones.length; chosen.clear(); if (!all) drones.forEach(d => chosen.add(d.drone_id)); step1(); } },
          chosen.size === drones.length ? 'Clear selection' : 'All drones'),
        h('span', { style: { flex: 1 } }),
        h('button', { class: 'ks-btn', onclick: close }, 'Cancel'),
        h('button', { class: 'ks-btn danger', disabled: !chosen.size, onclick: step2 }, chosen.size ? `Continue — ${chosen.size} drone${chosen.size === 1 ? '' : 's'}` : 'Choose a drone')));
  }

  function step2() {
    const list = drones.filter(d => chosen.has(d.drone_id));
    const flying = list.filter(d => droneInfo(d).flying);
    const fill = h('i', { class: 'ks-fill' });
    const label = h('span', {}, 'PRESS AND HOLD TO KILL');
    const fire = async () => {
      close();
      try {
        await api('/api/emergency', { drone_ids: list.map(d => d.drone_id), action: 'KILL', reason: 'operator kill switch', confirm: 'KILL' });
        toast(`KILL sent: ${list.map(d => d.label).join(', ')}`, 'Motors are being stopped. Watch each drone report disarmed.', 'bad', 12000);
      } catch (e) { toast('KILL not sent', `${e.message} — use the RC transmitter kill switch.`, 'bad', 15000); }
    };
    const stopHold = () => { clearTimeout(holdTimer); cancelAnimationFrame(raf); holdTimer = null; fill.style.width = '0%'; label.textContent = 'PRESS AND HOLD TO KILL'; };
    const startHold = e => {
      e.preventDefault(); holdStart = performance.now(); label.textContent = 'HOLD…';
      const anim = () => { fill.style.width = `${Math.min(100, (performance.now() - holdStart) / HOLD_MS * 100)}%`; raf = requestAnimationFrame(anim); };
      anim(); holdTimer = setTimeout(fire, HOLD_MS);
    };
    const hold = h('button', { class: 'ks-hold', onpointerdown: startHold, onpointerup: stopHold, onpointerleave: stopHold, onpointercancel: stopHold,
      onkeydown: e => { if ((e.key === ' ' || e.key === 'Enter') && !holdTimer) startHold(e); }, onkeyup: stopHold }, fill, label);
    box.replaceChildren(
      h('div', { class: 'ks-head crit' }, h('span', { class: 'ks-skull' }, '⚠'), h('b', {}, 'CRITICAL WARNING'), h('span', { style: { flex: 1 } }),
        h('button', { class: 'ks-x', title: 'Close (Esc)', onclick: close }, '×')),
      h('div', { class: 'ks-warn' },
        h('p', {}, h('b', {}, `The motors of ${list.map(d => d.label).join(', ')} stop INSTANTLY.`)),
        flying.length ? h('p', {}, h('b', {}, `${flying.map(d => d.label).join(', ')} ${flying.length === 1 ? 'is' : 'are'} FLYING and will FALL and CRASH.`)) : null,
        h('p', {}, 'Use this only when a drone is out of control and RTL / Land do not work. It cannot be undone. Make sure nobody is under the drone.')),
      h('div', { class: 'ks-chips' }, ...list.map(d => h('span', { class: 'ks-chip' }, d.label))),
      hold,
      h('div', { class: 'ks-row' }, h('button', { class: 'ks-btn', onclick: step1 }, '‹ Back'), h('span', { style: { flex: 1 } }),
        h('button', { class: 'ks-btn', onclick: close }, 'Cancel')));
    setTimeout(() => hold.focus(), 50);
  }
  step1();
}
