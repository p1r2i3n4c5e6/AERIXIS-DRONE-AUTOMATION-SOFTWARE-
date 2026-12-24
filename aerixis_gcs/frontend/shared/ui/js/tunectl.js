// Live speed / altitude sliders for the Operations page (2026-12-06, user request):
//   * fleet strip on the map's left edge (every drone at once) and the same pair in a drone's detail panel;
//   * vertical sliders, top = higher / faster, the bar filled dark -> bright up to the value; the value is sent
//     LIVE while dragging (2026-12-06, user): at most one request per drone set in flight, and when it returns the
//     newest value is sent next (latest wins, nothing queued up behind a slow radio), plus once on release;
//   * each drone acknowledges the request over its signed link (the GCS sends it again up to 3 times) and then
//     reports what its runtime actually flies (tuning_applied); the slider shows ✓ only when that matches.
// Onboard: the mission manager latches the value, the runtime changes the leg in flight (GoTo modify / AI
// avoidance legs) and the route check accepts only that altitude. Search legs only: deliveries, drops, take-off,
// landing and return keep their own heights and speeds.
import { h, api, store, toast } from './core.js';

export const SPEED = { min: 1, max: 8, step: 0.5, unit: 'm/s' };
export const ALT = { min: 5, max: 50, step: 0.5, unit: 'm' };
const AI_NEAR_MPS = 3, AI_CLEAR_MPS = 5;   // AI legs: plan speed (<= 5) while clear, <= 3 m/s near another drone
const APPLY_WAIT_S = 12;        // after this, a value the drone does not report back is shown as not applied

/** The plan's search altitude and speed for a drone (its staged bundle / tree), or nulls. */
export function planned(id) {
  const a = store.assigned?.get?.(id);
  const altitude = a?.bundle?.coverage?.altitude_m ?? store.plan?.bundles?.find?.(b => b.drone_id === id)?.coverage?.altitude_m ?? null;
  const m = /<SurveyWaypoint[^>]*\sspeed="([\d.]+)"/.exec(a?.xml || '');
  return { altitude: Number.isFinite(+altitude) ? +altitude : null, speed: m ? +m[1] : null };
}

/** What a drone was asked (manager record) and what its runtime flies now. */
export function tuningOf(d) {
  const data = d?.data || {}, want = data.tuning || {}, got = data.tuning_applied || {};
  const same = (a, b) => (a == null && b == null) || (a != null && b != null && Math.abs(a - b) < 0.01);
  const known = got.seq != null;
  return { speed: want.speed_mps ?? null, altitude: want.altitude_m ?? null, seq: want.seq ?? null,
    applied: known && got.seq === want.seq && same(got.speed_mps, want.speed_mps) && same(got.altitude_m, want.altitude_m),
    appliedSpeed: got.speed_mps ?? null, appliedAltitude: got.altitude_m ?? null, known };
}

const aiOn = d => d?.data?.ros?.rescue?.data?.avoidance?.enabled === true;

/** Send speed and/or altitude (null = as planned) to these drones; resolves to {drone_id: ok|error}. */
export async function sendTuning(ids, values) {
  const r = await api('/api/tuning', { drone_ids: ids, ...values });
  const bad = Object.entries(r.results || {}).filter(([, v]) => v && v.error);
  if (bad.length) toast('Not every drone took the change', bad.map(([k, v]) => `${k}: ${v.error}`).join(' · '), 'bad', 9000);
  return r.results || {};
}

/**
 * One slider pair. opts: { title, ids() -> drone ids, compact }.
 * Returns { el, update() } — update() refreshes values/state in place (never re-creates the inputs).
 */
export function tunePair(opts) {
  const state = { sentAt: 0, dragging: { speed: false, altitude: false } };
  const make = (kind, spec, color) => {
    const value = h('b', { class: 'tn-val' }, '—');
    const note = h('small', { class: 'tn-note' }, '');
    const input = h('input', { type: 'range', min: spec.min, max: spec.max, step: spec.step, class: 'tn-range', 'aria-label': kind });
    input.style.setProperty('--tc', color);
    const show = () => {
      value.textContent = `${(+input.value).toFixed(1)}`;
      input.style.setProperty('--pct', `${(100 * (input.value - spec.min) / (spec.max - spec.min)).toFixed(1)}%`);
    };
    // Live sending: one request in flight; the newest value goes next when it returns.
    const live = { busy: false, sent: null, failed: false };
    const pump = async () => {
      if (live.busy) return;
      const v = +input.value, ids = opts.ids();
      if (!ids.length || v === live.sent) return;
      live.busy = true; live.sent = v; state.sentAt = Date.now();
      note.textContent = 'sending…'; note.className = 'tn-note info';
      try { await sendTuning(ids, { [kind === 'speed' ? 'speed_mps' : 'altitude_m']: v }); live.failed = false; }
      catch (e) { if (!live.failed) toast(`${kind === 'speed' ? 'Speed' : 'Altitude'} not changed`, e.message, 'bad'); live.failed = true; live.sent = null; }
      live.busy = false;
      if (+input.value !== live.sent && !live.failed) pump(); else pair.update();
    };
    input.addEventListener('pointerdown', () => { state.dragging[kind] = true; live.sent = null; });
    input.addEventListener('input', () => { state.dragging[kind] = true; show(); pump(); });
    input.addEventListener('change', () => { state.dragging[kind] = false; live.failed = false; pump(); });
    const col = h('div', { class: `tn-col tn-${kind}` },
      h('span', { class: 'tn-label' }, kind === 'speed' ? 'SPD' : 'ALT'), value, h('small', { class: 'tn-unit' }, spec.unit),
      h('div', { class: 'tn-track' }, input), note);
    return { col, input, value, note, show };
  };
  const alt = make('altitude', ALT, '#22d3ee'), spd = make('speed', SPEED, '#60a5fa');
  const reset = h('button', { class: 'tn-reset', title: 'Back to the planned speed and altitude', onclick: async () => {
    const ids = opts.ids(); if (!ids.length) return;
    state.sentAt = Date.now();
    try { await sendTuning(ids, { speed_mps: null, altitude_m: null }); toast('Speed and altitude: as planned', '', 'ok'); }
    catch (e) { toast('Not reset', e.message, 'bad'); }
    pair.update();
  } }, 'PLAN');
  const warn = h('div', { class: 'tn-warn' });
  const el = h('div', { class: `tn ${opts.compact ? 'compact' : ''} ${opts.horizontal ? 'horizontal' : ''}` },
    opts.title ? h('div', { class: 'tn-title' }, opts.title) : null,
    h('div', { class: 'tn-cols' }, alt.col, spd.col), reset, warn);

  const pair = {
    el,
    update() {
      const drones = opts.ids().map(id => store.drone(id)).filter(Boolean);
      if (!drones.length) { el.classList.add('off'); return; }
      el.classList.remove('off');
      const t = drones.map(tuningOf), first = drones[0];
      const plan = planned(first.drone_id), live = first.data?.ros?.rescue?.data?.vehicle || {};
      const pick = (key, planKey, liveValue) => {
        const vals = t.map(x => x[key]).filter(v => v != null);
        return vals.length ? vals[0] : plan[planKey] ?? liveValue;
      };
      const altValue = pick('altitude', 'altitude', live.position?.[2]), spdValue = pick('speed', 'speed', null);
      const mixed = key => new Set(t.map(x => x[key] == null ? 'plan' : x[key].toFixed(1))).size > 1;
      for (const [s, v, key, spec] of [[alt, altValue, 'altitude', ALT], [spd, spdValue, 'speed', SPEED]]) {
        if (!state.dragging[key] && document.activeElement !== s.input && v != null) { s.input.value = Math.max(spec.min, Math.min(spec.max, v)); s.show(); }
        const asked = t.filter(x => x[key] != null).length;
        const ok = t.filter(x => x.applied).length;
        if (state.dragging[key]) continue;
        if (!asked) { s.note.textContent = mixed(key) ? 'mixed' : 'plan'; s.note.className = 'tn-note faint'; }
        else if (ok === t.length) { s.note.textContent = t.length > 1 ? `✓ ${ok}/${t.length}` : '✓ set'; s.note.className = 'tn-note ok'; }
        else if (Date.now() - state.sentAt < APPLY_WAIT_S * 1000) { s.note.textContent = `… ${ok}/${t.length}`; s.note.className = 'tn-note info'; }
        else { s.note.textContent = `${ok}/${t.length} set`; s.note.className = 'tn-note bad'; }
        if (asked && mixed(key) && !state.dragging[key]) s.note.textContent += ' · mixed';
      }
      const notes = [];
      if (spdValue != null && spdValue > AI_NEAR_MPS && drones.some(aiOn))
        notes.push(`AI avoidance on: ${Math.min(spdValue, AI_CLEAR_MPS).toFixed(1)} m/s while clear, ≤ ${AI_NEAR_MPS} m/s near another drone`);
      if (plan.altitude != null && altValue != null && altValue < plan.altitude - 0.05) notes.push(`Below the planned ${plan.altitude} m: the camera strip narrows, lanes may leave gaps`);
      warn.textContent = notes.join(' · ');
      warn.style.display = notes.length ? '' : 'none';
    },
  };
  return pair;
}
