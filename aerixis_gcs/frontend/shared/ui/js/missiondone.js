// Mission completion pop-ups (2026-11-07, operator request): a pop-up when each drone completes its
// part of the mission successfully, and one when the whole mission is over: "Mission completed
// successfully" when every drone succeeded, otherwise how many completed and which did not.
// Source: the GCS mission archive (/api/archive, the same record Operations → Mission time and
// Logs use), polled every 3 s from any page. Results already present when the page opens are not
// announced again; announced runs are remembered for this browser session.
import { h, api, icon, toast } from './core.js';

const POLL_MS = 3000;
const ANNOUNCED = 'aerixis.missionDone';
let announced;
try { announced = new Set(JSON.parse(sessionStorage.getItem(ANNOUNCED) || '[]')); } catch { announced = new Set(); }
let primed = false;
let finalOpen = null;
const droneCards = [];

function remember(key) {
  announced.add(key);
  try { sessionStorage.setItem(ANNOUNCED, JSON.stringify([...announced].slice(-400))); } catch { /* private window */ }
}

const ok = r => r === 'SUCCESS';
// Cooperative phase 2 (2026-12-04): the drone flew home normally but a delivery failed (the onboard
// tree runner adds "delivery not done: <person> <step: reason>" to the result).
const undelivered = d => /delivery not done/.test(d.detail || '');
const ended = r => ['SUCCESS', 'FAILURE', 'ERROR', 'CANCELLED', 'INTERRUPTED'].includes(r);
const runKey = run => `${run.mode}:${run.mission}:${Math.round(run.started_at || 0)}`;

/** Small pop-up at the top of the screen for one drone; stacks, closes after 12 s or on OK. */
function droneDone(run, d) {
  const close = () => { card.classList.add('leaving'); setTimeout(() => card.remove(), 220); clearTimeout(timer); };
  const card = h('div', { class: 'md-drone', role: 'status' },
    h('span', { class: 'md-icon ok', html: icon('check') }),
    h('div', { class: 'md-text' },
      h('b', {}, `${d.label} completed its mission`),
      h('span', {}, [`Mission ${run.mission}`, d.duration ? `flight ${d.duration}` : null,
        d.geotags ? `${d.geotags} geotag${d.geotags === 1 ? '' : 's'}` : null,
        d.packages_delivered ? `${d.packages_delivered} delivered` : null].filter(Boolean).join(', '))),
    h('button', { class: 'btn small', onclick: close }, 'OK'));
  let host = document.querySelector('.md-stack');
  if (!host) { host = h('div', { class: 'md-stack' }); document.body.append(host); }
  host.append(card);
  const timer = setTimeout(close, 12000);
  droneCards.push(card);
}

/** Modal summary when every drone of the run has ended. */
function missionDone(run) {
  if (finalOpen) finalOpen.close();
  const drones = run.drones || [];
  const good = drones.filter(d => ok(d.result) && !undelivered(d));
  const all = drones.length > 0 && good.length === drones.length;
  const tags = run.geotags ?? drones.reduce((n, d) => n + (d.geotags || 0), 0);
  const packages = run.packages_delivered ?? drones.reduce((n, d) => n + (d.packages_delivered || 0), 0);
  const time = run.mission_time || run.elapsed || '';
  const dialog = h('dialog', { class: `md-dialog ${all ? 'ok' : 'warn'}`, 'aria-labelledby': 'md-title' },
    h('div', { class: 'md-head' },
      h('span', { class: `md-icon ${all ? 'ok' : 'warn'}`, html: icon(all ? 'check' : 'warn') }),
      h('div', {},
        h('h2', { id: 'md-title' }, all ? 'Mission completed successfully' : 'Mission finished'),
        h('p', {}, all
          ? `All ${drones.length} drone${drones.length === 1 ? '' : 's'} completed Mission ${run.mission}.`
          : `${good.length} of ${drones.length} drones completed Mission ${run.mission}.`))),
    h('dl', { class: 'md-figures' },
      h('div', {}, h('dt', {}, 'Mission time'), h('dd', {}, time || '—')),
      h('div', {}, h('dt', {}, 'Geotags'), h('dd', {}, String(tags))),
      h('div', {}, h('dt', {}, 'Packages delivered'), h('dd', {}, String(packages))),
      h('div', {}, h('dt', {}, 'Mode'), h('dd', {}, run.mode || '—'))),
    h('table', { class: 'md-table' },
      h('thead', {}, h('tr', {}, h('th', {}, 'Drone'), h('th', {}, 'Result'), h('th', { class: 'num' }, 'Flight'), h('th', { class: 'num' }, 'Geotags'))),
      h('tbody', {}, ...drones.map(d => h('tr', {},
        h('td', {}, d.label || d.drone_id || '—'),
        h('td', {}, ok(d.result) && undelivered(d)
          ? h('span', { class: 'badge warn', title: d.detail }, 'Delivery not done')
          : h('span', { class: `badge ${ok(d.result) ? 'ok' : 'bad'}` }, ok(d.result) ? 'Completed' : (d.result || 'Not finished').toLowerCase())),
        h('td', { class: 'num' }, d.duration || '—'),
        h('td', { class: 'num' }, String(d.geotags ?? '—')))))),
    h('div', { class: 'md-actions' },
      h('button', { class: 'btn', onclick: () => { close(); location.hash = '#logs'; } }, 'Open mission logs'),
      h('button', { class: 'btn primary', onclick: () => close(), autofocus: true }, 'Done')));
  const close = () => { dialog.close(); dialog.remove(); finalOpen = null; };
  dialog.addEventListener('cancel', e => { e.preventDefault(); close(); });
  document.body.append(dialog);
  dialog.showModal();
  finalOpen = { close };
  toast(all ? 'Mission completed successfully' : 'Mission finished', `Mission ${run.mission}: ${good.length}/${drones.length} drones completed`, all ? 'ok' : 'warn', 8000);
}

async function poll() {
  try {
    const archive = await api('/api/archive');
    const cur = archive.current, last = archive.history?.[0];
    if (!primed) {
      // Opening the GCS: everything already finished is old news.
      if (cur?.running) for (const d of cur.drones || []) if (ended(d.result)) remember(`${runKey(cur)}:${d.drone_id || d.label}`);
      if (last) remember(`final:${last.mode}:${last.mission}`);
      if (cur?.running && (cur.drones || []).length && cur.drones.every(d => ended(d.result))) remember(`final:${cur.mode}:${cur.mission}`);
      primed = true;
      return;
    }
    if (cur?.running) {
      for (const d of cur.drones || []) {
        const key = `${runKey(cur)}:${d.drone_id || d.label}`;
        if (ok(d.result) && !announced.has(key)) { remember(key); droneDone(cur, d); }
        else if (ended(d.result) && !announced.has(key)) remember(key);   // failures: the existing alert toast
      }
      const drones = cur.drones || [];
      const finalKey = `final:${cur.mode}:${cur.mission}`;
      if (drones.length && drones.every(d => ended(d.result)) && !announced.has(finalKey)) { remember(finalKey); missionDone(cur); }
    }
    if (last) {
      // A run that closed between two polls (or a drone list completed only at closing).
      const finalKey = `final:${last.mode}:${last.mission}`;
      if (!announced.has(finalKey) && (last.drones || []).length) { remember(finalKey); missionDone(last); }
    }
  } catch { /* GCS server restarting: the splash/alerts already say so */ }
}

export function startMissionDone() {
  poll();
  setInterval(poll, POLL_MS);
}

// Test hook: window.__missionDone.preview() shows both pop-ups with sample data.
window.__missionDone = {
  preview() {
    const run = { mission: 12, mode: 'Simulation', elapsed: '6 min 41 s', started_at: Date.now() / 1000,
      drones: [{ drone_id: 'drone0', label: 'res1', result: 'SUCCESS', duration: '6 min 2 s', geotags: 2, packages_delivered: 1 },
        { drone_id: 'drone1', label: 'res2', result: 'SUCCESS', duration: '6 min 41 s', geotags: 1, packages_delivered: 0 }] };
    run.drones.forEach(d => droneDone(run, d));
    setTimeout(() => missionDone(run), 600);
  },
};
