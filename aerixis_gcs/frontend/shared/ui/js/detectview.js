// Live detection view (2026-12-13): every drone's onboard detection video - the Pi tracker's preview with the
// person boxes, http://<drone computer>:8080/stream.mjpg - in one window, the space split between the drones
// (1 = full, 2 = side by side, 3-4 = 2 x 2, ...). Opening it closes the raw RTSP camera window, so the radio link
// carries one video per drone, not two. Closing it drops every stream: a drone encodes preview video only while
// someone watches. The raw camera window stays available from this view's header ("Raw camera").
// Drones are found like Onboard calibration does it (GCS server: /api/onboard/discover).
import { h, icon, api, store, toast } from './core.js';
import { cameraUrl, cameraOpen } from './camerawin.js';

const COLOR = '#2f7de1';
const STREAM_PORT = 8080;          // hybrid_tracker --stream (onboard_web.py CAMERA_STREAM_PORT)
const RETRY_MS = 3000;
let view = null, grid = null, status = null, empty = null, open = false, generation = 0;
let tiles = [];

export const streamUrl = ip => `http://${ip}:${STREAM_PORT}/stream.mjpg`;

/** Columns x rows for n tiles: as square as possible, wider than tall. */
export function layoutFor(n) {
  const cols = Math.max(1, Math.ceil(Math.sqrt(n)));
  return { cols, rows: Math.max(1, Math.ceil(n / cols)) };
}

export async function discover(fresh) {
  try {
    const r = await fetch('/api/onboard/discover' + (fresh ? '?fresh=1' : ''), { cache: 'no-store' });
    return (await r.json()).panels || [];
  } catch { return []; }
}

function setStatus(kind, text) {
  status.className = 'oc-status ' + kind;
  status.replaceChildren(h('span', { class: 'dot ' + (kind === 'ok' ? 'ok' : kind === 'bad' ? 'bad' : 'warn') }), text);
}

export function labelOf(panel) {
  const known = (store.fleet || []).find(d => d.drone_id === panel.drone_id);
  return (known && (known.label || known.drone_id)) || panel.drone_id || panel.hostname || panel.address;
}

/** One drone's video tile. alive(): false once its view is closed (no reconnect after that). Shared with the
 *  Operations page's small video box (detectpip.js). */
export function makeTile(panel, alive = () => open) {
  const img = h('img', { class: 'dv-img', alt: `${labelOf(panel)} detection video`, decoding: 'async' });
  const state = h('span', { class: 'dv-state' }, 'Connecting…');
  const tile = h('figure', { class: 'dv-tile' }, img,
    h('figcaption', { class: 'dv-cap' }, h('b', {}, labelOf(panel)), h('span', { class: 'mono' }, panel.address), state));
  let retry = null, frames = 0;
  const start = () => {
    if (!alive() || tile.stopped) return;
    state.textContent = 'Connecting…';
    // The drone's stream server answers the exact path only (no query string): clear, then reconnect.
    img.src = 'data:,';
    requestAnimationFrame(() => { if (alive() && !tile.stopped) img.src = streamUrl(panel.address); });
  };
  const placeholder = () => img.src.startsWith('data:');
  img.onload = () => {                                          // first frame of the stream
    if (placeholder()) return;
    frames += 1;
    tile.classList.remove('bad');
    state.textContent = 'Live';
  };
  img.onerror = () => {
    if (placeholder()) return;                                  // the blank set before a reconnect
    tile.classList.add('bad');
    state.textContent = 'No video · retrying';
    clearTimeout(retry);
    retry = setTimeout(start, RETRY_MS);
  };
  tile.stop = () => {                                           // closes the HTTP stream: the drone stops encoding
    tile.stopped = true;
    clearTimeout(retry);
    img.onload = img.onerror = null;
    img.removeAttribute('src');
    img.src = 'data:,';
  };
  start();
  return tile;
}

function stopAll() {
  tiles.forEach(t => t.stop());
  tiles = [];
  grid.replaceChildren();
}

async function load(fresh = false) {
  const id = ++generation;
  setStatus('warn', 'Looking for the drones on this network…');
  const panels = await discover(fresh);
  if (id !== generation || !open) return;
  stopAll();
  if (!panels.length) {
    empty.hidden = false; grid.hidden = true;
    setStatus('bad', 'No drone computer found');
    return;
  }
  empty.hidden = true; grid.hidden = false;
  const sorted = sortPanels(panels);
  const { cols, rows } = layoutFor(sorted.length);
  grid.style.gridTemplateColumns = `repeat(${cols}, minmax(0, 1fr))`;
  grid.style.gridTemplateRows = `repeat(${rows}, minmax(0, 1fr))`;
  tiles = sorted.map(p => makeTile(p));
  grid.replaceChildren(...tiles);
  setStatus('ok', `${sorted.length} drone${sorted.length > 1 ? 's' : ''} · onboard detection video (boxes drawn on the drone)`);
}

async function rawCamera() {
  close();
  try {
    if (cameraOpen()) { toast('Raw camera window', 'Already open.', 'ok'); return; }
    const r = await api('/api/camera/window', { action: 'open', url: cameraUrl() });
    toast('Raw camera window', r.result === 'opened' ? `Opening ${r.url} in its own window (a few seconds).` : 'Already open.', 'ok');
  } catch (e) { toast('Raw camera window', e.message, 'warn', 9000); }
}

function build() {
  status = h('div', { class: 'oc-status' });
  grid = h('div', { class: 'dv-grid' });
  empty = h('div', { class: 'oc-empty', hidden: true },
    h('div', { class: 'oc-empty-ic', html: icon('camera') }),
    h('h2', {}, 'No drone video found'),
    h('p', {}, 'The detection video comes from each drone computer over the drone network (Wi-Fi, hotspot or the IP radio), not the telemetry radio.'),
    h('ol', {}, h('li', {}, 'Put this laptop on the same network as the drones.'),
      h('li', {}, 'Check the drone computer is on and its camera is set to Track or Preview.'),
      h('li', {}, 'Search again.')),
    h('button', { class: 'btn primary', style: { '--accent': COLOR }, onclick: () => load(true) }, h('span', { html: icon('refresh') }), 'Search again'));
  view = h('div', { class: 'oc-view dv-view', id: 'detect-view', role: 'dialog', 'aria-modal': 'true', 'aria-label': 'Live detection', hidden: true },
    h('header', { class: 'oc-bar' },
      h('button', { class: 'oc-back', title: 'Back to mission control (Esc)', onclick: () => close() },
        h('span', { html: '<svg viewBox="0 0 24 24"><path d="M15 5l-7 7 7 7"/></svg>' }), h('b', {}, 'Back')),
      h('div', { class: 'oc-title' }, h('span', { class: 'oc-ic dv-ic', html: icon('camera') }),
        h('div', {}, h('b', {}, 'Live detection'), h('small', {}, 'Every drone camera with its detections'))),
      h('div', { class: 'oc-tools' },
        h('button', { class: 'btn', title: 'Search the network for drones again', onclick: () => load(true) }, h('span', { html: icon('refresh') }), 'Search again'),
        h('button', { class: 'btn', title: 'Close this view and open the raw camera video (RTSP) in its own window', onclick: () => rawCamera() },
          h('span', { html: icon('camera') }), 'Raw camera')),
      status),
    h('div', { class: 'oc-body dv-body' }, grid, empty));
  document.body.append(view);
  addEventListener('keydown', e => { if (open && e.key === 'Escape') close(); });
  addEventListener('hashchange', () => { if (open) close(); });
}

/** Close the raw RTSP camera window if it is open: one video per drone over the radio, not two. */
export async function closeRawCamera(why = 'Showing the onboard detection video instead.') {
  if (!cameraOpen()) return;
  try { await api('/api/camera/window', { action: 'close' }); toast('Raw camera window closed', why); }
  catch (e) { toast('Raw camera window', e.message, 'warn', 9000); }
}

/** Drones sorted by ID, as the tiles are laid out. */
export const sortPanels = panels => [...panels].sort((a, b) => String(a.drone_id).localeCompare(String(b.drone_id), undefined, { numeric: true }));

export function detectViewOpen() { return open; }

export async function openDetectView() {
  if (!view) build();
  if (open) return;
  open = true;
  view.hidden = false;
  document.documentElement.classList.add('oc-open');
  requestAnimationFrame(() => requestAnimationFrame(() => view.classList.add('in')));
  window.dispatchEvent(new CustomEvent('aerixis:detectview', { detail: true }));   // the small box pauses
  await closeRawCamera();                  // one video over the radio, not two
  load();
  setTimeout(() => view.querySelector('.oc-back')?.focus(), 50);
}

export function close() {
  if (!open) return;
  open = false;
  generation += 1;
  view.classList.remove('in');
  document.documentElement.classList.remove('oc-open');
  stopAll();
  window.dispatchEvent(new CustomEvent('aerixis:detectview', { detail: false }));
  const done = () => { if (!open) view.hidden = true; };
  matchMedia('(prefers-reduced-motion: reduce)').matches ? done() : setTimeout(done, 320);
}
