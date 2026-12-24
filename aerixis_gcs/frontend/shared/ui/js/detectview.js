// Live detection view (2026-12-13): every drone's onboard detection video - the Pi tracker's preview with the
// person boxes, http://<drone computer>:8080/stream.mjpg - in one window, the space split between the drones
// (1 = full, 2 = side by side, 3-4 = 2 x 2, ...). Opening it closes the raw RTSP camera window, so the radio link
// carries one video per drone, not two. Closing it drops every stream: a drone encodes preview video only while
// someone watches. Drones are found like Onboard calibration does it (GCS server: /api/onboard/discover).
// Raw feed (2026-12-24, user): the same window, switched to every A8 camera straight from the cameras (rawfeed.js), never
// through a drone's computer. Only one of the two runs at a time.
import { h, icon, api, store, toast } from './core.js';
import { CAMERA_URL, cameraUrl, cameraOpen } from './camerawin.js';
import { createRawFeed, layoutFor, splitGrid, SHAKY } from './rawfeed.js';
export { layoutFor };

const COLOR = '#2f7de1';
const STREAM_PORT = 8080;          // hybrid_tracker --stream (onboard_web.py CAMERA_STREAM_PORT)
const RETRY_MS = 3000;
let view = null, grid = null, status = null, empty = null, open = false, generation = 0;
let tiles = [], raw = null, mode = 'detect', wantedCamera = '';
const MODES = {
  detect: { title: 'Live detection', sub: 'From each drone\'s computer, with the people it found' },
  raw: { title: 'Raw feed', sub: 'Every A8 camera, straight from the camera' } };

export const streamUrl = ip => `http://${ip}:${STREAM_PORT}/stream.mjpg`;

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
  raw?.stop();
  tiles.forEach(t => t.stop());
  tiles = [];
  grid.replaceChildren();
}
const showEmpty = on => { empty.hidden = !on; grid.hidden = on; };

function load(fresh = false) { return mode === 'raw' ? loadRaw(fresh) : loadDetection(fresh); }

async function loadDetection(fresh) {
  const id = ++generation;
  setStatus('warn', 'Looking for the drones on this network…');
  const panels = await discover(fresh);
  if (id !== generation || !open) return;
  stopAll();
  showEmpty(!panels.length);
  if (!panels.length) { setStatus('bad', 'No drone computer found'); return; }
  const sorted = sortPanels(panels);
  splitGrid(grid, sorted.length);
  tiles = sorted.map(p => makeTile(p));
  grid.replaceChildren(...tiles);
  setStatus('ok', `${sorted.length} drone${sorted.length > 1 ? 's' : ''} with detection video (boxes drawn on the drone)`);
}

/** Every A8 camera. The server keeps looking: a camera that is switched on later appears by itself. */
function loadRaw(fresh) {
  generation += 1;
  if (fresh) api('/api/net/scan', {}).catch(e => toast('Search not started', e.message, 'warn'));
  raw ||= createRawFeed(grid, { player: playerWindow, camera: cameraUrl() === CAMERA_URL ? '' : cameraUrl(), onList: showCameras });
  if (!grid.children.length) { showEmpty(false); setStatus('warn', 'Looking for the cameras…'); }
  raw.start();
}
let seen = 0;
function showCameras(cameras, error) {
  if (!open || mode !== 'raw') return;
  if (error) { setStatus('bad', error); return; }
  const live = cameras.filter(c => c.state === 'live').length;
  seen = cameras.length ? Date.now() : seen || Date.now();
  // The first search takes a few seconds: only then "none" is an answer.
  showEmpty(!cameras.length && Date.now() - seen > 6000);
  if (cameras.some(c => c.shaky)) setStatus('warn', SHAKY);
  else setStatus(live ? 'ok' : cameras.length ? 'warn' : empty.hidden ? 'warn' : 'bad', !cameras.length ? empty.hidden ? 'Looking for the cameras…' : 'No camera found'
    : live === cameras.length ? `${live} camera${live > 1 ? 's' : ''}, straight from the camera${live > 1 ? 's' : ''}` : `${live} of ${cameras.length} cameras show video`);
  if (wantedCamera && raw.showOnly(wantedCamera)) wantedCamera = '';
}

/** One camera in the separate player window of this computer (field_camera.py). This view closes: one video per camera over the radio. */
async function playerWindow(url) {
  close();
  try {
    const r = await api('/api/camera/window', { action: 'open', url });
    toast('Camera in its own window', r.result === 'opened' ? `Opening ${r.url} (a few seconds).` : 'Already open.', 'ok');
  } catch (e) { toast('Camera window', e.message, 'warn', 9000); }
}
/** The whole split screen in a window of its own, for a second screen or beside the map. */
function ownWindow() {
  const made = window.open('/ui/raw.html', 'aerixis-raw', 'popup,width=1280,height=760');
  if (made) close(); else toast('Window blocked', 'Allow this page to open windows, then press the button again.', 'warn');
}

/** Back to the map: the same video goes on in the small box in its left corner (detectpip.js). */
function minimise() {
  const which = mode;
  close();
  if (location.hash.split('/')[0] !== '#live') location.hash = '#live';
  setTimeout(() => window.dispatchEvent(new CustomEvent('aerixis:pip', { detail: which })), 50);
}

function setMode(next) {
  mode = next; seen = 0;
  view.setAttribute('aria-label', MODES[mode].title);
  view.querySelector('.oc-title b').textContent = MODES[mode].title;
  view.querySelector('.oc-title small').textContent = MODES[mode].sub;
  view.querySelectorAll('[data-video]').forEach(b => { b.classList.toggle('active', b.dataset.video === mode); b.setAttribute('aria-pressed', String(b.dataset.video === mode)); });
  view.querySelectorAll('[data-for]').forEach(el => { el.hidden = el.dataset.for !== mode; });
}
function switchTo(next) { if (next === mode) return; stopAll(); setMode(next); load(); }

function build() {
  status = h('div', { class: 'oc-status', role: 'status' });
  grid = h('div', { class: 'dv-grid' });
  const again = () => h('button', { class: 'btn primary', style: { '--accent': COLOR }, onclick: () => load(true) }, h('span', { html: icon('refresh') }), 'Search again');
  empty = h('div', { class: 'oc-empty', hidden: true },
    h('div', { class: 'oc-empty-ic', html: icon('camera') }),
    h('div', { 'data-for': 'detect' }, h('h2', {}, 'No drone video found'),
      h('p', {}, 'The detection video comes from each drone computer over the drone network (Wi-Fi, hotspot or the IP radio), not the telemetry radio.'),
      h('ol', {}, h('li', {}, 'Put this laptop on the same network as the drones.'),
        h('li', {}, 'Check the drone computer is on and its camera is set to Track or Preview.'),
        h('li', {}, 'Search again.')), again()),
    h('div', { 'data-for': 'raw' }, h('h2', {}, 'No camera found'),
      h('p', {}, 'This window shows every A8 camera that this computer can reach. They appear by themselves.'),
      h('ol', {}, h('li', {}, 'Switch the drone on: the camera needs its power.'),
        h('li', {}, 'HM30: plug it into this laptop or into a LAN port of your router.'),
        h('li', {}, 'MK15: join it to the router\'s Wi-Fi, open AERIXIS Link and press Start.')), again()));
  const tab = (id, title) => h('button', { 'data-video': id, title, onclick: () => switchTo(id) }, MODES[id].title);
  view = h('div', { class: 'oc-view dv-view', id: 'detect-view', role: 'dialog', 'aria-modal': 'true', 'aria-label': 'Live detection', hidden: true },
    h('header', { class: 'oc-bar' },
      h('button', { class: 'oc-back', title: 'Back to mission control (Esc)', onclick: () => close() },
        h('span', { html: '<svg viewBox="0 0 24 24"><path d="M15 5l-7 7 7 7"/></svg>' }), h('b', {}, 'Back')),
      h('div', { class: 'oc-title' }, h('span', { class: 'oc-ic dv-ic', html: icon('camera') }),
        h('div', {}, h('b', {}, 'Live detection'), h('small', {}, ''))),
      h('div', { class: 'seg dv-seg', role: 'group', 'aria-label': 'Which video' }, tab('detect', 'The drones\' own video with a box around every person found'), tab('raw', 'Every A8 camera, straight from the camera')),
      h('div', { class: 'oc-tools' },
        h('button', { class: 'btn', title: 'Search the network again', onclick: () => load(true) }, h('span', { html: icon('refresh') }), 'Search again'),
        h('button', { class: 'btn', 'data-for': 'raw', title: 'All cameras in a window of their own, for a second screen or beside the map', onclick: () => ownWindow() },
          h('span', { html: icon('external') }), 'Own window'),
        h('button', { class: 'btn', title: 'Small box in the left corner of the Operations map', onclick: () => minimise() },
          h('span', { html: '<svg viewBox="0 0 24 24"><path d="M4 5h16v14H4z"/><path d="M4 13h7v6H4z"/></svg>' }), 'Small box')),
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

/** Every A8 camera in one split screen, straight from the cameras. ``url``: show this one large first. */
export function openRawFeed(url = '') { wantedCamera = url; return openDetectView('raw'); }

export async function openDetectView(which = 'detect') {
  if (!view) build();
  if (open) { switchTo(which); return; }
  open = true;
  setMode(which);
  view.hidden = false;
  document.documentElement.classList.add('oc-open');
  requestAnimationFrame(() => requestAnimationFrame(() => view.classList.add('in')));
  window.dispatchEvent(new CustomEvent('aerixis:detectview', { detail: true }));   // the small box pauses
  await closeRawCamera(which === 'raw' ? 'The Raw feed shows this camera now.' : undefined);         // one video over the radio, not two
  if (open) load();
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
