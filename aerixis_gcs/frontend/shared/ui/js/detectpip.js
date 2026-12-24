// Operations page: small video box in the map's bottom-left corner (2026-12-13, user). Two kinds of video, one at a time:
//   Live detection  every drone's onboard detection video (the Pi tracker's preview with its person boxes)
//   Raw feed        every A8 camera straight from the camera, never through a drone's computer (2026-12-24, user)
// split between the drones like the full view. Hover it for its bar: the switch between the two, ⇄ swaps it with the map (video
// large, the map in the small box; click the small map to swap back), ↻ searches again, ⤢ opens the full view, – makes it a
// small tab in the same corner (no video runs then), × closes it. One video per drone over the radio: opening it closes the
// separate player window, and the video pauses while another page or the full view is shown.
import { h, icon, prefs } from './core.js';
import { discover, makeTile, layoutFor, sortPanels, closeRawCamera, openDetectView, detectViewOpen } from './detectview.js';
import { createRawFeed, splitGrid } from './rawfeed.js';
import { CAMERA_URL, cameraUrl } from './camerawin.js';

const NAMES = { detect: 'Live detection', raw: 'Raw feed' };
const TILE_ASPECT = { detect: 640 / 429, raw: 16 / 9 };       // the drone's preview picture (hybrid_tracker PREVIEW_MAX_W), the A8's own
const BOX_W = { 1: 360, 2: 480, 3: 540 };   // small box width by columns, px
const SVG = {
  swap: '<svg viewBox="0 0 24 24"><path d="M7 7h11l-3-3M17 17H6l3 3"/></svg>',
  full: '<svg viewBox="0 0 24 24"><path d="M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"/></svg>',
  min: '<svg viewBox="0 0 24 24"><path d="M5 18h14"/></svg>',
  close: '<svg viewBox="0 0 24 24"><path d="M6 6l12 12M18 6L6 18"/></svg>',
};

/** ox: the Operations page element (.ox) holding mapBox; onLayout(): called after the box or swap changes. */
export function createDetectPip(ox, mapBox, { onLayout } = {}) {
  let mode = prefs.get('opsPipMode', 'detect') === 'raw' ? 'raw' : 'detect';
  let open = false, big = false, small = false, paused = false, generation = 0, count = 1, panels = [], tiles = [];
  const grid = h('div', { class: 'dv-grid ox-pip-grid' });
  const note = h('div', { class: 'ox-pip-note' });
  const btn = (svg, title, fn, cls = '') => h('button', { class: `ox-pip-btn ${cls}`, title, 'aria-label': title, onclick: e => { e.stopPropagation(); fn(); } }, h('span', { html: svg }));
  const swapBtn = btn(SVG.swap, 'Swap: video full size, map small', () => setBig(!big));
  const tab = id => h('button', { 'data-video': id, title: id === 'raw' ? 'Every A8 camera, straight from the camera' : 'The drones\' own video with a box around every person found', onclick: e => { e.stopPropagation(); setMode(id); } }, id === 'raw' ? 'Raw feed' : 'Detection');
  const bar = h('div', { class: 'ox-pip-bar' }, h('div', { class: 'ox-pip-seg', role: 'group', 'aria-label': 'Which video' }, tab('detect'), tab('raw')), h('span', { style: { flex: 1 } }), swapBtn,
    btn(icon('refresh'), 'Search again', () => load(true), 'again'),
    btn(SVG.full, 'Open the full view', () => openDetectView(mode)),
    btn(SVG.min, 'Minimise to a small tab', () => setSmall(true)),
    btn(SVG.close, 'Close the video', () => setOpen(false)));
  const box = h('div', { class: 'ox-pip ox-glass', hidden: true }, grid, note, bar);
  // Small box click (not on a button): swap. Only the small one swaps on a click; the full-size video does not.
  box.addEventListener('click', () => { if (!big) setBig(true); });
  // Minimised: a tab in the same corner, above the drones' cards.
  const chipName = h('b'), chip = h('div', { class: 'ox-pip-chip ox-glass', hidden: true },
    h('button', { class: 'ox-pip-restore', title: 'Show the video again', onclick: () => setSmall(false) }, h('span', { html: icon('camera') }), chipName),
    btn(SVG.close, 'Close the video', () => setOpen(false)));
  // The map, when it is the small box: a cover that swaps back on a click (the small map is not dragged).
  const mapCover = h('button', { class: 'ox-pip-mapcover', title: 'Click: map full size, video small', onclick: () => setBig(false) },
    h('span', { class: 'ox-pip-mapcover-tag' }, h('span', { html: SVG.swap }), 'Map'));
  ox.append(box, chip, mapCover);

  const alive = () => open && !paused && !small;
  let looking = 0;
  const raw = createRawFeed(grid, { camera: cameraUrl() === CAMERA_URL ? '' : cameraUrl(), canEnlarge: () => big, onList(cameras, error) {
    if (mode !== 'raw' || !alive()) return;
    if (cameras?.length) looking = 0; else looking ||= Date.now();
    note.hidden = !error && !!cameras?.length;
    // The first search takes a few seconds: only then "none" is an answer.
    note.textContent = error || (Date.now() - looking < 6000 ? 'Looking for the cameras…' : 'No camera found yet. It appears here by itself once the drone is on and its HM30 or MK15 is connected.');
    if (cameras && cameras.length !== count) { count = cameras.length || 1; size(); layout(); }
  } });
  const stopVideo = () => { raw.stop(); tiles.forEach(t => t.stop()); tiles = []; grid.replaceChildren(); };

  function size() {
    const { cols, rows } = layoutFor(Math.max(1, count));
    const w = Math.min(BOX_W[cols] || 540, Math.max(240, ox.clientWidth * 0.45));
    const hgt = Math.min(Math.round(w / cols * rows / TILE_ASPECT[mode]), Math.max(160, ox.clientHeight * 0.45));
    ox.style.setProperty('--pip-w', `${Math.round(w)}px`);
    ox.style.setProperty('--pip-h', `${hgt}px`);
    box.classList.toggle('narrow', w < 330);
    const cards = ox.querySelector('.ox-fleet');
    ox.style.setProperty('--pip-chip', `${cards?.offsetHeight ? ox.clientHeight - cards.offsetTop + 8 : 40}px`);
  }
  function startVideo() {
    stopVideo();
    if (!alive()) return;
    if (mode === 'raw') { looking = 0; note.hidden = false; note.textContent = 'Looking for the cameras…'; raw.start(); return; }
    splitGrid(grid, Math.max(1, panels.length));
    tiles = panels.map(p => makeTile(p, alive));
    grid.replaceChildren(...tiles);
  }
  async function load(fresh = false) {
    const id = ++generation;
    if (mode === 'raw') { if (fresh) fetch('/api/net/scan', { method: 'POST', headers: { 'X-AS2-GCS': '1', 'Content-Type': 'application/json' }, body: '{}' }).catch(() => {}); startVideo(); return; }
    note.hidden = false; note.textContent = 'Looking for the drones…';
    const found = await discover(fresh);
    if (id !== generation || !open || mode !== 'detect') return;
    panels = sortPanels(found); count = panels.length || 1;
    note.hidden = !!panels.length;
    note.textContent = panels.length ? '' : 'No drone video found. The video needs the drone network (IP radio, Wi-Fi), not the telemetry radio. ↻ searches again.';
    size(); layout();
    startVideo();
  }
  function layout() {
    const shown = open && !small;
    ox.classList.toggle('pip-on', shown);
    ox.classList.toggle('pip-big', shown && big);
    ox.classList.toggle('pip-min', open && small);
    box.hidden = !shown; chip.hidden = !(open && small);
    chipName.textContent = NAMES[mode];
    box.title = big ? '' : 'Click: video full size, map small';
    swapBtn.title = big ? 'Swap: map full size, video small' : 'Swap: video full size, map small';
    bar.querySelectorAll('[data-video]').forEach(b => { b.classList.toggle('on', b.dataset.video === mode); b.setAttribute('aria-pressed', String(b.dataset.video === mode)); });
    mapBox.setAttribute('aria-hidden', shown && big ? 'true' : 'false');
    onLayout?.();
  }
  function setBig(on) {
    big = !!on; prefs.set('opsPipBig', big);
    layout();
  }
  function setSmall(on) {
    if (!open || on === small) return;
    small = on; prefs.set('opsPipMin', small);
    size(); layout();
    if (small) { generation += 1; stopVideo(); chip.querySelector('button').focus({ preventScroll: true }); } else load();
  }
  function setMode(next) {
    if (next === mode) return;
    mode = next; prefs.set('opsPipMode', mode);
    if (!open) return;
    stopVideo(); count = 1;
    size(); layout(); load();
  }
  async function setOpen(on) {
    if (on === open) return;
    open = !!on; prefs.set('opsPip', open);
    if (!open) { generation += 1; stopVideo(); big = small = false; prefs.set('opsPipMin', false); layout(); return; }
    big = prefs.get('opsPipBig', false); small = prefs.get('opsPipMin', false);
    size(); layout();
    if (small) return;
    await closeRawCamera(mode === 'raw' ? 'The Raw feed shows this camera now.' : undefined);
    if (alive()) load();
  }
  /** The buttons "Live detection" and "Raw feed": open the box with this video, switch it over, or close it. */
  function toggle(which = mode) {
    if (open && !small && which === mode) { setOpen(false); return; }
    if (!open) { mode = which; prefs.set('opsPipMode', mode); prefs.set('opsPipMin', false); setOpen(true); return; }
    if (which !== mode) { mode = which; prefs.set('opsPipMode', mode); stopVideo(); count = 1; if (!small) { size(); layout(); load(); return; } }
    setSmall(false);
  }
  /** Pause while another page or the full view is shown; restart on return. */
  function setPaused(on) {
    if (on === paused) return;
    paused = on;
    if (!open || small) return;
    if (paused) stopVideo(); else if (mode === 'detect' && !panels.length) load(); else startVideo();
  }
  window.addEventListener('aerixis:page', e => setPaused(e.detail !== 'live' || detectViewOpen()));      // not "hidden": the full view closes with an animation
  window.addEventListener('aerixis:detectview', e => setPaused(e.detail || window.__page !== 'live'));
  // "Minimise" in the full view: its video goes on here, in the corner.
  window.addEventListener('aerixis:pip', e => { if (!open || small || mode !== e.detail) toggle(e.detail); if (big) setBig(false); });
  window.addEventListener('resize', () => { if (open) size(); });
  new ResizeObserver(() => { if (open && small) size(); }).observe(ox.querySelector('.ox-fleet') || ox);
  if (window.__page && window.__page !== 'live') paused = true;
  if (prefs.get('opsPip', false)) setOpen(true);
  return { toggle, isOpen: which => open && !small && (!which || which === mode), isBig: () => open && !small && big, setBig, close: () => setOpen(false) };
}
