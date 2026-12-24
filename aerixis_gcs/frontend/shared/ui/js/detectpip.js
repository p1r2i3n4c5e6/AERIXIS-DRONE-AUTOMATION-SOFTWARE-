// Operations page: small detection video box on the map (2026-12-13, user). The camera button opens every drone's
// onboard detection video (the Pi tracker's preview with its person boxes) in a small box in the map's bottom-left
// corner, split between the drones like the full Live detection view. Hover it for its bar: ⇄ swaps the two, so the
// video fills the page and the map becomes the small box (click the small map to swap back), ↻ searches for the
// drones again, ⤢ opens the full Live detection view, × closes it. One video per drone over the radio: opening it
// closes the raw RTSP window, and the streams pause while another page or the full view is shown (the drone draws
// and encodes preview video only while someone watches).
import { h, icon, prefs } from './core.js';
import { discover, makeTile, layoutFor, sortPanels, closeRawCamera, openDetectView } from './detectview.js';

const TILE_ASPECT = 640 / 429;              // the drone's preview picture (hybrid_tracker PREVIEW_MAX_W)
const BOX_W = { 1: 360, 2: 480, 3: 540 };   // small box width by columns, px
const SWAP_SVG = '<svg viewBox="0 0 24 24"><path d="M7 7h11l-3-3M17 17H6l3 3"/></svg>';
const FULL_SVG = '<svg viewBox="0 0 24 24"><path d="M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"/></svg>';

/** ox: the Operations page element (.ox) holding mapBox; onLayout(): called after the box or swap changes. */
export function createDetectPip(ox, mapBox, { onLayout } = {}) {
  let open = false, big = false, paused = false, generation = 0, panels = [], tiles = [];
  const grid = h('div', { class: 'dv-grid ox-pip-grid' });
  const note = h('div', { class: 'ox-pip-note' });
  const count = h('span', { class: 'ox-pip-count' }, '');
  const btn = (svg, title, fn) => h('button', { class: 'ox-pip-btn', title, onclick: e => { e.stopPropagation(); fn(); } }, h('span', { html: svg }));
  const swapBtn = btn(SWAP_SVG, 'Swap: video full size, map small', () => setBig(!big));
  const bar = h('div', { class: 'ox-pip-bar' },
    h('span', { class: 'ox-pip-title' }, h('span', { html: icon('camera') }), h('b', {}, 'Live detection'), count),
    h('span', { style: { flex: 1 } }),
    swapBtn,
    btn(icon('refresh'), 'Search for the drones again', () => load(true)),
    btn(FULL_SVG, 'Open the full Live detection view', () => openDetectView()),
    btn('<svg viewBox="0 0 24 24"><path d="M6 6l12 12M18 6L6 18"/></svg>', 'Close the detection video', () => setOpen(false)));
  const box = h('div', { class: 'ox-pip ox-glass', hidden: true, title: 'Click: video full size, map small' }, grid, note, bar);
  // Small box click (not on a button): swap. Only the small one swaps on a click; the full-size video does not.
  box.addEventListener('click', () => { if (!big) setBig(true); });
  // The map, when it is the small box: a cover that swaps back on a click (the small map is not dragged).
  const mapCover = h('button', { class: 'ox-pip-mapcover', title: 'Click: map full size, video small', onclick: () => setBig(false) },
    h('span', { class: 'ox-pip-mapcover-tag' }, h('span', { html: SWAP_SVG }), 'Map'));
  ox.append(box, mapCover);

  const alive = () => open && !paused;
  const stopTiles = () => { tiles.forEach(t => t.stop()); tiles = []; grid.replaceChildren(); };

  function size() {
    const n = Math.max(1, panels.length), { cols, rows } = layoutFor(n);
    const w = Math.min(BOX_W[cols] || 540, Math.max(240, ox.clientWidth * 0.45));
    const hgt = Math.min(Math.round(w / cols * rows / TILE_ASPECT), Math.max(160, ox.clientHeight * 0.45));
    ox.style.setProperty('--pip-w', `${Math.round(w)}px`);
    ox.style.setProperty('--pip-h', `${hgt}px`);
  }
  function startTiles() {
    stopTiles();
    if (!alive() || !panels.length) return;
    const { cols, rows } = layoutFor(panels.length);
    grid.style.gridTemplateColumns = `repeat(${cols}, minmax(0, 1fr))`;
    grid.style.gridTemplateRows = `repeat(${rows}, minmax(0, 1fr))`;
    tiles = panels.map(p => makeTile(p, alive));
    grid.replaceChildren(...tiles);
  }
  async function load(fresh = false) {
    const id = ++generation;
    note.hidden = false; note.textContent = 'Looking for the drones…';
    const found = await discover(fresh);
    if (id !== generation || !open) return;
    panels = sortPanels(found);
    count.textContent = panels.length ? `${panels.length} drone${panels.length > 1 ? 's' : ''}` : '';
    note.hidden = !!panels.length;
    note.textContent = panels.length ? '' : 'No drone video found. The video needs the drone network (IP radio, Wi-Fi), not the telemetry radio. ↻ searches again.';
    size(); layout();
    startTiles();
  }
  function layout() {
    ox.classList.toggle('pip-on', open);
    ox.classList.toggle('pip-big', open && big);
    box.hidden = !open;
    box.title = big ? '' : 'Click: video full size, map small';
    swapBtn.title = big ? 'Swap: map full size, video small' : 'Swap: video full size, map small';
    mapBox.setAttribute('aria-hidden', open && big ? 'true' : 'false');
    onLayout?.();
  }
  function setBig(on) {
    big = !!on; prefs.set('opsPipBig', big);
    layout();
  }
  async function setOpen(on) {
    if (on === open) return;
    open = !!on; prefs.set('opsPip', open);
    if (!open) { generation += 1; stopTiles(); big = false; layout(); return; }
    big = prefs.get('opsPipBig', false);
    size(); layout();
    await closeRawCamera();
    load();
  }
  /** Pause while another page or the full Live detection view is shown; restart on return. */
  function setPaused(on) {
    if (on === paused) return;
    paused = on;
    if (!open) return;
    if (paused) stopTiles(); else startTiles();
  }
  window.addEventListener('aerixis:page', e => setPaused(e.detail !== 'live' || document.getElementById('detect-view')?.hidden === false));
  window.addEventListener('aerixis:detectview', e => setPaused(e.detail || window.__page !== 'live'));
  window.addEventListener('resize', () => { if (open) size(); });
  if (window.__page && window.__page !== 'live') paused = true;
  if (prefs.get('opsPip', false)) setOpen(true);
  return { toggle: () => setOpen(!open), isOpen: () => open, isBig: () => open && big, setBig, close: () => setOpen(false) };
}
