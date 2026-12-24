// Raw feed (2026-12-24): every A8 camera in one split screen, straight from the cameras (GCS server: backend/raw_video.py).
// The server sends all cameras over one connection, because a browser opens only six to one address:
//   kind (1 byte) | camera (1 byte) | length (4 bytes, big endian) | data      kind 0 = list and states (JSON), 1 = picture (JPEG)
import { h, icon } from './core.js';

const RETRY_MS = 2000;
const STATE = { wait: 'Connecting…', live: 'Live', lost: 'No video, trying again' };

/** Columns x rows for n tiles: as square as possible, wider than tall. */
export function layoutFor(n) {
  const cols = Math.max(1, Math.ceil(Math.sqrt(n)));
  return { cols, rows: Math.max(1, Math.ceil(n / cols)) };
}
export function splitGrid(grid, n) {
  const { cols, rows } = layoutFor(n);
  grid.style.gridTemplateColumns = `repeat(${cols}, minmax(0, 1fr))`;
  grid.style.gridTemplateRows = `repeat(${rows}, minmax(0, 1fr))`;
}

/** What to do when the videos stop again and again. The usual reason, measured on 2026-12-24: the open Wi-Fi settings of the
 *  computer let its Wi-Fi card search for networks every few seconds. */
export const SHAKY = 'The Wi-Fi interrupts the video. Close the Wi-Fi settings window of this computer, or connect it to the router by cable.';

/** Pictures made by VLC (Windows) use only the brightness 16 to 235, and black looked grey: this spreads them over 0 to 255. */
const SPREAD = 'contrast(1.164)';

/** JPEG bytes -> something a canvas can draw. */
async function decode(data) {
  const blob = new Blob([data], { type: 'image/jpeg' });
  if (window.createImageBitmap) return createImageBitmap(blob);
  const img = new Image(), url = URL.createObjectURL(blob);
  try { await new Promise((ok, bad) => { img.onload = ok; img.onerror = bad; img.src = url; }); return img; } finally { URL.revokeObjectURL(url); }
}

function makeTile(camera, { enlarge, player }) {
  const canvas = h('canvas', { class: 'dv-img', width: 1280, height: 720, role: 'img', 'aria-label': `Video of ${camera.radio || camera.name}` }), draw = canvas.getContext('2d', { alpha: false });
  const name = h('b'), drone = h('span'), address = h('span', { class: 'mono' }), state = h('span', { class: 'dv-state' }), note = h('div', { class: 'rf-note' });
  const big = h('button', { class: 'rf-btn', onclick: e => { e.stopPropagation(); enlarge(camera.id); }, html: '<svg viewBox="0 0 24 24"><path d="M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"/></svg>' });
  const tile = h('figure', { class: 'dv-tile rf-tile', onclick: () => enlarge(camera.id) }, canvas, note, h('figcaption', { class: 'dv-cap' }, name, drone, address, state),
    h('span', { class: 'rf-tools' }, big, player ? h('button', { class: 'rf-btn', title: 'This camera alone in the player window of this computer', 'aria-label': 'Open in the player window', html: icon('external'),
      onclick: e => { e.stopPropagation(); player(tile.camera.url); } }) : null));
  let busy = false, next = null;
  tile.show = async data => {                                  // the newest picture only: never a queue
    if (busy) { next = data; return; }
    busy = true;
    try {
      const picture = await decode(data);
      if (canvas.width !== picture.width || canvas.height !== picture.height) { canvas.width = picture.width; canvas.height = picture.height; }
      draw.drawImage(picture, 0, 0); picture.close?.(); tile.drawn = true;
    } catch { /* one damaged picture: the next one is 40 ms away */ }
    busy = false;
    if (next) { const data = next; next = null; tile.show(data); }
  };
  tile.set = (c, alone, only) => {
    tile.camera = c;
    name.textContent = c.radio || c.name; drone.textContent = c.drone; address.textContent = c.address;
    tile.classList.toggle('bad', c.state === 'lost'); tile.classList.toggle('dark', c.state !== 'live');
    state.textContent = c.state === 'live' ? `Live, ${c.rate} pictures/s` : STATE[c.state] || '';
    note.textContent = c.state === 'lost' ? c.why : c.state === 'wait' && !tile.drawn ? 'Waiting for the first picture…' : '';
    tile.title = c.shaky ? SHAKY : ''; canvas.style.filter = c.flat ? SPREAD : '';
    big.hidden = alone; big.title = only ? 'Back to all cameras' : 'Show this camera alone'; big.setAttribute('aria-label', big.title);
  };
  return tile;
}

/** The split screen in ``grid``. onList(cameras | null, error): how it is going. player(url): opens the separate player window.
 *  canEnlarge(): may a click show one camera alone right now? */
export function createRawFeed(grid, { onList, player, camera = '', canEnlarge = () => true } = {}) {
  let running = null, tiles = new Map(), order = [], only = null, last = [];

  function layout(cameras) {
    last = cameras;
    if (only && !cameras.some(c => c.id === only)) only = null;
    for (const [id, tile] of tiles) if (!cameras.some(c => c.id === id)) { tile.remove(); tiles.delete(id); }
    order = cameras.map(c => {
      if (!tiles.has(c.id)) tiles.set(c.id, makeTile(c, { player, enlarge: id => { if (last.length < 2 || !canEnlarge()) return; only = only === id ? null : id; layout(last); } }));
      const tile = tiles.get(c.id);
      tile.set(c, cameras.length < 2, only === c.id);
      tile.hidden = !!only && only !== c.id;
      return tile;
    });
    order.forEach((tile, i) => { if (grid.children[i] !== tile) grid.insertBefore(tile, grid.children[i] || null); });
    splitGrid(grid, only ? 1 : Math.max(1, order.length));
  }
  function take(kind, index, data) {
    if (kind === 0) { const cameras = JSON.parse(new TextDecoder().decode(data)).cameras; layout(cameras); onList?.(cameras); }
    else if (kind === 1 && !order[index]?.hidden) order[index]?.show(data);
  }
  async function read(signal) {
    const answer = await fetch('/api/raw/stream' + (camera ? `?camera=${encodeURIComponent(camera)}` : ''), { cache: 'no-store', signal });
    if (!answer.ok) throw new Error((await answer.json().catch(() => ({}))).error || `The ground station answered ${answer.status}`);
    const reader = answer.body.getReader(), chunks = [];
    let have = 0, head = null;
    const cut = n => {
      const out = new Uint8Array(n);
      for (let at = 0; at < n;) {
        const part = chunks[0].subarray(0, n - at);
        out.set(part, at); at += part.length;
        if (part.length === chunks[0].length) chunks.shift(); else chunks[0] = chunks[0].subarray(part.length);
      }
      have -= n;
      return out;
    };
    for (;;) {
      const { done, value } = await reader.read();
      if (done) return;
      chunks.push(value); have += value.length;
      while (have >= (head ? head[2] : 6)) {
        if (!head) { const b = cut(6), v = new DataView(b.buffer); head = [b[0], b[1], v.getUint32(2)]; } else { const [kind, index, size] = head; head = null; take(kind, index, cut(size)); }
      }
    }
  }
  async function run() {
    const mine = running = new AbortController();
    while (running === mine) {
      let error = 'The connection to the ground station ended.';
      try { await read(mine.signal); } catch (e) { error = e.message; }
      if (running !== mine) return;
      onList?.(null, error);
      order.forEach(tile => tile.set({ ...tile.camera, state: 'lost', why: '' }, order.length < 2, only === tile.camera.id));
      await new Promise(done => setTimeout(done, RETRY_MS));
    }
  }
  const halt = () => { running?.abort(); running = null; };
  let on = false;
  // A hidden window needs no video: the radio link has better things to do.
  document.addEventListener('visibilitychange', () => { if (on) { if (document.hidden) halt(); else if (!running) run(); } });
  return {
    start() { if (!on) { on = true; run(); } },
    stop() { on = false; halt(); tiles.forEach(t => t.remove()); tiles.clear(); order = []; only = null; },
    showOnly(url) { const c = last.find(x => x.url === url); if (c && last.length > 1) { only = c.id; layout(last); } return !!c; },
  };
}
