// Every A8 camera in a window of its own (2026-12-24): /ui/raw.html, opened by "Own window" in the Raw feed.
import { h } from './core.js';
import { CAMERA_URL, cameraUrl } from './camerawin.js';
import { createRawFeed, SHAKY } from './rawfeed.js';

const head = h('div', { class: 'rf-head', role: 'status' }), grid = h('div', { class: 'dv-grid' });
document.body.append(head, grid);
const say = (kind, text) => head.replaceChildren(h('span', { class: `dot ${kind}` }), text);
say('warn', 'Looking for the cameras…');
createRawFeed(grid, {
  camera: cameraUrl() === CAMERA_URL ? '' : cameraUrl(),
  onList(cameras, error) {
    if (error) return say('bad', error);
    const live = cameras.filter(c => c.state === 'live').length;
    if (cameras.some(c => c.shaky)) return say('warn', SHAKY);
    say(live && live === cameras.length ? 'ok' : 'warn', cameras.length ? `${live} of ${cameras.length} cameras show video` : 'No camera yet. Switch a drone on: its camera appears by itself.');
  },
}).start();
