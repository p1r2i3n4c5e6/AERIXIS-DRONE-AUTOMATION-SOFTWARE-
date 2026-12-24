// Drone camera window (2026-11-19). Field: the drone camera's RTSP video over an IP radio link (SIYI MK15 air unit +
// HM30 ground unit) in its own low-latency window on this laptop - the GCS server runs backend/field_camera.py.
// Simulation: the existing simulated camera window. Read-only: never the camera's control port (the Pi's tracker).
import { h, icon, api, store, prefs, toast } from './core.js';
import { openDetectView, openRawFeed } from './detectview.js';

export const CAMERA_URL = 'rtsp://192.168.144.25:8554/main.264';
export function cameraUrl() { return prefs.get('cameraUrl', CAMERA_URL) || CAMERA_URL; }
export function cameraOpen() { return !!store.state?.camera_window?.running; }
/** Video needs an IP link (or the simulation): not over a serial telemetry radio. */
export function cameraAvailable() { return store.mode === 'sim' || store.state?.connection?.type === 'udp'; }

export async function toggleCameraWindow() {
  try {
    if (store.mode === 'sim') {
      const r = await api('/api/sim/cameras', {});
      toast('Drone camera window', r.result === 'opened' ? 'Opening in its own window.' : 'Already open.', 'ok');
      return;
    }
    if (cameraOpen()) { await api('/api/camera/window', { action: 'close' }); toast('Camera window closed'); return; }
    const r = await api('/api/camera/window', { action: 'open', url: cameraUrl() });
    toast('Drone camera window', r.result === 'opened' ? `Opening ${r.url} in its own window (a few seconds).` : 'Already open.', 'ok');
  } catch (e) { toast('Camera window', e.message, 'warn', 9000); }
}

/** Raw feed button (2026-12-24, user): every A8 camera in one split screen, straight from the cameras. Not in simulation. */
// opts.toggle / opts.isOpen, like cameraButton: the small box on the Operations map instead of the full view.
export function rawButton(cls = 'btn sm', opts = {}) {
  const button = h('button', { class: cls, 'data-needs': 'camera', title: 'Every A8 camera in one split screen, straight from the cameras', onclick: () => (opts.toggle ? opts.toggle() : openRawFeed()) },
    h('span', { html: icon('camera') }), 'Raw feed');
  button.sync = () => { button.style.display = store.mode === 'sim' ? 'none' : ''; button.classList.toggle('active', !!opts.isOpen?.()); };
  return button;
}

/** Camera button (2026-12-13): field = Live detection, every drone's onboard detection video split in one view
 * (it closes the raw RTSP window; the Raw feed is one click away inside the view). Simulation: the simulated camera
 * window as before. Call .sync() on every page update. */
// opts.toggle / opts.isOpen (2026-12-13, Operations page): open and close the small detection video box on the map
// instead of the full Live detection view.
export function cameraButton(cls = 'btn sm', opts = {}) {
  const label = h('span', {}, 'Live detection');
  const button = h('button', { class: cls, title: 'Every drone camera with its detections, split in one view',
    onclick: () => (store.mode === 'sim' ? toggleCameraWindow() : opts.toggle ? opts.toggle() : openDetectView()) },
    h('span', { html: icon('camera') }), label);
  button.sync = () => {
    const sim = store.mode === 'sim';
    label.textContent = sim ? 'Camera window' : 'Live detection';
    button.title = sim ? 'Simulated drone camera in its own window' : 'Every drone camera with its detections, split in one view';
    if (!sim && opts.toggle) button.title = opts.isOpen?.() ? 'Hide the detection video box' : 'Every drone camera with its detections, in a small box on the map';
    button.classList.toggle('active', !sim && (opts.isOpen ? opts.isOpen() : cameraOpen()));
  };
  return button;
}
