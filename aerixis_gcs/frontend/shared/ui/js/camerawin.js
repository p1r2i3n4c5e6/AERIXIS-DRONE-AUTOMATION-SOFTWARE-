// Drone camera window (2026-11-19). Field: the drone camera's RTSP video over an IP radio link (SIYI MK15 air unit +
// HM30 ground unit) in its own low-latency window on this laptop - the GCS server runs tools/camera_window.sh.
// Simulation: the existing simulated camera window. Read-only: never the camera's control port (the Pi's tracker).
import { h, icon, api, store, prefs, toast } from './core.js';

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

/** Open/close button; call .sync() on every page update so its label follows the window. */
export function cameraButton(cls = 'btn sm') {
  const label = h('span', {}, 'Camera window');
  const button = h('button', { class: cls, title: 'Drone camera video in its own window on this laptop', onclick: () => toggleCameraWindow() },
    h('span', { html: icon('camera') }), label);
  button.sync = () => {
    const open = store.mode !== 'sim' && cameraOpen();
    label.textContent = open ? 'Close camera' : 'Camera window';
    button.classList.toggle('active', open);
  };
  return button;
}
