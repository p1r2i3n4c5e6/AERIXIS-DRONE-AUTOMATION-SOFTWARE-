// Step 1 — Connect. One chain, top to bottom: open the GCS telemetry link (serial radio in the
// field, UDP in SITL), then register the aircraft that answer on that link.
import { h, icon, card, badge, hint, api, store, prefs, toast, fill, refreshPorts, linkUp, isFresh, rescueOf, linksOf, fmtAge, confirmDialog, lqClass, kbps } from './core.js';
import { features } from './features.js';
import { archPanel } from './links.js';
import { cameraButton, rawButton, cameraUrl, CAMERA_URL } from './camerawin.js';
import { sim, refreshSim, watchSim } from './simarena.js';
import { createSimOverlay } from './simoverlay.js';
import { linksCard } from './dronelinks.js';
import { gcsPosition } from './mapview.js';

const BAUDS = [9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600];

export const page = {
  id: 'connect', title: 'Connect', sub: 'Link & aircraft', ic: 'link',
  intro: 'Open the telemetry link first, then add the aircraft on it. Every aircraft shares the one link and is told apart by its MAVLink system ID.',
  mount(root) {
    this.root = root;
    // --- chain overview
    this.pipe = h('div', { class: 'pipeline' });
    // --- link
    this.modeSeg = h('div', { class: 'seg' },
      h('button', { 'data-mode': 'sim', onclick: () => this.setMode('sim') }, h('span', { html: icon('sim') }), 'Simulation (SITL)'),
      h('button', { 'data-mode': 'real', onclick: () => this.setMode('real') }, h('span', { html: icon('radio') }), 'Field link'));
    // Field link kind (2026-11-19): the serial telemetry radio, or Ethernet/UDP through an IP radio such as the
    // SIYI MK15 air unit + HM30 ground unit (laptop on the ground unit's LAN, the Pi's GCS link set to UDP).
    this.fieldLink = prefs.get('fieldLink', 'serial');
    this.linkSeg = h('div', { class: 'seg', style: { marginTop: '10px' } },
      h('button', { 'data-link': 'serial', 'data-needs': 'serial', onclick: () => this.setFieldLink('serial') }, h('span', { html: icon('radio') }), 'Radio (serial)'),
      h('button', { 'data-link': 'udp', 'data-needs': 'network', onclick: () => this.setFieldLink('udp') }, h('span', { html: icon('link') }), 'Ethernet (UDP)'));
    this.ethHost = h('input', { value: prefs.get('ethHost', '192.168.144.20'), placeholder: '192.168.144.20' });
    this.ethPort = h('input', { type: 'number', value: prefs.get('ethPort', 14550) });
    this.ethListen = h('input', { type: 'number', value: prefs.get('ethListen', 14551) });
    this.ethFields = h('div', { class: 'fields' },
      h('label', { class: 'field' }, 'Drone IP address', this.ethHost, h('small', {}, 'the Pi on the drone network')),
      h('label', { class: 'field' }, 'Drone port', this.ethPort, h('small', {}, 'onboard gateway: 14550')),
      h('label', { class: 'field' }, 'GCS listen port', this.ethListen, h('small', {}, 'the Pi sends here: 14551')),
      h('label', { class: 'field', 'data-needs': 'camera' }, 'Camera video (RTSP)', this.camUrl = h('input', { value: cameraUrl(), placeholder: CAMERA_URL,
        onchange: () => prefs.set('cameraUrl', this.camUrl.value.trim() || CAMERA_URL) }), h('small', {}, 'only for a camera with another address; the Raw feed finds every A8 by itself')));
    this.camBtn = cameraButton('btn'); this.camBtn.dataset.needs = 'camera'; this.rawBtn = rawButton('btn');
    // Find drone (2026-11-20): search the HM30 cable and Wi-Fi for drones, connect with one click - no IP to type.
    this.findBtn = h('button', { class: 'btn sm', onclick: () => this.findDrones(true) }, h('span', { html: icon('drone') }), 'Find drone');
    this.findList = h('div');
    this.findBox = h('div', { style: { marginTop: '8px' } },
      h('div', { class: 'row', style: { gap: '8px', alignItems: 'center' } }, this.findBtn,
        h('small', { class: 'faint' }, 'searches the HM30 cable and Wi-Fi for drones — no IP to type')), this.findList);
    this.port = h('select'); this.baud = h('select', {}, ...BAUDS.map(b => h('option', { value: b }, b)));
    this.baud.value = prefs.get('baud', 57600);
    this.udpHost = h('input', { value: prefs.get('udpHost', '127.0.0.1') });
    this.udpPort = h('input', { type: 'number', value: prefs.get('udpPort', 14555) });
    this.listen = h('input', { type: 'number', value: prefs.get('listenPort', 14551) });
    this.serialFields = h('div', { class: 'fields' },
      h('label', { class: 'field' }, 'Radio serial port', this.port),
      h('label', { class: 'field' }, 'Baud rate', this.baud, h('small', {}, 'Same on both radios')));
    this.udpFields = h('div', { class: 'fields' },
      h('label', { class: 'field' }, 'Onboard host', this.udpHost),
      h('label', { class: 'field' }, 'Onboard port', this.udpPort, h('small', {}, 'simulation: 14555')),
      h('label', { class: 'field' }, 'GCS listen port', this.listen, h('small', {}, 'default 14551')));
    this.connectBtn = h('button', { class: 'btn primary', onclick: () => this.connect() }, h('span', { html: icon('link') }), 'Open link');
    this.disconnectBtn = h('button', { class: 'btn', onclick: () => this.disconnect() }, 'Close');
    this.linkStatus = h('dl', { class: 'kv' });
    this.modeHelp = h('div');
    // Simulation: the arena panel on top; the UDP fields are technical, so they fold away.
    this.simHost = h('div');
    this.udpBox = h('details', { class: 'link-details' }, h('summary', { class: 'kicker' }, 'Link settings (UDP)'), this.udpFields);
    this.linkCard = card({ title: '1 · Telemetry link', sub: 'GCS ↔ onboard gateway', ic: 'radio', accent: 'violet',
      right: h('button', { class: 'btn sm ghost', title: 'Rescan serial ports', onclick: async () => { await refreshPorts(); this.fillPorts(); }, html: icon('refresh') }) },
      this.modeSeg, this.simHost, this.linkSeg, this.serialFields, this.ethFields, this.findBox, this.udpBox, h('div', { class: 'row' }, this.connectBtn, this.disconnectBtn, this.camBtn, this.rawBtn),
      h('div', { class: 'sep', style: { margin: '2px 12px' } }), this.linkStatus, this.modeHelp);
    for (const el of [this.serialFields, this.ethFields, this.udpBox]) el.style.marginTop = '10px';
    // --- aircraft
    this.simBox = h('div');
    const f = this.form = {
      id: h('input', { placeholder: 'drone0', value: 'drone0' }), label: h('input', { placeholder: 'Rescue 1' }),
      sys: h('input', { type: 'number', min: 1, max: 254, value: 1 }), token: h('input', { placeholder: 'Onboard GUI → Pairing token', type: 'password' }) };
    this.addBtn = h('button', { class: 'btn', onclick: () => this.addAircraft() }, h('span', { html: icon('plus') }), 'Add');
    this.manual = h('details', { open: !store.fleet.length },
      h('summary', { class: 'kicker', style: { cursor: 'pointer', padding: '4px 0' } }, 'Add aircraft manually'),
      h('div', { class: 'fields', style: { marginTop: '6px' } },
        h('label', { class: 'field' }, 'Drone ID', f.id, h('small', {}, 'ROS namespace')), h('label', { class: 'field' }, 'Label', f.label),
        h('label', { class: 'field' }, 'System ID', f.sys, h('small', {}, 'PX4 MAV_SYS_ID')), h('label', { class: 'field', style: { gridColumn: 'span 2' } }, 'Pairing token', f.token)),
      h('div', { class: 'row', style: { marginTop: '8px' } }, this.addBtn));
    this.table = h('div');
    this.manualSep = h('div', { class: 'sep' });
    this.aircraftCard = card({ title: '2 · Aircraft on this link', sub: 'ID · system ID · onboard status', ic: 'drone', accent: 'teal' }, this.simBox, this.table, this.manualSep, this.manual);
    // Per-aircraft architecture: every hop GCS -> gateway -> AERIXIS core -> XRCE-DDS -> PX4, vehicle, data.
    this.archTabs = h('div', { class: 'seg' }); this.archBox = h('div'); this.archPanels = new Map();
    this.archCard = h('div', { class: 'arch-wrap' }, h('div', { class: 'row', style: { margin: '18px 0 10px' } },
      h('h3', { class: 'section-title' }, 'System architecture — per aircraft'), this.archTabs), this.archBox);
    root.append(h('section', { class: 'card c-blue', style: { marginBottom: '14px' } }, h('div', { class: 'card-head' }, h('div', { class: 'card-icon', html: icon('wave') }), h('div', {}, h('h3', {}, 'Connection chain'), h('p', {}, 'fleet overview — each hop turns green once confirmed live'))), this.pipe),
      h('div', { class: 'cols-connect' }, this.linkCard, this.aircraftCard), this.moreLinks = linksCard(), this.nearbyCard = this.buildNearby(), this.netCard = this.networksCard(), this.archCard);
    this.moreLinks.dataset.needs = 'swarm'; this.netCard.dataset.needs = 'network';
    this.buildSimPanel();
    this.fillPorts(); this.setMode(store.mode, true);
    // No simulator installed / switched on: no Simulation mode at all (2026-11-12).
    features.on(() => {
      const simBtn = this.modeSeg.querySelector('[data-mode="sim"]');
      simBtn.style.display = this.modeSeg.style.display = features.simulation ? '' : 'none';
      if (!features.simulation && store.mode === 'sim') this.setMode('real', false, true);      // no simulator here: nothing to tell
      // Settings -> Hardware: only a radio, or only network links: no choice to make.
      if (features.has('serial') !== features.has('network')) this.setFieldLink(features.has('network') ? 'udp' : 'serial', true); else this.showFieldLink();
    });
  },
  // ---------- Simulation arena (Simulation mode only, started from this GCS computer) ----------
  buildSimPanel() {
    const saved = prefs.get('simArena', {});
    this.simN = h('select', {}, ...[1, 2, 3, 4].map(n => h('option', { value: n, selected: (saved.drones || 1) === n }, n)));
    this.simLat = h('input', { type: 'number', step: '0.000001', value: saved.lat ?? '', placeholder: 'latitude' });
    this.simLon = h('input', { type: 'number', step: '0.000001', value: saved.lon ?? '', placeholder: 'longitude' });
    // Defaults 2026-12-06: no 3D window (with 3-4 Gazebo drones it halves the simulation speed and take-offs
    // failed), no auto camera window, no auto-stop: the same as the runs that worked; each is one click away.
    this.sim3d = h('input', { type: 'checkbox', checked: saved.show3d ?? false });
    // People standing in the arena, scattered over it (2026-12-04).
    this.simPeople = h('input', { type: 'number', min: 1, max: 200, step: 1, value: saved.people ?? 50 });
    // Simulator engine (2026-11-12): Light = PX4's built-in physics and sensors (SIH): no Gazebo,
    // no GPU, any laptop, real EKF2 sensor fusion, QGC connects as to a real drone; 3D = Gazebo with
    // the 3D world and drone camera images (strong GPU). Only installed engines are offered.
    this.simEngine = h('select', { onchange: () => { this.simValues(); this.renderSim(); } },
      h('option', { value: 'sih', selected: (saved.engine || 'sih') === 'sih' }, 'Light — PX4 SIH (no Gazebo, any laptop)'),
      h('option', { value: 'gazebo', selected: saved.engine === 'gazebo' }, '3D — Gazebo (3D world + cameras, needs a GPU)'));
    this.simCam = h('input', { type: 'checkbox', checked: saved.cameraOnMission ?? false });
    // Stop PX4 SITL + Gazebo by itself once every mission ended and every drone is landed (server side).
    this.simAuto = h('input', { type: 'checkbox', checked: prefs.get('simAutoStop', false), onchange: e => { prefs.set('simAutoStop', e.target.checked); return api('/api/sim/auto_stop', { enabled: e.target.checked })
      .then(() => toast('Simulation auto-stop', e.target.checked ? 'On: the simulation stops 60 s after every mission has ended and all drones are landed.' : 'Off: stop the simulation yourself.', 'ok'))
      .catch(err => { e.target.checked = !e.target.checked; toast('Auto-stop not changed', err.message, 'bad'); }); } });
    this.simAutoBox = h('div');
    const setLoc = (lat, lon, what) => { this.simLat.value = (+lat).toFixed(6); this.simLon.value = (+lon).toFixed(6); toast('Arena location', `${what}: ${(+lat).toFixed(5)}, ${(+lon).toFixed(5)}`); };
    this.simStart = h('button', { class: 'btn primary', onclick: async () => { if (await this.startSim(!sim.status?.components?.px4)) this.overlay.open(true); } }, h('span', { html: icon('play') }), 'Start simulation');
    this.simAddBtn = h('button', { class: 'btn', title: 'One more drone in the same arena (same Gazebo world), up to 4', onclick: () => this.overlay.add() }, h('span', { html: icon('plus') }), 'Add drone');
    this.sim3dBtn = h('button', { class: 'btn', title: 'Open the Gazebo 3D window of the running arena', onclick: () => this.openGui() }, h('span', { html: icon('grid') }), '3D window');
    this.simStop = h('button', { class: 'btn', onclick: () => this.stopSim() }, h('span', { html: icon('stop') }), 'Stop');
    this.simCamBtn = h('button', { class: 'btn', title: 'Open the window with every simulated drone camera', onclick: () => this.openCameras(true) }, h('span', { html: icon('camera') }), 'Camera window');
    this.simState = h('div', { class: 'sim-state' });
    this.simLog = h('pre', { class: 'sim-log' });
    this.simPanel = h('div', { class: 'sim-panel' },
      h('div', { class: 'sim-title' }, h('b', {}, 'Simulation arena'), h('span', { class: 'faint' }, '300 × 300 m · 50 people · 180 trees')),
      h('div', { class: 'fields', style: { marginTop: '8px' } },
        h('label', { class: 'field sim-n' }, 'Drones', this.simN, h('small', {}, '1 to 4, 20 m apart in the arena centre')),
        h('label', { class: 'field sim-n' }, 'People in the arena', this.simPeople, h('small', {}, 'scattered over the whole arena (1 to 200)')),
        h('label', { class: 'field' }, 'Simulator', this.simEngine, this.simEngineNote = h('small', {}, '')),
        h('label', { class: 'field' }, 'Latitude', this.simLat), h('label', { class: 'field' }, 'Longitude', this.simLon)),
      h('div', { class: 'row', style: { marginTop: '6px', flexWrap: 'wrap' } },
        h('span', { class: 'faint', style: { fontSize: '11.5px' } }, 'Arena centre:'),
        h('button', { class: 'btn sm', onclick: () => { const c = prefs.get('mapCenter', null); c ? setLoc(c[0], c[1], 'Map centre') : toast('No map yet', 'Open the Plan or Operations map and move it to your area first.', 'warn'); } }, h('span', { html: icon('map') }), 'Map centre'),
        h('button', { class: 'btn sm', onclick: () => { const f = gcsPosition.fix; f ? setLoc(f.lat, f.lon, 'Your location') : toast('Location unknown', 'Allow location in the browser, or use the map centre.', 'warn'); } }, h('span', { html: icon('gps') }), 'My location')),
      h('div', { class: 'row', style: { marginTop: '8px', flexWrap: 'wrap', gap: '14px' } },
        this.sim3dLabel = h('label', { class: 'check' }, this.sim3d, h('span', {}, '3D world window (Gazebo)')),
        this.simCamLabel = h('label', { class: 'check' }, this.simCam, h('span', {}, 'Camera window when a camera mission starts')),
        h('label', { class: 'check', title: 'After every mission has ended and all drones are landed and disarmed for 60 s' }, this.simAuto, h('span', {}, 'Stop the simulation when all missions end'))),
      h('div', { class: 'row', style: { marginTop: '10px', flexWrap: 'wrap' } }, this.simStart, this.simAddBtn, this.sim3dBtn, this.simCamBtn, this.simStop),
      this.simState, this.simAutoBox,
      h('details', {}, h('summary', { class: 'kicker', style: { cursor: 'pointer', marginTop: '6px' } }, 'Launcher output'), this.simLog));
    sim.listeners.add(() => this.renderSim());
    // The big start window (setup -> live stages -> ready); the work is done by this page.
    this.overlay = createSimOverlay({
      values: () => this.simValues(),
      setDrones: n => { this.simN.value = n; this.simValues(); },
      location: () => this.simLocation(true),
      useMyLocation: () => { const f = gcsPosition.fix; if (f) setLoc(f.lat, f.lon, 'Your location'); else toast('Location unknown', 'Allow location for this page in the browser, or use the map centre.', 'warn'); },
      useMapCentre: () => { const c = prefs.get('mapCenter', null); if (c) setLoc(c[0], c[1], 'Map centre'); else toast('No map position yet', 'Open the Plan or Operations map once, or type latitude/longitude in the Simulation panel.', 'warn'); },
      checkbox3d: () => h('input', { type: 'checkbox', checked: this.sim3d.checked, onchange: e => { this.sim3d.checked = e.target.checked; this.simValues(); } }),
      start: () => this.startSim(true),
      stop: () => this.stopSim(),
      add: () => this.addDrone(),
      gui: () => this.openGui(),
    });
  },
  simValues() {
    const lat = parseFloat(this.simLat.value), lon = parseFloat(this.simLon.value);
    const v = { drones: +this.simN.value, lat, lon, show3d: this.sim3d.checked, cameraOnMission: this.simCam.checked, engine: this.simEngine?.value || 'sih',
      people: Math.max(1, Math.min(200, Math.round(+this.simPeople.value || 50))) };
    prefs.set('simArena', v);
    return v;
  },
  /** Arena centre: typed, else this laptop's location, else the map centre, else the arena's own
   *  default (PX4's test field), so Start never fails for want of a location. */
  simLocation(withSource) {
    let lat = parseFloat(this.simLat.value), lon = parseFloat(this.simLon.value), source = 'chosen in the Simulation panel';
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) {
      const f = gcsPosition.fix, c = prefs.get('mapCenter', null);
      if (f) { [lat, lon, source] = [f.lat, f.lon, 'your location (this laptop)']; }
      else if (c) { [lat, lon, source] = [c[0], c[1], 'where the map is looking']; }
      else { [lat, lon, source] = [47.397742, 8.545594, 'arena default (no location yet: press My location or Map centre)']; }
    }
    return withSource ? { lat: +lat, lon: +lon, source } : [+lat, +lon];
  },
  async startSim(auto) {
    const [lat, lon] = this.simLocation(), v = this.simValues();
    const running = sim.status?.components?.px4;
    if (!auto && running && !(await confirmDialog('Restart the simulation?', `The running simulation stops and starts again with ${v.drones} drone(s) at ${lat.toFixed(5)}, ${lon.toFixed(5)}.`, { ok: 'Restart' }))) return false;
    try {
      // The camera window opens later, when a mission that uses the camera starts (Upload & start).
      // 3-4 Gazebo drones: no 3D window at start (halves the simulation speed on a laptop); open it later.
      const heavy = v.engine === 'gazebo' && v.drones >= 3 && v.show3d;
      await api('/api/sim/start', { drones: v.drones, home: [lat, lon, 0], show3d: v.engine === 'gazebo' && v.show3d && !heavy, cameras: false, engine: v.engine, people: v.people });
      if (heavy) toast('3D window not opened', `With ${v.drones} Gazebo drones the 3D window halves the simulation speed. The simulation runs in the background; open the window any time with "3D window".`, 'warn', 12000);
      api('/api/sim/auto_stop', { enabled: this.simAuto.checked }).catch(() => {});   // the operator's choice, every start
      this.simWasReady = false; this.simPaired = false; this.overlay?.setDrones(v.drones);
      if (!this.overlay?.isOpen) toast('Starting the simulation', `${v.drones} drone(s) at ${lat.toFixed(4)}, ${lon.toFixed(4)} — ${v.engine === 'sih' ? 'light simulator, about 30–60 s' : 'about 1–3 minutes'}.`, 'ok', 8000);
      refreshSim();
      return true;
    } catch (e) { toast('Simulation not started', e.message, 'bad', 9000); return false; }
  },
  async stopSim() {
    if (!(await confirmDialog('Stop the simulation?', 'PX4, the simulator (Gazebo or SIH), the simulated onboard software and the camera window are closed.', { ok: 'Stop', kind: 'danger' }))) return false;
    try { await api('/api/sim/stop', {}); toast('Stopping the simulation'); refreshSim(); return true; } catch (e) { toast('Stop failed', e.message, 'bad'); return false; }
  },
  async pairSim(quiet) {
    try { const r = await api('/api/sim/pair', {}); this.simPaired = true;
      if (!quiet) toast('Simulated drones added', `${r.added.join(', ')} — in the simulation aircraft list only.`, 'ok');
      if (!linkUp()) this.connect(); }
    catch (e) { if (!quiet) toast('Simulated drones not added', e.message, 'warn', 9000); }
  },
  async addDrone() {
    try {
      const r = await api('/api/sim/add', {});
      this.simN.value = r.drones; this.simValues(); this.overlay.setDrones(r.drones);
      toast(`Adding drone ${r.drones}`, 'It joins the same arena and Gazebo window; the others wait on the ground.', 'ok');
      refreshSim(); return true;
    } catch (e) { toast('Drone not added', e.message, 'warn', 9000); return false; }
  },
  async openGui() {
    try { await api('/api/sim/gui', {}); toast('Gazebo 3D window', 'Opening (it can take a few seconds).', 'ok'); }
    catch (e) { toast('3D window', e.message, 'warn'); }
  },
  async openCameras(manual) {
    if ((sim.status?.settings?.engine || this.simEngine?.value) === 'sih' && sim.status?.components?.px4) {
      if (manual) toast('No camera images in the light simulator', 'The simulated camera still finds the arena\'s people. Choose 3D (Gazebo) for camera images.', 'warn', 8000);
      return;
    }
    try { const r = await api('/api/sim/cameras', {}); if (manual || r.result === 'opened') toast('Drone camera window', r.result === 'opened' ? 'Opening in its own window.' : 'Already open.', 'ok'); }
    catch (e) { if (manual) toast('Camera window', e.message, 'warn'); }
  },
  renderSim() {
    if (!this.simPanel) return;
    const st = sim.status, comps = st?.components || {}, state = st?.state || (sim.error ? 'unavailable' : '…');
    const busy = state === 'starting' || state === 'stopping' || state === 'adding';
    this.simStart.disabled = busy; this.simStop.disabled = busy || !(comps.px4 || state === 'failed'); this.simCamBtn.disabled = !comps.px4;
    this.simStart.lastChild.textContent = comps.px4 ? 'Restart' : 'Start simulation';
    this.simAddBtn.disabled = busy || state === 'adding' || !comps['sitl-onboard'] || +(st?.settings?.drones || 1) >= 4;
    this.sim3dBtn.disabled = !comps.px4 || !!comps['gazebo-gui'];
    // Engine: what is installed, and what the running simulation uses (3D-only buttons hidden in Light).
    const engines = st?.engines || {}, runningEngine = comps.px4 ? (st?.settings?.engine || 'gazebo') : null;
    for (const o of this.simEngine.options) o.disabled = engines[o.value] === false;
    if (engines[this.simEngine.value] === false) { const ok = [...this.simEngine.options].find(o => !o.disabled); if (ok) this.simEngine.value = ok.value; }
    const light = (runningEngine || this.simEngine.value) === 'sih';
    for (const el of [this.sim3dBtn, this.simCamBtn, this.sim3dLabel, this.simCamLabel]) el.style.display = light ? 'none' : '';
    this.simEngineNote.textContent = runningEngine ? `running: ${runningEngine === 'sih' ? 'Light (PX4 SIH)' : '3D (Gazebo)'}`
      : engines.gazebo === false ? 'Gazebo not installed: Light only' : light ? 'real sensor fusion, QGC connects; no 3D view or camera images' : '3D view and drone camera images';
    const kind = state === 'running' ? 'ok' : state === 'failed' || state === 'unavailable' ? 'bad' : busy ? 'warn' : '';
    const parts = comps.px4 ? [`PX4 ${runningEngine === 'sih' ? 'SIH (light)' : '+ Gazebo'} ${comps.px4 ? 'on' : 'off'}`, `onboard ${comps['sitl-onboard'] ? 'on' : 'off'}`, `cameras ${comps['sim-cameras'] ? 'open' : 'closed'}`] : [];
    fill(this.simState, [h('div', { class: 'row', style: { marginTop: '8px', gap: '8px', flexWrap: 'wrap' } },
      h('span', { class: `dot ${kind}` }), h('b', {}, { running: 'Running', starting: 'Starting…', adding: 'Adding a drone…', stopping: 'Stopping…', failed: 'Failed', idle: 'Not running' }[state] || state),
      h('span', { class: 'muted', style: { fontSize: '12px' } }, sim.error || st?.message || ''),
      parts.length ? h('span', { class: 'faint', style: { fontSize: '11.5px' } }, parts.join(' · ')) : null),
      comps.px4 ? hint(h('span', {}, 'Next: Plan → ', h('b', {}, 'Use arena as search area'), ', pick a mission, then Upload & start. The camera window opens with a camera mission.')) : null]);
    this.simLog.textContent = (st?.log || []).join('\n');
    this.renderAutoStop(st, comps);
    // Ready (or found running after a GCS restart): add the simulated drones to the simulation
    // list and open the UDP link, once, without any typing.
    const ready = state === 'running' && !!comps['sitl-onboard'];
    // Another GCS window switched the server to Field mode: never touch the link from here.
    const fieldElsewhere = store.state?.link_mode === 'real';
    if (fieldElsewhere && store.mode === 'sim') this.simState.append(hint('The GCS link is in Field mode (another GCS window chose Field radio). Click Simulation (SITL) here to use the simulation again.', 'warn'));
    if (ready && store.mode === 'sim' && !fieldElsewhere) {
      const ids = new Set(store.fleet.map(d => d.drone_id));
      const want = +(st?.settings?.drones || 0);
      const wanted = new Set([...Array(want).keys()].map(i => 'drone' + i));
      const missing = !want || [...wanted].some(id => !ids.has(id)) || [...ids].some(id => !wanted.has(id));
      if (missing && !this.simPairing && Date.now() - (this.simPairedAt || 0) > 10000) { this.simPairedAt = Date.now(); this.simPairing = true; this.pairSim(true).finally(() => { this.simPairing = false; }); }
      else {
        // The simulated radio is UDP 14555. A link on 14550 (PX4's own port, the server default)
        // shows PX4's heartbeat and looks fine, but no drone answers there.
        const conn = store.state?.connection || {};
        const wrong = conn.type !== 'udp' || !/:14555$/.test(String(conn.target || ''));
        if ((wrong || !linkUp()) && !this.simLinking) {
          this.simLinking = true; this.udpHost.value = '127.0.0.1'; this.udpPort.value = 14555;
          this.connect().finally(() => { setTimeout(() => { this.simLinking = false; }, 8000); });
        }
      }
    }
    this.simWasReady = ready;
  },
  /** Auto-stop line: countdown with "Keep running", or what it is still waiting for. */
  renderAutoStop(st, comps) {
    const auto = st?.auto_stop;
    if (!auto) { fill(this.simAutoBox, []); return; }
    if (document.activeElement !== this.simAuto) this.simAuto.checked = !!auto.enabled;
    let line = null;
    if (comps.px4 && auto.enabled && !auto.skip && auto.stops_in_s != null) {
      line = hint(h('span', {}, h('b', {}, 'All missions ended'), ` and every drone is landed: PX4 SITL and Gazebo stop in ${auto.stops_in_s} s. `,
        h('button', { class: 'btn sm', onclick: () => api('/api/sim/auto_stop', { keep_running: true }).then(() => toast('Simulation keeps running', 'Auto-stop is off until the next simulation start.', 'ok')).catch(e => toast('Not changed', e.message, 'bad')) }, 'Keep running')), 'warn');
    } else if (comps.px4 && auto.enabled && auto.skip) {
      line = h('div', { class: 'faint', style: { fontSize: '11.5px', marginTop: '4px' } }, 'Auto-stop skipped for this simulation (Keep running).');
    } else if (comps.px4 && auto.enabled && auto.mission_seen && auto.waiting) {
      line = h('div', { class: 'faint', style: { fontSize: '11.5px', marginTop: '4px' } }, `Auto-stop waits: ${auto.waiting}.`);
    }
    fill(this.simAutoBox, line ? [line] : []);
  },
  fillPorts() {
    const keep = this.port.value || prefs.get('port', '');
    this.port.replaceChildren(...(store.ports.length ? store.ports : [{ device: '/dev/ttyUSB0', description: 'not detected' }]).map(p =>
      h('option', { value: p.device }, `${p.device}${p.description && p.description !== 'n/a' ? ' — ' + p.description : ''}`)));
    if (keep) this.port.value = keep;
  },
  /** silent: the page follows the server. quiet: tells the server, without messages (the program decided, not the user). */
  setMode(mode, silent, quiet) {
    store.mode = mode; prefs.set('mode', mode);
    // Simulation and Field have separate aircraft lists AND links on the GCS server. Only a click
    // changes the server's mode; a page that loads adopts the server's mode (see update()), so an old
    // tab can never close the field radio link.
    if (!silent) api('/api/fleet/use', { mode }).then(r => {
      if (r.note && r.changed) toast('Aircraft list damaged', r.note, 'bad', 20000);
      if (quiet) return;
      if (r.changed) toast(mode === 'sim' ? 'Simulation aircraft' : 'Field aircraft', `Using the ${mode === 'sim' ? 'simulation' : 'field'} aircraft list.`);
      if (r.link_closed) toast('Link closed', `${mode === 'sim' ? 'Simulation' : 'Field'} mode closed the ${r.link_closed}.`, 'warn', 8000);
    }).catch(e => toast('Mode not switched on the GCS', e.message, 'warn', 9000));
    this.modeSeg.querySelectorAll('button').forEach(b => b.classList.toggle('active', b.dataset.mode === mode));
    const sim = mode === 'sim';
    this.udpBox.style.display = sim ? '' : 'none'; this.showFieldLink();
    // Simulated drones are added by the simulation itself: no ID / token form in Simulation.
    this.manual.style.display = this.manualSep.style.display = sim ? 'none' : '';
    if (sim && +this.udpPort.value !== 14555) { this.udpPort.value = 14555; this.udpHost.value = '127.0.0.1'; }
    fill(this.simHost, sim ? [this.simPanel] : []);
    this.simChecked = 0; this.update(store);
    if (sim) { watchSim(); if (!silent) refreshSim().then(async () => {
      const c = sim.status?.components || {}, state = sim.status?.state;
      if (!c.px4 && state !== 'starting' && state !== 'stopping') { if (await this.startSim(true)) this.overlay.open(true); }
      else this.overlay.open();
    }); }
    if (!silent && !quiet) toast(sim ? 'Simulation mode' : 'Field mode', sim ? 'Simulated drones on this laptop.' : this.fieldLink === 'udp' ? 'Link over Ethernet (UDP).' : 'Link over the serial telemetry radio.');
  },
  /** Search every network of this laptop for drones (their onboard panels); HM30 cable first. */
  async findDrones(manual) {
    if (this.finding) return this.found || [];
    this.finding = true; this.findBtn.classList.add('busy');
    if (manual) fill(this.findList, [h('p', { class: 'faint' }, 'Searching the HM30 cable and Wi-Fi …')]);
    try { this.found = (await api('/api/drones/find' + (manual ? '' : '?cached'))).drones || []; }
    catch (e) { this.found = []; if (manual) toast('Find drone', e.message, 'warn'); }
    finally { this.finding = false; this.findBtn.classList.remove('busy'); }
    this.renderFound();
    return this.found;
  },
  renderFound() {
    const list = this.found || [];
    fill(this.findList, !list.length
      ? [h('p', { class: 'faint' }, 'No drone found. Is it powered (it needs about a minute to start) and is the HM30 cable or Wi-Fi connected?')]
      : list.map(d => h('div', { class: 'row', style: { gap: '8px', alignItems: 'center', marginTop: '6px' } },
          h('span', { class: `dot ${d.fc_connected ? 'ok' : 'warn'}`, title: d.fc_connected ? 'flight controller connected' : 'flight controller not connected' }),
          h('b', {}, d.drone_id || 'drone'), h('span', { class: 'mono' }, d.address),
          h('span', { class: 'faint' }, `system ${d.system_id ?? '?'} · ${d.siyi ? 'HM30 cable' : d.routed ? 'HM30 on your router' : d.wired ? 'Ethernet' : 'Wi-Fi (bench only)'}`
            + (d.also?.length ? ` · also at ${d.also.join(', ')}` : '')),
          h('button', { class: 'btn sm primary', style: { marginLeft: 'auto' }, onclick: () => this.useDrone(d) }, 'Connect'))));
  },
  async useDrone(d) {
    this.ethHost.value = d.address; this.ethPort.value = d.port || 14550; this.ethListen.value = d.listen_port || 14551;
    this.setFieldLink('udp'); await this.connect();
  },
  /** No heartbeat for 6 s on the Ethernet link: search, and connect by itself when exactly one drone is on the
   *  HM30 cable / wired network (a wrong saved IP or a changed address then fixes itself). */
  autoFind(up) {
    if (store.mode === 'sim' || this.fieldLink !== 'udp') { this.downSince = null; return; }
    const now = Date.now();
    if (up) { this.downSince = null; return; }
    this.downSince = this.downSince || now;
    if (now - this.downSince < 6000 || now - (this.autoAt || 0) < 20000) return;
    this.autoAt = now;
    this.findDrones(false).then(list => {
      const wired = list.filter(d => d.siyi || d.wired || d.routed);
      if (wired.length === 1 && !linkUp()) {
        toast('Drone found', `${wired[0].drone_id} at ${wired[0].address} ${wired[0].routed ? 'on your router' : 'on the HM30 cable'}, connecting.`, 'ok');
        this.useDrone(wired[0]);
      }
    });
  },
  /** Field link: serial radio or Ethernet (UDP). Only changes the form; Open link uses it. */
  setFieldLink(kind, silent) {
    this.fieldLink = kind === 'udp' ? 'udp' : 'serial'; if (!silent) prefs.set('fieldLink', this.fieldLink);
    this.showFieldLink();
  },
  showFieldLink() {
    const field = store.mode !== 'sim', udp = this.fieldLink === 'udp';
    this.linkSeg.style.display = field && features.has('serial') && features.has('network') ? '' : 'none';
    this.camBtn.style.display = this.rawBtn.style.display = field && udp ? '' : 'none';   // video needs the IP link
    this.linkSeg.querySelectorAll('button').forEach(b => b.classList.toggle('active', b.dataset.link === this.fieldLink));
    this.serialFields.style.display = field && !udp ? '' : 'none';
    this.ethFields.style.display = field && udp ? '' : 'none';
    this.findBox.style.display = field && udp ? '' : 'none';
    if (field && udp && !this.found) this.findDrones(false);
    fill(this.modeHelp, !field ? [] : udp
      ? [hint(h('span', {}, 'Plug the laptop into the IP radio\'s ground unit (e.g. SIYI HM30 LAN) and give it an address on that network (e.g. 192.168.144.30). On each Pi set ', h('b', {}, 'GCS link: UDP'), ' to this laptop\'s address, port 14551, and read its ', h('b', {}, 'pairing token'), '.'))]
      : [hint(h('span', {}, 'Plug in the GCS radio. On each Pi open the onboard GUI, connect its FC and GCS radio, and read its ', h('b', {}, 'pairing token'), '.'))]);
  },
  async connect() {
    const b = this.connectBtn; b.classList.add('busy');
    try {
      const body = store.mode === 'sim'
        ? { type: 'udp', host: this.udpHost.value.trim(), port: +this.udpPort.value, listen_port: +this.listen.value }
        : this.fieldLink === 'udp'
          ? { type: 'udp', host: this.ethHost.value.trim(), port: +this.ethPort.value, listen_port: +this.ethListen.value }
          : { type: 'serial', port: this.port.value, baud: +this.baud.value };
      if (store.mode !== 'sim' && body.type === 'udp') {
        if (!/^\d{1,3}(\.\d{1,3}){3}$/.test(body.host)) throw new Error('Enter the drone\'s IP address, e.g. 192.168.144.20');
        prefs.set('ethHost', body.host); prefs.set('ethPort', body.port); prefs.set('ethListen', body.listen_port);
      }
      if (store.mode === 'sim') { prefs.set('udpHost', body.host || '127.0.0.1'); prefs.set('udpPort', +this.udpPort.value); prefs.set('listenPort', +this.listen.value); }
      prefs.set('port', this.port.value); prefs.set('baud', +this.baud.value);
      await api('/api/connect', body);
      toast('Link opened', body.type === 'udp' ? `UDP ${body.host}:${body.port}, listening on ${body.listen_port}` : `${body.port} @ ${body.baud} baud`, 'ok');
    } catch (e) { toast('Could not open link', e.message, 'bad', 9000); } finally { b.classList.remove('busy'); }
  },
  async disconnect() { try { await api('/api/disconnect', {}); toast('Link closed'); } catch (e) { toast('Close failed', e.message, 'bad'); } },
  async addAircraft() {
    const f = this.form, b = this.addBtn; b.classList.add('busy');
    try {
      await api('/api/fleet/profile', { drone_id: f.id.value.trim(), label: f.label.value.trim() || f.id.value.trim(), transport: 'mavlink', system_id: +f.sys.value, token: f.token.value.trim() });
      toast('Aircraft added', `${f.id.value} · system ID ${f.sys.value}`, 'ok'); f.token.value = '';
    } catch (e) { toast('Could not add aircraft', e.message, 'bad'); } finally { b.classList.remove('busy'); }
  },
  async remove(d) {
    if (!(await confirmDialog(`Remove ${d.label}?`, 'The GCS forgets this aircraft and its token. Nothing is sent to the aircraft.', { ok: 'Remove', kind: 'danger' }))) return;
    try { await api('/api/fleet/remove', { drone_id: d.drone_id }); toast(`${d.label} removed`); } catch (e) { toast('Remove failed', e.message, 'bad'); }
  },
  refreshSim() {
    // Simulated aircraft are added exactly like real ones (ID, system ID, pairing token): the GCS
    // never reads the onboard computer's files, so the same steps work with a Pi over the radio.
    fill(this.simBox, []); this.simKey = null;
  },
  // ---------- Nearby drones (2026-12-03): automatic discovery + pairing (AXP1, GCS server pairing_discovery) ----------
  // The GCS keeps asking every drone on the open link and at the addresses below; drones paired with this GCS
  // answer with their connection data and appear here with a Connect button. First time: the drone's panel PIN.
  buildNearby() {
    this.nbTarget = h('input', { placeholder: '192.168.144.20  or  192.168.144.255  or  IP:port',
      onkeydown: e => { if (e.key === 'Enter') this.addTarget(); } });
    this.nbTargets = h('div', { class: 'row', style: { flexWrap: 'wrap', gap: '6px', marginTop: '6px' } });
    this.nbPin = h('input', { type: 'password', placeholder: 'panel PIN of the drone(s)', autocomplete: 'off', style: { maxWidth: '220px' },
      onkeydown: e => { if (e.key === 'Enter') this.pairPin(); } });
    this.nbPinBtn = h('button', { class: 'btn sm', onclick: () => this.pairPin() }, h('span', { html: icon('link') }), 'Pair');
    this.nbAllBtn = h('button', { class: 'btn sm primary', onclick: () => this.connectAllFound() }, h('span', { html: icon('plus') }), 'Connect all available');
    this.nbList = h('div', { style: { marginTop: '8px' } });
    this.nbWho = h('small', { class: 'faint mono' });
    const body = h('div', { class: 'nearby' },
      h('div', { class: 'fields', style: { gridTemplateColumns: '1fr' } },
        h('label', { class: 'field' }, 'Drone network addresses (HM30 / Ethernet)',
          h('div', { class: 'row', style: { gap: '6px' } }, this.nbTarget, h('button', { class: 'btn sm', onclick: () => this.addTarget() }, h('span', { html: icon('plus') }), 'Add')),
          h('small', {}, 'each drone\'s IP, IP:port, or the network\'s broadcast address — the open link (radio or UDP) is always asked too'))),
      this.nbTargets, this.nbList,
      h('div', { class: 'sep', style: { margin: '10px 0' } }),
      h('div', { class: 'row', style: { gap: '8px', alignItems: 'center', flexWrap: 'wrap' } },
        h('b', { style: { fontSize: '12.5px' } }, 'First time with a drone:'), this.nbPin, this.nbPinBtn,
        h('small', { class: 'faint' }, 'the drone stores this GCS; afterwards it is found by itself. Adding a drone by hand with its token pairs it too.')));
    return card({ title: 'Nearby drones', sub: 'found automatically on the link and the drone networks · connect with one click', ic: 'drone', accent: 'amber', cls: 'span-all',
      right: h('div', { class: 'row', style: { gap: '8px', alignItems: 'center' } }, this.nbWho,
        h('button', { class: 'btn sm ghost', title: 'Ask now', onclick: () => api('/api/pairing/discover', {}).then(() => setTimeout(() => this.loadNearby(true), 900)).catch(e => toast('Search', e.message, 'warn')), html: icon('refresh') })) }, body);
  },
  async loadNearby(force) {
    const now = Date.now(); if (!force && now - (this.nbAt || 0) < 2000) return; this.nbAt = now;
    try { this.nearby = await api('/api/pairing'); } catch (e) { fill(this.nbList, [h('p', { class: 'faint' }, 'Nearby drones: ' + e.message)]); return; }
    this.renderNearby();
  },
  renderNearby() {
    const n = this.nearby || { drones: [], targets: [] };
    this.nbWho.textContent = n.gcs_name ? `this GCS: ${n.gcs_name} · ${n.gcs_id}` : '';
    // Pairing results as toasts, once each.
    for (const m of n.messages || []) { if (m.time > (this.nbSeen || 0)) { this.nbSeen = m.time; if (this.nbPrimed) toast('Drone paired', m.text, 'ok'); } }
    this.nbPrimed = true;
    const tKey = (n.targets || []).join('|');
    if (tKey !== this.nbTKey) {
      this.nbTKey = tKey;
      fill(this.nbTargets, (n.targets || []).map(t => h('span', { class: 'badge', style: { gap: '6px' } }, h('span', { class: 'mono' }, t),
        h('button', { class: 'btn sm ghost', style: { padding: '0 4px', minHeight: '0' }, title: 'Remove', onclick: () => this.setTargets((this.nearby.targets || []).filter(x => x !== t)) }, '✕'))));
    }
    const label = { available: ['Available — can connect', 'ok'], connected: ['Connected', 'ok'], not_paired: ['Not paired with this GCS', 'warn'] };
    const rows = (n.drones || []).map(d => {
      const [text, kind] = d.conflict ? ['ID in use: another token', 'bad'] : label[d.status] || [d.status, ''];
      const via = d.via === 'link' ? (store.mode === 'sim' ? 'simulated link' : 'telemetry link') : d.via === 'udp' ? `${d.host}` : `link + ${d.host}`;
      return h('tr', {},
        h('td', {}, h('b', {}, d.drone_id)), h('td', { class: 'mono' }, d.system_id), h('td', { class: 'mono faint' }, via),
        h('td', {}, badge(text, kind)), h('td', { class: 'mono faint' }, `${d.age_s.toFixed(0)} s`),
        h('td', { style: { textAlign: 'right' } }, d.status === 'available'
          ? h('button', { class: 'btn sm primary', onclick: e => this.connectFound(d, e.currentTarget) }, d.conflict ? 'Replace' : 'Connect') : null));
    });
    const avail = (n.drones || []).filter(d => d.status === 'available' && !d.conflict);
    this.nbAllBtn.style.display = avail.length > 1 ? '' : 'none';
    const empty = !n.enabled ? 'Discovery is off.'
      : (n.link_open || (n.targets || []).length) ? 'Searching… drones answer within a few seconds once they are powered and on the link or network.'
      : 'Open the telemetry link, or add a drone network address above, to search for drones.';
    fill(this.nbList, rows.length
      ? [h('table', { class: 'table' }, h('thead', {}, h('tr', {}, ...['Drone', 'SYS', 'Found via', 'Status', 'Heard', ''].map(x => h('th', {}, x)))), h('tbody', {}, ...rows)),
         h('div', { class: 'row', style: { marginTop: '6px' } }, this.nbAllBtn)]
      : [h('p', { class: 'faint', style: { margin: '6px 0' } }, empty)]);
  },
  async setTargets(targets) {
    try { this.nearby = await api('/api/pairing/targets', { targets }); this.renderNearby(); }
    catch (e) { toast('Address not saved', e.message, 'bad'); }
  },
  addTarget() {
    const t = this.nbTarget.value.trim(); if (!t) return;
    const list = [...(this.nearby?.targets || [])]; if (!list.includes(t)) list.push(t);
    this.setTargets(list).then(() => { if ((this.nearby?.targets || []).includes(t)) this.nbTarget.value = ''; });
  },
  async pairPin() {
    const pin = this.nbPin.value.trim(); if (!pin) { toast('Panel PIN', 'Enter the PIN shown on the drone\'s onboard panel.', 'warn'); return; }
    this.nbPinBtn.classList.add('busy');
    try { const r = await api('/api/pairing/pin', { pin }); this.nbPin.value = '';
      toast('Pairing request sent', `Asked ${r.sent} link(s)/address(es). Drones with this PIN appear as Available in a few seconds.`, 'ok');
      setTimeout(() => this.loadNearby(true), 1500); setTimeout(() => this.loadNearby(true), 4000); }
    catch (e) { toast('Pairing not sent', e.message, 'bad'); } finally { this.nbPinBtn.classList.remove('busy'); }
  },
  async connectFound(d, btn) {
    if (d.conflict && !(await confirmDialog(`Replace ${d.drone_id}?`, `The aircraft list already has ${d.drone_id} with another token. Use the drone that answered now?`, { ok: 'Replace' }))) return;
    btn?.classList.add('busy');
    try { const r = await api('/api/pairing/connect', { key: d.key });
      toast(`${r.drone_id} connected`, `system ID ${r.system_id}${r.link_opened ? ` · link opened to ${r.link_opened}` : ''}`, 'ok'); this.loadNearby(true); return true; }
    catch (e) { toast(`${d.drone_id} not connected`, e.message, 'bad', 9000); return false; } finally { btn?.classList.remove('busy'); }
  },
  async connectAllFound() {
    const list = (this.nearby?.drones || []).filter(d => d.status === 'available' && !d.conflict);
    let ok = 0; for (const d of list) if (await this.connectFound(d)) ok++;
    toast('Connect all', `${ok} of ${list.length} drone(s) connected.`, ok === list.length ? 'ok' : 'warn');
  },
  /** Networks card (2026-11-20): every network on this laptop with a plain name, which one carries the drone
   *  telemetry, and which devices on the drone's SIYI network answer. Field mode only; refreshed every 5 s. */
  networksCard() {
    this.netBody = h('div');
    return card({ title: 'Networks', sub: 'this laptop · drone network · which one carries the telemetry', ic: 'link', accent: 'teal', cls: 'span-all',
      right: h('button', { class: 'btn sm ghost', title: 'Refresh', onclick: () => this.loadNetworks(true), html: icon('refresh') }) }, this.netBody);
  },
  async loadNetworks(force) {
    if (store.mode === 'sim') { this.netCard.style.display = 'none'; return; }
    this.netCard.style.display = '';
    const now = Date.now(); if (!force && now - (this.netAt || 0) < 5000) return; this.netAt = now;
    let d; try { d = await api('/api/networks'); } catch (e) { fill(this.netBody, [h('p', { class: 'faint' }, 'Networks: ' + e.message)]); return; }
    const mark = on => on ? h('b', { style: { color: 'var(--ok)' } }, ' ← drone telemetry') : null;
    const ifRows = d.interfaces.map(i => h('tr', {},
      h('td', {}, h('span', { class: `dot ${i.up && i.addresses.length ? 'ok' : 'bad'}` }), ' ', h('b', {}, i.label), mark(i.telemetry)),
      h('td', { class: 'mono' }, i.device + (i.connection ? ` · ${i.connection}` : '')),
      h('td', { class: 'mono' }, i.addresses.join(', ') || '—'),
      h('td', { class: 'mono' }, i.up ? (i.speed_mbps ? `${i.speed_mbps} Mbit/s` : 'up') : 'no link')));
    const tbl = (head, rows) => h('table', { class: 'tbl' }, h('thead', {}, h('tr', {}, ...head.map(t => h('th', {}, t)))), h('tbody', {}, ...rows));
    fill(this.netBody, [
      h('div', { class: 'kicker' }, 'This laptop'), tbl(['Network', 'Interface', 'Address', 'Link'], ifRows),
      d.telemetry?.via ? h('p', { class: 'faint' }, 'Drone telemetry via ' + d.telemetry.via) : null,
      ...this.ethernetView(d.ethernet, mark, tbl, d.telemetry),
      ...this.fcView(tbl)]);
  },
  /** Flight controller, shown apart (2026-12-10, user): it is on the drone only, wired to the drone computer and
   *  talking micro XRCE-DDS. Its state comes from each drone's own report. */
  fcView(tbl) {
    const drones = store.fleet || [];
    if (!drones.length) return [];
    return [h('div', { class: 'kicker', style: { marginTop: '12px' } }, 'Flight controller (on the drone only)'),
      tbl(['Drone', 'Flight controller link', 'State'], drones.map(dr => {
        const fc = linksOf(dr).fc || {}, st = fc.status || {}, ok = !!st.nav;
        return h('tr', {},
          h('td', {}, h('span', { class: `dot ${ok ? 'ok' : isFresh(dr) ? 'bad' : 'warn'}` }), ' ', h('b', {}, dr.label || dr.drone_id)),
          h('td', { class: 'faint' }, 'PX4 192.168.1.10 ⇄ drone computer 192.168.1.50 : UDP 8888 (micro XRCE-DDS), Ethernet inside the drone'),
          h('td', { class: 'mono' }, !isFresh(dr) ? 'drone not reporting' : ok ? `connected · ${st.nav}${st.arming ? ' · ' + st.arming : ''}` : 'NO DATA from the flight controller'));
      }))];
  },
  /** Every device on each wired network with a link (2026-12-09): found by the GCS's background scan, named from
   *  the known AERIXIS addresses, the services they offer, their host name and their network card's maker. */
  ethernetView(e, mark, tbl, telemetry) {
    if (!e) return [];
    const host = telemetry?.type === 'udp' ? String(telemetry.target || '').split(':')[0] : '';
    const at = e.at ? new Date(e.at * 1000).toLocaleTimeString([], { hour12: false }) : null;
    const head = h('div', { class: 'kicker', style: { marginTop: '12px' } }, 'Devices on the Ethernet cable',
      h('span', { class: 'faint', style: { marginLeft: '8px', textTransform: 'none', letterSpacing: 0 } },
        e.scanning ? 'scanning…' : at ? `scanned ${at} · every 30 s and when the network changes` : ''));
    if (!e.networks.length) return [head, h('p', { class: 'faint' }, e.scanning ? 'Looking for devices on the cable…'
      : 'No Ethernet cable with a link: plug in the HM30 (best with the USB-C LAN adapter).')];
    return [head, ...e.networks.flatMap(n => [
      h('div', { class: 'faint', style: { margin: '6px 0 2px' } }, h('b', {}, n.label), ` · ${n.device} · ${n.network}`,
        n.note ? ` · ${n.note}` : '', ` · ${n.devices.filter(x => !x.missing).length} device(s)`),
      n.devices.length ? tbl(['Device', 'Address', 'What it is', 'Network card (maker · MAC)', 'Answers'], n.devices.map(x => h('tr', {},
        h('td', {}, h('span', { class: `dot ${x.ms != null ? 'ok' : x.missing ? 'bad' : 'warn'}` }), ' ', h('b', {}, x.name), mark(x.ip === host)),
        h('td', { class: 'mono' }, x.ip), h('td', { class: 'faint' }, x.detail || '—'),
        h('td', { class: 'mono faint' }, [x.vendor, x.mac].filter(Boolean).join(' · ') || '—'),
        h('td', { class: 'mono' }, x.ms != null ? `${x.ms} ms` : x.missing ? 'missing' : 'seen, no ping'))))
        : h('p', { class: 'faint' }, 'No device answered on this cable.')])];
  },
  /** Link quality readout: bar, percentage, packets lost of received in the window. */
  lqView(q, systems) {
    if (q == null) return '—';
    const got = systems.reduce((a, v) => a + (v.link_rx || 0), 0), lost = systems.reduce((a, v) => a + (v.link_lost || 0), 0);
    return h('span', { class: 'lq' }, h('span', { class: `lq-bar ${lqClass(q)}`, style: { '--p': q + '%' } }, h('i')),
      h('b', { class: lqClass(q) }, `${q}%`), h('small', { class: 'faint' }, `${lost} lost of ${got + lost} in 10 s`));
  },
  update(s) {
    // Follow the GCS server's mode (set by the last click in any GCS window, or start_field.sh).
    // A server that has no mode yet takes this page's saved one.
    const serverMode = s.state?.link_mode;
    if (s.stateOk && serverMode === undefined && !this.modeClaimed) { this.modeClaimed = true; api('/api/fleet/use', { mode: store.mode }).catch(() => {}); }
    else if (serverMode && serverMode !== store.mode && this.root) { this.setMode(serverMode, true); return; }
    const st = s.state || {}, t = st.traffic || {}, conn = st.connection || {}, up = linkUp(), drones = s.fleet;
    this.camBtn.sync(); if (store.mode === 'sim') this.rawBtn.sync();
    this.loadNetworks();
    this.loadNearby();
    this.moreLinks.update(st);
    this.autoFind(linkUp());
    // Only an open link: a closed one says "Disconnected", and 127.0.0.1 was the simulation's.
    if (!this.linkSynced && store.mode !== 'sim' && (conn.type === 'serial' || (conn.type === 'udp' && /^(?!127\.)\d+(\.\d+){3}:\d+$/.test(conn.target || '')))) {
      this.linkSynced = true;
      if (conn.type !== this.fieldLink) this.setFieldLink(conn.type, true);
      if (conn.type === 'udp' && conn.target) { const [host, port] = conn.target.split(':'); this.ethHost.value = host; if (port) this.ethPort.value = port; if (conn.listen_port) this.ethListen.value = conn.listen_port; }
    }
    // Radio capacity: 10 bits per byte on a UART; UDP has none worth showing.
    const capacity = conn.type === 'serial' && conn.baud && !(st.links || []).length ? conn.baud / 10 / 1024 : null;
    const load = capacity ? Math.round(100 * ((t.rx_rate || 0) + (t.tx_rate || 0)) / capacity) : null;
    fill(this.linkStatus, [
      h('dt', {}, 'State'), h('dd', {}, h('span', { class: 'row', style: { justifyContent: 'flex-end', gap: '6px' } }, h('span', { class: `dot ${up ? 'ok' : s.stateOk ? 'warn' : 'bad'}` }), up ? 'heartbeat OK' : s.stateOk ? 'no heartbeat' : 'GCS server offline')),
      h('dt', {}, 'Transport'), h('dd', {}, conn.type ? `${conn.type.toUpperCase()} ${conn.target || ''}${conn.baud ? ' @ ' + conn.baud : ''}${conn.listen_port ? ' · rx :' + conn.listen_port : ''}` : 'closed'),
      h('dt', {}, 'Heartbeat'), h('dd', {}, `${st.heartbeat_hz ?? 0} Hz · ${st.heartbeat_age ?? '—'} s`),
      // Link quality (2026-11-19): packets from the aircraft that arrived, from MAVLink sequence gaps, last 10 s.
      h('dt', {}, 'Link quality'), h('dd', {}, this.lqView(st.link_quality, Object.values(st.systems || {}))),
      ...(Object.keys(st.systems || {}).length > 1 ? Object.entries(st.systems).flatMap(([sid, v]) => [h('dt', {}, `· system ${sid}`),
        h('dd', {}, `${v.link_pct ?? '—'}% · ↓${kbps(v.rx_rate)} KB/s`)]) : []),
      h('dt', {}, 'Speed ↓ / ↑'), h('dd', {}, `${kbps(t.rx_rate)} / ${kbps(t.tx_rate)} KB/s`),
      capacity ? h('dt', {}, 'Radio load') : null, capacity ? h('dd', { style: { color: load > 80 ? 'var(--bad)' : load > 60 ? 'var(--warn)' : '' } }, `${load}% of ${capacity.toFixed(1)} KB/s`) : null]);
    const anyFresh = drones.some(isFresh), anyRos = drones.some(d => (d.data?.ros?.count || 0) > 0), anyPx4 = drones.some(d => rescueOf(d)?.vehicle?.connected);
    const nodes = [
      ['GCS server', s.stateOk ? 'running' : 'offline', s.stateOk ? 'on' : 'off'],
      [store.mode === 'sim' ? 'UDP link' : conn.type === 'udp' ? 'Ethernet link (UDP)' : 'Telemetry radio', up ? `${st.heartbeat_hz} Hz heartbeat` : 'no heartbeat', up ? 'on' : s.stateOk ? 'half' : ''],
      ['Mission managers', drones.length ? `${drones.filter(isFresh).length}/${drones.length} answering` : 'no aircraft', anyFresh ? (drones.every(isFresh) ? 'on' : 'half') : drones.length ? 'off' : ''],
      ['AERIXIS core', anyRos ? `${drones.filter(d => (d.data?.ros?.count || 0) > 5).length}/${drones.length} up` : '—', anyRos ? 'on' : ''],
      ['PX4', anyPx4 ? `${drones.filter(d => rescueOf(d)?.vehicle?.connected).length}/${drones.length} connected` : '—', anyPx4 ? 'on' : ''],
    ];
    fill(this.pipe, nodes.map(([b, small, cls]) => h('div', { class: `pnode ${cls}` }, h('b', {}, b), h('small', {}, small))));
    // Rows are kept per aircraft and only their cells refreshed: the remove button stays put.
    this.rows ||= new Map();
    const rows = drones.map(d => {
      const fresh = isFresh(d), r = rescueOf(d), id = d.drone_id;
      let row = this.rows.get(id);
      if (!row) {
        row = h('tr'); row._cells = [0, 1, 2, 3, 4, 5].map(() => h('td'));
        row._remove = h('button', { class: 'btn sm ghost', title: 'Remove from GCS', onclick: () => this.remove(store.drone(id)) }, '✕');
        row.append(...row._cells, h('td', {}, row._remove)); this.rows.set(id, row);
      }
      const c = row._cells;
      fill(c[0], [h('b', {}, d.label), ' ', h('span', { class: 'faint mono' }, id), d.error ? h('div', { style: { color: 'var(--bad)', fontSize: '11px' } }, d.error) : null]);
      c[1].className = 'mono'; c[1].textContent = String(d.endpoint || '').replace('mavlink://', '');
      fill(c[2], [badge(fresh ? 'CONNECTED' : d.connection, fresh ? 'ok' : d.connection === 'ERROR' || d.connection === 'DISCONNECTED' ? 'bad' : 'warn')]);
      c[3].className = 'mono'; c[3].textContent = d.data?.ros?.count ?? '—';
      fill(c[4], [r?.vehicle ? badge(r.vehicle.armed ? 'ARMED' : r.vehicle.connected ? 'ok' : 'no FC', r.vehicle.armed ? 'warn' : r.vehicle.connected ? 'ok' : 'bad') : '—']);
      c[5].className = 'mono faint'; c[5].textContent = fmtAge(d.age_s);
      row._remove.disabled = !!d.data?.active;
      return row;
    });
    for (const id of [...this.rows.keys()]) if (!drones.some(d => d.drone_id === id)) this.rows.delete(id);
    if (!this.tableEl) { this.tbody = h('tbody'); this.tableEl = h('table', { class: 'table' }, h('thead', {}, h('tr', {}, ...['Aircraft', 'SYS', 'Onboard', 'Core', 'PX4', 'Age', ''].map(x => h('th', {}, x)))), this.tbody); }
    fill(this.tbody, rows);
    const none = store.mode === 'sim' ? 'The simulated drones appear here by themselves once the simulation is ready.' : 'No aircraft yet — connect one from Nearby drones, or add it with its pairing token below.';
    if (!this.noneEl) this.noneEl = h('p', { class: 'muted', style: { margin: '4px 0' } });
    this.noneEl.textContent = none;
    fill(this.table, [drones.length ? this.tableEl : this.noneEl]);
    this.refreshSim();
    // architecture panel for the selected aircraft
    if (!drones.some(d => d.drone_id === this.archSel)) this.archSel = drones[0]?.drone_id;
    const tabKey = drones.map(d => d.drone_id + isFresh(d)).join() + this.archSel;
    if (tabKey !== this.archTabKey) {
      this.archTabKey = tabKey;
      fill(this.archTabs, drones.map(d => h('button', { class: d.drone_id === this.archSel ? 'active' : '', onclick: () => { this.archSel = d.drone_id; this.update(store); } },
        h('span', { class: `dot ${isFresh(d) ? 'ok' : 'bad'}` }), d.label)));
    }
    const sel = store.drone(this.archSel);
    if (sel) { const el = archPanel(sel, this.archPanels.get(sel.drone_id)); this.archPanels.set(sel.drone_id, el); fill(this.archBox, [el]); }
    else fill(this.archBox, [h('p', { class: 'faint' }, 'Add an aircraft to see its link chain.')]);
    this.done = up && anyFresh;
  },
  leaveWarnings(s) {
    const out = [];
    if (!s.stateOk) out.push('The GCS server is not responding.');
    else if (!linkUp()) out.push('Telemetry link has no heartbeat — open the link first.');
    if (!s.fleet.length) out.push('No aircraft added yet.');
    for (const d of s.fleet) if (!isFresh(d)) out.push(`${d.label}: onboard status not answering (${d.error || d.connection}).`);
    return out;
  },
};
