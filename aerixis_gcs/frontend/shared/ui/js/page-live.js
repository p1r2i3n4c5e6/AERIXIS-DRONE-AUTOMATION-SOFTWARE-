// Step 5 — Operations console (redesigned 2026-12-05, user request), a dark professional GCS view:
//   * the map fills the page: MapLibre GL, 2D / 3D switch (3D = tilted over real terrain), one world when
//     zoomed out, Esri or Google satellite (mapview-gl.js);
//   * bottom: one compact card per drone with only what matters at a glance (battery % and volts, satellites,
//     PX4 mode, packages, speed);
//   * click a drone (card or map icon): its full live panel slides in on the left, transparent and
//     colour-coded (status, flight, power, GNSS, payload, swarm job, links, issues, last log); it hides by
//     itself after 20 s without the mouse over it unless pinned;
//   * right: the selected drone's live tree, BT execution and links (opened from the panel);
//   * drone icons glide between position fixes (MAVLink GLOBAL_POSITION_INT at 2 Hz, /api/positions);
//   * left edge: live speed / altitude sliders for the whole fleet; the detail panel has the same pair for
//     its drone (tunectl.js). A click on empty map hides the panel and the sliders (the tab brings them back).
import { h, icon, badge, hint, api, store, toast, fill, confirmDialog, emptyState, isFresh, rescueOf, linksOf, stripAnsi, prefs, fleetGeotags } from './core.js';
import { DRONE_COLORS, autoZoom } from './mapview.js';
import { createDetectPip } from './detectpip.js';
import { createGlMap } from './mapview-gl.js';
import { sim } from './simarena.js';
import { cameraButton, rawButton, cameraAvailable } from './camerawin.js';
import { fromLive, treeViewer, legend } from './tree.js';
import { gnss, problems, readyToFly } from './dronecard.js';
import { btLogView } from './btlog.js';
import { archPanel } from './links.js';
import { features } from './features.js';
import { tunePair } from './tunectl.js';
import { page as uploadPage } from './page-upload.js';

export const OPS = { SurveyWaypoint: 'Flying survey lane', ApproachOverhead: 'Approaching person (gimbal → nadir)', GeotagOverhead: 'Geotagging person',
  DropPayload: 'Releasing payload', TrackTarget: 'Tracking person', OrbitTarget: 'Orbiting person', ReturnToLaunch: 'Returning to launch',
  ManagedTakeoff: 'Taking off', ManagedLand: 'Landing', PauseCoverage: 'Holding', ResumeCoverage: 'Resuming search', ScanArea: 'Watching area (yaw sweep)',
  SetSearchArea: 'Loading search area', SetGimbalSearch: 'Gimbal to search pose', ReleaseTargetLock: 'Releasing camera lock', RequestRecovery: 'Recovery hold',
  HelpRemainingLanes: 'Helping another drone’s lanes', AcquireTarget: 'Waiting for a delivery job', FlyToTarget: 'Flying to a person (delivery)',
  DropAtTarget: 'Dropping package (delivery)' };

const FAST_POLL_MS = 150;      // /api/positions
// Smooth icons (2026-12-05): each drone is drawn a little in the past, interpolated BETWEEN its last two real
// fixes. Extrapolating along the velocity (before) overshot every lane corner and the trail recorded a
// zig-zag the drone never flew (PX4's log: clean 90-degree turns).
const RENDER_DELAY_MIN_S = 0.25, RENDER_DELAY_MAX_S = 1.2;
const AUTO_HIDE_S = 20;        // the detail panel closes by itself unless pinned or hovered

const fmt = (v, digits = 1, unit = '') => (v == null || !Number.isFinite(+v) ? '—' : `${(+v).toFixed(digits)}${unit}`);
const compass = enuYawRad => (enuYawRad == null ? null : ((90 - enuYawRad * 180 / Math.PI) % 360 + 360) % 360);

function gimbalGauge(pitch, yaw) {
  const p = pitch == null ? 0 : Math.max(-90, Math.min(25, pitch)), a = (-p) * Math.PI / 180;
  const x = 60 + 44 * Math.cos(a), y = 20 + 44 * Math.sin(a), nadir = pitch != null && pitch <= -84;
  const g = h('div', { class: 'gauge', style: { height: '80px', width: '120px' } });
  g.innerHTML = `<svg viewBox="0 0 120 80"><path d="M16 20 A44 44 0 0 1 60 64" fill="none" stroke="var(--line)" stroke-width="6"/>
    <line x1="60" y1="20" x2="${x}" y2="${y}" stroke="${nadir ? 'var(--ok)' : 'var(--accent)'}" stroke-width="3"/><circle cx="60" cy="20" r="5" fill="var(--muted)"/></svg>
    <div class="g-val" style="place-items:start end;padding:2px 4px;font-size:13px"><div>${pitch == null ? '—' : pitch.toFixed(0) + '°'}<small>${nadir ? 'nadir' : 'pitch'} · yaw ${yaw == null ? '—' : yaw.toFixed(0)}°</small></div></div>`;
  return g;
}

/** Number of survey lanes planned for a drone (its staged plan in this GCS tab, else the last plan shown). */
function laneTotal(id) {
  const wp = store.assigned?.get?.(id)?.bundle?.coverage?.waypoints
    || store.plan?.bundles?.find?.(b => b.drone_id === id)?.coverage?.waypoints;
  return Array.isArray(wp) && wp.length ? Math.ceil(wp.length / 2) : null;
}

/** Packages of a drone (2026-12-06, user: "0 of 0" after every landing). The payload node reports loaded/remaining
 *  only while a mission is loaded (it clears both after landing), so the GCS mission archive's count, which keeps the
 *  highest values seen, fills in: this mission while it runs, else the last mission (marked as such). */
export function packagesOf(d, archive) {
  const pay = linksOf(d).payload || {};
  const live = Number.isFinite(pay.loaded) && pay.loaded > 0 && Number.isFinite(pay.remaining)
    ? { loaded: pay.loaded, left: pay.remaining, dropped: Math.max(0, pay.loaded - pay.remaining), last: false } : null;
  const pick = rows => (rows || []).find(r => r.drone_id === d.drone_id) || (rows || []).find(r => r.label === d.label);
  const cur = archive?.current?.running ? pick(archive.current.drones) : null;
  const row = cur || (!live ? pick(archive?.history?.[0]?.drones) : null);
  const fromArchive = row && Number.isFinite(row.packages_delivered) ? { dropped: row.packages_delivered,
    loaded: Number.isFinite(row.packages_loaded) && row.packages_loaded > 0 ? row.packages_loaded : null, last: !cur } : null;
  if (live && (!fromArchive || fromArchive.last || live.dropped >= fromArchive.dropped)) return live;
  if (fromArchive) return { ...fromArchive, left: fromArchive.loaded != null ? Math.max(0, fromArchive.loaded - fromArchive.dropped) : null };
  return live || { loaded: null, left: null, dropped: null, last: false };
}

/** Everything shown for a drone, from its status (and the fast position when fresher). */
function liveOf(d, fast, archive) {
  const r = rescueOf(d) || {}, L = linksOf(d), v = r.vehicle || {}, fc = L.fc || {}, data = d.data || {};
  const pay = L.payload || {}, work = L.swarm?.work || {}, vis = L.vision || {}, bat = fc.battery || {};
  const pk = packagesOf(d, archive), loaded = pk.loaded, left = pk.left, dropped = pk.dropped, pkgLast = pk.last;
  const lane = work.lanes?.lane;
  const sys = d.system_id != null ? store.state?.systems?.[String(d.system_id)] : null;
  return {
    op: r.active_operation, exec: data.execution || {}, active: !!data.active,
    mode: fc.status?.nav || (v.offboard ? 'OFFBOARD' : null), armed: v.armed ?? (fc.status ? fc.status.arming === 'armed' : null),
    pos: fast ? [fast.lat, fast.lon] : r.gps ? [r.gps.latitude, r.gps.longitude] : null,
    alt: fast ? fast.alt : (v.position?.[2] ?? null), speed: fast ? Math.hypot(fast.vn, fast.ve) : v.speed,
    heading: fast?.hdg ?? compass(v.yaw), climb: fast ? -fast.vd : null,
    batteryPct: bat.percent ?? (Number.isFinite(v.battery) ? Math.round(v.battery * 100) : null),
    volts: bat.voltage_v ?? null, amps: bat.current_a ?? null, cells: bat.cells ?? null,
    gps: fc.gps || null, gnssText: gnss(d).text,
    loaded, left, dropped, pkgLast, geotags: (r.geotags || []).length,
    lane: Number.isInteger(lane) && lane >= 0 ? lane + 1 : null, laneTotal: laneTotal(d.drone_id),
    work, vis, linkPct: sys?.link_pct ?? null, peers: L.swarm?.peers_fresh, meshRequired: !!L.swarm?.required,
    fcOk: !!v.connected, abort: r.flags?.AbortRequested ? (r.flags.reason || 'latched') : null,
    logs: (data.logs || []).slice(-4).reverse(),
  };
}

const level = (pct, warn, bad) => (pct == null ? '' : pct < bad ? 'bad' : pct < warn ? 'warn' : 'ok');

function swarmLines(x) {
  const w = x.work || {}, out = [];
  out.push(['State', (w.state || '—').replace('_', ' ')]);
  if (w.free_in_s != null && w.state === 'busy') out.push(['Free in', fmt(w.free_in_s, 0, ' s')]);
  const pickId = typeof w.pick === 'string' ? w.pick : w.pick?.id, pickEta = w.pick_eta_s ?? w.pick?.eta_s;   // compact or full status
  if (pickId) out.push(['Next person', `${pickId}${pickEta != null ? ` · arrives in ${fmt(pickEta, 0, ' s')}` : ''}`]);
  else if (w.why) out.push(['Delivery', w.why]);
  if (w.help?.owner) out.push(['Helping', `${w.help.owner} lanes ${(w.help.from_lane ?? 0) + 1}+`]);
  if (w.handover?.helper) out.push(['Handed over', `lanes ${(w.handover.from_lane ?? 0) + 1}+ to ${w.handover.helper}`]);
  if (w.lanes?.abandoned) out.push(['Own lanes', 'left unfinished — the other drones take them over']);
  else if (w.lanes?.done) out.push(['Own lanes', 'all done']);
  if (w.help?.lost) out.push(['Taking over', `${w.help.owner}'s unfinished lanes ${(w.help.from_lane ?? 0) + 1}+`]);
  return out;
}

export const page = {
  id: 'live', title: 'Operations', sub: 'Map · fleet · live tree', ic: 'live', full: true,
  intro: '',
  mount(root) {
    this.root = root; this.selected = null; this.detailOpen = false; this.pinned = prefs.get('opsPinned', false);
    this.fast = {}; this.fastAt = 0; this.lastTouch = 0;
    this.mapBox = h('div', { class: 'map' });
    this.summary = h('div', { class: 'ox-summary ox-glass' });
    this.missionBox = h('div', { class: 'mission-time ox-glass' });
    this.fleetBar = h('div', { class: 'ox-fleet' });
    this.detail = h('div', { class: 'ox-detail ox-glass' });
    // Detail panel = re-drawn top + the drone's slider pair (kept, so a drag survives the 1 s refresh) + re-drawn rest.
    this.detailTop = h('div'); this.detailRest = h('div');
    this.droneTune = tunePair({ title: 'Speed · altitude', horizontal: true, ids: () => (this.selected ? [this.selected] : []) });
    this.detail.append(this.detailTop, h('section', { class: 'ox-sec c-cyan ox-tune-sec' }, this.droneTune.el), this.detailRest);
    this.fleetTune = tunePair({ title: 'FLEET', compact: true, ids: () => store.fleet.filter(isFresh).map(d => d.drone_id) });
    this.tuneOpen = prefs.get('opsTune', true);
    this.tuneStrip = h('div', { class: `ox-tune ox-glass ${this.tuneOpen ? '' : 'closed'}` },
      h('button', { class: 'ox-x ox-tune-hide', title: 'Hide the sliders', onclick: () => this.openTune(false) }, '›'), this.fleetTune.el);
    this.tuneTab = h('button', { class: `ox-tune-tab ox-glass ${this.tuneOpen ? 'closed' : ''}`, title: 'Fleet speed and altitude', onclick: () => this.openTune(true) },
      h('span', {}, 'SPD'), h('span', {}, 'ALT'));
    this.detail.addEventListener('pointerenter', () => { this.hover = true; });
    this.detail.addEventListener('pointerleave', () => { this.hover = false; this.lastTouch = Date.now(); });
    // Start all / Fly again from Operations (2026-12-06, user): same checks and confirmation as the Upload page.
    // Mission actions in their own tucked-away widget (2026-12-06, user): a tab on the right edge under SPD/ALT;
    // hover or click slides out Start all / Fly again / KILL. Leaving it slides it back; a click on the tab keeps it.
    // Only two buttons (2026-12-06, user): Upload all (every drone's assigned tree; also flies the same mission again,
    // each upload gets a new package ID) and Start mission (every drone ready). KILL is in the Controls card.
    this.uploadBtn = h('button', { class: 'ox-act-btn up', title: "Upload every drone's assigned tree and validate it onboard", onclick: () => { this.showAct(false); if (this.actBusy) return toast('Mission running', 'Upload when every drone has landed.', 'warn'); uploadPage.all('stage'); } }, '⇪ Upload all');
    this.startBtn = h('button', { class: 'ox-act-btn go', title: 'Start every drone whose uploaded tree is ready (asks first)', onclick: () => { this.showAct(false); if (this.actBusy) return toast('Mission running', 'The drones are already flying their mission.', 'warn'); uploadPage.startAll(); } }, '▶ Start mission');
    this.actNote = h('div', { class: 'ox-act-note' });
    this.actCard = h('div', { class: 'ox-act ox-glass' }, h('div', { class: 'ox-act-title' }, 'MISSION'), this.uploadBtn, this.startBtn, this.actNote);
    this.actTab = h('button', { class: 'ox-act-tab ox-glass', title: 'Upload all · Start mission (hover; click to keep open)',
      onclick: () => { this.actPinned = !this.actPinned; this.showAct(this.actPinned); } }, h('span', { class: 'go' }, 'RUN'));
    this.actTab.addEventListener('pointerenter', () => this.showAct(true));
    this.actCard.addEventListener('pointerenter', () => clearTimeout(this.actTimer));
    this.actCard.addEventListener('pointerleave', () => { if (!this.actPinned) { clearTimeout(this.actTimer); this.actTimer = setTimeout(() => this.showAct(false), 500); } });
    const tools = h('div', { class: 'ox-tools ox-glass' },
      h('button', { class: 'ox-btn', onclick: () => { this.map?.resetView(); this.map?.follow(this.points || []); } }, 'Follow fleet'),
      h('button', { class: 'ox-btn', onclick: () => this.map?.clearTrails() }, 'Clear trails'),
      // Two video buttons (2026-12-13 and 2026-12-24, user): the same small box on the map (detectpip.js) shows either one.
      this.camBtn = cameraButton('ox-btn', { toggle: () => this.pip?.toggle('detect'), isOpen: () => !!this.pip?.isOpen('detect') }),
      this.rawBtn = rawButton('ox-btn', { toggle: () => this.pip?.toggle('raw'), isOpen: () => !!this.pip?.isOpen('raw') }),
      this.fullBtn = h('button', { class: 'ox-btn ox-full-btn', title: 'Full window: hide the menu and the top bar (Esc to leave)', onclick: () => this.setFullWindow(!this.fullWindow) }, 'Full window'));
    // Full window (2026-12-06, user): inside AERIXIS, not the laptop's full screen. Default ON. The menu and the top
    // bar hide; the emergency button, link status and flight controls move onto the map in a glass card; the top
    // bar slides down while the mouse is at the top edge.
    this.fullWindow = prefs.get('opsFullWindow', true);
    // The controls card hides at the left edge (2026-12-06, user: it covered the map next to the drone panel). A slim
    // tab stays with a one-click Emergency; hovering the tab or touching the left edge slides the card out, leaving it
    // slides it back. Click the tab to keep it open.
    this.ctlCard = h('div', { class: 'ox-ctl ox-glass' }, this.ctlHead = h('div', { class: 'ox-ctl-head' }), this.ctlBody = h('div', { class: 'ox-ctl-body' }));
    this.ctlPinned = false;
    // Top centre (2026-12-06, user): hover the handle and the whole controls card slides down from the top.
    this.ctlTab = h('div', { class: 'ox-ctl-tab ox-glass' },
      h('button', { class: 'ox-ctl-em', title: 'Emergency: return to launch or land one or all aircraft', onclick: () => document.querySelector('#em-btn')?.click() }, '⚠ Emergency'),
      h('button', { class: 'ox-ctl-open', title: 'Flight controls (hover; click to keep open)', onclick: () => { this.ctlPinned = !this.ctlPinned; this.showCtl(this.ctlPinned); } },
        'Controls ▾'));
    this.ctlTab.addEventListener('pointerenter', () => this.showCtl(true));
    this.ctlCard.addEventListener('pointerenter', () => { clearTimeout(this.ctlTimer); });
    this.ctlCard.addEventListener('pointerleave', () => { if (!this.ctlPinned) { clearTimeout(this.ctlTimer); this.ctlTimer = setTimeout(() => this.showCtl(false), 500); } });
    this.moved = [];
    this.fullBtn.textContent = this.fullWindow ? 'Exit full window' : 'Full window';
    this.drawerTitle = h('b', {}, '—');
    this.treeBadge = badge('—');
    this.tab = prefs.get('opsTab', 'tree');
    this.tabBar = h('div', { class: 'ox-tabs' }, ...[['tree', 'Live tree'], ['bt', 'BT execution'], ['links', 'Links & data']].map(([id, t]) =>
      h('button', { 'data-tab': id, class: id === this.tab ? 'on' : '', onclick: () => this.setTab(id) }, t)));
    this.drawer = h('div', { class: `ox-drawer ox-glass ${prefs.get('opsDrawer', false) ? '' : 'closed'}` },
      h('div', { class: 'ox-drawer-bar' }, this.drawerTitle, this.treeBadge, this.tabBar, h('span', { style: { flex: 1 } }),
        h('button', { class: 'ox-x', title: 'Close', onclick: () => this.openDrawer(false) }, '×')),
      this.bodyTree = h('div', { class: 'ox-drawer-body' }, this.treeBox = h('div', { class: 'ox-tree' }), this.treeDetail = h('div', { class: 'ops-detail' })),
      this.bodyBt = h('div', { class: 'ox-drawer-scroll' }),
      this.bodyLinks = h('div', { class: 'ox-drawer-scroll' }));
    this.archPanels = new Map();
    this.ox = h('div', { class: `ox ${this.tuneOpen ? 'tune-open' : ''}` }, this.mapBox,
      h('div', { class: 'ox-top' }, h('div', { class: 'ox-top-left' }, this.summary, this.missionBox), tools),
      this.tuneStrip, this.tuneTab, this.actTab, this.actCard, this.ctlTab, this.ctlCard, this.detail, this.drawer, this.fleetBar);
    root.append(this.ox);
    this.map = createGlMap(this.mapBox);
    this.autoZoom = autoZoom(this.map, this.mapBox);
    this.pip = createDetectPip(this.ox, this.mapBox, { onLayout: () => { this.map?.resize(); this.camBtn?.sync(); this.rawBtn?.sync(); } });
    // No camera in this set-up (Settings -> Hardware): no camera button, and no video running behind it.
    this.camBtn.dataset.needs = 'camera';
    features.on(() => { if (!features.has('camera')) this.pip.close(); });
    // Empty map clicked: hide the drone panel and the sliders, like a professional GCS (drones/markers excluded).
    this.map.onBackgroundClick?.(() => { if (this.detailOpen) this.openDetail(false); if (this.tuneOpen) this.openTune(false); });
    window.addEventListener('aerixis:page', e => this.applyFullWindow(e.detail === 'live'));
    document.addEventListener('keydown', e => { if (e.key === 'Escape' && this.fullActive && !document.querySelector('dialog[open], .modal.open')) this.setFullWindow(false); });
    document.addEventListener('mousemove', e => {
      const app = document.querySelector('.app'); if (!app || !this.fullActive) return;
      const bar = document.querySelector('.topbar'), peek = app.classList.contains('top-peek');
      // Top edge: over the controls handle it opens the controls; anywhere else it shows the top bar.
      const tab = this.ctlTab.getBoundingClientRect(), overTab = e.clientX >= tab.left - 60 && e.clientX <= tab.right + 60;
      if (e.clientY <= 6 && overTab) { if (!this.ctlShown) this.showCtl(true); return; }
      if (!peek && e.clientY <= 6) app.classList.add('top-peek');
      else if (peek && e.clientY > (bar?.offsetHeight || 56) + 40 && !document.querySelector('#notif-panel:not([hidden])')) app.classList.remove('top-peek');
    });
    if (window.__page === 'live') this.applyFullWindow(true);
    this.viewer = treeViewer(this.treeBox);
    this.loop();
  },
  shown() { this.map?.resize(); this.planShown = null; this.setTab(this.tab); },
  visible() { return !!this.root?.isConnected && this.root.getClientRects().length > 0 && this.mapBox.clientHeight > 0; },
  /** Fast positions (5 Hz), smooth marker animation and the panel's auto-hide; idle on other pages. */
  loop() {
    let failures = 0;
    this.fixes = {};                      // system id -> recent real fixes [{t, lat, lon, hdg}] (server time)
    this.clockOffset = null;              // server time - local time (s)
    const poll = async () => {
      if (this.visible()) {
        try {
          const r = await api('/api/positions');
          this.fast = r.positions || {}; this.fastAt = performance.now(); failures = 0;
          const offset = r.server_time - Date.now() / 1000;
          this.clockOffset = this.clockOffset == null ? offset : this.clockOffset * 0.9 + offset * 0.1;
          for (const [sid, p] of Object.entries(this.fast)) {
            const buf = this.fixes[sid] || (this.fixes[sid] = []);
            if (!buf.length || p.t > buf[buf.length - 1].t + 1e-3) {
              buf.push({ t: p.t, lat: p.lat, lon: p.lon, hdg: p.hdg });
              if (buf.length > 12) buf.shift();
              const d = store.fleet.find(x => String(x.system_id) === sid);
              if (d) this.map?.addTrailPoint(d.drone_id, [p.lat, p.lon]);   // trails: real fixes only
            }
          }
        } catch { failures += 1; }          // older GCS server without /api/positions: back off, status positions stay
      }
      setTimeout(poll, !this.visible() ? 1000 : failures > 2 ? 5000 : FAST_POLL_MS);
    };
    poll();
    const frame = () => {
      if (this.visible() && this.map && this.clockOffset != null) {
        const now = Date.now() / 1000 + this.clockOffset;
        for (const d of store.fleet) {
          const buf = d.system_id != null ? this.fixes[String(d.system_id)] : null;
          if (!buf || !buf.length || now - buf[buf.length - 1].t > 4) continue;   // stale: the status position stays
          // Delay = about one fix interval, so there is (almost) always a later fix to move towards.
          const gaps = buf.slice(1).map((f, i) => f.t - buf[i].t).filter(g => g > 0).sort((a, b) => a - b);
          const delay = Math.min(RENDER_DELAY_MAX_S, Math.max(RENDER_DELAY_MIN_S, (gaps[gaps.length >> 1] || 0.5) * 1.15));
          const at = now - delay;
          let a = buf[0], b = buf[buf.length - 1];
          for (let i = buf.length - 1; i > 0; i--) if (buf[i - 1].t <= at) { a = buf[i - 1]; b = buf[i]; break; }
          const k = b.t > a.t ? Math.max(0, Math.min(1, (at - a.t) / (b.t - a.t))) : 1;
          const lat = a.lat + (b.lat - a.lat) * k, lon = a.lon + (b.lon - a.lon) * k;
          let hdg = b.hdg;
          if (a.hdg != null && b.hdg != null) { const dh = ((b.hdg - a.hdg + 540) % 360) - 180; hdg = (a.hdg + dh * k + 360) % 360; }
          this.map.moveDrone(d.drone_id, [lat, lon], hdg != null ? 90 - hdg : null, false);
        }
        if (this.detailOpen && !this.pinned && !this.hover && Date.now() - this.lastTouch > AUTO_HIDE_S * 1000) this.openDetail(false);
      }
      requestAnimationFrame(frame);
    };
    requestAnimationFrame(frame);
  },
  fastOf(d) {
    const p = d && d.system_id != null ? this.fast[String(d.system_id)] : null;
    return p && (p.age_s || 0) + (performance.now() - this.fastAt) / 1000 < 4 ? p : null;
  },
  setTab(id) {
    this.tab = id; prefs.set('opsTab', id);
    this.tabBar.querySelectorAll('button').forEach(b => b.classList.toggle('on', b.dataset.tab === id));
    this.bodyTree.style.display = id === 'tree' ? '' : 'none';
    this.bodyBt.style.display = id === 'bt' ? '' : 'none';
    this.bodyLinks.style.display = id === 'links' ? '' : 'none';
    this.update(store);
  },
  openDetail(on) { this.detailOpen = on; this.lastTouch = Date.now(); this.detail.classList.toggle('open', on); this.update(store); },
  openTune(on) {
    this.tuneOpen = on; prefs.set('opsTune', on);
    this.tuneStrip.classList.toggle('closed', !on); this.tuneTab.classList.toggle('closed', on); this.ox.classList.toggle('tune-open', on);
    if (on) this.fleetTune.update();
  },
  showAct(on) {
    clearTimeout(this.actTimer);
    if (!on) this.actPinned = false;
    this.actCard.classList.toggle('shown', on); this.actTab.classList.toggle('on', on);
    if (on && !this.actPinned) this.actTimer = setTimeout(() => { if (!this.actCard.matches(':hover') && !this.actTab.matches(':hover')) this.showAct(false); }, 2500);
  },
  showCtl(on) {
    clearTimeout(this.ctlTimer);
    this.ctlShown = on; if (!on) this.ctlPinned = false;
    this.ctlCard.classList.toggle('shown', on); this.ctlTab.classList.toggle('hidden', on);
    if (on && !this.ctlPinned) this.ctlTimer = setTimeout(() => { if (!this.ctlCard.matches(':hover')) this.showCtl(false); }, 2500);
  },
  setFullWindow(on) { this.fullWindow = on; prefs.set('opsFullWindow', on); this.applyFullWindow(window.__page === 'live'); },
  /** Full window on/off for the page being shown (only while Operations is the page on screen). */
  applyFullWindow(onPage) {
    const app = document.querySelector('.app'), on = !!(onPage && this.fullWindow && app);
    if (on === !!this.fullActive) return;
    this.fullActive = on;
    // Animated switch (2026-12-06, user): the menu column and the top bar move away (CSS, .ops-anim), the map and
    // its cards follow, and the moved buttons fly from where they were to where they go (FLIP: measured right
    // after the move, animated back to zero while the layout itself is still moving).
    const animate = this.mountedOnce && !document.hidden && !matchMedia('(prefers-reduced-motion: reduce)').matches;
    this.mountedOnce = true;
    const flying = ['#status-pill', '#em-btn', '#flight-controls'].map(sel => document.querySelector(sel)).filter(Boolean);
    const first = new Map(flying.map(el => [el, el.getBoundingClientRect()]));
    if (animate && app) { app.classList.add('ops-anim'); clearTimeout(this.animTimer); this.animTimer = setTimeout(() => app.classList.remove('ops-anim'), 650); }
    app?.classList.toggle('ops-full', on); app?.classList.remove('top-peek');
    this.ox.classList.toggle('has-ctl', on);
    this.showCtl(on);       // the buttons land in the open card, which then tucks itself away (2.5 s)
    this.fullBtn.textContent = this.fullWindow ? 'Exit full window' : 'Full window';
    this.fullBtn.classList.toggle('on', this.fullWindow);
    if (on) {
      // Moved, not copied: the same buttons keep working (flightctl.js / emergency.js); put back on exit.
      for (const [sel, target] of [['#status-pill', this.ctlHead], ['#em-btn', this.ctlHead], ['#flight-controls', this.ctlBody]]) {
        const el = document.querySelector(sel); if (!el) continue;
        this.moved.push([el, el.parentNode, el.nextSibling]); target.append(el);
      }
    } else {
      for (const [el, parent, next] of this.moved.splice(0).reverse()) parent.insertBefore(el, next && next.parentNode === parent ? next : null);
    }
    if (animate) {
      for (const el of flying) {
        const a = first.get(el), b = el.getBoundingClientRect();
        if (!a.width || !b.width) continue;
        const dx = a.left - b.left, dy = a.top - b.top;
        el.animate([{ transform: `translate(${dx}px, ${dy}px)`, opacity: .5 }, { transform: 'none', opacity: 1 }],
          { duration: 420, easing: 'cubic-bezier(.2, .8, .2, 1)' });
      }
    }
    setTimeout(() => this.map?.resize(), 480);
  },
  openDrawer(on) { this.drawer.classList.toggle('closed', !on); prefs.set('opsDrawer', on); this.update(store); },
  select(id) {
    const again = this.selected === id && this.detailOpen;
    this.selected = id;
    if (again) { this.openDetail(false); return; }
    const d = store.drone(id), f = this.fastOf(d), g = rescueOf(d)?.gps;
    this.map?.focus(f ? [f.lat, f.lon] : g ? [g.latitude, g.longitude] : null);
    this.openDetail(true);
  },
  async cancel(d) {
    if (!(await confirmDialog(`Cancel ${d.label}?`, 'The onboard tree is halted and the aircraft holds position. It does not land by itself.', { ok: 'Cancel mission', kind: 'danger' }))) return;
    try { await api('/api/fleet/command', { drone_id: d.drone_id, action: 'cancel', mission_id: d.data.execution.mission_id, revision: d.data.execution.revision }); toast(`${d.label}: cancel requested`, '', 'warn'); }
    catch (e) { toast('Cancel failed', e.message, 'bad'); }
  },
  /** Mission time (GCS mission archive): whole mission and each drone, refreshed every 2 s. */
  missionTime() {
    const now = Date.now();
    if (now - (this.archiveAt || 0) > 2000) {
      this.archiveAt = now;
      api('/api/archive').then(r => { this.archive = r; this.renderMissionTime(); }).catch(() => {});
    }
    this.renderMissionTime();
  },
  renderMissionTime() {
    const cur = this.archive?.current, last = this.archive?.history?.[0];
    if (cur?.running) {
      fill(this.missionBox, [h('div', { class: 'mt-head' }, h('b', {}, `Mission ${cur.mission}`), badge(cur.mode === 'Simulation' ? 'SIM' : 'REAL', cur.mode === 'Simulation' ? 'info' : 'warn'),
        h('span', { class: 'mt-clock' }, cur.elapsed), cur.ending_in_s != null ? h('span', { class: 'faint' }, `all drones done · closing in ${cur.ending_in_s} s`) : null),
        h('div', { class: 'mt-drones' }, ...cur.drones.map(d => h('span', { class: 'mt-drone', title: d.detail || '' },
          `${d.label} ${d.duration}`, d.result && d.result !== 'RUNNING' ? badge(d.result, d.result === 'SUCCESS' ? 'ok' : 'bad') : null)))]);
    } else if (last) {
      fill(this.missionBox, [h('div', { class: 'mt-head' }, h('span', { class: 'faint' }, `Last: Mission ${last.mission} (${last.mode === 'Simulation' ? 'sim' : 'real'})`),
        h('span', { class: 'mt-clock small' }, last.mission_time), h('span', { class: 'faint' }, `${last.geotags} geotags · ${last.packages_delivered} packages`))]);
    } else fill(this.missionBox, []);
  },
  /** Compact card: battery, satellites, mode, packages, speed. */
  mini(d, index) {
    const x = liveOf(d, this.fastOf(d), this.archive), id = d.drone_id, color = DRONE_COLORS[index % DRONE_COLORS.length], fresh = isFresh(d);
    const state = x.active ? (x.op ? (OPS[x.op] || x.op) : 'running') : x.exec.state ? x.exec.state.toLowerCase() : 'idle';
    const m = (cls, label, value, sub) => h('div', { class: `ox-m ${cls}` }, h('span', {}, label), h('b', {}, value), sub ? h('small', {}, sub) : null);
    return h('button', { class: `ox-mini ${id === this.selected && this.detailOpen ? 'sel' : ''} ${fresh ? '' : 'stale'} ${x.abort ? 'alarm' : ''}`,
      style: { '--dc': color }, onclick: () => this.select(id) },
      h('div', { class: 'ox-mini-head' }, h('i', { class: 'ox-dot' }), h('b', {}, d.label), h('span', { class: 'ox-state' }, fresh ? state : `no status ${fmt(d.age_s, 0, 's')}`)),
      h('div', { class: 'ox-mini-row' },
        m(`bat ${level(x.batteryPct, 45, 25)}`, 'BAT', x.batteryPct == null ? '—' : `${x.batteryPct}%`, x.volts != null ? `${x.volts.toFixed(1)} V` : null),
        m(`sat ${x.gps ? (x.gps.sats >= 10 ? 'ok' : x.gps.sats >= 6 ? 'warn' : 'bad') : ''}`, 'SAT', x.gps ? String(x.gps.sats) : '—', x.gps?.fix || null),
        m('mode', 'MODE', (x.mode || '—').replace('POSITION', 'POS'), x.armed == null ? null : x.armed ? 'armed' : 'disarmed'),
        features.has('payload') && m('pkg', 'PKG', x.dropped == null ? '—' : `${x.dropped}${x.loaded != null ? '/' + x.loaded : ''}`,
          x.pkgLast ? 'last mission' : x.left != null ? `${x.left} left` : 'dropped'),
        m('spd', 'SPD', fmt(x.speed, 1), 'm/s')));
  },
  /** Full live panel of the selected drone. */
  renderDetail(d, index) {
    const x = liveOf(d, this.fastOf(d), this.archive), id = d.drone_id, color = DRONE_COLORS[index % DRONE_COLORS.length], fresh = isFresh(d);
    const now = x.op ? (OPS[x.op] || x.op) : x.active ? 'Between operations' : x.armed ? 'Armed, not in a mission' : 'On the ground';
    const kv = (k, v, cls = '') => [h('dt', {}, k), h('dd', { class: cls }, v)];
    const section = (cls, title, rows, extra) => h('section', { class: `ox-sec ${cls}` }, h('h4', {}, title), h('dl', {}, ...rows.flat()), extra || null);
    const p = level(x.batteryPct, 45, 25), ready = readyToFly(d);
    this.detail.style.setProperty('--dc', color);
    this.droneTune.update();
    const top = [
      h('div', { class: 'ox-detail-head' }, h('i', { class: 'ox-dot' }), h('b', {}, d.label), h('span', { class: 'mono faint' }, id),
        badge(x.active ? 'RUNNING' : x.exec.state || 'idle', x.active ? 'warn' : x.exec.state === 'SUCCESS' ? 'ok' : ['ERROR', 'FAILURE'].includes(x.exec.state) ? 'bad' : ''),
        h('span', { style: { flex: 1 } }),
        h('button', { class: `ox-x ${this.pinned ? 'on' : ''}`, title: this.pinned ? 'Pinned: stays open (click to let it hide)' : `Hides after ${AUTO_HIDE_S} s — click to keep it open`,
          onclick: () => { this.pinned = !this.pinned; prefs.set('opsPinned', this.pinned); this.update(store); } }, this.pinned ? 'PIN' : 'AUTO'),
        h('button', { class: 'ox-x', title: 'Close', onclick: () => this.openDetail(false) }, '×')),
      h('div', { class: 'ox-now' }, now, x.lane != null ? h('span', { class: 'ox-lane' }, `lane ${x.lane}${x.laneTotal ? ' / ' + x.laneTotal : ''}`) : null,
        fresh ? null : h('span', { class: 'ox-warn' }, `no status for ${fmt(d.age_s, 0, ' s')}`)),
      x.abort ? h('div', { class: 'ox-issue bad' }, `Abort: ${x.abort}`) : null,
      ...problems(d).slice(0, 4).map(([src, text, kind]) => h('div', { class: `ox-issue ${kind}` }, h('b', {}, src), ' ', text))];
    fill(this.detailTop, top);
    fill(this.detailRest, [
      section('c-blue', 'Flight', [kv('Mode', x.mode || '—'), kv('Armed', x.armed == null ? '—' : x.armed ? 'yes' : 'no', x.armed ? 'warn' : ''),
        kv('Altitude', fmt(x.alt, 1, ' m')), kv('Speed', fmt(x.speed, 1, ' m/s')), kv('Climb', fmt(x.climb, 1, ' m/s')),
        kv('Heading', x.heading == null ? '—' : `${Math.round(x.heading)}°`),
        kv('Position', x.pos ? `${x.pos[0].toFixed(7)}, ${x.pos[1].toFixed(7)}` : 'no position', 'mono')]),
      section(`c-green`, 'Power', [kv('Battery', x.batteryPct == null ? '—' : `${x.batteryPct} %`, p), kv('Voltage', fmt(x.volts, 2, ' V')),
        kv('Current', fmt(x.amps, 1, ' A')), kv('Cells', x.cells ?? '—'), kv('Per cell', x.volts && x.cells ? fmt(x.volts / x.cells, 2, ' V') : '—')],
        h('div', { class: `oc-batt ${p}` }, h('span', { style: { width: `${Math.max(0, Math.min(100, x.batteryPct ?? 0))}%` } }))),
      section('c-cyan', 'GNSS', [kv('Fix', x.gps?.fix || x.gnssText || '—'), kv('Satellites', x.gps ? x.gps.sats : '—'), kv('HDOP', fmt(x.gps?.hdop, 2)),
        kv('Jamming', x.gps ? (x.gps.jamming >= 2 ? 'DETECTED' : 'none') : '—', x.gps?.jamming >= 2 ? 'bad' : '')]),
      section('c-amber', features.has('payload') ? 'Payload & search' : 'Search', [features.has('payload') ? [...kv('Packages dropped', x.dropped == null ? '—' : `${x.dropped}${x.loaded != null ? ' of ' + x.loaded : ''}${x.pkgLast ? ' (last mission)' : ''}`),
        ...kv('Left on board', x.pkgLast ? '—' : x.left ?? '—')] : [],
        kv('Geotags', x.geotags), kv('Lane', x.lane != null ? `${x.lane}${x.laneTotal ? ' of ' + x.laneTotal : ''}` : '—')]),
      features.has('swarm') && section('c-violet', 'Swarm', swarmLines(x).map(([k, v]) => kv(k, v))),
      section('c-pink', 'Links', [kv('Flight controller', x.fcOk ? 'connected' : 'NO DATA', x.fcOk ? 'ok' : 'bad'),
        !features.has('camera') ? [] : kv('Camera', x.vis.fresh ? `${Math.round(x.vis.fps || 0)} fps${x.vis.locked ? ' · lock ' + x.vis.label : ''}` : 'offline', x.vis.fresh ? 'ok' : 'bad'),
        !features.has('mesh') && !x.meshRequired ? [] : kv('Mesh', x.meshRequired ? (x.peers ? 'peers fresh' : 'PEERS LOST') : 'not used', x.meshRequired ? (x.peers ? 'ok' : 'bad') : ''),
        kv('Radio link', x.linkPct == null ? '—' : `${x.linkPct} %`, x.linkPct == null ? '' : x.linkPct >= 80 ? 'ok' : 'warn'),
        kv('Pre-flight', ready ? 'ready' : 'not ready', ready ? 'ok' : 'warn')]),
      h('section', { class: 'ox-sec c-grey' }, h('h4', {}, 'Onboard log'), ...(x.logs.length ? x.logs.map(l => h('div', { class: `ox-log ${l.level === 'ERROR' ? 'bad' : l.level === 'WARN' ? 'warn' : ''}` },
        `${new Date(l.time * 1000).toLocaleTimeString([], { hour12: false })} ${stripAnsi(l.message).slice(0, 140)}`)) : [h('div', { class: 'faint' }, 'none')])),
      h('div', { class: 'ox-actions' },
        h('button', { class: 'ox-btn', onclick: () => { this.setTab('tree'); this.openDrawer(true); } }, 'Live tree'),
        h('button', { class: 'ox-btn', onclick: () => { this.setTab('bt'); this.openDrawer(true); } }, 'BT execution'),
        h('button', { class: 'ox-btn', onclick: () => { this.setTab('links'); this.openDrawer(true); } }, 'Links'),
        x.active ? h('button', { class: 'ox-btn danger', onclick: () => this.cancel(store.drone(id)) }, 'Cancel mission') : null)]);
  },
  update(s) {
    // Field: Live detection works over any network that reaches the drone computers (not only a UDP link).
    if (this.camBtn) { this.camBtn.sync(); this.rawBtn.sync(); this.camBtn.style.display = (cameraAvailable() || store.mode !== 'sim') ? '' : 'none'; }
    const drones = s.fleet;
    if (!drones.length) { fill(this.fleetBar, [emptyState('drone', 'No aircraft', 'Add aircraft in step 1.')]); return; }
    if (!this.selected || !drones.some(d => d.drone_id === this.selected)) this.selected = drones[0].drone_id;
    const flying = drones.filter(d => d.data?.active).length, tags = drones.reduce((n, d) => n + (rescueOf(d)?.geotags || []).length, 0);
    // Fleet total: every drone's packages dropped (and loaded), same source as each card.
    const pks = drones.map(d => packagesOf(d, this.archive));
    const dropped = pks.reduce((n, p) => n + (p.dropped || 0), 0), loadedAll = pks.reduce((n, p) => n + (p.loaded || 0), 0);
    const pkLast = pks.some(p => p.last) && !this.archive?.current?.running;
    fill(this.summary, [h('b', {}, 'FLEET'), h('span', { class: drones.every(isFresh) ? 'ok' : 'warn' }, `${drones.filter(isFresh).length}/${drones.length} online`),
      h('span', { class: flying ? 'info' : '' }, `${flying} flying`), h('span', {}, `${tags} geotags`), features.has('payload') ? h('span', { class: dropped ? 'ok' : '' }, `${dropped}${loadedAll ? '/' + loadedAll : ''} packages dropped${pkLast ? ' (last mission)' : ''}`) : null]);
    this.missionTime();
    fill(this.fleetBar, drones.map((d, i) => this.mini(d, i)));
    const anyActive = drones.some(d => d.data?.active), anyReady = drones.some(d => d.data?.can_start);
    const anyAssigned = drones.some(d => store.assigned.has(d.drone_id));
    // Never disabled (2026-12-06, user: clicking a greyed Start did nothing): dimmed, and a click says why.
    this.uploadBtn.classList.toggle('dim', anyActive || !anyAssigned);
    this.startBtn.classList.toggle('dim', anyActive || !anyReady);
    this.actBusy = anyActive;
    this.actNote.textContent = anyActive ? 'Mission running' : !anyAssigned ? 'Plan trees first (step 3)' : !anyReady ? 'Upload all first, then Start mission' : '';
    this.actNote.style.display = this.actNote.textContent ? '' : 'none';
    if (this.tuneOpen) this.fleetTune.update();
    const sel = store.drone(this.selected), selIndex = drones.findIndex(d => d.drone_id === this.selected);
    if (this.detailOpen && sel) this.renderDetail(sel, selIndex);
    // map
    if (store.plan && this.planShown !== store.plan) { this.planShown = store.plan; this.map?.showPlan(store.plan); }
    const marks = drones.map((d, index) => { const r = rescueOf(d) || {}, f = this.fastOf(d);
      return { id: d.drone_id, label: d.label, index, latlon: f ? [f.lat, f.lon] : r.gps ? [r.gps.latitude, r.gps.longitude] : null,
        yawDeg: f?.hdg != null ? 90 - f.hdg : (r.vehicle?.yaw || 0) * 180 / Math.PI,
        alt: f ? f.alt : r.vehicle?.position?.[2], selected: d.drone_id === this.selected && this.detailOpen, stale: !isFresh(d), animated: !!f }; });
    const points = this.map?.showDrones(marks, id => this.select(id)) || [];
    this.map?.showArena(store.mode === 'sim' ? sim.arena : null);
    this.map?.showGeotags(fleetGeotags(drones));
    this.points = points;
    // Auto zoom (2026-12-13): to each drone's first GPS position, else to this laptop's location (mapview.js).
    if (flying) this.map?.follow(points);
    else this.autoZoom?.(marks, { hold: !this.visible() });
    // right drawer: the selected drone's live tree, BT execution, links
    const d = sel, data = d.data || {}, r = rescueOf(d) || {}, vis = linksOf(d).vision || {}, fc = linksOf(d).fc || {}, exec = data.execution || {};
    this.drawerTitle.textContent = d.label;
    this.treeBadge.className = `badge ${data.active ? 'warn' : exec.state === 'SUCCESS' ? 'ok' : exec.state ? 'bad' : ''}`;
    this.treeBadge.textContent = (data.bt_nodes || []).length ? (data.active ? `RUNNING · ${data.bt_running_count || 0} nodes` : exec.state || 'idle') : 'no tree run yet';
    if (this.drawer.classList.contains('closed')) return;
    if (this.tab === 'bt') fill(this.bodyBt, [btLogView(d.drone_id, { limit: 150 })]);
    if (this.tab === 'links') {
      const el = archPanel(d, this.archPanels.get(d.drone_id)); this.archPanels.set(d.drone_id, el); fill(this.bodyLinks, [el]);
    }
    if (this.tab === 'tree') {
      const tree = fromLive(data.bt_nodes), key = `${d.drone_id}:${exec.mission_id || ''}`;
      const sig = (data.bt_nodes || []).map(n => n.status[0] + (n.display_status || ' ')[0]).join('');
      if (key !== this.treeKey || sig !== this.treeSig) { this.viewer.update(tree, { keepView: key === this.treeKey }); this.treeKey = key; this.treeSig = sig; }
      const op = r.active_operation;
      fill(this.treeDetail, [
        h('div', { class: 'kicker' }, 'Now'), h('div', { style: { fontWeight: 600, margin: '2px 0 8px' } }, op ? (OPS[op] || op) : data.active ? 'Between operations' : 'Not flying'),
        h('div', { style: { display: 'grid', gridTemplateColumns: '120px 1fr', gap: '10px', alignItems: 'start' } }, gimbalGauge(vis.gimbal_pitch, vis.gimbal_yaw),
          h('dl', { class: 'kv' }, h('dt', {}, 'Camera'), h('dd', {}, vis.fresh ? `${vis.source || ''} ${Math.round(vis.fps || 0)} fps` : 'offline'),
            h('dt', {}, 'Lock'), h('dd', {}, vis.locked ? vis.label : vis.lock_state || '—'),
            h('dt', {}, 'GNSS'), h('dd', {}, gnss(d).text), h('dt', {}, 'Mode'), h('dd', {}, fc.status ? `${fc.status.nav} · ${fc.status.arming}` : '—'))),
        r.flags?.AbortRequested ? hint(`Abort: ${r.flags.reason || 'latched'} — returning to launch and landing.`, 'bad') : null,
        h('div', { class: 'kicker', style: { marginTop: '8px' } }, `Geotags (${(r.geotags || []).length})`),
        ...(r.geotags || []).slice(-5).reverse().map(t => h('div', { class: 'mono', style: { fontSize: '11px' } }, `${t.label}  ${t.latitude.toFixed(7)}, ${t.longitude.toFixed(7)}  ±${t.sigma_m} m`)),
        h('div', { class: 'kicker', style: { marginTop: '8px' } }, 'PX4 messages'),
        ...((fc.messages || []).length ? fc.messages.slice(-4).reverse().map(m => h('div', { class: 'mono', style: { fontSize: '11px', color: m.severity <= 3 ? 'var(--bad)' : 'var(--warn)' } }, m.text))
          : [h('div', { class: 'faint', style: { fontSize: '11px' } }, fc.mavlink === 'ok' ? 'none' : `tap ${fc.mavlink || 'off'}`)]),
        legend()]);
    }
  },
};
