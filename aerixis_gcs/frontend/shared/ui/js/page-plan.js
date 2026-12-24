// Step 3 — Plan: mission type and its conditions -> KML area -> only that mission's options ->
// one tree per drone, assigned straight to Upload (the trees are reviewed there).
import { sim, arenaKml } from './simarena.js';
import { h, icon, card, badge, hint, api, store, prefs, toast, fill, isFresh, linksOf, rescueOf, payloadOf, cameraOf, radioFrames, confirmDialog } from './core.js';
import { createMap, autoZoom } from './mapview.js';
import { createAreaDrawer, kmlFromPoints, polygonStats, selfIntersects, fmtArea, fmtLen } from './areadraw.js';
import { parseXml, countNodes, loadCatalog } from './tree.js';
import { gnss } from './dronecard.js';
import { features } from './features.js';
import { catalog, isCustom, customById, emergencyAction, setEmergencyAction, deleteMission, isStudio, treeById, studioNeeds, loadMissions } from './missions.js';
import { openBuilder } from './builder.js';
import { openStudio } from './btstudio.js';
import { saveMission } from './missions.js';

// Option catalogue: [key, label, default, min, max, remembered-as (default: key)]
const O = {
  altitude_m: ['altitude_m', 'Altitude above take-off (m)', 15, 1, 50],
  spacing_m: ['spacing_m', 'Lane spacing (m)', 15, 2, 200],
  // Area split (2026-11-02): 0 = strips (bands of lanes), 1 = squares (a near-square grid, 2 x 2 for 4),
  // 2 = best (2026-12-05: the planner plans both with EQUAL AREA per drone and keeps the faster one).
  split_grid: ['split_grid', 'Area split between drones', 2, 0, 2],
  speed_mps: ['speed_mps', 'Survey speed (m/s)', 4, 0.1, 5],
  transit_mps: ['speed_mps', 'Transit speed to station (m/s)', 4, 0.1, 5],
  // 2026-12-12 (mission 43 zig-zag): lanes along the area's long side by default; the heading only when chosen.
  lane_align: ['lane_align', 'Lane direction', 0, 0, 1],
  heading_deg: ['heading_deg', 'Lane heading (°, used when the direction is "Heading below")', 0, -180, 180],
  corridor_m: ['corridor_m', 'Separation between drones (m)', 2.5, 0, 100],
  search_pitch_deg: ['search_pitch_deg', 'Gimbal search pitch (°, 0 = level, -45 = 45° down; never above level)', -45, -90, 0],
  // Geotag missions: 45 deg down facing forward by default (2026-12-10, user: straight down lost people under
  // the drone while it slowed down); -90 = straight down, sweeping sideways (2026-10-31) stays selectable.
  // Remembered under a new name so an old remembered -90 does not come back.
  search_pitch_nadir: ['search_pitch_deg', 'Gimbal search pitch (°, -45 = 45° down facing forward; -90 = straight down; max 0 = level)', -45, -90, 0, 'search_pitch_geotag'],
  lost_timeout_s: ['lost_timeout_s', 'Person lost after (s)', 3, 0.5, 30],
  rtl_speed: ['rtl_speed', 'Return speed (m/s)', 4, 0.3, 8],
  track_duration_s: ['track_duration_s', 'Track for (s, 0 = until lost)', 0, 0, 1700],
  // 2026-11-12: follow the person at a kept distance (0 = hold position, else 5-40 m) and record video onboard.
  track_distance_m: ['track_distance_m', 'Follow distance (m, 0 = hold position, else 5 … 40)', 0, 0, 40],
  track_record: ['track_record', 'Record video while tracking', 0, 0, 1],
  track_wait_s: ['search_time_s', 'Without a KML: wait for a person up to (s)', 900, 30, 1740, 'track_wait_s'],
  approach_speed: ['approach_speed', 'Approach speed (m/s)', 1, 0.2, 2],
  delivery_wait_s: ['delivery_wait_s', 'Delivery drones wait for a geotag up to (s)', 1500, 10, 1800],
  delivery_speed: ['delivery_speed', 'Delivery flight speed (m/s)', 4, 0.3, 5],
  // Height layers (2026-11-01): delivery drones fly above the search drones so they never meet.
  delivery_altitude_m: ['delivery_altitude_m', 'Delivery flight height (m, 0 = 5 m above the search height)', 0, 0, 50],
  // Camera field of view for the straight-down search sweep: 0 = what each drone reports.
  camera_hfov_deg: ['camera_hfov_deg', 'Camera horizontal field of view (°, 0 = from the drone)', 0, 0, 170],
  camera_vfov_deg: ['camera_vfov_deg', 'Camera vertical field of view (°, 0 = from the drone)', 0, 0, 170],
  airborne_wait_s: ['airborne_wait_s', 'In the air, wait for the next person up to (s)', 120, 10, 1800],
  orbit_radius_m: ['orbit_radius_m', 'Orbit radius (m)', 10, 3, 100],
  orbit_laps: ['orbit_laps', 'Orbit laps', 2, 0.25, 20],
  orbit_speed: ['orbit_speed', 'Orbit speed (m/s)', 1, 0.2, 3],
  search_time_s: ['search_time_s', 'Watch window (s)', 600, 30, 1740],
  scan_rate_dps: ['scan_rate_dps', 'Yaw sweep rate (°/s)', 12, 2, 30],
};

// Options shown as a choice instead of a number: name -> labels of the values 0, 1.
const SELECTS = { split_grid: ['Strips (parallel bands, equal area)', 'Blocks (2 x 2 for 4 drones, equal area)', 'Best (planner picks, equal area)'],
  track_record: ['Off', 'On (video saved on the drone)'],
  lane_align: ["Along the area's long side (auto)", 'Heading below'] };
// Area "around the drones" (no KML, 2026-11-12): half the side of the square, metres.
const LOCAL_RADII = [50, 100, 150, 250, 400];

const VISION_REQ = [
  ['cam', 'Camera / tracker streaming on every aircraft', d => linksOf(d).vision?.fresh, d => linksOf(d).vision?.fresh ? `${Math.round(linksOf(d).vision.fps || 0)} fps` : 'offline'],
  ['gimbal', 'Gimbal attitude feedback', d => linksOf(d).vision?.gimbal_pitch != null, d => linksOf(d).vision?.gimbal_pitch != null ? 'ok' : 'none'],
];
const GNSS_REQ = ['gnss', 'GNSS 3D fix, ≥ 6 satellites, HDOP ≤ 2.5', d => gnss(d).state === 'ok', d => gnss(d).text];

export const MISSIONS = [
  { id: 'human_track_rtl', n: 1, title: 'Track & target', ic: 'person', summary: 'Lock and track the first person — over survey lanes, or with no KML right over the drones; follow at a set distance, record video; return when lost.',
    options: ['altitude_m', 'spacing_m', 'split_grid', 'speed_mps', 'lane_align', 'heading_deg', 'corridor_m', 'search_pitch_deg', 'lost_timeout_s', 'track_duration_s', 'track_distance_m', 'track_record', 'approach_speed', 'track_wait_s', 'rtl_speed'],
    requires: [...VISION_REQ],
    does: ['Flies survey lanes inside the KML area only.', 'Only a person standing inside the area counts as a detection.',
      'Holds position, faces the person and keeps the gimbal lock — or follows them at the set distance, and records video if set.',
      'Without a KML ("Around the drones"): no lanes — takes off, holds over the drones\' position and tracks the first person seen.',
      'Returns to launch and lands when the person is lost for the set time (or the track time ends).'],
    limits: ['One person per flight; the tracker picks the person nearest the image centre.', 'Ground assumed flat at take-off height for range estimates.'] },
  { id: 'human_orbit', n: 2, title: 'Orbit person', ic: 'orbit', summary: 'No survey lanes, no KML needed: watch from a station (or right over the drones) and orbit the first person found.',
    options: ['altitude_m', 'transit_mps', 'search_time_s', 'scan_rate_dps', 'search_pitch_deg', 'orbit_radius_m', 'orbit_laps', 'orbit_speed', 'lost_timeout_s', 'rtl_speed'],
    requires: [...VISION_REQ],
    does: ['No waypoints are generated: each aircraft flies straight to one station in the middle of its share of the area.',
      'Holds the station and sweeps yaw slowly for the watch window, gimbal at the search pitch.',
      'A person detected inside the KML area interrupts the watch; people outside it are ignored.',
      'No KML needed: "Around the drones" makes a square area centred on the drones; a single drone then watches from where it took off.',
      'Follows the person and circles them at the set radius, camera kept on them, for the set laps.',
      'Then returns to launch and lands. Person lost → returns to launch.'],
    limits: ['Orbit radius 3–100 m; the circle may extend beyond the KML edge by up to the radius.', 'Orbit speed ≤ 3 m/s.',
      'Keep the radius larger than obstacles around the person (trees, poles).'] },
  { id: 'human_geotag_resume', n: 3, title: 'Geotag & resume', ic: 'pin', summary: 'Survey; fly overhead each person, geotag, release the lock, resume.',
    options: ['altitude_m', 'spacing_m', 'split_grid', 'speed_mps', 'lane_align', 'heading_deg', 'corridor_m', 'search_pitch_nadir', 'camera_hfov_deg', 'camera_vfov_deg', 'lost_timeout_s', 'approach_speed', 'rtl_speed'],
    requires: [...VISION_REQ, GNSS_REQ],
    does: ['Flies survey lanes inside the KML area.', 'For each new person inside the area: approaches until the gimbal looks straight down, records latitude/longitude.',
      'Releases the lock, looks away, resumes the lane from the interruption point.', 'People within 6 m of an earlier geotag are not tagged twice.'],
    limits: ['Geotag accuracy depends on GNSS quality and flat ground (shown as ± metres).'] },
  { id: 'human_geotag_drop_resume', n: 4, title: 'Geotag + drop', payloadChoice: true, ic: 'gift', summary: 'Mission 3 plus one payload release over the first person at nadir.',
    options: ['altitude_m', 'spacing_m', 'split_grid', 'speed_mps', 'lane_align', 'heading_deg', 'corridor_m', 'search_pitch_nadir', 'camera_hfov_deg', 'camera_vfov_deg', 'lost_timeout_s', 'approach_speed', 'delivery_speed', 'airborne_wait_s', 'rtl_speed'],
    requires: [...VISION_REQ, GNSS_REQ,
      ['flight', 'Flight allowed and overhead drop envelope verified in the aircraft profile', d => !!d.data?.flight_enabled, d => d.data?.flight_enabled ? 'yes' : 'no']],
    does: ['Everything in mission 3.', 'Over the first geotagged person: releases the payload once, only when steady and inside the drop height window.',
      'A release is never repeated automatically.'],
    limits: ['Operator must confirm the package is loaded at upload (servo command does not prove delivery).', 'Drop height window comes from the aircraft profile.',
      'Releasing over a person is a deliberate choice: make sure the package is safe to drop.'] },
  { id: 'search_orbit', n: 6, title: 'Search & orbit', ic: 'orbit', auto: true, orbitChoice: true,
    summary: 'Just give the area: drones plan their own lanes, geotag each person, and the drones you choose also orbit them.',
    // Planned as a custom mission: every drone searches and geotags; the chosen drones also orbit.
    features: { camera: true, payload: false, type: 'coverage', detect: true, geotag: true, orbit: false, drop: false, resume: true, finish: 'RTL', emergency: 'RTL' },
    orbitFeatures: { camera: true, payload: false, type: 'coverage', detect: true, geotag: true, orbit: true, drop: false, resume: true, finish: 'RTL', emergency: 'RTL' },
    options: ['altitude_m', 'spacing_m', 'split_grid', 'speed_mps', 'lane_align', 'heading_deg', 'corridor_m', 'search_pitch_nadir', 'camera_hfov_deg', 'camera_vfov_deg', 'lost_timeout_s', 'approach_speed', 'orbit_radius_m', 'orbit_laps', 'orbit_speed', 'rtl_speed'],
    requires: [...VISION_REQ, GNSS_REQ],
    does: ['No Generate step: as soon as the area is set (file, drawn, or the arena) and the conditions are accepted, the lanes are planned and assigned automatically.',
      'Every aircraft flies its share of the area, camera straight down and sweeping sideways.',
      'For each new person beside its lane: moves over them, geotags, then rejoins the lane right there.',
      'The aircraft you allow to orbit also circle that person at the set radius for the set laps before rejoining the lane.',
      'With several aircraft you choose which ones may orbit; the others only geotag and keep searching.'],
    limits: ['Orbit radius 3–100 m; the circle may extend beyond the area edge by up to the radius.', 'Orbit speed ≤ 3 m/s.',
      'Keep the radius larger than obstacles around the person (trees, poles).',
      'Geotag accuracy depends on GNSS quality and flat ground (shown as ± metres).'] },
  { id: 'search_deliver', n: 7, title: 'Search, geotag & deliver', ic: 'gift', auto: true, roleChoice: true, delivers: true,
    summary: 'Search drones geotag people; delivery drones get the geotags over the mesh, split them and drop a package to each.',
    features: { camera: true, payload: false, type: 'coverage', detect: true, geotag: true, orbit: false, drop: false, resume: true, finish: 'RTL', emergency: 'RTL' },
    options: ['altitude_m', 'spacing_m', 'split_grid', 'speed_mps', 'lane_align', 'heading_deg', 'corridor_m', 'search_pitch_nadir', 'camera_hfov_deg', 'camera_vfov_deg', 'lost_timeout_s', 'approach_speed', 'delivery_wait_s', 'delivery_speed', 'delivery_altitude_m', 'airborne_wait_s', 'rtl_speed'],
    requires: [...VISION_REQ, GNSS_REQ],
    does: ['No Generate step: set the area, accept the conditions and choose each aircraft\'s role — it plans and assigns by itself.',
      'Search drones share the area, camera straight down and sweeping sideways, and geotag every person beside their lanes (as mission 3).',
      'Every geotag goes over the drone mesh to the delivery drones.',
      'Delivery drones wait on the ground. Each claims the nearest geotagged person nobody else serves — two delivery drones never take the same person; if one takes person A, the other takes person B.',
      'The delivery drone takes off, flies over the person at mission height, holds steady and releases one package.',
      'With packages left it takes the next person nobody serves (waiting in the air up to the set time for new geotags); when all its packages are dropped — or nobody new is found — it returns and lands.',
      'Each drone\'s package count comes from its own control panel (servos and drops), fetched when it connects.'],
    limits: ['People within 8 m of each other count as one target.',
      'The drop is over the geotag position (no camera check at the drop): accuracy is the geotag\'s (± metres shown).',
      'Drop height must be inside the drop window of the aircraft profile; the package must be safe to drop.',
      'Operator must confirm each delivery drone\'s loaded packages at upload (servo command does not prove delivery).'] },
  { id: 'my_tasks', n: 8, title: 'My drones, my tasks', ic: 'drone', auto: true, perDrone: true,
    summary: 'Every drone its own job, from its own sensors: search lanes, geotag, drop a package at each person, orbit, or deliver to the others\' geotags.',
    // Planned as a custom mission with per-aircraft features (planner, 2026-11-02).
    features: { camera: true, payload: false, type: 'coverage', detect: true, geotag: true, orbit: false, drop: false, resume: true, finish: 'RTL', emergency: 'RTL' },
    options: ['altitude_m', 'spacing_m', 'split_grid', 'speed_mps', 'lane_align', 'heading_deg', 'corridor_m', 'search_pitch_nadir', 'camera_hfov_deg', 'camera_vfov_deg', 'lost_timeout_s', 'approach_speed', 'orbit_radius_m', 'orbit_laps', 'orbit_speed', 'delivery_wait_s', 'delivery_speed', 'delivery_altitude_m', 'airborne_wait_s', 'rtl_speed'],
    requires: [GNSS_REQ],
    does: ['Set each drone\'s job in the table: Search (its own band of lanes), Camera (switch off if removed — then lanes only), Geotag each person, Drop a package over each person it geotags (while packages last), Orbit each person, or Deliver (no lanes: flies to the others\' geotags and drops).',
      'The table starts from what each drone reports (camera, payload servos); a drone with no job stays on the ground.',
      'Geotagged people are shared over the mesh: nobody is geotagged or served twice.',
      'Every drone returns to launch at the end; on an emergency or leaving the area: the emergency action.'],
    limits: ['Drops need a payload servo on that drone and a confirmed load at upload.', 'Geotag accuracy depends on GNSS quality and flat ground.',
      'Delivery drones need at least one drone that searches and geotags.'] },
  { id: 'swarm_coverage', n: 5, title: 'Swarm coverage', ic: 'mesh', summary: 'Every aircraft flies its share of the area. No detection.',
    options: ['altitude_m', 'spacing_m', 'split_grid', 'speed_mps', 'lane_align', 'heading_deg', 'corridor_m', 'rtl_speed'],
    requires: [],
    does: ['Splits the area into one contiguous band of lanes per aircraft.', 'Flies the lanes, returns to launch, lands.'],
    limits: ['No camera use.'] },
];
const MCOLOR = ['#4f8df7', '#9b6cf6', '#ec5fa0', '#f0a12c', '#16a596', '#f2556b', '#22b07d'];
const PAYLOAD_REQ = ['flight', 'Flight allowed and overhead drop envelope verified in the aircraft profile', d => !!d.data?.flight_enabled, d => d.data?.flight_enabled ? 'yes' : 'no'];

/** Hardware a mission cannot do without ('camera payload swarm'); Settings -> Hardware hides the missions it cannot fly. */
export function needsOf(m) {
  const need = m.record?.xml ? studioNeeds(m.record.xml) : {};
  return [(m.requires || []).some(r => VISION_REQ.includes(r)) || need.camera ? 'camera' : '', m.payloadChoice || m.delivers || m.features?.drop || need.payload ? 'payload' : '', m.roleChoice ? 'swarm' : ''].filter(Boolean).join(' ') || null;
}

/** Parameters a custom mission uses, from its features (same catalogue as the built-ins). */
export function optionsFor(f) {
  const o = ['altitude_m'];
  if (f.type === 'watch') o.push('transit_mps', 'search_time_s', 'scan_rate_dps'); else o.push('spacing_m', 'split_grid', 'speed_mps', 'lane_align', 'heading_deg', 'corridor_m');
  if (f.detect) o.push(...(f.geotag ? ['search_pitch_nadir', 'camera_hfov_deg', 'camera_vfov_deg'] : ['search_pitch_deg']), 'lost_timeout_s');
  if (f.type === 'track') o.push('track_duration_s', 'track_distance_m', 'track_record', 'track_wait_s');
  if (f.geotag) o.push('approach_speed');
  if (f.orbit) o.push('orbit_radius_m', 'orbit_laps', 'orbit_speed');
  o.push('rtl_speed');
  return o;
}
export { O as OPTION_CATALOGUE };

/** Mission descriptor for a BT Studio tree (2026-12-04; same shape as MISSIONS entries). Its blocks
 *  (Search my lanes, Watch my station, ...) are filled in for each drone by the planner (template 'studio'). */
function studioMission(rec) {
  const x = rec.xml || '', lanes = /<SearchMyLanes\b/.test(x), watch = /<WatchMyStation\b/.test(x), need = studioNeeds(x);
  const deliver = /<AcquireTarget\b/.test(x);
  return { id: rec.id, n: 'BT', studio: true, record: rec, title: rec.name, ic: 'tree', features: null,
    summary: rec.safe ? `Behaviour tree${lanes ? ' · search lanes' : watch ? ' · watch station' : ''}${deliver ? ' · delivers' : ''}${need.payload ? ' · drops packages' : ''} · safety shell intact`
      : `Draft · ${rec.problems} problem(s): fix it in the studio before flying`,
    options: ['altitude_m', ...(watch ? ['split_grid', 'corridor_m'] : lanes ? ['spacing_m', 'split_grid', 'speed_mps', 'lane_align', 'heading_deg', 'corridor_m'] : []),
      ...(need.camera && lanes ? ['search_pitch_nadir', 'camera_hfov_deg', 'camera_vfov_deg'] : []), 'delivery_altitude_m'],
    requires: [...(need.camera ? VISION_REQ : []), ...(need.gnss ? [GNSS_REQ] : []), ...(need.payload ? [PAYLOAD_REQ] : [])],
    does: ['Your own behaviour tree from the studio. AERIXIS checks its safety shell here and every drone checks it again on upload.',
      ...(lanes ? ['Each drone whose tree has "Search my lanes" flies its own share of the area (planned lanes; separation gates in a fleet).'] : []),
      ...(watch ? ['Each drone whose tree has "Watch my station" flies to its planned station inside the area and watches.'] : []),
      ...(deliver ? ['Drones with AcquireTarget fly to geotagged people nobody has served yet (any drone\'s geotag) and drop a package.'] : []),
      'Take-off height: the plan altitude for drones that search, the delivery layer (plan altitude + 5 m, or the value set below) for the others.'],
    limits: ['AERIXIS checks the safety shell, every node setting and every planned leg. What the mission body does is your design: try it in Simulation first.',
      ...(need.camera ? ['Only people inside the KML area count when the tree uses "Search area filter".'] : [])] };
}

/** Mission descriptor for a saved custom mission (same shape as MISSIONS entries). */
function customMission(rec) {
  const f = rec.features, deliver = !!rec.delivery_drones;
  return { id: rec.id, n: 'C', custom: true, record: rec, title: rec.name, ic: deliver ? 'gift' : f.orbit ? 'orbit' : f.geotag ? 'pin' : f.type === 'track' ? 'person' : 'grid',
    // Delivery drones: the Plan page asks each aircraft's role (search / delivery), as mission 7.
    roleChoice: deliver, delivers: deliver,
    summary: summaryOf(f) + (deliver ? ' · delivery drones bring packages to every geotag' : ''),
    options: [...optionsFor(f), ...(deliver ? ['delivery_wait_s', 'delivery_speed', 'delivery_altitude_m', 'airborne_wait_s'] : [])], features: f,
    requires: [...(f.detect ? VISION_REQ : []), ...(f.geotag ? [GNSS_REQ] : []), ...(f.drop ? [PAYLOAD_REQ] : [])],
    does: rec._does || [summaryOf(f)],
    limits: [...(f.detect ? ['Only people inside the KML area count; the tracker picks the person nearest the image centre.'] : ['No camera use.']),
      ...(f.orbit ? ['Orbit radius 3–100 m; the circle may extend beyond the KML edge by up to the radius. Orbit and tracking are not separation-gated.'] : []),
      ...(f.geotag ? ['Geotag accuracy depends on GNSS quality and flat ground (shown as ± metres).'] : []),
      ...(f.drop ? ['Confirm the package is loaded at upload; the servo command does not prove delivery. A release is never repeated automatically.'] : []),
      ...(f.finish === 'LAND' ? ['Lands where the mission ends — make sure that place is safe to land (not water).'] : []),
      ...(rec.notes ? [`Notes: ${rec.notes}`] : [])] };
}
export function summaryOf(f) {
  const type = { coverage: 'Survey lanes', watch: 'Watch stations', track: 'Survey, then track a person' }[f.type];
  const acts = [f.geotag && 'geotag', f.drop && 'drop', f.orbit && 'orbit'].filter(Boolean);
  return `${type}${f.detect ? (acts.length ? ` · ${acts.join(' + ')}` : '') + (f.resume ? ' · resume' : ' · then end') : ' · no camera'} · finish ${f.finish}`;
}

const COMMON_REQ = [
  ['fresh', 'Aircraft status fresh over the link', d => isFresh(d), d => isFresh(d) ? 'fresh' : d.connection],
];

export const page = {
  id: 'plan', title: 'Plan', sub: 'Mission & area', ic: 'map',
  intro: 'Choose the mission, read and accept its conditions, draw the search area on the map or load a KML file. One tree per aircraft is generated and assigned to Upload.',
  mount(root) {
    this.root = root; this.kmlText = null; this.kmlName = ''; this.inputs = {};
    this.list = h('div', { class: 'mission-list' });
    this.renderList();
    catalog.listeners.add(() => {
      this.renderList();
      const id = store.missionType, rec = customById(id);
      // A deleted mission falls back to the default; changed features need new options and a new plan.
      if ((isCustom(id) && !rec) || (isStudio(id) && !treeById(id))) this.pick('human_geotag_resume', true);
      else if (isCustom(id) && this.shownFeatures !== JSON.stringify(rec.features)) this.pick(id, true);
      else this.renderTerms();
    });
    this.terms = h('div', { class: 'terms' });
    this.accept = h('input', { type: 'checkbox', onchange: () => { this.updateButtons(); this.autoPlan(); } });
    this.missionCard = card({ title: 'Mission', sub: 'last choice is remembered', ic: 'grid', accent: 'violet' },
      h('div', { class: 'row', style: { gap: '6px', marginBottom: '6px' } },
        // BT Studio (2026-12-03): a fully custom mission from the drone's behaviour-tree nodes.
        h('button', { class: 'btn sm', title: 'Build your own mission node by node: actions, conditions, decorators and controls. The safety shell stays locked.',
          onclick: () => openStudio({ onUse: id => this.useTree(id) }) }, h('span', { html: icon('tree') }), 'Build with behaviour tree'),
        h('button', { class: 'btn sm primary', onclick: () => this.build({}) }, h('span', { html: icon('plus') }), 'New mission')), this.list);
    this.termsCard = card({ title: 'Conditions', ic: 'shield', accent: 'amber', right: this.termsBadge = badge('—') }, this.terms);
    // area
    this.fileInput = h('input', { type: 'file', accept: '.kml', style: { display: 'none' }, onchange: e => this.loadFile(e.target.files[0]) });
    this.drop = h('div', { class: 'drop', onclick: () => this.fileInput.click() },
      h('b', {}, 'Load KML area — drop the file here or click'), h('small', {}, 'or draw the area on the map below · polygon; holes and no-fly zones in a file are respected'), this.fileInput);
    ['dragenter', 'dragover'].forEach(ev => this.drop.addEventListener(ev, e => { e.preventDefault(); this.drop.classList.add('over'); }));
    ['dragleave', 'drop'].forEach(ev => this.drop.addEventListener(ev, e => { e.preventDefault(); this.drop.classList.remove('over'); }));
    this.drop.addEventListener('drop', e => this.loadFile(e.dataTransfer.files[0]));
    this.mapBox = h('div', { class: 'map' });
    // Simulation: the whole rescue arena (10 m inside its edges) as the search area, one click.
    this.arenaBtn = h('button', { class: 'btn sm', style: { display: 'none', marginTop: '8px' }, onclick: () => this.useArena() },
      h('span', { html: icon('grid') }), 'Use arena as search area');
    // Draw the area on the map (Simulation and Field): toggle, corners by clicking, finish -> KML.
    this.drawToggle = h('input', { type: 'checkbox', onchange: e => (e.target.checked ? this.drawer?.start() : this.drawer?.stop()) });
    this.drawInfo = h('span', { class: 'draw-info' });
    const dbtn = (ic, label, title, fn, cls = 'btn sm') => h('button', { class: cls, title, onclick: fn }, h('span', { html: icon(ic) }), label);
    this.drawBtns = {
      undo: dbtn('undo', 'Undo', 'Remove the last corner (Ctrl+Z)', () => this.drawer?.undo()),
      clear: dbtn('stop', 'Clear', 'Remove every corner', () => this.drawer?.clear()),
      fit: dbtn('map', 'Zoom to it', 'Show the whole drawn area', () => this.drawer?.fit()),
      save: dbtn('download', 'Save .kml', 'Save the drawn area as a KML file (to reuse or share)', () => this.saveDrawn()),
      use: dbtn('check', 'Use as search area', 'Finish the polygon and plan the mission in it (Enter)', () => this.useDrawn(this.drawer?.points || []), 'btn sm primary'),
    };
    this.drawHelp = h('div', { class: 'draw-help faint' }, 'Click the map to add corners · drag a corner to move it · drag a small dot to add a corner between two · right-click a corner to remove it · click the first corner, double-click or press Enter to finish · Esc stops drawing.');
    this.drawBar = h('div', { class: 'draw-bar' },
      h('label', { class: 'switch draw-switch', title: 'Draw the search area on the map instead of loading a file' }, this.drawToggle, h('span', { class: 'slider' }),
        h('b', {}, h('span', { html: icon('pen') }), 'Draw area on map')),
      this.drawInfo,
      h('div', { class: 'draw-actions' }, ...Object.values(this.drawBtns)),
      this.drawHelp);
    // No KML (2026-11-12): a square centred on the drones, for watch/orbit and track missions.
    this.localRadius = h('select', { title: 'Half the side of the square around the drones',
      onchange: () => { prefs.set('localRadius', +this.localRadius.value); if (this.localArea) this.useAroundDrones(); } },
      ...LOCAL_RADII.map(r => h('option', { value: r, selected: +prefs.get('localRadius', 150) === r }, `${r} m`)));
    this.localBar = h('div', { class: 'row local-area-bar', style: { marginTop: '8px', gap: '8px', alignItems: 'center' } },
      h('button', { class: 'btn sm', title: 'No KML: a square area centred on the drones (orbit or track the first person seen there)', onclick: () => this.useAroundDrones() },
        h('span', { html: icon('drone') }), 'Around the drones (no KML)'),
      this.localRadius, h('span', { class: 'faint', style: { fontSize: '11.5px' } }, 'each side of the drones · best for Orbit person and Track & target'),
      this.fixNote = h('span', { class: 'faint', style: { fontSize: '11.5px', marginLeft: 'auto' } }));
    this.areaCard = card({ title: 'Search area', ic: 'map', accent: 'teal', right: this.areaBadge = badge('no KML') }, this.drop, this.localBar, this.arenaBtn, this.mapBox, this.drawBar);
    // options + generate
    this.optionBox = h('div', { class: 'fields' });
    this.fleetBox = h('div', { class: 'fields' });
    this.genBtn = h('button', { class: 'btn primary', onclick: () => this.generate() }, h('span', { html: icon('bolt') }), 'Generate & assign trees');
    this.toUpload = h('button', { class: 'btn', disabled: true, onclick: () => { location.hash = '#upload'; } }, 'Review in Upload', h('span', { html: icon('arrow') }));
    this.progress = h('div', { class: 'progress', style: { display: 'none' } }, h('span'));
    this.result = h('div');
    this.emBox = h('div', { class: 'seg' });
    this.saveVals = h('button', { class: 'btn sm', style: { display: 'none' }, onclick: () => this.saveValues() }, 'Save values to this mission');
    this.optCard = card({ title: 'Parameters', sub: 'only what this mission uses', ic: 'bolt', accent: 'pink', right: this.saveVals }, this.optionBox,
      h('div', { class: 'row', style: { marginTop: '12px' } }, h('span', { class: 'kicker' }, 'On emergency'), this.emBox,
        h('span', { class: 'faint', style: { fontSize: '11.5px' } }, 'recovery branch of every tree + default in the Emergency view')),
      this.orbitBox = h('div', { class: 'orbit-pick', style: { display: 'none' } }),
      h('div', { class: 'kicker', style: { marginTop: '12px' } }, 'Measured endurance per aircraft (min)'), this.fleetBox,
      h('div', { class: 'row', style: { marginTop: '12px' } }, this.genBtn, this.toUpload, this.genNote = h('span', { class: 'faint', style: { fontSize: '11.5px' } })), this.progress, this.result);
    root.append(h('div', { class: 'cols-plan' },
      h('div', { class: 'grid', style: { alignContent: 'start' } }, this.missionCard, this.termsCard),
      h('div', { class: 'grid', style: { alignContent: 'start' } }, this.areaCard, this.optCard)));
    this.map = createMap(this.mapBox);
    this.autoZoom = autoZoom(this.map, this.mapBox);
    this.setupDrawing();
    loadCatalog();
    this.pick(MISSIONS.some(m => m.id === store.missionType) || isCustom(store.missionType) || isStudio(store.missionType) ? store.missionType : 'human_geotag_resume', true);
    // A set-up without a camera (Settings -> Hardware) starts with a mission it can fly; an existing plan is left alone.
    features.on(() => { if (!store.plan && String(needsOf(this.mission()) || '').split(' ').some(n => n && !features.has(n))) this.pick('swarm_coverage', true); });
  },
  shown() { this.map?.resize(); this.renderFleet(); this.renderOrbit(); },
  /** Put a plan from the AI planner into this form (mission, parameters, roles, emergency). The
   *  operator still reads and accepts the conditions; the planner then makes the trees. */
  async applyAiPlan(p) {
    let id = p.mission;
    if (id === 'custom') {
      const taken = new Set(catalog.custom.map(r => r.name.toLowerCase()));
      let name = `AI ${p.custom_name || 'mission'}`.slice(0, 52);
      if (taken.has(name.toLowerCase())) name = `${name} ${new Date().toTimeString().slice(0, 5)}`;
      const options = Object.fromEntries(Object.entries(p.params || {}).filter(([n]) => O[n]).map(([n, v]) => [O[n][0], v]));
      const rec = await saveMission({ name, features: { ...p.features, emergency: p.emergency }, options,
        delivery_drones: !!p.delivery_drones, notes: 'Planned with the offline AI planner' });
      id = rec.id;
    }
    if (!(MISSIONS.some(m => m.id === id) || isCustom(id) || isStudio(id))) throw new Error(`Unknown mission ${id}`);
    this.pick(id, true);
    for (const [name, value] of Object.entries(p.params || {})) {
      const spec = O[name]; if (!spec) continue;
      const [key, , , , , remembered = key] = spec;
      prefs.set('opt.' + remembered, value);
      const input = this.inputs[key + ':' + name]; if (input) input.value = value;
    }
    if (Object.keys(p.roles || {}).length) prefs.set('droneRoles', { ...(prefs.get('droneRoles', {}) || {}), ...p.roles });
    if (p.orbit_drones?.length) prefs.set('orbitDrones', p.orbit_drones);
    if (p.tasks && Object.keys(p.tasks).length) prefs.set('droneTasks', { ...(prefs.get('droneTasks', {}) || {}), ...p.tasks });
    setEmergencyAction(p.emergency, id);
    this.renderEmergency(); this.renderOrbit(); this.renderTerms();
    this.termsCard.scrollIntoView({ behavior: 'smooth', block: 'center' });
  },
  mission() {
    if (isStudio(store.missionType)) {
      const rec = treeById(store.missionType);
      if (rec) return studioMission(rec);
      return { id: store.missionType, n: 'BT', studio: true, title: 'Behaviour tree (loading…)', options: ['altitude_m'], requires: [], does: [], limits: [], features: null };
    }
    if (isCustom(store.missionType)) {
      const rec = customById(store.missionType);
      if (rec) return customMission(rec);
      // Saved missions are still loading (or this one was deleted): show it as a placeholder.
      return { id: store.missionType, n: 'C', custom: true, title: 'Saved mission (loading…)', options: ['altitude_m'], requires: [], does: [], limits: [], features: null };
    }
    return MISSIONS.find(m => m.id === store.missionType) || MISSIONS[2];
  },
  renderList() {
    const id = store.missionType;
    const row = (m, color, acts) => h('div', { class: `mrow ${m.id === id ? 'selected' : ''}`, 'data-mission': m.id, 'data-needs': needsOf(m), style: { '--m': color } },
      h('button', { class: 'mpick', onclick: () => this.pick(m.id) }, h('span', { class: 'n' }, m.n), h('span', {}, h('b', {}, m.title), h('small', {}, m.summary))),
      h('div', { class: 'acts' }, ...acts));
    const act = (ic, title, fn, cls = '') => h('button', { class: `icon-btn sm ${cls}`, title, 'aria-label': title, html: icon(ic), onclick: e => { e.stopPropagation(); fn(); } });
    const custom = catalog.custom;
    fill(this.list, [
      h('div', { class: 'kicker' }, 'Built-in · always available, never deleted'),
      ...MISSIONS.map((m, i) => row(m, MCOLOR[i], [act('file', 'Edit a copy', () => this.build({ copyOf: m }))])),
      h('div', { class: 'kicker', style: { marginTop: '8px' } }, `My missions · saved on this GCS (${custom.length})`),
      ...(custom.length ? custom.map((rec, i) => row(customMission(rec), ['#22b5c9', '#5b6cf0', '#f2556b', '#3fae5a'][i % 4], [
        act('code', 'Edit', () => this.build({ record: rec })),
        act('file', 'Edit a copy', () => this.build({ record: rec, copy: true })),
        act('stop', 'Delete', () => this.remove(rec), 'del')]))
        : [h('p', { class: 'faint', style: { margin: '2px 4px', fontSize: '12px' } }, catalog.error ? `Saved missions unavailable: ${catalog.error}` : 'None yet — press "New mission" or edit a copy of a built-in one.')]),
      // BT Studio trees (2026-12-04): built node by node; the planner fills in each drone's blocks.
      h('div', { class: 'kicker', style: { marginTop: '8px' } }, `My behaviour trees · built in the studio (${catalog.trees.length})`),
      ...(catalog.trees.length ? catalog.trees.map((rec, i) => row(studioMission(rec), ['#8b5cf6', '#ec4899', '#14b8a6', '#f59e0b'][i % 4], [
        act('code', 'Open in the studio', () => openStudio({ open: rec, onUse: id => this.useTree(id) }))]))
        : [h('p', { class: 'faint', style: { margin: '2px 4px', fontSize: '12px' } }, 'None yet — press "Build with behaviour tree".')])]);
  },
  build(arg) {
    const values = {};
    for (const input of Object.values(this.inputs)) if (input.dataset.key) values[input.dataset.key] = +input.value;
    openBuilder({ ...arg, values, fleetSize: store.fleet.length || 1, onSaved: rec => this.pick(rec.id) });
  },
  async remove(rec) {
    if (!(await confirmDialog(`Delete "${rec.name}"?`, 'The saved mission is removed from this GCS. Built-in missions and trees already uploaded to aircraft are not affected.', { ok: 'Delete', kind: 'danger' }))) return;
    try { await deleteMission(rec.id); toast('Mission deleted', rec.name, 'ok'); } catch (e) { toast('Delete failed', e.message, 'bad'); }
  },
  async saveValues() {
    const m = this.mission(); if (!m.custom || !m.record) return;
    const options = { ...m.record.options };
    for (const input of this.optionBox.querySelectorAll('input, select')) options[input.dataset.key] = +input.value;
    try {
      const { saveMission } = await import('./missions.js');
      await saveMission({ id: m.record.id, name: m.record.name, features: { ...m.record.features, emergency: emergencyAction() }, options, notes: m.record.notes, based_on: m.record.based_on });
      toast('Values saved', m.record.name, 'ok');
    } catch (e) { toast('Save failed', e.message, 'bad'); }
  },
  renderEmergency() {
    const cur = emergencyAction();
    fill(this.emBox, ['RTL', 'LAND'].map(a => h('button', { class: cur === a ? 'active' : '', onclick: () => { setEmergencyAction(a); this.renderEmergency(); this.renderTerms(); } },
      a === 'RTL' ? 'Return to launch' : 'Land in place')));
  },
  /** "Fly this tree" in the studio: reload the saved trees, then choose it as the mission. */
  async useTree(id) {
    await loadMissions().catch(() => {});
    if (!treeById(id)) return toast('Behaviour tree', 'The tree was not found on this GCS.', 'bad');
    this.pick(id, true);
    this.missionCard.scrollIntoView({ behavior: 'smooth', block: 'start' });
    toast('Behaviour tree chosen', `"${treeById(id).name}": load or draw the area, accept the conditions, then Generate & assign trees.`, 'ok', 8000);
  },
  pick(id, silent) {
    const changed = store.missionType !== id;
    store.missionType = id; prefs.set('mission', id);
    this.list.querySelectorAll('.mrow').forEach(b => b.classList.toggle('selected', b.dataset.mission === id));
    if (changed || silent) this.accept.checked = false;
    const m = this.mission();
    if (m.custom && m.record && changed) {
      // A saved mission brings its own parameter values.
      for (const [key, value] of Object.entries(m.record.options || {})) {
        prefs.set('opt.' + key, value);
        for (const input of Object.values(this.inputs)) if (input.dataset.key === key) input.value = value;
      }
    }
    if (m.custom && m.record && !m.record._does) import('./missions.js').then(x => x.describeMission(m.record.features, store.fleet.length || 1))
      .then(r => { m.record._does = r.does; if (store.missionType === m.id) this.renderTerms(); }).catch(() => {});
    this.saveVals.style.display = m.custom && m.record ? '' : 'none';
    this.renderEmergency();
    this.shownFeatures = JSON.stringify(m.features || null);
    fill(this.optionBox, m.options.map(name => {
      const [key, label, def, min, max, remembered = key] = O[name];
      const input = this.inputs[key + ':' + name] ||= SELECTS[name]
        ? h('select', { onchange: () => { prefs.set('opt.' + remembered, +input.value); this.autoPlan(); } },
            ...SELECTS[name].map((text, v) => h('option', { value: v, selected: +prefs.get('opt.' + remembered, def) === v }, text)))
        : h('input', { type: 'number', step: 'any', min, max, value: prefs.get('opt.' + remembered, def),
        onchange: () => { prefs.set('opt.' + remembered, +input.value); } });
      input.dataset.key = key;
      return h('label', { class: 'field' }, label, input, h('small', {}, SELECTS[name] ? SELECTS[name].join(' or ').toLowerCase() : `${min} … ${max}`));
    }));
    this.renderTerms();
    this.renderOrbit();
    store.plan = null; this.map?.showPlan(null); fill(this.result, []); this.toUpload.disabled = true; this.done = false;
    if (!silent && changed) toast(m.custom ? `My mission: ${m.title}` : `Mission ${m.n}: ${m.title}`, 'Read and accept its conditions before generating.');
  },
  requirements() {
    const m = this.mission(), drones = store.fleet;
    const rows = [['Search area (KML, drawn, or around the drones)', !!this.kmlText, this.kmlText ? this.kmlName : 'none', true],
      ['At least one aircraft registered', drones.length > 0, `${drones.length}`, true]];
    for (const [, label, test, value] of [...COMMON_REQ, ...m.requires]) {
      const pass = drones.filter(test);
      rows.push([label, drones.length > 0 && pass.length === drones.length, drones.length ? drones.map(d => `${d.drone_id}: ${value(d)}`).join(' · ') : '—', false]);
    }
    if (drones.length > 1) {
      const meshOk = drones.every(d => !linksOf(d).swarm?.required || linksOf(d).swarm?.peers_fresh);
      rows.push(['Mesh link between all aircraft (fleet > 1)', meshOk, meshOk ? 'peers fresh' : 'peer missing', false]);
      const close = drones.filter(d => linksOf(d).swarm?.required && !linksOf(d).swarm?.separation_safe).map(d => d.drone_id);
      rows.push(['Aircraft ≥ 15 m apart (10 m + GNSS uncertainty)', !close.length, close.length ? `too close: ${close.join(', ')}` : 'separated', false]);
    }
    return rows;
  },
  renderTerms() {
    const m = this.mission(), rows = this.requirements();
    if (m.custom && m.record?._does) m.does = m.record._does;
    const blocking = rows.filter(r => r[3] && !r[1]).length, pending = rows.filter(r => !r[3] && !r[1]).length;
    this.termsBadge.className = `badge ${blocking ? 'bad' : pending ? 'warn' : 'ok'}`;
    this.termsBadge.textContent = blocking ? `${blocking} missing` : pending ? `${pending} not met yet` : 'all met';
    fill(this.terms, [
      h('h4', {}, 'Requirements'), h('div', { style: { padding: '2px 0 6px' } }, ...rows.map(([label, ok, value, hard]) =>
        h('div', { class: `req ${ok ? 'ok' : hard ? 'bad' : 'warn'}`, title: hard ? 'required to plan' : 'required before Start (checked again onboard)' },
          h('span', { class: 'm' }), h('span', {}, label), h('span', { class: 'v' }, value)))),
      h('h4', {}, 'What the aircraft will do'), h('ul', {}, ...m.does.map(t => h('li', {}, t))),
      h('h4', {}, 'Limits and operator duties'), h('ul', {}, ...m.limits.map(t => h('li', {}, t)),
        h('li', {}, 'A geofence and RC/manual override must be configured on the flight controller.'),
        store.fleet.length > 1 ? h('li', {}, 'Fleet: launch points at least 15 m apart. A swarm aircraft stops its search and returns if another comes closer than 10 m plus GNSS uncertainty.') : null,
        h('li', {}, `Low battery, lost position or an unhealthy vehicle aborts the mission: ${emergencyAction() === 'LAND' ? 'land in place (operator setting)' : 'return to launch and land'}.`)),
      h('label', { class: 'accept' }, this.accept, h('span', {}, `I have read the conditions of ${m.custom || m.studio ? `"${m.title}"` : `mission ${m.n}`} and the area is clear for flight.`))]);
    this.updateButtons();
  },
  updateButtons() {
    const hard = this.requirements().filter(r => r[3] && !r[1]);
    this.genBtn.disabled = !this.accept.checked || hard.length > 0;
    this.genNote.textContent = hard.length ? hard.map(r => r[0]).join('; ') : !this.accept.checked ? 'Accept the conditions first' : '';
  },
  // Mission 6 "Search & orbit": which aircraft may orbit a person (the others geotag only).
  orbitDrones(drones = store.fleet.filter(isFresh)) {
    if (drones.length === 1) return [drones[0].drone_id];
    const chosen = prefs.get('orbitDrones', []) || [];
    return drones.map(d => d.drone_id).filter(id => chosen.includes(id));
  },
  /** Camera field of view for this drone's search sweep: the manual value, else its report. */
  /** Where the drone is now (2026-12-12): its route starts at the lane end nearest to it. */
  homeEntry(d) {
    const g = rescueOf(d)?.gps;
    return g && isFinite(g.latitude) && isFinite(g.longitude) && (g.latitude || g.longitude) ? { home: { latitude: +g.latitude, longitude: +g.longitude } } : {};
  },
  cameraEntry(d) {
    const val = name => +([...this.optionBox.querySelectorAll('input')].find(i => i.dataset.key === name)?.value || 0);
    const cam = cameraOf(d), hfov = val('camera_hfov_deg') || cam?.hfov, vfov = val('camera_vfov_deg') || cam?.vfov;
    return hfov && vfov ? { camera_hfov_deg: hfov, camera_vfov_deg: vfov } : {};
  },
  // Mission 7: role of each aircraft ('search' | 'delivery'); default first half search.
  droneRoles(drones = store.fleet.filter(isFresh)) {
    const saved = prefs.get('droneRoles', {}) || {}, half = Math.ceil(drones.length / 2);
    // Default: a drone that reports no payload servo searches; otherwise first half search.
    return Object.fromEntries(drones.map((d, i) => [d.drone_id, saved[d.drone_id]
      || (payloadOf(d) && !payloadOf(d).capacity ? 'search' : i < half ? 'search' : 'delivery')]));
  },
  rolesValid(roles) {
    const v = Object.values(roles);
    return v.includes('search') && v.includes('delivery') && !this.emptyDeliverers(roles).length;
  },
  /** Delivery drones that report no payload servo (cannot deliver anything). */
  emptyDeliverers(roles) {
    return store.fleet.filter(d => roles[d.drone_id] === 'delivery' && payloadOf(d) && !payloadOf(d).capacity).map(d => d.label);
  },
  /** Mission 4 (2026-12-06, user): which drones carry packages. Without: search, geotag and help only (no drop or
   *  delivery steps in its tree, nothing to load at upload). Default: drones that report a payload servo carry. */
  payloadDrones(drones = store.fleet.filter(isFresh)) {
    const saved = prefs.get('payloadDrones', {}) || {};
    return Object.fromEntries(drones.map(d => [d.drone_id, saved[d.drone_id] ?? !(payloadOf(d) && !payloadOf(d).capacity)]));
  },
  renderPayload(drones) {
    const carry = this.payloadDrones(drones);
    const n = Object.values(carry).filter(Boolean).length;
    fill(this.orbitBox, [
      h('div', { class: 'kicker' }, 'Which drones carry packages'),
      h('div', { class: 'orbit-list' }, ...drones.map(d => {
        const on = carry[d.drone_id], pay = payloadOf(d), noServo = pay && !pay.capacity;
        return h('button', { class: `orbit-chip role-chip ${on ? 'on delivery' : 'search'}`,
          title: noServo ? 'This drone reports no payload servo: it can only search.' : 'Click to switch: carries packages (geotag + drop + deliver) or search only',
          onclick: () => { if (noServo && !on) return toast(`${d.label} has no payload servo`, 'Set one on its control panel to carry packages.', 'warn');
            prefs.set('payloadDrones', { ...(prefs.get('payloadDrones', {}) || {}), [d.drone_id]: !on }); this.renderOrbit(); this.autoPlan(); } },
          h('span', { html: icon(on ? 'gift' : 'pin') }), `${d.label} · ${on ? `Packages${pay?.capacity ? ' (' + pay.capacity + ')' : ''}` : 'Search only'}`);
      })),
      h('small', { class: 'faint' }, n ? `${n} drone${n === 1 ? '' : 's'} carr${n === 1 ? 'ies' : 'y'} packages; the others search, geotag and help only. Click a drone to switch.`
        : 'No drone carries packages: everyone searches and geotags (no drops).')]);
  },
  renderRoles(drones) {
    const roles = this.droneRoles(drones);
    const n = r => Object.values(roles).filter(x => x === r).length;
    fill(this.orbitBox, [
      h('div', { class: 'kicker' }, 'Role of each aircraft'),
      h('div', { class: 'orbit-list' }, ...drones.map(d => {
        const role = roles[d.drone_id];
        const pay = payloadOf(d), packages = pay ? ` · ${pay.capacity} pkg${pay.capacity === 1 ? '' : 's'}` : '';
        return h('button', { class: 'orbit-chip role-chip on ' + role, title: pay ? `Payload set-up on the drone: ${pay.servos.map(s => `set ${s.set} × ${s.drops}`).join(', ') || 'none'}. Click to switch between search and delivery.` : 'Click to switch between search and delivery',
          onclick: () => { prefs.set('droneRoles', { ...(prefs.get('droneRoles', {}) || {}), [d.drone_id]: role === 'search' ? 'delivery' : 'search' });
            this.orbitBox.classList.remove('ask'); this.renderOrbit(); this.autoPlan(); } },
          h('span', { html: icon(role === 'search' ? 'pin' : 'gift') }), `${d.label} · ${role === 'search' ? 'Search' : 'Delivery' + packages}`);
      })),
      (() => {
        const empty = this.emptyDeliverers(roles);
        const total = drones.filter(d => roles[d.drone_id] === 'delivery').reduce((a, d) => a + (payloadOf(d)?.capacity || 0), 0);
        return h('small', { class: empty.length ? '' : 'faint', style: empty.length ? { color: '#e5484d' } : {} },
          empty.length ? `${empty.join(', ')} report no payload servo — make them search, or set a servo on their control panel.`
            : this.rolesValid(roles) ? `${n('search')} search, ${n('delivery')} delivery${total ? ` · ${total} packages on board` : ''}. Click an aircraft to switch its role.`
              : drones.length < 2 ? 'Mission 7 needs at least two aircraft (one searches, one delivers).' : 'Needs at least one search drone and one delivery drone.');
      })()]);
  },
  /** Mission 8: each drone's job, starting from what it reports (camera, payload servos). */
  droneTasks(drones = store.fleet.filter(isFresh)) {
    const saved = prefs.get('droneTasks', {}) || {};
    return Object.fromEntries(drones.map(d => {
      const cam = !!cameraOf(d), pkg = (payloadOf(d)?.capacity || 0) > 0, t = saved[d.drone_id] || {};
      const camera = cam && t.camera !== false;
      return [d.drone_id, { search: t.search ?? true, camera, geotag: camera && (t.geotag ?? true), drop: pkg && camera && !!t.drop,
        orbit: camera && !!t.orbit, deliver: pkg && !!t.deliver, hasCam: cam, hasPkg: pkg, packages: payloadOf(d)?.capacity || 0 }];
    }));
  },
  setTask(id, key, value) {
    const all = prefs.get('droneTasks', {}) || {}, t = { ...(all[id] || {}), [key]: value };
    if (key === 'deliver' && value) t.search = false;          // a delivery drone flies no lanes
    if (key === 'search' && value) t.deliver = false;
    if (key === 'drop' && value) t.geotag = true;              // the drop follows the geotag
    all[id] = t; prefs.set('droneTasks', all);
    this.renderOrbit(); this.autoPlan();
  },
  /** Fleet entries for the planner from the task table (null = drone stays on the ground). */
  taskEntry(t) {
    if (t.deliver) return { role: 'delivery' };
    if (!t.search) return null;
    const detect = t.camera && (t.geotag || t.orbit);
    return { features: { camera: t.camera, payload: t.drop, type: 'coverage', detect, geotag: detect && t.geotag, orbit: detect && t.orbit,
      drop: detect && t.geotag && t.drop, resume: true, finish: 'RTL' } };
  },
  tasksValid(tasks) {
    const v = Object.values(tasks), searching = v.filter(t => t.search && !t.deliver);
    if (!searching.length) return 'Give at least one drone the Search job.';
    if (v.some(t => t.deliver) && !searching.some(t => t.camera && t.geotag)) return 'Delivery drones need at least one drone that searches with its camera and geotags.';
    return '';
  },
  renderTasks(drones) {
    const tasks = this.droneTasks(drones), problem = this.tasksValid(tasks);
    const cell = (d, key, label, enabled, title) => h('label', { class: 'task-cell' + (tasks[d.drone_id][key] ? ' on' : '') + (enabled ? '' : ' off'), title },
      h('input', { type: 'checkbox', checked: tasks[d.drone_id][key], disabled: !enabled, onchange: e => this.setTask(d.drone_id, key, e.target.checked) }), label);
    fill(this.orbitBox, [
      h('div', { class: 'kicker' }, 'Each drone\'s job'),
      h('div', { class: 'task-table' }, ...drones.map(d => {
        const t = tasks[d.drone_id];
        return h('div', { class: 'task-row' },
          h('b', {}, d.label, h('small', { class: 'faint' }, ` ${t.hasCam ? 'camera' : 'no camera'} · ${t.packages} pkg`)),
          cell(d, 'search', 'Search', !t.deliver, 'Its own band of survey lanes'),
          cell(d, 'camera', 'Camera', t.hasCam && t.search, t.hasCam ? 'Switch off if the camera is removed: lanes only' : 'This drone reports no camera'),
          cell(d, 'geotag', 'Geotag', t.search && t.camera, 'Fly over each person found and record the position'),
          cell(d, 'drop', 'Drop', t.search && t.camera && t.hasPkg, t.hasPkg ? 'Drop a package over each person it geotags, while packages last' : 'No payload servo on this drone'),
          cell(d, 'orbit', 'Orbit', t.search && t.camera, 'Circle each person found'),
          cell(d, 'deliver', 'Deliver', t.hasPkg, t.hasPkg ? 'No lanes: fly to the others\' geotags and drop a package to each' : 'No payload servo on this drone'));
      })),
      h('small', { class: problem ? '' : 'faint', style: problem ? { color: '#e5484d' } : {} }, problem || 'A drone with neither Search nor Deliver stays on the ground. Change any box: the plan updates by itself.')]);
  },
  renderOrbit() {
    if (!this.orbitBox) return;
    const m = this.mission(), drones = store.fleet.filter(isFresh);
    this.orbitBox.style.display = m.orbitChoice || m.roleChoice || m.perDrone || m.studio || (m.payloadChoice && drones.length) ? '' : 'none';
    if (m.studio) return this.renderStudioTrees(drones);
    if (m.perDrone) return this.renderTasks(drones);
    if (m.roleChoice) return this.renderRoles(drones);
    if (m.payloadChoice) return this.renderPayload(drones);
    if (!m.orbitChoice) return;
    const chosen = this.orbitDrones(drones);
    fill(this.orbitBox, [
      h('div', { class: 'kicker' }, drones.length > 1 ? 'Which aircraft may orbit a person?' : 'Orbit'),
      drones.length > 1
        ? h('div', { class: 'orbit-list' }, ...drones.map(d => h('label', { class: 'orbit-chip' + (chosen.includes(d.drone_id) ? ' on' : '') },
            h('input', { type: 'checkbox', checked: chosen.includes(d.drone_id), onchange: e => {
              const set = new Set(prefs.get('orbitDrones', []) || []);
              e.target.checked ? set.add(d.drone_id) : set.delete(d.drone_id);
              prefs.set('orbitDrones', [...set]); this.orbitBox.classList.remove('ask'); this.renderOrbit(); this.autoPlan();
            } }), h('span', { html: icon('orbit') }), d.label)))
        : h('p', { class: 'faint', style: { margin: '2px 0 0', fontSize: '12px' } }, drones.length ? `${drones[0].label} geotags and orbits each person.` : 'Connect an aircraft first.'),
      drones.length > 1 ? h('small', { class: 'faint' }, chosen.length ? `${chosen.length} of ${drones.length} orbit; the others geotag and keep searching.` : 'None chosen yet: tick at least one.') : null]);
  },
  /** Studio missions: which saved tree each aircraft flies (default: the chosen tree), or none. */
  studioTrees(drones = store.fleet.filter(isFresh)) {
    const chosen = prefs.get('studioTrees', {}) || {}, out = {};
    for (const d of drones) { const v = chosen[d.drone_id]; out[d.drone_id] = v === 'ground' ? 'ground' : treeById(v)?.safe ? v : this.mission().id; }
    return out;
  },
  renderStudioTrees(drones) {
    const m = this.mission(), map = this.studioTrees(drones), safe = catalog.trees.filter(t => t.safe);
    fill(this.orbitBox, [h('div', { class: 'kicker' }, 'Tree for each aircraft'),
      drones.length ? h('div', { class: 'studio-trees' }, ...drones.flatMap(d => [h('b', {}, d.label),
        h('select', { onchange: e => { const all = { ...(prefs.get('studioTrees', {}) || {}) }; all[d.drone_id] = e.target.value; prefs.set('studioTrees', all); this.renderOrbit(); } },
          ...safe.map(t => h('option', { value: t.id, selected: map[d.drone_id] === t.id }, t.id === m.id ? `${t.name} (this mission)` : t.name)),
          h('option', { value: 'ground', selected: map[d.drone_id] === 'ground' }, 'Stays on the ground'))]))
        : h('p', { class: 'faint', style: { margin: '2px 0 0', fontSize: '12px' } }, 'Connect an aircraft first.'),
      h('small', { class: 'faint' }, 'Drones whose tree has "Search my lanes" share the area; the others get no lanes and fly at the delivery layer.')]);
  },
  askOrbit() {
    this.renderOrbit(); this.orbitBox.classList.add('ask');
    this.orbitBox.scrollIntoView({ behavior: 'smooth', block: 'center' });
  },
  /** Missions with auto planning (6): plan and assign as soon as everything needed is there. */
  autoPlan() {
    const m = this.mission();
    if (!m.auto || !this.kmlText || !this.accept.checked) return;
    if (this.requirements().some(r => r[3] && !r[1])) return;
    const drones = store.fleet.filter(isFresh);
    if (m.orbitChoice && drones.length > 1 && !this.orbitDrones(drones).length) return this.askOrbit();
    if (m.roleChoice && !this.rolesValid(this.droneRoles(drones))) return this.askOrbit();
    if (m.perDrone && this.tasksValid(this.droneTasks(drones))) return this.askOrbit();
    clearTimeout(this.autoTimer);
    this.autoTimer = setTimeout(() => this.generate(false), 400);
  },
  renderFleet() {
    const drones = store.fleet;
    fill(this.fleetBox, drones.length ? drones.map(d => {
      const key = 'endurance.' + d.drone_id;
      const input = this.inputs[key] ||= h('input', { type: 'number', min: 1, step: 'any', value: prefs.get(key, 20), onchange: () => prefs.set(key, +input.value) });
      return h('label', { class: 'field' }, d.label, input);
    }) : [h('p', { class: 'muted', style: { margin: 0 } }, 'Add aircraft in step 1 — one tree is made per registered aircraft.')]);
  },
  setupDrawing() {
    if (!this.map) return;
    this.drawer = createAreaDrawer(this.map, { onChange: s => this.renderDraw(s), onFinish: pts => this.useDrawn(pts) });
    // The same toggle as a button on the map itself.
    const plan = this;
    const Draw = L.Control.extend({ options: { position: 'topleft' }, onAdd() {
      const b = L.DomUtil.create('a', 'draw-ctl'); b.href = '#'; b.title = 'Draw the search area on the map';
      b.innerHTML = `${icon('pen')}<span>Draw area</span>`;
      L.DomEvent.disableClickPropagation(b);
      L.DomEvent.on(b, 'click', e => { L.DomEvent.preventDefault(e); plan.drawer.toggle(); });
      const wrap = L.DomUtil.create('div', 'leaflet-bar draw-ctl-wrap'); wrap.append(b); plan.drawCtl = b; return wrap; } });
    new Draw().addTo(this.map.map);
    this.renderDraw({ active: false, points: this.drawer.points, used: false });
  },
  renderDraw({ active, points }) {
    const n = points.length, st = polygonStats(points), bad = n >= 4 && selfIntersects(points);
    this.drawToggle.checked = active;
    this.drawCtl?.classList.toggle('on', active);
    this.drawBar.classList.toggle('on', active);
    this.drawHelp.style.display = active ? '' : 'none';
    this.drawInfo.className = `draw-info ${bad ? 'bad' : ''}`;
    this.drawInfo.textContent = !n ? (active ? 'Click the map to place the first corner' : '')
      : bad ? `${n} corners · edges cross — move a corner so the outline does not cross itself`
        : `${n} corner${n > 1 ? 's' : ''}${n >= 3 ? ` · ${fmtArea(st.area_m2)} · perimeter ${fmtLen(st.perimeter_m)}` : ` · ${3 - n} more to make an area`}`;
    const shape = n >= 3 && !bad;
    this.drawBtns.undo.disabled = !n; this.drawBtns.clear.disabled = !n; this.drawBtns.fit.disabled = !n;
    this.drawBtns.save.disabled = !shape; this.drawBtns.use.disabled = !shape;
    this.drawBtns.undo.style.display = this.drawBtns.clear.style.display = active || n ? '' : 'none';
    this.drawBtns.fit.style.display = this.drawBtns.save.style.display = this.drawBtns.use.style.display = n ? '' : 'none';
  },
  drawnCheck(pts) {
    if (pts.length < 3) { toast('Not an area yet', 'Place at least 3 corners.', 'warn'); return false; }
    if (selfIntersects(pts)) { toast('Outline crosses itself', 'Move a corner so the edges do not cross, then try again.', 'bad', 8000); return false; }
    const st = polygonStats(pts);
    if (st.area_m2 < 100) { toast('Area too small', `${fmtArea(st.area_m2)} — draw at least 10 × 10 m.`, 'warn'); return false; }
    // Simulation: the drones only have ground (and people) inside the 300 m arena.
    const a = sim.arena;
    if (a && store.mode === 'sim') {
      const o = a.home, [[w, s], [e, n]] = a.bounds_enu, k = 111320, c = Math.cos(o.latitude_deg * Math.PI / 180);
      const out = pts.filter(([lat, lon]) => { const x = (lon - o.longitude_deg) * k * c, y = (lat - o.latitude_deg) * k; return x < w || x > e || y < s || y > n; }).length;
      if (out) toast('Partly outside the arena', `${out} corner${out > 1 ? 's are' : ' is'} outside the orange arena outline: there is no ground or people there in the simulation.`, 'warn', 9000);
    }
    return true;
  },
  useDrawn(pts) {
    if (!this.drawnCheck(pts)) return;
    const st = polygonStats(pts), name = `drawn_area_${pts.length}pts_${fmtArea(st.area_m2).replace(/[^0-9a-z.]+/gi, '')}.kml`;
    this.loadFile(new File([kmlFromPoints(pts, 'AERIXIS drawn search area')], name, { type: 'application/vnd.google-earth.kml+xml' }));
    this.drawer.markUsed();
    toast('Search area set', `${pts.length} corners · ${fmtArea(st.area_m2)}. Turn on Draw area again to change it.`, 'ok');
  },
  saveDrawn() {
    const pts = this.drawer?.points || [];
    if (!this.drawnCheck(pts)) return;
    const url = URL.createObjectURL(new Blob([kmlFromPoints(pts, 'AERIXIS drawn search area')], { type: 'application/vnd.google-earth.kml+xml' }));
    const a = h('a', { href: url, download: `aerixis_area_${new Date().toISOString().slice(0, 16).replace(/[-:T]/g, '')}.kml` });
    document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(url), 2000);
  },
  useArena() {
    if (!sim.arena) return toast('No arena running', 'Start the simulation on the Connect page first.', 'warn');
    this.loadFile(new File([arenaKml(sim.arena)], 'rescue_arena_sim.kml', { type: 'application/vnd.google-earth.kml+xml' }));
  },
  /** The drones' average GPS position (fresh aircraft with a fix), else null. */
  dronesCentre() {
    const fixes = store.fleet.filter(isFresh).map(d => rescueOf(d)?.gps)
      .filter(g => g && isFinite(g.latitude) && isFinite(g.longitude) && (g.latitude || g.longitude));
    if (!fixes.length) return null;
    return { latitude: fixes.reduce((a, g) => a + g.latitude, 0) / fixes.length, longitude: fixes.reduce((a, g) => a + g.longitude, 0) / fixes.length, count: fixes.length };
  },
  /** Area "around the drones" (no KML): the planner builds the same square from local_area. */
  async useAroundDrones(radius = +this.localRadius?.value || 150) {
    const c = this.dronesCentre();
    if (!c) return toast('No drone position yet', 'The drones need a GPS fix (or the simulation running) to make an area around them.', 'warn', 9000);
    const dlat = radius / 110540, dlon = radius / (111320 * Math.cos(c.latitude * Math.PI / 180));
    const pts = [[c.latitude - dlat, c.longitude - dlon], [c.latitude - dlat, c.longitude + dlon], [c.latitude + dlat, c.longitude + dlon], [c.latitude + dlat, c.longitude - dlon]];
    const kml = kmlFromPoints(pts, `Around the drones (${radius} m)`);
    await this.loadFile(new File([kml], `around the drones · ${radius} m`, { type: 'application/vnd.google-earth.kml+xml' }),
      { latitude: +c.latitude.toFixed(7), longitude: +c.longitude.toFixed(7), radius_m: radius });
    return true;
  },
  async loadFile(file, local = null) {
    if (!file) return;
    // A KML file, a drawn area or the arena replaces "around the drones" (and the other way round).
    this.localArea = local;
    if (file.size > 1e6) return toast('KML too large', 'Choose a file up to 1 MB.', 'bad');
    this.kmlText = await file.text(); this.kmlName = file.name;
    this.areaBadge.className = 'badge info'; this.areaBadge.textContent = `${file.name} · ${(file.size / 1024).toFixed(1)} KB`;
    this.map?.resetView(); this.renderTerms();
    // Preview the area right away (no assignment until the conditions are accepted); missions
    // that plan by themselves (6) then plan and assign at once if everything is ready.
    await this.generate(true);
    this.autoPlan();
  },
  /** Draw the lanes of the current form on the map (one band per search drone) without assigning
   *  trees: used after the Copilot fills the form. Trees come after the conditions are accepted. */
  previewLanes() { return this.generate(true, true); },
  /** generate() with a counter of runs in progress (the Copilot waits for them, 2026-11-02). */
  async generate(preview, lanes = false) {
    this.generating = (this.generating || 0) + 1;
    try { return await this.generateNow(preview, lanes); } finally { this.generating -= 1; }
  },
  async generateNow(preview, lanes = false) {
    if (!this.kmlText) return toast('Load a KML area first', '', 'warn');
    this.renderFleet();
    // Plan only for aircraft that answer right now: an offline aircraft in the plan would make
    // every other tree wait for a mesh partner that never comes.
    const drones = store.fleet.filter(isFresh), offline = store.fleet.filter(d => !isFresh(d));
    if (!drones.length) return toast('No aircraft answering', 'Connect at least one aircraft (step 1) before planning.', 'warn');
    if (offline.length && !preview) toast(`Planning without ${offline.map(d => d.label).join(', ')}`, 'Not answering right now, so left out of this plan. Re-plan once they are connected.', 'warn', 10000);
    const m = this.mission();
    if (m.custom && !m.features) return toast('Saved missions not loaded yet', 'Wait a moment and try again.', 'warn');
    // Mission 6: a custom mission underneath, with the orbit only for the drones chosen to orbit.
    const orbiters = m.orbitChoice ? this.orbitDrones(drones) : null;
    if (m.orbitChoice && !preview && !orbiters.length) { this.askOrbit(); return toast('Choose the orbit drones', 'Tick which aircraft may orbit a person (the others geotag and keep searching).', 'warn', 9000); }
    // Mission 7: each aircraft searches or delivers; at least one of each.
    const roles = m.roleChoice ? this.droneRoles(drones) : null;
    if (roles && !preview && !this.rolesValid(roles)) { this.askOrbit(); return toast('Choose the roles', this.emptyDeliverers(roles).length ? `${this.emptyDeliverers(roles).join(', ')} carry no packages: make them search.` : 'Mission 7 needs at least one search drone and one delivery drone.', 'warn', 9000); }
    // Mission 8: each drone's own job; a drone with no job stays on the ground.
    const tasks = m.perDrone ? this.droneTasks(drones) : null;
    if (tasks && !preview && this.tasksValid(tasks)) { this.askOrbit(); return toast('Set the drones\' jobs', this.tasksValid(tasks), 'warn', 9000); }
    const studioTrees = m.studio ? this.studioTrees(drones) : null;
    if (m.studio && !m.record?.safe) return toast('Fix the tree first', `"${m.title}" still has problems: open it in the studio.`, 'warn', 9000);
    const flying = tasks ? drones.filter(d => this.taskEntry(tasks[d.drone_id])) : studioTrees ? drones.filter(d => studioTrees[d.drone_id] !== 'ground') : drones;
    if (!flying.length) return toast('No drone has a job', 'Tick Search or Deliver for at least one drone.', 'warn');
    const request = { mission_id: crypto.randomUUID().replaceAll('-', ''), template: m.studio ? 'studio' : m.custom || m.features ? 'custom' : m.id, ...(this.localArea ? { local_area: this.localArea } : { kml: this.kmlText }), payload_confirmation: 'operator',
      emergency_action: emergencyAction(), ...(m.custom || m.features ? { features: m.features } : {}),
      ...(studioTrees ? { studio: { default: m.id, trees: Object.fromEntries(flying.map(d => [d.drone_id, studioTrees[d.drone_id]])) } } : {}),
      fleet: flying.map(d => ({ drone_id: d.drone_id, endurance_s: (+this.inputs['endurance.' + d.drone_id]?.value || 20) * 60, reserve_fraction: .25, coverage: true,
        ...(orbiters?.includes(d.drone_id) ? { features: m.orbitFeatures } : {}),
        ...(roles ? { role: roles[d.drone_id] } : {}), ...this.homeEntry(d), ...(m.payloadChoice && !this.payloadDrones(drones)[d.drone_id] ? { payload: false } : {}), ...(tasks ? this.taskEntry(tasks[d.drone_id]) : {}), ...this.cameraEntry(d) })) };
    for (const input of this.optionBox.querySelectorAll('input, select')) {
      const v = +input.value, min = input.tagName === 'SELECT' ? 0 : +input.min, max = input.tagName === 'SELECT' ? input.options.length - 1 : +input.max;
      if (!isFinite(v) || v < min || v > max) return toast('Parameter out of range', `${input.closest('label').firstChild.textContent}: ${min} … ${max}`, 'bad');
      request[input.dataset.key] = v;
    }
    const drops = m.id === 'human_geotag_drop_resume' || !!m.features?.drop || !!m.delivers || !!(tasks && Object.values(tasks).some(t => t.drop || t.deliver));
    request.drop_mode = drops ? 'overhead' : 'beside'; request.overhead_authorized = drops;
    this.genBtn.classList.add('busy'); this.progress.style.display = ''; this.progress.classList.add('indeterminate');
    try {
      const plan = await api('/api/plan/kml', request);
      store.plan = plan;
      // Loading an area shows the area only (2026-11-02: the preview drew the lanes of the mission
      // chosen last - e.g. 2 search drones of mission 7 - before the operator had planned anything).
      // The lanes, one band per search drone, appear when the mission is actually planned.
      this.map?.showPlan(preview && !lanes ? { ...plan, bundles: [] } : plan);
      if (preview && lanes) {
        const searching = plan.bundles.filter(b => (b.coverage?.waypoints || []).length).length;
        fill(this.result, [h('div', { class: 'faint', style: { marginTop: '10px', fontSize: '12px' } },
          `Lanes drawn for ${searching} search drone${searching === 1 ? '' : 's'} (preview). Read and accept the conditions to assign the trees.`)]);
        return plan;
      }
      if (preview) { fill(this.result, [h('div', { class: 'faint', style: { marginTop: '10px', fontSize: '12px' } }, 'Search area loaded — this boundary is also the geofence (a drone that leaves it lands or returns). No lanes yet: choose the mission and which drones search, accept the conditions (or use the AERIXIS Copilot) — the lanes are then drawn, one band per search drone.')]); return; }
      if (!plan.complete) { fill(this.result, [hint(plan.reason, 'warn')]); toast('Plan needs attention', plan.reason, 'warn', 9000); return; }
      // usesCamera: Simulation opens the drone camera window when such a mission starts.
      const usesCamera = m.studio ? Object.values(plan.studio?.uses_camera || {}).some(Boolean) : m.custom ? !!m.features?.detect : (m.requires || []).length > 0 && m.id !== 'swarm_coverage';
      for (const b of plan.bundles) store.assigned.set(b.drone_id, { xml: plan.xml[b.drone_id], bundle: b, label: `${m.studio ? 'BT ' + (plan.studio?.trees?.[b.drone_id] || m.title) : (m.custom ? '' : 'M' + m.n + ' ') + m.title}${orbiters?.includes(b.drone_id) ? ' (orbits)' : ''}${roles ? (roles[b.drone_id] === 'delivery' ? ' (delivery)' : ' (search)') : ''}${m.payloadChoice && this.payloadDrones(drones)[b.drone_id] === false ? ' (search only)' : ''}${tasks ? ` (${Object.entries(tasks[b.drone_id] || {}).filter(([k, v]) => v === true && ['search', 'geotag', 'drop', 'orbit', 'deliver'].includes(k)).map(([k]) => k).join('+')})` : ''} · ${this.kmlName}`, source: 'plan', template: plan.template, usesCamera, emergency_action: plan.emergency_action || emergencyAction() });
      store.saveAssigned();
      const rows = await Promise.all(plan.bundles.map(async b => {
        const xml = plan.xml[b.drone_id], frames = await radioFrames({ xml, route_bundle: b });
        let nodes = 0; try { nodes = countNodes(parseXml(xml)); } catch { /* shown in Upload */ }
        const pts = b.coverage.waypoints.length;
        return h('tr', {}, h('td', {}, h('b', {}, b.drone_id)), h('td', { class: 'mono' }, plan.stations ? 'station' : `${pts} wp`),
          h('td', { class: 'mono' }, `${nodes}`), h('td', { class: 'mono' }, `${(xml.length / 1024).toFixed(1)} KB`),
          h('td', { class: 'mono' }, `${frames} frames`), h('td', { class: 'mono' }, `~${Math.round(b.assignment.estimated_duration_s / 60)} min`));
      }));
      fill(this.result, [h('table', { class: 'table', style: { marginTop: '10px' } },
        h('thead', {}, h('tr', {}, ...['Aircraft', 'Route', 'Nodes', 'XML', 'Radio upload', 'Flight'].map(x => h('th', {}, x)))), h('tbody', {}, ...rows)),
        h('div', { class: 'faint', style: { fontSize: '11.5px', marginTop: '6px' } }, `Common origin ${plan.origin.latitude.toFixed(7)}, ${plan.origin.longitude.toFixed(7)} — applied onboard automatically.`),
        ...Object.entries(plan.cameras || {}).map(([id, c]) => h('div', { class: 'faint', style: { fontSize: '11.5px', marginTop: '4px' } },
          `${id} camera ${c.hfov_deg}°×${c.vfov_deg}°: ${c.sweep_deg > 0 ? `sweeps ±${c.sweep_deg}° every ${c.period_s} s, sees ${c.swath_m} m across` : `straight down, sees ${c.nadir_swath_m} m across — no sweep needed`} (each lane must see ${(+request.spacing_m || 10).toFixed(0)} m).`))]);
      this.toUpload.disabled = false; this.done = true;
      const roleText = roles ? ` · delivery: ${Object.keys(roles).filter(id => roles[id] === 'delivery').join(', ')}` : '';
      toast(m.auto ? 'Planned automatically' : 'Trees assigned', `${plan.bundles.length} aircraft${orbiters ? ` · orbit: ${orbiters.length ? orbiters.join(', ') : 'none'}` : ''}${roleText}. Review and upload them in step 4.`, 'ok');
    } catch (e) { toast('Planning failed', e.message, 'bad', 9000); }
    finally { this.genBtn.classList.remove('busy'); this.progress.style.display = 'none'; }
  },
  leaveWarnings(s) {
    const out = [];
    if (!this.kmlText) out.push('No KML search area loaded.');
    if (!this.accept.checked) out.push(`Conditions of ${this.mission().custom || this.mission().studio ? `"${this.mission().title}"` : `mission ${this.mission().n}`} not accepted.`);
    if (!this.done) out.push('Trees have not been generated and assigned for this mission.');
    // Requirement rows beyond the two already covered above (KML, aircraft count).
    for (const r of this.requirements().slice(2).filter(r => !r[1])) out.push(`${r[0]}: ${r[2]}`);
    return out;
  },
  update(s) {
    if (this.fleetCount !== s.fleet.length) { this.fleetCount = s.fleet.length; this.renderFleet(); }
    const arena = store.mode === 'sim' ? sim.arena : null;
    this.map?.showArena(arena); this.arenaBtn.style.display = arena ? '' : 'none';
    const now = Date.now(); if (now - (this.termsAt || 0) > 2000) { this.termsAt = now; this.renderTerms(); }
    // Payload set-ups arrive with the drones' status (missions 6/7 chips): redraw when they change.
    const key = s.fleet.filter(isFresh).map(d => `${d.drone_id}:${payloadOf(d)?.capacity ?? '-'}`).join(',');
    if (key !== this.payloadKey) { this.payloadKey = key; this.renderOrbit(); }
    // Drone icons on this map too (2026-11-19: only Live had them), so the area is drawn where the drones
    // are. Their first GPS fix centres the map on them once - not over a loaded area or while drawing.
    this.map?.showDrones(s.fleet.map((d, index) => { const r = rescueOf(d) || {};
      return { id: d.drone_id, label: d.label, index, latlon: r.gps ? [r.gps.latitude, r.gps.longitude] : null,
        yawDeg: (r.vehicle?.yaw || 0) * 180 / Math.PI, alt: r.vehicle?.position?.[2], stale: !isFresh(d) }; }));
    // Auto zoom (2026-12-13): to each drone's first GPS position, else to this laptop's location - not over a
    // loaded area or while drawing (mapview.js autoZoom).
    this.autoZoom?.(s.fleet.map(d => { const g = rescueOf(d)?.gps; return { id: d.drone_id, latlon: g ? [g.latitude, g.longitude] : null }; }),
      { hold: !!this.kmlText || !!this.drawer?.active });
    const fix = s.fleet.filter(isFresh).map(d => { const g = gnss(d), r = rescueOf(d) || {};
      return r.gps ? `${d.label}: on the map · ${g.text}` : `${d.label}: no GPS position yet (${g.text}) - shown once it has a fix`; }).join(' · ');
    if (this.fixNote && this.fixNote.textContent !== fix) this.fixNote.textContent = fix;
  },
};
