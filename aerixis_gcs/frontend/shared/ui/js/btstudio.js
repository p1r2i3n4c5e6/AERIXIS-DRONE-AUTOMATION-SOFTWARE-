// Behaviour-tree studio (2026-12-03, BT Studio phase S2): build a fully custom mission from the drone's
// behaviour-tree nodes (actions, conditions, decorators, controls).
//
// The AERIXIS safety shell is always there and locked: wait until healthy, the health gate around the
// whole flight, Offboard -> Arm -> take-off at the start, (return) -> land -> disarm at the end, and the
// recovery branch. The operator edits the mission body inside it, plus the shell's settings (take-off
// height, finish, emergency action). Every change is checked with the drone's own safety rule
// (POST /api/tree/check = backend/tree_shell.py; the drone checks again in C++ on upload, so a tree the
// drone would refuse is shown as such here). Trees are saved on this GCS (/api/trees, drafts allowed).
// S3/S4 (2026-12-04): BLOCKS stand for what only the planner knows per drone (Search my lanes, Watch my
// station, Search area filter, Wait for the fleet, Search camera pose); "Fly this tree" hands the saved
// tree to the Plan page, whose planner fills the blocks in for every drone (backend/studio_plan.py).
import { h, icon, api, toast, badge, confirmDialog } from './core.js';
import { parseXml } from './tree.js';
import { loadMissions } from './missions.js';

const COLORS = { Control: '#8b5cf6', Decorator: '#f59e0b', Action: '#3b82f6', Condition: '#10b981', SubTree: '#ec4899', Block: '#ec4899' };
const BLOCK_NAMES = { SearchMyLanes: 'Search my lanes', WatchMyStation: 'Watch my station', SearchAreaFilter: 'Search area filter',
  WaitForFleet: 'Wait for the fleet', SearchCameraPose: 'Search camera pose' };
// Placed by the planner: in a studio tree they come only from their block.
const PLANNED_ONLY = { SurveyWaypoint: 'SearchMyLanes', ScanArea: 'WatchMyStation' };
const ROLE = {
  anywhere: ['Anywhere', 'Allowed anywhere: it never moves the aircraft.'],
  flight: ['Flight only', 'Moves or acts in flight: only inside the mission body.'],
  start: ['Shell start', 'The safety shell adds it at the start of every flight.'],
  end: ['Shell end', 'The safety shell adds it at the end of every flight.'],
  refused: ['Not allowed', 'Raw Aerostack2 control: it skips AERIXIS route approval, separation and the corridor check.'],
};
const OPTIONAL_PORTS = new Set(['server_name', 'server_timeout']);
const WRAPS = ['Timeout', 'RetryUntilSuccessful', 'ForceSuccess', 'ForceFailure', 'Inverter', 'KeepRunningUntilFailure',
  'Delay', 'Repeat', 'StableFor', 'Sequence', 'Fallback', 'ReactiveFallback', 'ReactiveSequence'];
const QUICK = ['Sequence', 'Fallback', 'ReactiveFallback', 'HumanDetected', 'ApproachOverhead', 'GeotagOverhead',
  'DropPayload', 'AcquireTarget', 'FlyToTarget', 'DropAtTarget', 'PayloadAvailable', 'OrbitTarget', 'TrackTarget',
  'Timeout', 'RetryUntilSuccessful', 'ForceSuccess', 'KeepRunningUntilFailure'];
const W = 168, HN = 50, GX = 16, GY = 58;

let CAT = null;
async function catalog() {
  if (!CAT) CAT = await (await fetch('/data/bt_catalog.json', { cache: 'no-cache' })).json();
  return CAT;
}

// ---------------------------------------------------------------- tree model
let uid = 0;
const mk = (type, ports = {}, children = [], name = '') => ({ id: ++uid, type, name, ports: { ...ports }, children });
const fromTemplate = t => { const p = { ...(t.ports || {}) }; const name = p.name || ''; delete p.name; return mk(t.type, p, (t.children || []).map(fromTemplate), name); };
const fromParsed = p => mk(p.type, p.ports || {}, (p.children || []).map(fromParsed), p.name || '');
const serial = n => ({ t: n.type, n: n.name, p: n.ports, c: n.children.map(serial) });
const unserial = s => mk(s.t, s.p, s.c.map(unserial), s.n);
const clone = n => unserial(serial(n));
const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const nodeXml = n => {
  const attrs = (n.name ? ` name="${esc(n.name)}"` : '') + Object.entries(n.ports).map(([k, v]) => ` ${k}="${esc(v)}"`).join('');
  return n.children.length ? `<${n.type}${attrs}>${n.children.map(nodeXml).join('')}</${n.type}>` : `<${n.type}${attrs}/>`;
};
export const toXml = root => `<root BTCPP_format="4" main_tree_to_execute="Mission"><BehaviorTree ID="Mission">${nodeXml(root)}</BehaviorTree></root>`;

function index(root) {
  const byPath = new Map(), pathOf = new Map(), parentOf = new Map();
  const walk = (n, path, parent) => { byPath.set(path, n); pathOf.set(n, path); parentOf.set(n, parent); n.children.forEach((c, i) => walk(c, `${path}.${i}`, n)); };
  walk(root, '0', null);
  return { byPath, pathOf, parentOf };
}

const unwrap = n => { while (['RetryUntilSuccessful', 'Timeout'].includes(n.type) && n.children.length === 1) n = n.children[0]; return n; };
/** Where the safety shell, the flight sequence and the editable body are (same structure as the rule). */
export function analyze(root) {
  const find = (n, pred) => (pred(n) ? n : n.children.reduce((a, c) => a || find(c, pred), null));
  const shell = find(root, n => n.type === 'RecoverThenFail');
  if (!shell || shell.children.length !== 2) return { ok: false };
  const gateIn = n => {
    if (!['Sequence', 'Fallback'].includes(n.type)) return null;
    for (const [i, c] of n.children.entries()) {
      if (c.type === 'SafetyGate' && c.ports.flag === 'VehicleHealthy') return n.type === 'Sequence' && i === n.children.length - 1 ? c : null;
      const g = gateIn(c);
      if (g) return g;
    }
    return null;
  };
  const gate = gateIn(shell.children[0]);
  if (!gate || gate.children.length !== 1 || gate.children[0].type !== 'Sequence') return { ok: false, shell };
  const life = gate.children[0], steps = life.children, last = steps.length - 1;
  if (steps.length < 5 || unwrap(steps[0]).type !== 'Offboard' || unwrap(steps[1]).type !== 'Arm' || unwrap(steps[2]).type !== 'ManagedTakeoff'
      || steps[last].type !== 'Disarm' || unwrap(steps[last - 1]).type !== 'ManagedLand') return { ok: false, shell, gate };
  let bodyEnd = last - 1;
  if (bodyEnd > 3 && steps[bodyEnd - 1].type === 'ReturnToLaunch') bodyEnd--;
  return { ok: true, shell, rec: shell.children[1], gate, life, bodyStart: 3, bodyEnd, takeoff: unwrap(steps[2]),
    finish: steps[bodyEnd]?.type === 'ReturnToLaunch' ? 'RTL' : 'LAND',
    emergency: shell.children[1].type === 'RequestRecovery' ? 'HOLD'
      : shell.children[1].children[0]?.children?.[0]?.type === 'ReturnToLaunch' ? 'RTL' : 'LAND' };
}

// ---------------------------------------------------------------- studio
export async function openStudio({ open = null, onUse = null, onClose } = {}) {
  let cat;
  try { cat = await catalog(); } catch (e) { toast('Behaviour-tree studio', 'Node catalog not found: ' + e.message, 'bad'); return; }
  if (!cat.shell) { toast('Behaviour-tree studio', 'This node catalog has no safety rules (rebuild the catalog).', 'bad'); return; }
  // Blocks (filled in by the planner for each drone) are shown and checked like nodes.
  const nodes = { ...cat.nodes, ...Object.fromEntries(Object.entries(cat.blocks || {}).map(([k, v]) => [k, { ...v, block: true }])) };
  const titles = cat.template_titles || {}, templates = cat.studio_templates || cat.templates;
  const info = type => nodes[type] || { category: 'Action', ports: {}, description: 'Unknown node: not on the drone', safety: '', shell_role: 'flight' };
  const category = type => info(type).category;
  const color = type => COLORS[info(type).block ? 'Block' : category(type)] || COLORS.Action;

  let root = null, selected = null, collapsed = new Set(), view = { x: 30, y: 30, k: 1 }, fitted = false;
  let current = { id: '', name: '', notes: '', based_on: '' }, dirty = false;
  let undo = [], redo = [], clip = null, verdict = null, checkSeq = 0, checkTimer = null, problems = [];

  // ---------- layout of the dialog
  const nameIn = h('input', { class: 'st-name', maxlength: 60, placeholder: 'Mission name', oninput: () => { current.name = nameIn.value; dirty = true; } });
  const btn = (ic, label, title, fn, cls = 'btn sm') => h('button', { class: cls, title, onclick: fn }, ic ? h('span', { html: icon(ic) }) : null, label);
  const status = h('div', { class: 'st-status' });
  const search = h('input', { type: 'search', placeholder: 'Search 118 nodes…', oninput: () => renderPalette() });
  const palette = h('div', { class: 'st-palette-list' });
  const svgNS = 'http://www.w3.org/2000/svg';
  const svg = document.createElementNS(svgNS, 'svg'), g = document.createElementNS(svgNS, 'g');
  svg.append(g);
  const canvas = h('div', { class: 'st-canvas' },
    h('div', { class: 'st-canvas-tools' }, btn('', 'Fit', 'Fit the tree to the window', () => fit()), btn('', '+', 'Zoom in', () => zoom(1.2)),
      btn('', '−', 'Zoom out', () => zoom(1 / 1.2)), btn('', 'Fold shell', 'Fold or unfold the locked safety-shell parts', () => foldShell())),
    svg);
  const inspector = h('div', { class: 'st-inspector' });
  const problemList = h('div', { class: 'st-problems' });
  const fileIn = h('input', { type: 'file', accept: '.xml,application/xml,text/xml', style: { display: 'none' }, onchange: e => importFile(e.target.files[0]) });
  const dialog = h('dialog', { class: 'glass-dialog studio c-violet' },
    h('div', { class: 'card-head st-head' }, h('div', { class: 'card-icon', html: icon('tree') }),
      h('div', {}, h('h3', {}, 'Behaviour-tree studio'), h('p', {}, 'Your own mission from the drone\'s nodes · the safety shell is locked')),
      nameIn,
      h('div', { class: 'right' },
        btn('plus', 'New', 'Start a new tree', () => chooseStart()), btn('folder', 'Open', 'Open a saved tree', () => openSaved()),
        onUse ? btn('play', 'Fly this tree', 'Save it and plan it for the drones on the Plan page', () => fly(), 'btn sm go') : null,
        btn('check', 'Save', 'Save this tree on the GCS (Ctrl+S)', () => save(false), 'btn sm primary'), btn('', 'Save as new', 'Save a copy', () => save(true)),
        btn('undo', '', 'Undo (Ctrl+Z)', () => doUndo(), 'icon-btn sm'), btn('refresh', '', 'Redo (Ctrl+Shift+Z)', () => doRedo(), 'icon-btn sm'),
        btn('download', 'XML', 'Export the tree as BehaviorTree.CPP XML', () => exportXml()), btn('upload', 'Import', 'Import a tree from an XML file', () => fileIn.click()),
        h('button', { class: 'icon-btn', 'aria-label': 'Close', title: 'Close', onclick: () => close(), html: '×' }), fileIn)),
    h('div', { class: 'st-grid' },
      h('div', { class: 'st-palette' }, h('div', { class: 'kicker' }, 'Nodes'), search, palette),
      h('div', { class: 'st-center' }, canvas, h('div', { class: 'st-bottom' }, status, problemList)),
      inspector));
  document.body.append(dialog);
  dialog.showModal();
  dialog.addEventListener('cancel', e => { e.preventDefault(); close(); });
  dialog.addEventListener('keydown', onKey);

  async function close() {
    if (dirty && !await confirmDialog('Close the studio?', 'The tree has changes that are not saved.', { ok: 'Close without saving', kind: 'danger' })) return;
    dialog.close(); dialog.remove(); onClose?.();
  }

  // ---------- history
  const snapshot = () => JSON.stringify({ r: serial(root), s: selected ? index(root).pathOf.get(selected) : null });
  function restore(text) {
    const v = JSON.parse(text); root = unserial(v.r);
    selected = v.s ? index(root).byPath.get(v.s) || null : null;
  }
  function changed(before) {
    undo.push(before); if (undo.length > 100) undo.shift();
    redo = []; dirty = true; render(); scheduleCheck();
  }
  const edit = fn => { const before = snapshot(); if (fn() === false) return; changed(before); };
  function doUndo() { if (!undo.length) return; redo.push(snapshot()); restore(undo.pop()); dirty = true; render(); scheduleCheck(); }
  function doRedo() { if (!redo.length) return; undo.push(snapshot()); restore(redo.pop()); dirty = true; render(); scheduleCheck(); }

  // ---------- loading
  function load(newRoot, meta = {}) {
    root = newRoot; selected = null; collapsed = new Set(); fitted = false; undo = []; redo = []; dirty = false;
    current = { id: meta.id || '', name: meta.name || '', notes: meta.notes || '', based_on: meta.based_on || '' };
    nameIn.value = current.name;
    const a = analyze(root);
    if (a.ok) foldShell(true);
    render(); scheduleCheck(0);
  }
  function emptyMission() {
    const base = fromTemplate(templates.human_geotag_resume);
    const a = analyze(base);
    a.life.children.splice(a.bodyStart, a.bodyEnd - a.bodyStart);
    return base;
  }
  function chooseStart() {
    const pick = (label, sub, fn) => h('button', { class: 'choice', onclick: () => { menu.close(); menu.remove(); fn(); } },
      h('span', { class: 'ci', html: icon('tree') }), h('span', {}, h('b', {}, label), h('small', {}, sub)));
    const order = ['human_track_rtl', 'human_orbit', 'human_geotag_resume', 'human_geotag_drop_resume', 'swarm_coverage', 'delivery_drone',
      'cooperative_search_deliver'];
    const menu = h('dialog', { class: 'glass-dialog st-menu c-violet' },
      h('div', { class: 'card-head' }, h('div', { class: 'card-icon', html: icon('plus') }), h('div', {}, h('h3', {}, 'Start a new tree')),
        h('div', { class: 'right' }, h('button', { class: 'icon-btn', 'aria-label': 'Close', onclick: () => { menu.close(); menu.remove(); }, html: '×' }))),
      h('div', { class: 'choices col st-menu-list' },
        pick('Safety shell only', 'Take-off, landing and recovery; add your own mission body', () => go(emptyMission(), { name: '' })),
        ...order.filter(k => templates[k]).map(k => pick(titles[k] || k, 'Start from this ready-made mission and change it',
          () => go(fromTemplate(templates[k]), { name: `${titles[k] || k} (my copy)`.slice(0, 60), based_on: k })))));
    const go = async (tree, meta) => { if (dirty && !await confirmDialog('Start a new tree?', 'The current tree has changes that are not saved.', { ok: 'Discard changes', kind: 'danger' })) return; load(tree, meta); };
    document.body.append(menu); menu.showModal();
  }
  async function openSaved() {
    let list = [];
    try { list = (await api('/api/trees')).trees || []; } catch (e) { toast('Saved trees', e.message + ' (restart the GCS to enable the studio\'s storage)', 'bad'); return; }
    const menu = h('dialog', { class: 'glass-dialog st-menu c-violet' });
    const shut = () => { menu.close(); menu.remove(); };
    const row = t => h('div', { class: 'st-saved' },
      h('button', { class: 'choice', onclick: async () => {
        if (dirty && !await confirmDialog('Open this tree?', 'The current tree has changes that are not saved.', { ok: 'Discard changes', kind: 'danger' })) return;
        shut(); try { load(fromParsed(parseXml(t.xml)), t); } catch (e) { toast('Open', e.message, 'bad'); }
      } }, h('span', { class: 'ci', html: icon('tree') }),
        h('span', {}, h('b', {}, t.name), h('small', {}, `${t.safe ? 'Safety shell intact' : `${t.problems} problem(s)`} · saved ${new Date(t.updated * 1000).toLocaleString()}${t.notes ? ' · ' + t.notes : ''}`))),
      badge(t.safe ? 'safe' : 'draft', t.safe ? 'ok' : 'warn'),
      h('button', { class: 'icon-btn sm', title: 'Delete this saved tree', 'aria-label': 'Delete', html: icon('stop'), onclick: async () => {
        if (!await confirmDialog('Delete this saved tree?', `"${t.name}" is removed from this GCS.`, { ok: 'Delete', kind: 'danger' })) return;
        try { await api('/api/trees/delete', { id: t.id }); shut(); if (current.id === t.id) current.id = ''; openSaved(); } catch (e) { toast('Delete', e.message, 'bad'); }
      } }));
    menu.append(h('div', { class: 'card-head' }, h('div', { class: 'card-icon', html: icon('folder') }), h('div', {}, h('h3', {}, 'Saved trees')),
      h('div', { class: 'right' }, h('button', { class: 'icon-btn', 'aria-label': 'Close', onclick: shut, html: '×' }))),
      list.length ? h('div', { class: 'st-menu-list' }, ...list.map(row)) : h('p', { class: 'muted', style: { padding: '0 16px 16px' } }, 'No saved trees yet.'));
    document.body.append(menu); menu.showModal();
  }
  async function save(asNew) {
    const name = nameIn.value.trim();
    if (!name) { toast('Save', 'Give the tree a name first.', 'warn'); nameIn.focus(); return; }
    try {
      const rec = await api('/api/trees/save', { id: asNew ? '' : current.id, name, notes: current.notes, xml: toXml(root), based_on: current.based_on });
      current.id = rec.id; current.name = rec.name; dirty = false;
      toast('Saved', `${rec.name}: ${rec.safe ? 'safety shell intact' : `${rec.problems} problem(s), saved as a draft`}`, rec.safe ? 'ok' : 'warn');
      loadMissions().catch(() => {});      // the Plan page lists saved trees
      return rec;
    } catch (e) { toast('Save', e.message.includes('HTTP 404') ? 'Restart the GCS to enable saving studio trees.' : e.message, 'bad'); }
    return null;
  }
  async function fly() {
    if (problems.length) { toast('Fly this tree', `Fix the ${problems.length} problem(s) first: the drone would refuse this tree.`, 'warn'); return; }
    const rec = !current.id || dirty ? await save(false) : { id: current.id, safe: true };
    if (!rec) return;
    if (!rec.safe) { toast('Fly this tree', 'Saved as a draft: fix its problems first.', 'warn'); return; }
    dialog.close(); dialog.remove();
    onUse(rec.id);
  }
  function exportXml() {
    const a = h('a', { href: URL.createObjectURL(new Blob([toXml(root)], { type: 'application/xml' })),
      download: `${(nameIn.value.trim() || 'mission').replace(/[^\w.-]+/g, '_')}.xml` });
    a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 2000);
  }
  async function importFile(file) {
    fileIn.value = '';
    if (!file) return;
    try {
      const tree = fromParsed(parseXml(await file.text()));
      if (dirty && !await confirmDialog('Import this tree?', 'The current tree has changes that are not saved.', { ok: 'Discard changes', kind: 'danger' })) return;
      load(tree, { name: file.name.replace(/\.xml$/i, '').slice(0, 60) });
    } catch (e) { toast('Import', e.message, 'bad'); }
  }

  // ---------- editing rules
  function locks() {
    const a = analyze(root), idx = index(root);
    const body = new Set();
    if (a.ok) for (let i = a.bodyStart; i < a.bodyEnd; i++) {
      const walk = n => { body.add(n); n.children.forEach(walk); };
      walk(a.life.children[i]);
    }
    return { a, idx, editable: n => !a.ok || body.has(n), container: n => a.ok && n === a.life };
  }
  function insert(newNode, target = selected) {
    const L = locks();
    if (L.a.ok && (!target || L.container(target) || !L.editable(target))) {
      L.a.life.children.splice(L.a.bodyEnd, 0, newNode); return newNode;       // end of the mission body
    }
    if (!target) target = root;
    const cat = category(target.type), parent = L.idx.parentOf.get(target);
    if (cat === 'Control') target.children.push(newNode);
    else if (cat === 'Decorator' && !target.children.length) target.children.push(newNode);
    else if (parent) parent.children.splice(parent.children.indexOf(target) + 1, 0, newNode);
    else if (category(root.type) === 'Control') root.children.push(newNode);
    else { toast('Add node', 'Select a control node (e.g. Sequence) to add into.', 'warn'); return null; }
    return newNode;
  }
  function addType(type) {
    const role = info(type).shell_role;
    if (role === 'refused' || info(type).upload_supported === false) { toast(type, ROLE.refused[1], 'warn'); return; }
    if (role === 'start' || role === 'end') { toast(type, ROLE[role][1], 'info'); return; }
    if (PLANNED_ONLY[type]) { toast(type, `Placed by the planner for each drone: add the "${BLOCK_NAMES[PLANNED_ONLY[type]]}" block instead.`, 'info'); return; }
    const ports = {};
    for (const [k, p] of Object.entries(info(type).ports || {})) if (p.direction === 0 && !p.has_default && !OPTIONAL_PORTS.has(k)) ports[k] = '';
    edit(() => { const n = insert(mk(type, ports)); if (!n) return false; selected = n; collapsed.delete(n.id); });
  }
  function remove(n = selected) {
    const L = locks(), parent = L.idx.parentOf.get(n);
    if (!n || !parent || !L.editable(n)) { toast('Delete', 'Part of the safety shell: it cannot be removed.', 'warn'); return; }
    edit(() => { parent.children.splice(parent.children.indexOf(n), 1); selected = parent; });
  }
  function move(n, d) {
    const L = locks(), parent = L.idx.parentOf.get(n);
    if (!n || !parent || !L.editable(n)) return;
    const i = parent.children.indexOf(n), j = i + d;
    const lo = L.container(parent) ? L.a.bodyStart : 0, hi = L.container(parent) ? L.a.bodyEnd - 1 : parent.children.length - 1;
    if (j < lo || j > hi) return;
    edit(() => { parent.children.splice(i, 1); parent.children.splice(j, 0, n); });
  }
  function wrap(n, type) {
    const L = locks(), parent = L.idx.parentOf.get(n);
    if (!n || !parent || !L.editable(n)) return;
    const ports = {};
    for (const [k, p] of Object.entries(info(type).ports || {})) if (p.direction === 0 && !p.has_default && !OPTIONAL_PORTS.has(k)) ports[k] = '';
    edit(() => { const w = mk(type, ports, [n]); parent.children.splice(parent.children.indexOf(n), 1, w); selected = w; });
  }
  function unwrapNode(n) {
    const L = locks(), parent = L.idx.parentOf.get(n);
    if (!n || !parent || !L.editable(n) || n.children.length !== 1) return;
    edit(() => { parent.children.splice(parent.children.indexOf(n), 1, n.children[0]); selected = n.children[0]; });
  }
  function duplicate(n = selected) {
    const L = locks(), parent = L.idx.parentOf.get(n);
    if (!n || !parent || !L.editable(n)) return;
    edit(() => { const c = clone(n); parent.children.splice(parent.children.indexOf(n) + 1, 0, c); selected = c; });
  }
  const copy = (n = selected) => { if (n) { clip = serial(n); toast('Copied', n.name || n.type, 'info', 1500); } };
  function cut(n = selected) { const L = locks(); if (!n || !L.editable(n) || !L.idx.parentOf.get(n)) return; copy(n); remove(n); }
  function paste() {
    if (!clip) return;
    edit(() => { const n = insert(unserial(clip)); if (!n) return false; selected = n; });
  }
  function setPort(n, key, value) {
    edit(() => { if (value === '' && info(n.type).ports?.[key]?.has_default) delete n.ports[key]; else n.ports[key] = value; });
  }
  function setName(n, value) { edit(() => { n.name = value.slice(0, 60); }); }
  // Shell settings: take-off height, finish (return & land / land), emergency (return & land / land).
  function setFinish(kind) {
    const a = analyze(root); if (!a.ok || a.finish === kind) return;
    edit(() => {
      if (kind === 'RTL') a.life.children.splice(a.bodyEnd, 0, mk('ReturnToLaunch', { speed: '2.0', timeout_s: '900' }));
      else a.life.children.splice(a.bodyEnd, 1);
    });
  }
  function setEmergency(kind) {
    const a = analyze(root); if (!a.ok || a.emergency === kind) return;
    edit(() => {
      const land = mk('ManagedLand', { ...unwrap(a.life.children[a.life.children.length - 2]).ports });
      const steps = kind === 'RTL' ? [mk('ReturnToLaunch', { speed: '2.0', timeout_s: '900' }), land] : [land];
      a.shell.children[1] = mk('Fallback', {}, [mk('Sequence', {}, steps, kind === 'RTL' ? 'ReturnAndLand' : 'LandInPlace'),
        mk('RequestRecovery', { timeout_s: '15' })], 'Recovery');
    });
  }

  // ---------- palette
  function renderPalette() {
    const q = search.value.trim().toLowerCase();
    const match = ([k, v]) => !q || k.toLowerCase().includes(q) || String(v.description || '').toLowerCase().includes(q);
    const item = ([k, v]) => {
      const role = v.shell_role || 'flight', planned = PLANNED_ONLY[k];
      const off = role === 'refused' || v.upload_supported === false || role === 'start' || role === 'end' || !!planned;
      const el = h('button', { class: `st-node ${off ? 'off' : ''} ${v.block ? 'block' : ''}`, draggable: off ? 'false' : 'true', style: { '--nc': color(k) },
        title: `${v.block ? BLOCK_NAMES[k] + ' · block, filled in by the planner' : k + ' · ' + v.category}\n${v.description || ''}${v.safety ? '\n' + v.safety : ''}\n${planned ? `Placed by the planner: use the "${BLOCK_NAMES[planned]}" block.` : (ROLE[role] || ROLE.flight)[1]}`,
        onclick: () => addType(k) }, h('b', {}, v.block ? BLOCK_NAMES[k] : k),
        h('small', {}, planned ? `Use the "${BLOCK_NAMES[planned]}" block` : off ? (ROLE[role] || ROLE.refused)[0] : v.description || ''));
      el.addEventListener('dragstart', e => { e.dataTransfer.setData('text/x-bt-node', k); e.dataTransfer.effectAllowed = 'copy'; });
      return el;
    };
    const entries = Object.entries(nodes).filter(match);
    const groups = [['Planned for each drone (blocks)', entries.filter(([, v]) => v.block)],
      ['Mission nodes', entries.filter(([k]) => QUICK.includes(k)).sort((a, b) => QUICK.indexOf(a[0]) - QUICK.indexOf(b[0]))],
      ...['Action', 'Condition', 'Decorator', 'Control'].map(c => [c === 'Condition' ? 'Conditions' : c === 'Action' ? 'Actions' : c === 'Decorator' ? 'Decorators' : 'Controls',
        entries.filter(([k, v]) => v.category === c && !v.block && !PLANNED_ONLY[k] && !['refused', 'start', 'end'].includes(v.shell_role) && v.upload_supported !== false).sort((a, b) => a[0].localeCompare(b[0]))]),
      ['Added by the shell / planner · not allowed', entries.filter(([k, v]) => PLANNED_ONLY[k] || ['refused', 'start', 'end'].includes(v.shell_role) || v.upload_supported === false).sort((a, b) => a[0].localeCompare(b[0]))]];
    palette.replaceChildren(...groups.filter(([, list]) => list.length).flatMap(([title, list]) =>
      [h('div', { class: 'st-group' }, `${title} · ${list.length}`), ...list.map(item)]));
  }

  // ---------- canvas
  const apply = () => g.setAttribute('transform', `translate(${view.x},${view.y}) scale(${view.k})`);
  function zoom(f) { const r = svg.getBoundingClientRect(); const cx = r.width / 2, cy = r.height / 2; view.x = cx - (cx - view.x) * f; view.y = cy - (cy - view.y) * f; view.k *= f; apply(); }
  let size = { w: 0, h: 0 };
  function fit() { const r = svg.getBoundingClientRect(); if (!size.w || !r.width) return; const k = Math.min(1.2, (r.width - 40) / size.w, (r.height - 50) / size.h); view = { k, x: (r.width - size.w * k) / 2, y: 28 }; apply(); }
  function foldShell(quiet) {
    const L = locks();
    if (!L.a.ok) return;
    const shellParts = [L.a.shell.children[0].children[0], L.a.rec, ...L.a.life.children.slice(0, L.a.bodyStart).filter(n => n.children.length)];
    const fold = !shellParts.every(n => collapsed.has(n.id));
    shellParts.forEach(n => (fold || quiet ? collapsed.add(n.id) : collapsed.delete(n.id)));
    if (!quiet) render();
  }
  let drag = null, panned = false;
  svg.addEventListener('pointerdown', e => { panned = false; if (e.target.closest('.st-tn')) return; drag = { x: e.clientX, y: e.clientY }; svg.setPointerCapture(e.pointerId); });
  svg.addEventListener('pointermove', e => {
    if (!drag) return;
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    if (Math.abs(dx) + Math.abs(dy) > 2) panned = true;
    view.x += dx; view.y += dy; drag = { x: e.clientX, y: e.clientY }; apply();
  });
  svg.addEventListener('pointerup', () => { drag = null; });
  svg.addEventListener('click', e => { if (!panned && !e.target.closest('.st-tn')) { selected = null; render(); } });
  svg.addEventListener('wheel', e => { e.preventDefault(); zoom(e.deltaY > 0 ? 0.9 : 1.1); }, { passive: false });
  svg.addEventListener('dragover', e => { if (e.dataTransfer.types.includes('text/x-bt-node')) e.preventDefault(); });
  svg.addEventListener('drop', e => { const t = e.dataTransfer.getData('text/x-bt-node'); if (!t) return; e.preventDefault(); selected = null; addType(t); });

  function render() {
    renderCanvas(); renderInspector(); renderProblems();
  }
  function renderCanvas() {
    g.replaceChildren();
    if (!root) return;
    const L = locks(), errorsAt = new Map();
    for (const p of problems) if (p.node) errorsAt.set(p.node, (errorsAt.get(p.node) || 0) + 1);
    const layout = (n, depth, next) => {
      const kids = collapsed.has(n.id) ? [] : n.children;
      if (!kids.length) { n._x = next.x; next.x += W + GX; } else { kids.forEach(c => layout(c, depth + 1, next)); n._x = (kids[0]._x + kids[kids.length - 1]._x) / 2; }
      n._y = depth * (HN + GY); n._kids = kids;
    };
    const next = { x: 0 }; layout(root, 0, next);
    let maxY = 0;
    const edges = document.createElementNS(svgNS, 'g'), boxes = document.createElementNS(svgNS, 'g');
    const walk = n => {
      maxY = Math.max(maxY, n._y);
      for (const c of n._kids) {
        const p = document.createElementNS(svgNS, 'path'), x1 = n._x + W / 2, y1 = n._y + HN, x2 = c._x + W / 2, y2 = c._y, my = (y1 + y2) / 2;
        p.setAttribute('d', `M${x1},${y1} C${x1},${my} ${x2},${my} ${x2},${y2}`);
        p.setAttribute('class', `edge ${L.editable(c) ? 'body' : ''}`);
        edges.append(p); walk(c);
      }
      const cat = category(n.type), locked = !L.editable(n), errs = errorsAt.get(n) || 0, isBlock = !!info(n.type).block;
      const el = document.createElementNS(svgNS, 'g');
      el.setAttribute('class', `st-tn ${locked ? 'locked' : ''} ${n === selected ? 'sel' : ''} ${errs ? 'err' : ''} ${L.container(n) ? 'container' : ''} ${nodes[n.type] ? '' : 'unknown'} ${isBlock ? 'block' : ''}`);
      el.setAttribute('transform', `translate(${n._x},${n._y})`);
      const label = n.name || (isBlock ? BLOCK_NAMES[n.type] : n.type), sub = isBlock ? 'block · planned per drone' : `${cat}${n.name ? ' · ' + n.type : ''}${n.children.length ? ` · ${n.children.length}` : ''}`;
      el.innerHTML = `<rect class="box" width="${W}" height="${HN}" rx="11"/><rect x="0" y="0" width="5" height="${HN}" rx="2.5" fill="${color(n.type)}"/>
        <text x="14" y="21">${esc(label.length > 20 ? label.slice(0, 19) + '…' : label)}</text>
        <text class="sub" x="14" y="38">${esc(sub.length > 26 ? sub.slice(0, 25) + '…' : sub)}</text>
        ${locked ? `<g transform="translate(${W - 22},8) scale(.58)" class="lock">${icon('lock').replace(/^<svg[^>]*>|<\/svg>$/g, '')}</g>` : ''}
        ${errs ? `<circle cx="${W - 10}" cy="${HN - 10}" r="7" class="errdot"/><text class="errn" x="${W - 10}" y="${HN - 6.5}" text-anchor="middle">${errs}</text>` : ''}
        ${n.children.length ? `<text class="sub fold" x="${locked ? W - 40 : W - 18}" y="21">${collapsed.has(n.id) ? '＋' : ''}</text>` : ''}`;
      const title = document.createElementNS(svgNS, 'title');
      title.textContent = `${n.type}${n.name ? ' "' + n.name + '"' : ''}${locked ? ' · safety shell (locked)' : ''}\n${Object.entries(n.ports).map(([k, v]) => `${k} = ${v}`).join('\n')}`;
      el.append(title);
      el.addEventListener('click', e => { e.stopPropagation(); selected = n; render(); });
      el.addEventListener('dblclick', e => { e.stopPropagation(); if (!n.children.length) return; collapsed.has(n.id) ? collapsed.delete(n.id) : collapsed.add(n.id); render(); });
      el.addEventListener('dragover', e => { if (e.dataTransfer.types.includes('text/x-bt-node')) { e.preventDefault(); el.classList.add('drop'); } });
      el.addEventListener('dragleave', () => el.classList.remove('drop'));
      el.addEventListener('drop', e => { const t = e.dataTransfer.getData('text/x-bt-node'); if (!t) return; e.preventDefault(); e.stopPropagation(); selected = n; addType(t); });
      boxes.append(el);
    };
    walk(root);
    g.append(edges, boxes);
    size = { w: Math.max(next.x - GX, W), h: maxY + HN };
    if (!fitted) { fitted = true; requestAnimationFrame(fit); }
    apply();
  }

  // ---------- inspector
  function field(n, key, p, locked) {
    locked = locked || (!locks().editable(n) && ['service_name', 'flag'].includes(key));
    const t = String(p.type || '').toLowerCase(), numeric = /double|float|int|long/.test(t), value = n.ports[key] ?? '';
    const input = t === 'bool'
      ? h('select', { disabled: locked, onchange: e => setPort(n, key, e.target.value) }, ...['', 'true', 'false'].map(v => h('option', { value: v, selected: String(value) === v }, v || `default (${p.default ?? '—'})`)))
      : h('input', { type: numeric ? 'number' : 'text', step: 'any', value, disabled: locked, placeholder: p.has_default ? `default ${p.default}` : 'required',
        onchange: e => setPort(n, key, e.target.value.trim()) });
    const required = p.direction === 0 && !p.has_default && !OPTIONAL_PORTS.has(key);
    return h('label', { class: `field st-port ${required && value === '' ? 'missing' : ''}` },
      h('span', {}, key, required ? h('em', {}, ' required') : null, h('small', { class: 'faint' }, ` ${p.type || ''}`)), input,
      p.description ? h('small', {}, p.description) : null);
  }
  function renderInspector() {
    if (!root) { inspector.replaceChildren(); return; }
    const L = locks();
    if (!selected) {
      const a = L.a;
      inspector.replaceChildren(...[h('div', { class: 'kicker' }, 'Mission settings'),
        a.ok ? h('div', {},
          h('p', { class: 'st-help', style: { margin: 0 } }, h('b', {}, 'Take-off height '), 'is set when planning: the plan altitude for drones that search, the delivery layer (plan altitude + 5 m) for drones without lanes.'),
          h('div', { class: 'st-seg' }, h('span', {}, 'When the mission ends'),
            ...[['RTL', 'Return & land'], ['LAND', 'Land in place']].map(([k, t]) => h('button', { class: a.finish === k ? 'active' : '', onclick: () => setFinish(k) }, t))),
          h('div', { class: 'st-seg' }, h('span', {}, 'On an emergency'),
            ...[['RTL', 'Return & land'], ['LAND', 'Land in place']].map(([k, t]) => h('button', { class: a.emergency === k ? 'active' : '', onclick: () => setEmergency(k) }, t))),
          h('div', { class: 'kicker', style: { marginTop: '12px' } }, 'Always included (locked)'),
          h('div', { class: 'locks' }, ...['Wait until the vehicle is healthy', 'Health gate around the whole flight', 'Offboard → arm → take-off',
            'Return / land → disarm at the end', 'Recovery: return / land, then hold'].map(t => h('span', { class: 'locked', html: icon('shield') + `<span>${t}</span>` }))),
          h('p', { class: 'muted st-help' }, 'Click a node in the palette to add it to the end of the mission body, or drag it onto a node. Select a node to change it. Keys: Delete, Ctrl+Z / Ctrl+Shift+Z, Ctrl+C / X / V, Ctrl+D, Ctrl+S.'))
          : h('div', {}, h('p', { class: 'hint warn' }, 'This tree has no intact safety shell, so nothing is locked. The drone will refuse it until the shell is back. Start from "Safety shell only" or a ready-made mission (New).'))].filter(Boolean));
      return;
    }
    const n = selected, nfo = info(n.type), locked = !L.editable(n), role = nfo.shell_role || 'flight';
    const portLocked = locked && !(nfo.category === 'Action' && !L.container(n));
    const allPorts = Object.entries(nfo.ports || {}).filter(([k]) => !['name', 'ID'].includes(k));
    // Every AERIXIS action has the same ~20 ports; show the ones this node uses (catalog relevant_ports,
    // plus any already set), the rest under "More settings".
    const rel = nfo.relevant_ports ? new Set([...nfo.relevant_ports, ...Object.keys(n.ports)]) : null;
    const ports = rel ? allPorts.filter(([k]) => rel.has(k)) : allPorts, more = rel ? allPorts.filter(([k]) => !rel.has(k)) : [];
    const nodeProblems = problems.filter(p => p.node === n);
    inspector.replaceChildren(...[
      h('div', { class: 'st-ihead', style: { '--nc': color(n.type) } }, h('b', {}, nfo.block ? BLOCK_NAMES[n.type] : n.type),
        h('span', { class: 'chips' }, badge(nfo.block ? 'block · planned per drone' : nfo.category), locked ? badge('safety shell', 'info') : badge((ROLE[role] || ROLE.flight)[0], role === 'flight' ? 'warn' : ''))),
      h('p', { class: 'st-desc' }, nfo.description || ''), nfo.safety ? h('p', { class: 'st-safety', html: icon('shield') + `<span>${esc(nfo.safety)}</span>` }) : null,
      ...nodeProblems.map(p => h('p', { class: 'hint bad' }, `${p.rule ? p.rule + ': ' : ''}${p.message}`)),
      h('label', { class: 'field' }, 'Name (optional)', h('input', { type: 'text', maxlength: 60, value: n.name, disabled: locked, placeholder: n.type, onchange: e => setName(n, e.target.value.trim()) })),
      ports.length ? h('div', { class: 'kicker' }, 'Settings') : null,
      ...ports.map(([k, p]) => field(n, k, p, portLocked)),
      more.length ? h('details', { class: 'st-more' }, h('summary', {}, `More settings (${more.length}, shared by every AERIXIS action; usually not needed)`),
        ...more.map(([k, p]) => field(n, k, p, portLocked))) : null,
      locked ? h('p', { class: 'muted st-help' }, portLocked ? 'Part of the safety shell: locked.' : 'Part of the safety shell: its settings can change, the node stays.') :
        h('div', { class: 'st-actions' },
          btn('', '↑ Up', 'Move up', () => move(n, -1)), btn('', '↓ Down', 'Move down', () => move(n, 1)),
          btn('', 'Duplicate', 'Duplicate (Ctrl+D)', () => duplicate(n)), btn('', 'Cut', 'Cut (Ctrl+X)', () => cut(n)),
          btn('', 'Copy', 'Copy (Ctrl+C)', () => copy(n)), btn('', 'Paste', 'Paste after / into (Ctrl+V)', () => paste()),
          h('select', { title: 'Wrap this node in a decorator or control', onchange: e => { if (e.target.value) wrap(n, e.target.value); } },
            h('option', { value: '' }, 'Wrap in…'), ...WRAPS.filter(t => nodes[t]).map(t => h('option', { value: t }, t))),
          n.children.length === 1 && ['Decorator', 'Control'].includes(nfo.category) ? btn('', 'Unwrap', 'Replace this node by its only child', () => unwrapNode(n)) : null,
          btn('stop', 'Delete', 'Delete (Del)', () => remove(n), 'btn sm danger'))].filter(Boolean));
  }

  // ---------- check
  function localProblems() {
    const out = [], idx = index(root), kinds = {};
    for (const [, n] of idx.byPath) kinds[n.type] = (kinds[n.type] || 0) + 1;
    for (const block of ['SearchMyLanes', 'WatchMyStation']) if ((kinds[block] || 0) > 1) {
      for (const [, n] of idx.byPath) if (n.type === block) out.push({ node: n, message: `"${BLOCK_NAMES[block]}" may appear only once in a tree.` });
    }
    if (kinds.SearchMyLanes && kinds.WatchMyStation) for (const [, n] of idx.byPath) if (n.type === 'WatchMyStation') out.push({ node: n, message: 'A tree either searches lanes or watches a station, not both.' });
    for (const [, n] of idx.byPath) if (PLANNED_ONLY[n.type]) out.push({ node: n, message: `${n.type} is placed by the planner: use the "${BLOCK_NAMES[PLANNED_ONLY[n.type]]}" block.` });
    for (const [, n] of idx.byPath) {
      const nfo = nodes[n.type];
      if (!nfo) { out.push({ node: n, message: `${n.type} is not a node on the drone.` }); continue; }
      for (const [k, p] of Object.entries(nfo.ports || {})) {
        const v = n.ports[k];
        if (p.direction === 0 && !p.has_default && !OPTIONAL_PORTS.has(k) && (v === undefined || v === '')) out.push({ node: n, message: `${n.type}: "${k}" is required.` });
        if (v !== undefined && v !== '' && /double|float|int|long/.test(String(p.type).toLowerCase()) && !isFinite(Number(v))) out.push({ node: n, message: `${n.type}: "${k}" must be a number.` });
      }
      for (const [k, v] of Object.entries(n.ports)) {
        if (!(k in (nfo.ports || {}))) out.push({ node: n, message: `${n.type} has no setting "${k}".` });
        if (['speed', 'max_speed'].includes(k) && v !== '' && !(Number(v) > 0 && Number(v) <= 5)) out.push({ node: n, message: `${n.type}: ${k} must be above 0 and at most 5 m/s.` });
        if (k === 'height' && v !== '' && !(Number(v) > 0 && Number(v) <= 50)) out.push({ node: n, message: `${n.type}: height must be above 0 and at most 50 m.` });
      }
      if (category(n.type) === 'Decorator' && n.children.length !== 1) out.push({ node: n, message: `${n.type} needs exactly one child.` });
      if (category(n.type) === 'Control' && !n.children.length) out.push({ node: n, message: `${n.type} needs at least one child.` });
    }
    return out;
  }
  function scheduleCheck(ms = 250) { clearTimeout(checkTimer); checkTimer = setTimeout(runCheck, ms); }
  async function runCheck() {
    const seq = ++checkSeq, idx = index(root);
    let v;
    try { v = await api('/api/tree/check', { xml: toXml(root) }); } catch (e) { v = { unavailable: e.message }; }
    if (seq !== checkSeq) return;
    verdict = v;
    problems = [...(v.errors || []).map(e => ({ ...e, node: idx.byPath.get(e.path) || null })), ...localProblems()];
    render();
  }
  function renderProblems() {
    const count = (root ? index(root).byPath.size : 0);
    if (!verdict) { status.replaceChildren(h('span', { class: 'muted' }, 'Checking…')); problemList.replaceChildren(); return; }
    const shell = verdict.shell || {};
    if (verdict.unavailable) status.replaceChildren(h('span', { class: 'st-chip warn', html: icon('warn') + '<span>Live check unavailable: restart the GCS to enable it</span>' }));
    else if (!problems.length) status.replaceChildren(h('span', { class: 'st-chip ok', html: icon('check') + `<span>Safety shell intact · the drone accepts this tree</span>` }),
      h('span', { class: 'faint' }, `${count} nodes · recovery ${shell.recovery || '—'}${onUse ? ' · ready: "Fly this tree" plans it for the drones' : ' · fly it from the Plan page'}`));
    else status.replaceChildren(h('span', { class: 'st-chip bad', html: icon('warn') + `<span>${problems.length} problem${problems.length > 1 ? 's' : ''} · the drone would refuse this tree</span>` }),
      h('span', { class: 'faint' }, `${count} nodes`));
    problemList.replaceChildren(...problems.slice(0, 30).map(p => h('button', { class: 'st-problem', onclick: () => { if (p.node) { selected = p.node; reveal(p.node); render(); } } },
      h('b', {}, p.rule || 'Setting'), h('span', {}, p.message))));
  }
  function reveal(n) { const idx = index(root); let p = idx.parentOf.get(n); while (p) { collapsed.delete(p.id); p = idx.parentOf.get(p); } }

  // ---------- keys
  function onKey(e) {
    const typing = /^(INPUT|SELECT|TEXTAREA)$/.test(document.activeElement?.tagName || '');
    const ctrl = e.ctrlKey || e.metaKey, k = e.key.toLowerCase();
    if (ctrl && k === 's') { e.preventDefault(); save(false); return; }
    if (typing) return;
    if (ctrl && k === 'z') { e.preventDefault(); e.shiftKey ? doRedo() : doUndo(); }
    else if (ctrl && k === 'y') { e.preventDefault(); doRedo(); }
    else if (ctrl && k === 'c') { e.preventDefault(); copy(); }
    else if (ctrl && k === 'x') { e.preventDefault(); cut(); }
    else if (ctrl && k === 'v') { e.preventDefault(); paste(); }
    else if (ctrl && k === 'd') { e.preventDefault(); duplicate(); }
    else if ((k === 'delete' || k === 'backspace') && selected) { e.preventDefault(); remove(); }
  }

  renderPalette();
  if (open?.xml) { try { load(fromParsed(parseXml(open.xml)), open); } catch (e) { toast('Open', e.message, 'bad'); load(emptyMission(), { name: '' }); } }
  else load(emptyMission(), { name: '' });
  return dialog;
}
