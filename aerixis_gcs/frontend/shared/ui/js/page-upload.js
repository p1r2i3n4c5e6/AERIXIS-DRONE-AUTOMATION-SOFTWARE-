// Step 4 — Upload & start: send each drone its tree, validate onboard, then start it.
import { h, icon, card, badge, hint, api, store, toast, fill, sha256, confirmDialog, emptyState, isFresh, rescueOf, radioFrames, alertBox , prefs, payloadOf } from './core.js';
import { parseXml, treeViewer, countNodes, loadCatalog } from './tree.js';
import { readyToFly } from './page-readiness.js';
import { sim } from './simarena.js';

/** A package ID nobody used before: kit_<drone>_<date>_<time> (letters, digits and _ only, like the drone wants). */
export function newPackageId(droneId) {
  const t = new Date(), p2 = n => String(n).padStart(2, '0');
  // Milliseconds too: two uploads of the same drone in one second must still get different IDs.
  return `kit_${droneId}_${t.getFullYear()}${p2(t.getMonth() + 1)}${p2(t.getDate())}_${p2(t.getHours())}${p2(t.getMinutes())}${p2(t.getSeconds())}${String(t.getMilliseconds()).padStart(3, '0')}`;
}

export const page = {
  id: 'upload', title: 'Upload & start', sub: 'Send trees onboard', ic: 'upload',
  intro: 'Each drone validates its tree onboard before it may start. Start is only offered when the onboard manager says the drone can fly.',
  mount(root) {
    this.root = root; this.cards = new Map(); this.busy = new Set(); this.started = new Set();  // started from here; status may lag
    this.uploadAll = h('button', { class: 'btn primary', onclick: () => this.all('stage') }, h('span', { html: icon('upload') }), 'Upload all');
    this.startAll = h('button', { class: 'btn go', onclick: () => this.all('start') }, h('span', { html: icon('play') }), 'Start all');
    this.top = card({ title: 'Fleet actions', sub: 'or work aircraft by aircraft below', ic: 'bolt', accent: 'amber', cls: 'span-all',
      right: h('div', { class: 'row' }, this.uploadAll, this.startAll) }, this.topInfo = h('div'));
    this.grid = h('div', { class: 'grid g2' });
    root.append(h('div', { class: 'grid' }, this.top, this.grid));
    loadCatalog();
  },
  cardFor(d, i) {
    if (this.cards.has(d.drone_id)) return this.cards.get(d.drone_id);
    const ui = {};
    ui.source = h('div', { class: 'row' });
    ui.file = h('input', { type: 'file', accept: '.xml', style: { display: 'none' }, onchange: async e => {
      // Hand-written files lose comments and indentation: same tree, fewer radio frames.
      const f = e.target.files[0]; if (!f) return;
      const xml = (await f.text()).replace(/<!--[\s\S]*?-->/g, '').replace(/>\s+</g, '><').trim();
      store.assigned.set(d.drone_id, { xml, label: f.name, source: 'file' }); store.saveAssigned(); e.target.value = ''; this.update(store); } });
    ui.treeBox = h('div'); ui.tree = null;
    ui.payloadCheck = h('input', { type: 'checkbox' }); ui.payloadId = h('input', { placeholder: 'Package ID (new for every load)', title: 'A new ID for every load: the drone refuses an ID used in an earlier mission' });
    // Several packages per drone (2026-11-01): how many are loaded, up to what the drone reports.
    // 0 = nothing loaded this flight (2026-12-06, user: 0 was refused): the drone searches and never drops.
    ui.payloadCount = h('input', { type: 'number', min: 0, max: 20, step: 1, value: 1, style: { width: '80px' } });
    ui.payloadCap = h('small', { class: 'faint' });
    // Package ID is automatic (2026-12-06, user: typing it / ticking "loaded" stopped mission starts). A fresh ID is made
    // on every upload; the operator only sets how many packages are on board (pre-filled from the drone's set-up).
    ui.payloadIdText = h('span', { class: 'mono faint' });
    ui.payload = h('div', { style: { marginTop: '12px', display: 'none' } },
      h('div', { class: 'row', style: { marginTop: '4px', alignItems: 'center' } },
        h('label', { class: 'field' }, 'Packages on board', ui.payloadCount),
        h('small', { class: 'faint', style: { flex: 1 } }, 'Package ID: automatic, new on every upload ', ui.payloadIdText)), ui.payloadCap);
    ui.stepper = h('div', { class: 'stepper' });
    ui.status = h('div', { class: 'kv', style: { marginTop: '10px' } });
    ui.stage = h('button', { class: 'btn primary', onclick: () => this.act(d.drone_id, 'stage') }, h('span', { html: icon('upload') }), 'Upload & validate');
    ui.start = h('button', { class: 'btn go', onclick: () => this.act(d.drone_id, 'start') }, h('span', { html: icon('play') }), 'Start');
    ui.cancel = h('button', { class: 'btn danger', onclick: () => this.act(d.drone_id, 'cancel') }, h('span', { html: icon('stop') }), 'Cancel');
    ui.reconcile = h('button', { class: 'btn', onclick: () => this.act(d.drone_id, 'reconcile'), html: icon('reconcile') + 'Reconcile' });
    ui.progress = h('div', { class: 'progress indeterminate', style: { display: 'none', marginTop: '10px' } }, h('span'));
    ui.progressText = h('div', { class: 'faint mono', style: { display: 'none', fontSize: '11.5px', marginTop: '4px' } });
    ui.card = card({ title: d.label, sub: d.drone_id, ic: 'drone', accent: ['blue', 'pink', 'teal', 'violet', 'green', 'coral'][i % 6],
      right: h('div', { class: 'row' }, ui.badge = badge('…'), h('button', { class: 'btn sm', onclick: () => ui.file.click(), html: icon('file') + 'XML file' }), ui.file) },
      ui.stepper, ui.source, h('div', { style: { marginTop: '10px' } }, ui.treeBox), ui.payload, ui.status,
      h('div', { class: 'row', style: { marginTop: '14px' } }, ui.stage, ui.start, ui.cancel, ui.reconcile), ui.progress, ui.progressText);
    ui.viewer = treeViewer(ui.treeBox, { collapsedDepth: 3 }); ui.treeBox.classList.add('small');
    this.cards.set(d.drone_id, ui);
    return ui;
  },
  async act(id, action) {
    const d = store.drone(id), ui = this.cards.get(id); if (!d || this.busy.has(id)) return;
    const data = d.data || {}, body = { drone_id: id, action };
    try {
      if (action === 'stage') {
        const a = store.assigned.get(id); if (!a) throw new Error('No tree for this drone yet — plan one in step 3 or choose an XML file.');
        if (ui.payloadVisible && store.mode !== 'sim' && !this.loadConfirmed && Math.round(+ui.payloadCount.value) > 0
            && !(await confirmDialog(`Packages loaded on ${d.label}?`, `${Math.round(+ui.payloadCount.value)} package(s) on board. The drone counts its drops from this number.`, { ok: 'Loaded — upload', kind: 'go' }))) return;
        body.xml = a.xml; body.sha256 = await sha256(a.xml);
        body.gcs_label = a.label || '';   // mission name for the GCS mission archive (not sent onboard)
        if (a.bundle) body.route_bundle = a.bundle;
        // The mission's RTL/LAND choice for the onboard FC guardian (handed over at start).
        if (a.emergency_action) body.emergency_action = a.emergency_action;
        if (ui.payloadVisible) {
          ui.payloadId.value = newPackageId(id); ui.payloadIdText.textContent = ui.payloadId.value;   // fresh for every upload
          const count = Math.round(+ui.payloadCount.value), cap = payloadOf(d)?.capacity;
          if (!(count >= 0 && count <= 20)) throw new Error('Packages on board: 0 to 20.');
          // Same rule as the drone (2026-12-04: "kit-d0" was refused with a confusing message).
          if (cap != null && count > cap) throw new Error(`${d.label} has servo steps for ${cap} package${cap === 1 ? '' : 's'} (set on the drone's control panel).`);
          // 0: no load record at all — the drop steps find no package and are skipped; nobody assigns it a delivery.
          if (count > 0) body.operator_payload = { confirmed_loaded: true, payload_id: ui.payloadId.value.trim(), count };
        }
      } else if (action === 'start') {
        if (!(await this.safetyReady())) return;
        if (!(await confirmDialog(`Start ${d.label}?`, 'The drone will arm, take off and fly its mission autonomously. Make sure the area is clear.', { ok: 'Start mission', kind: 'go' }))) return;
        Object.assign(body, { mission_id: data.mission.id, revision: data.mission.revision, command_id: crypto.randomUUID() });
      } else if (action === 'cancel') {
        Object.assign(body, { mission_id: data.execution.mission_id, revision: data.execution.revision });
      }
      this.busy.add(id); ui.progress.style.display = ''; this.update(store);
      await api('/api/fleet/command', body);
      toast(`${d.label}: ${{ stage: 'tree validated onboard', start: 'mission started', cancel: 'cancel requested', reconcile: 'ground state verified' }[action]}`, action === 'start' ? 'Follow it in Operations (step 5).' : '', 'ok');
      if (action === 'start') { this.started.add(id); this.packageSpent(id); this.simCameras([id]); setTimeout(() => { location.hash = '#live'; }, 800); }
    } catch (e) { toast(`${d.label}: ${action} failed`, e.message, 'bad', 10000); }
    finally { this.busy.delete(id); ui.progress.style.display = 'none'; this.update(store); }
  },
  /** Upload bar + line: chunks/bytes sent, speed and try while sending; onboard validation; result. */
  showProgress(ui, p, busy) {
    const kb = b => `${((b || 0) / 1024).toFixed(1)} KB`;
    ui.progress.style.display = busy || p ? '' : 'none';
    ui.progressText.style.display = p ? '' : 'none';
    if (!p) { ui.progress.className = 'progress indeterminate'; return; }
    const sending = p.phase === 'sending', finished = p.phase === 'done' || p.phase === 'failed';
    ui.progress.className = `progress${sending || finished ? '' : ' indeterminate'}${p.phase === 'failed' || p.ok === false ? ' bad' : ''}`;
    ui.progress.style.setProperty('--p', sending ? `${Math.round(100 * p.sent / Math.max(1, p.frames))}%` : '100%');
    const speed = p.kbps != null ? ` · ${p.kbps.toFixed(1)} KB/s` : '', tries = p.attempt > 1 ? ` · try ${p.attempt}` : '';
    const total = p.finished ? (p.finished - p.started).toFixed(1) : '?';
    ui.progressText.textContent = {
      queued: `Waiting for the link · tree ${kb(p.raw_bytes)} = ${kb(p.bytes)} over the link (${p.frames} chunks)`,
      sending: `Uploading tree: ${kb(p.sent_bytes)} of ${kb(p.bytes)} · ${p.sent}/${p.frames} chunks${speed}${tries} · tree ${kb(p.raw_bytes)} before compression`,
      waiting: `Sent ${kb(p.bytes)} (${p.frames} chunks)${speed}${tries} · validating onboard…${p.reply?.[1] ? ` · reply ${p.reply[0]}/${p.reply[1]}` : ''}`,
      done: p.ok ? `Uploaded: tree ${kb(p.raw_bytes)} as ${kb(p.bytes)} over the link in ${total} s${speed}${tries}` : `Delivered, but the drone refused it: ${p.error || 'see the message'}`,
      failed: `Upload failed after ${p.attempt} ${p.attempt === 1 ? 'try' : 'tries'}: ${p.sent}/${p.frames} chunks sent, no answer from the drone`,
    }[p.phase] || '';
  },
  /** Why an aircraft cannot start, in operator words ('' = it can). */
  blocker(d) {
    const data = d.data || {}, ui = this.cards.get(d.drone_id), m = data.mission;
    if (!isFresh(d)) return `no onboard status (${d.error || d.connection})`;
    if (data.active) return 'already executing';
    if (!store.assigned.get(d.drone_id)) return 'no tree assigned';
    if (!(m && ui?.assignedSha && m.sha256 === ui.assignedSha)) return 'tree not uploaded & validated';
    if (data.hold_lockout) return 'ground lockout after the last flight — reconcile on the ground';
    if (rescueOf(d)?.flags?.AbortRequested) return `abort latched (${rescueOf(d).flags.reason || 'reason not reported'}) — reconcile on the ground`;
    if (!data.flight_enabled) return 'flight not allowed by the onboard manager (observation only)';
    // A mission revision flies once (the drone refuses a second start). 2026-12-06: this showed "not on the ground /
    // not disarmed" and sent the operator to Disarm all although the drones were down and disarmed.
    if (data.execution?.mission_id && data.execution.mission_id === m?.id) return 'this mission already flew — use Fly again (uploads it again with new package IDs)';
    if (!data.can_start) return 'not on the ground / not disarmed and still';
    return '';
  },
  /** Safety switch SAFE blocks every start (GCS server). Say so BEFORE anything is sent, and offer READY in one step
   *  (2026-12-06, user: Start in Operations did nothing and never said the switch was SAFE). True = go on. */
  async safetyReady() {
    if (store.state?.safety_safe === false) return true;
    if (!(await confirmDialog('Safety switch is SAFE', 'Mission Start is blocked while the safety switch is SAFE. Switch it to READY and start now? (RTL, Land, Disarm and KILL work in both positions.)',
      { ok: 'Switch to READY and start', kind: 'go' }))) return false;
    try { const r = await api('/api/safety', { safe: false }); store.state.safety_safe = r.safe; toast('Safety switch READY', 'Mission Start is allowed.', 'warn'); return r.safe === false; }
    catch (e) { toast('Safety switch not changed', e.message, 'bad'); return false; }
  },
  async all(action) {
    if (action === 'start' && this.starting) return toast('Starting…', 'The start is already being sent.', 'info');
    const ids = store.fleet.map(d => d.drone_id).filter(id => {
      const d = store.drone(id); return action === 'stage' ? store.assigned.has(id) : d?.data?.can_start; });
    if (action === 'start') {
      const blocked = store.fleet.filter(d => !d.data?.can_start).map(d => [d, this.blocker(d)]).filter(([, why]) => why);
      if (blocked.length) {
        const lock = blocked.filter(([, why]) => why.includes('reconcile')).map(([d]) => d);
        const fix = await alertBox(ids.length ? `${blocked.length} aircraft cannot start` : 'No aircraft can start yet', ids.length ? `${ids.length} aircraft are ready; these are not:` : 'Fix these first:',
          { kind: 'warn', items: blocked.map(([d, why]) => `${d.label}: ${why}`), ok: lock.length ? `Reconcile ${lock.length} on ground` : 'Understood', cancel: lock.length ? 'Close' : null });
        if (fix && lock.length) for (const d of lock) await this.act(d.drone_id, 'reconcile');
        if (!ids.length) return;
      }
    }
    if (!ids.length) return toast('Nothing to upload', 'Plan trees in step 3 first.', 'warn');
    if (action === 'stage') {
      // Real aircraft: one confirmation of every drone's load for the whole upload (none in the simulator).
      const carrying = ids.filter(id => this.cards.get(id)?.payloadVisible && Math.round(+this.cards.get(id).payloadCount.value) > 0);
      if (carrying.length && store.mode !== 'sim' && !(await confirmDialog('Packages loaded?',
        carrying.map(id => `${store.drone(id)?.label || id}: ${Math.round(+this.cards.get(id).payloadCount.value)}`).join(' · ') + ' — each drone counts its drops from this number.',
        { ok: 'Loaded — upload all', kind: 'go' }))) return;
      this.loadConfirmed = true;
      try { for (const id of ids) await this.act(id, 'stage'); } finally { this.loadConfirmed = false; }
      return this.afterUpload(ids);
    }
    if (action === 'start') {
      if (!(await this.safetyReady())) return;
      if (!(await confirmDialog(`Start ${ids.length} drone(s)?`, 'All selected drones arm, take off and fly autonomously.', { ok: 'Start all', kind: 'go' }))) return;
      this.starting = true;
    }
    try { for (const id of ids) { if (action === 'start') { const d = store.drone(id); await api('/api/fleet/command', { drone_id: id, action, mission_id: d.data.mission.id, revision: d.data.mission.revision, command_id: crypto.randomUUID() }).then(() => { this.started.add(id); this.packageSpent(id); toast(`${id}: started`, '', 'ok'); }).catch(e => toast(`${id}: start failed`, e.message, 'bad')); } else await this.act(id, action); }
    } finally { if (action === 'start') this.starting = false; }
    if (action === 'start') this.simCameras(ids.filter(id => this.started.has(id)));
  },
  /** Every assigned drone validated its tree: go to Operations, where Start all is (2026-12-06, user). */
  async afterUpload(ids) {
    for (let i = 0; i < 20 && !ids.every(id => this.validated(id)); i++) await new Promise(r => setTimeout(r, 500));
    const ok = ids.filter(id => this.validated(id));
    if (ok.length && ok.length === ids.length) {
      toast('All trees uploaded', 'Start all from Operations when the area is clear.', 'ok');
      setTimeout(() => { location.hash = '#live'; }, 600);
    }
    return ok;
  },
  validated(id) {
    const d = store.drone(id), ui = this.cards.get(id), m = d?.data?.mission;
    return !!(m && ui?.assignedSha && m.sha256 === ui.assignedSha);
  },
  /** Fly the same mission again (2026-12-06, user): a mission revision flies once, so each drone's tree is uploaded
   *  again (new revision) with a NEW package ID, then all start. One confirmation covers both: the operator states
   *  that the packages are loaded again and the area is clear. */
  async flyAgain() {
    const ids = store.fleet.filter(d => isFresh(d) && !d.data?.active && store.assigned.has(d.drone_id)).map(d => d.drone_id);
    if (!ids.length) return toast('Nothing to fly again', 'No landed drone has a tree assigned (plan in step 3).', 'warn');
    const payload = ids.filter(id => this.cards.get(id)?.payloadVisible);
    if (!(await confirmDialog(`Fly the same mission again with ${ids.length} drone(s)?`,
      `Each tree is uploaded again${payload.length ? ', with a new package ID — load the packages on ' + payload.join(', ') + ' first' : ''}. Then every drone arms, takes off and flies. Make sure the area is clear.`,
      { ok: payload.length ? 'Packages loaded — fly again' : 'Fly again', kind: 'go' }))) return;
    this.loadConfirmed = true;
    try { for (const id of ids) await this.act(id, 'stage'); } finally { this.loadConfirmed = false; }
    for (let i = 0; i < 30 && !ids.every(id => store.drone(id)?.data?.can_start); i++) await new Promise(r => setTimeout(r, 500));
    const ready = ids.filter(id => store.drone(id)?.data?.can_start);
    if (!ready.length) return toast('Not started', 'No drone accepted the new upload; see the Upload page for why.', 'bad', 9000);
    for (const id of ready) {
      const d = store.drone(id);
      await api('/api/fleet/command', { drone_id: id, action: 'start', mission_id: d.data.mission.id, revision: d.data.mission.revision, command_id: crypto.randomUUID() })
        .then(() => { this.started.add(id); this.packageSpent(id); toast(`${d.label}: started again`, '', 'ok'); })
        .catch(e => toast(`${d.label}: start failed`, e.message, 'bad'));
    }
    this.simCameras(ready.filter(id => this.started.has(id)));
    if (ready.length < ids.length) toast(`${ids.length - ready.length} drone(s) not started`, 'See the Upload page for the reason.', 'warn', 9000);
  },
  /** Operations' Start all: the same checks and confirmation as here. */
  startAll() { return this.all('start'); },
  /** True when every landed drone has already flown its uploaded tree (Fly again is the next step). */
  allFlown() {
    const ds = store.fleet.filter(d => isFresh(d) && store.assigned.has(d.drone_id));
    return ds.length > 0 && ds.every(d => !d.data?.active && d.data?.execution?.mission_id && d.data.execution.mission_id === d.data?.mission?.id);
  },
  /** A started mission owns its package ID: the next load gets a new one. SITL 2026-11-01: the
   *  field kept the last ID, a re-run reused it and the drone (rightly) refused the packages.
   *  2026-12-06: the field was only emptied, and a new ID was made only for a NEW tree, so uploading the same
   *  mission again failed "Package ID: start with a letter…". A new ID is written at once now; the operator
   *  still confirms that the packages are loaded again (the check box is cleared). */
  packageSpent(id) {
    const ui = this.cards.get(id);
    if (ui?.payloadVisible) { ui.payloadId.value = ''; ui.payloadIdText.textContent = '(made on the next upload)'; this.update(store); }
  },
  /** Simulation: open the drone camera window when a started mission uses the camera. */
  simCameras(ids) {
    if (sim.status?.settings?.engine === 'sih') return;   // light simulator: no camera images
    if (store.mode !== 'sim' || !(prefs.get('simArena', {}).cameraOnMission ?? true)) return;
    const camera = ids.some(id => { const a = store.assigned.get(id); return a && (a.usesCamera ?? a.template !== 'swarm_coverage'); });
    if (camera) api('/api/sim/cameras', {}).then(r => { if (r.result === 'opened') toast('Drone camera window', 'Opening in its own window for this camera mission.', 'ok'); }).catch(() => {});
  },
  leaveWarnings(s) {
    const out = [];
    for (const d of s.fleet) {
      const ui = this.cards.get(d.drone_id), a = store.assigned.get(d.drone_id), m = d.data?.mission;
      if (!a) out.push(`${d.label}: no tree assigned (plan in step 3 or choose an XML file).`);
      else if (!(m && ui?.assignedSha && m.sha256 === ui.assignedSha)) out.push(`${d.label}: tree not uploaded & validated onboard.`);
      else if (!d.data?.active && d.data?.execution?.mission_id !== m.id && !this.started.has(d.drone_id)) out.push(`${d.label}: validated but not started.`);
    }
    return out;
  },
  update(s) {
    const drones = s.fleet;
    if (!drones.length) { if (!this.empty) this.empty = card({ title: 'No aircraft', ic: 'drone', cls: 'span-all' }, emptyState('drone', 'Add an aircraft first', 'Step 1 — Connect.'));
      fill(this.grid, [this.empty]); this.done = false; return; }
    let running = 0, staged = 0, finished = 0;
    fill(this.grid, drones.map((d, i) => {
      const ui = this.cardFor(d, i), data = d.data || {}, mission = data.mission, exec = data.execution || {};
      const a = store.assigned.get(d.drone_id), fresh = isFresh(d), busy = this.busy.has(d.drone_id);
      // tree source + preview
      if (a !== ui.shownAssignment) {
        ui.shownAssignment = a;
        let tree = null; try { tree = a ? parseXml(a.xml) : null; } catch (e) { toast(`${d.label}: XML invalid`, e.message, 'bad'); }
        ui.viewer.update(tree, { keepView: false });
        ui.payloadVisible = !!a && /<DropPayload|<ReleasePayload|<DropAtTarget/.test(a.xml);
        ui.payload.style.display = ui.payloadVisible ? '' : 'none';
        const pay = payloadOf(d);
        // Every load needs a new package ID (the drone refuses one used in an earlier mission).
        if (ui.payloadVisible && !ui.payloadIdText.textContent) ui.payloadIdText.textContent = '(made on upload)';
        if (ui.payloadVisible && pay?.capacity) ui.payloadCount.value = Math.min(pay.capacity, Math.max(1, +ui.payloadCount.value === 1 ? pay.capacity : +ui.payloadCount.value));
        ui.payloadCap.textContent = pay ? (pay.capacity ? `Drone set-up: ${pay.capacity} package${pay.capacity === 1 ? '' : 's'} on ${pay.servos.length} servo${pay.servos.length === 1 ? '' : 's'} (${pay.servos.map(s => `set ${s.set} × ${s.drops}`).join(', ')}).` : 'This drone reports no payload servo: set one on its control panel.') : 'Payload set-up not reported by this drone yet.';
        ui.assignedSha = null; if (a) sha256(a.xml).then(v => { ui.assignedSha = v; this.update(store); });
        const cost = h('span', { class: 'mono faint' });
        if (a) radioFrames({ xml: a.xml, route_bundle: a.bundle || null }).then(n => {
          const baud = store.state?.connection?.baud;
          cost.textContent = `${(a.xml.length / 1024).toFixed(1)} KB · ${n} radio frames${baud ? ` · ~${Math.ceil(n * 230 / (baud / 10)) + 1} s @ ${baud}` : ''}`; });
        fill(ui.source, [a ? badge(a.source === 'plan' ? 'PLANNED' : 'XML FILE', 'info') : badge('NO TREE', 'warn'),
          h('span', { class: 'faint' }, a ? `${a.label} · ${countNodes(tree)} nodes` : 'Plan in step 3, or choose an XML file'), cost]);
      }
      // The staged onboard mission counts only if it is exactly this drone's assigned tree.
      const validated = !!(mission && a && ui.assignedSha && mission.sha256 === ui.assignedSha);
      const thisRun = validated && exec.mission_id === mission.id;
      const active = !!data.active && thisRun, done = thisRun && ['SUCCESS', 'FAILURE', 'CANCELLED', 'ERROR', 'INTERRUPTED'].includes(exec.state);
      if (validated) staged++; if (data.active) running++; if (done) finished++;
      const stepState = [a ? 'done' : 'now', validated ? 'done' : a ? 'now' : '', active || done ? 'done' : validated && data.can_start ? 'now' : '', done ? 'done' : active ? 'now' : ''];
      fill(ui.stepper, ['Tree', 'Validated onboard', 'Started', 'Finished'].flatMap((label, j) => [j ? h('span', { class: 'bar' }) : null,
        h('span', { class: `s ${stepState[j]}` }, h('i', {}, stepState[j] === 'done' ? '✓' : j + 1), label)]));
      ui.badge.className = `badge ${active ? 'warn' : exec.state === 'SUCCESS' && done ? 'ok' : done ? 'bad' : fresh ? 'info' : 'bad'}`;
      ui.badge.textContent = active ? `RUNNING ${data.bt_running_count || ''}` : done ? exec.state : fresh ? (readyToFly(d) ? 'READY' : 'CHECKS') : d.connection;
      fill(ui.status, [h('dt', {}, 'Onboard mission'), h('dd', {}, mission ? `${mission.id.slice(0, 8)} · ${mission.node_count} nodes · ${mission.state}` : '—'),
        h('dt', {}, 'Execution'), h('dd', {}, exec.state ? `${exec.state}${exec.detail ? ' · ' + exec.detail : ''}` : '—'),
        h('dt', {}, 'Runtime'), h('dd', {}, rescueOf(d)?.active_operation || (rescueOf(d)?.flags?.VehicleHealthy ? 'idle · healthy' : rescueOf(d)?.flags?.reason || 'idle'))]);
      ui.stage.disabled = busy || !fresh || !!data.active || !a;
      ui.start.disabled = busy || !fresh || !data.can_start || !validated;
      ui.start.title = !validated ? 'Upload & validate this tree first' : data.can_start ? '' : 'Needs disarmed ground state and flight allowed onboard';
      ui.cancel.style.display = data.active ? '' : 'none'; ui.cancel.disabled = busy;
      ui.reconcile.style.display = data.hold_lockout || rescueOf(d)?.flags?.AbortRequested ? '' : 'none'; ui.reconcile.disabled = busy || !!data.active;
      // Tree upload progress over the link (2026-11-19): this drone's last upload, kept on screen 30 s after it ends.
      const prog = s.state?.traffic?.fleet_progress;
      const mine = prog && prog.drone_id === d.drone_id && prog.path === '/api/mission/stage' && (prog.age_s == null || prog.age_s < 30) ? prog : null;
      this.showProgress(ui, mine, busy);
      return ui.card;
    }));
    fill(this.topInfo, [h('div', { class: 'row' }, badge(`${store.assigned.size} tree(s) assigned`, 'info'), badge(`${staged} validated onboard`, 'info'), badge(`${running} running`, running ? 'warn' : ''),
      store.plan ? h('span', { class: 'faint' }, `Plan: ${store.plan.template} · ${store.plan.area || ''}`) : h('span', { class: 'faint' }, 'No plan yet — step 3'))]);
    this.done = running > 0 || finished > 0;
  },
};
