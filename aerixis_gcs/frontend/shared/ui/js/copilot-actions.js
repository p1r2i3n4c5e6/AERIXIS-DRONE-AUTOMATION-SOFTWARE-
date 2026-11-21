// AERIXIS Copilot — GCS actions (2026-11-02: "automate my GCS with the chat bot"). The model (or
// the server's command reader) proposes steps; this runs them in order with the same functions the
// GCS buttons use, so every check, signature and log line stays the same. Steps that move, arm or
// change a drone (start, RTL, land, mode, safety READY, upload, cancel, AI) only run after the
// operator presses Confirm under the reply; page, window and planning steps run at once.
import { api, store, toast, isFresh, notes } from './core.js';
import { setAiDrones, armAll } from './flightctl.js';
import { page as uploadPage } from './page-upload.js';
import { page as connectPage } from './page-connect.js';
import { sim } from './simarena.js';

const sleep = ms => new Promise(r => setTimeout(r, ms));

/** Wait until `ok()` is true (checked every second) or `seconds` pass; `say` reports progress. */
async function until(ok, seconds, what, say) {
  const t0 = Date.now();
  let told = 0;
  while (!ok()) {
    if ((Date.now() - t0) / 1000 > seconds) throw new Error(`${what}: not ready after ${seconds} s`);
    if (Date.now() - told > 30000) { told = Date.now(); if (told - t0 > 1000) say?.(`… still waiting: ${what}`); }
    await sleep(1000);
  }
}

const radio = ids => ids.filter(id => String(store.drone(id)?.endpoint || '').startsWith('mavlink://'));

export function actionRunner({ plan, applyPlan, say }) {
  const RUN = {
    async open_page(a) { location.hash = '#' + a.value; return `Opened ${a.value}.`; },
    async sim_start(a) {
      connectPage.simN.value = a.value || connectPage.simN.value;
      if (!(await connectPage.startSim(true))) throw new Error('the simulation did not start');
      connectPage.overlay?.open?.(true);
      const n = +a.value || 1;
      await until(() => store.fleet.filter(d => isFresh(d)).length >= n && sim.arena, 420, `${n} simulated drone(s) online`, say);
      return `Simulation running with ${n} drone(s).`;
    },
    async sim_stop() { await api('/api/sim/stop', {}); return 'Simulation stopping.'; },
    async sim_add_drone() { if (!(await connectPage.addDrone())) throw new Error('drone not added'); return 'Adding one drone.'; },
    async sim_3d() { await connectPage.openGui(); return '3D window opening.'; },
    async sim_cameras() { await connectPage.openCameras(true); return 'Camera window opening.'; },
    async use_arena() {
      if (!sim.arena) await until(() => sim.arena, 120, 'the arena', say);
      location.hash = '#plan'; await plan.useArena();
      await until(() => plan.kmlText, 20, 'the arena area', say);
      return 'Arena set as the search area.';
    },
    async around_drones(a) {
      // Missions without a KML (2026-11-12): a square around the drones' position.
      location.hash = '#plan';
      const radius = Math.max(50, Math.min(400, +a.value || 150));
      if (!(await plan.useAroundDrones(radius))) throw new Error('no drone position yet (the drones need a GPS fix)');
      return `Area set around the drones (${radius} m each side) - no KML needed.`;
    },
    async arm(a) {
      // The operator's Confirm in the chat is the go-ahead (no second dialog).
      const r = await armAll(true, a.drones, { confirmed: true });
      if (r && !r.ok) throw new Error('not armed - ' + r.failed.join('; '));
      return r ? `Armed: ${a.drones.join(', ')}.` : '';
    },
    async disarm(a) {
      const r = await armAll(false, a.drones, { confirmed: true });
      if (r && !r.ok) throw new Error('not disarmed - ' + r.failed.join('; '));
      return r ? `Disarmed: ${a.drones.join(', ')}.` : '';
    },
    async apply_plan(a, answer) {
      if (!answer?.plan?.mission) throw new Error('no plan in this answer');
      await applyPlan(answer.plan); return 'Plan applied to the form.';
    },
    async accept_conditions() {
      // The operator's own Confirm click is the acceptance; the conditions are shown in the chat
      // first (say) so they are read, exactly as on the Plan page.
      const m = plan.mission();
      say(`Conditions of ${m.custom ? `"${m.title}"` : `mission ${m.n} (${m.title})`}:\n• ` + [...(m.does || []), ...(m.limits || [])].join('\n• '));
      const missing = (plan.requirements?.() || []).filter(r => r[3] && !r[1]).map(r => r[0]);
      if (missing.length) throw new Error('requirements not met: ' + missing.join(', '));
      plan.accept.checked = true;
      plan.accept.dispatchEvent(new Event('change'));
      if (m.auto) {
        // This mission plans and assigns by itself once its conditions are accepted (0.4 s later):
        // wait for that instead of making the trees a second time. 2026-11-02 SITL: the page's
        // late second run replaced the trees just uploaded ("tree not uploaded & validated").
        await sleep(700);
        await until(() => plan.done && !plan.generating, 90, 'the Plan page making the trees', say);
        return 'Conditions accepted (by your Confirm); the trees were made by the Plan page.';
      }
      return 'Conditions accepted (by your Confirm).';
    },
    async generate() {
      location.hash = '#plan';
      if (!plan.kmlText) throw new Error('no search area yet (load a KML, draw one, or use the area around the drones)');
      // Trees only after the operator accepted the mission's conditions (2026-11-02: the Copilot
      // made trees without it and the GCS then stopped at "Conditions not accepted").
      if (!plan.accept.checked) throw new Error('the mission conditions are not accepted (ask me to accept them, or tick them on the Plan page)');
      clearTimeout(plan.autoTimer);
      await until(() => !plan.generating, 90, 'the Plan page finishing its trees', say);
      if (plan.mission().auto && plan.done) return 'Trees made and assigned to the drones (by the Plan page).';
      await plan.generate(false);
      await until(() => plan.done, 60, 'trees made and assigned', say);
      return 'Trees made and assigned to the drones.';
    },
    async upload(a) {
      // Never upload while the Plan page is still (re)making trees: they would be replaced.
      clearTimeout(plan.autoTimer);
      await until(() => !plan.generating, 90, 'the Plan page finishing its trees', say);
      location.hash = '#upload';
      const ids = a.drones.filter(id => store.assigned.has(id));
      if (!ids.length) throw new Error('no trees assigned yet (generate first)');
      const failed = [];
      for (const id of ids) {
        await uploadPage.act(id, 'stage');
        // act() shows its own error toast and returns: check the drone really has this tree
        // (2026-11-02 SITL: "Uploaded & validated" was reported while drone0 refused it).
        try { await until(() => uploadPage.blocker(store.drone(id)) !== 'tree not uploaded & validated', 10, `${id} validating its tree`); }
        catch {
          const why = notes.list.find(n => n.title.startsWith(`${store.drone(id)?.label}: stage failed`))?.text || 'not accepted onboard';
          failed.push(`${id}: ${why}`);
        }
      }
      if (failed.length) throw new Error('upload not accepted - ' + failed.join('; ') + (failed.some(f => /packages/i.test(f)) ? ' (confirm the loaded packages and a new package ID on the Upload page, then ask me again)' : ''));
      return `Uploaded & validated: ${ids.join(', ')}.`;
    },
    async start(a) {
      location.hash = '#upload';
      if (store.state?.safety_safe !== false) throw new Error('the Safety switch is SAFE: switch it to READY first (menu)');
      const ids = a.drones.filter(id => store.assigned.has(id));
      await until(() => ids.every(id => store.drone(id)?.data?.can_start), 60, 'drones ready to start', say);
      const started = [];
      for (const id of ids) {   // one at a time, as the operator does it (a 4-drone burst overloads SITL)
        // The operator's Confirm in the chat is the go-ahead (no second dialog per drone, as "Start all").
        const d = store.drone(id);
        await api('/api/fleet/command', { drone_id: id, action: 'start', mission_id: d.data.mission.id, revision: d.data.mission.revision, command_id: crypto.randomUUID() });
        uploadPage.started.add(id); uploadPage.packageSpent(id); started.push(id);
        await sleep(3000);
      }
      uploadPage.simCameras(started);
      return `Started: ${started.join(', ')}.`;
    },
    async cancel(a) { for (const id of a.drones) await uploadPage.act(id, 'cancel'); return `Cancel sent: ${a.drones.join(', ')}.`; },
    async reconcile(a) { for (const id of a.drones) await uploadPage.act(id, 'reconcile'); return `Reconcile sent: ${a.drones.join(', ')}.`; },
    async ai_on(a) {
      const on = new Set(store.fleet.filter(d => d.data?.ros?.rescue?.data?.avoidance?.enabled).map(d => d.drone_id));
      a.drones.forEach(id => on.add(id)); await setAiDrones([...on]); return `AI avoidance on: ${a.drones.join(', ')}.`;
    },
    async ai_off(a) {
      const on = new Set(store.fleet.filter(d => d.data?.ros?.rescue?.data?.avoidance?.enabled).map(d => d.drone_id));
      a.drones.forEach(id => on.delete(id)); await setAiDrones([...on]); return `AI avoidance off: ${a.drones.join(', ')}.`;
    },
    async rtl(a) { const ids = radio(a.drones); await api('/api/emergency', { drone_ids: ids, action: 'RTL', reason: 'Copilot (operator confirmed)' }); return `RTL sent: ${ids.join(', ')}.`; },
    async land(a) { const ids = radio(a.drones); await api('/api/emergency', { drone_ids: ids, action: 'LAND', reason: 'Copilot (operator confirmed)' }); return `Land sent: ${ids.join(', ')}.`; },
    async safety(a) { const r = await api('/api/safety', { safe: a.value !== 'ready' }); store.state.safety_safe = r.safe; return `Safety switch ${r.safe ? 'SAFE' : 'READY'}.`; },
    async mode(a) { const ids = radio(a.drones); await api('/api/mode', { drone_ids: ids, mode: a.value }); return `Mode ${a.value} sent: ${ids.join(', ')}.`; },
    async status() { return ''; },
  };

  /** Run the steps in order; stops at the first failure and says why. */
  async function run(actions, answer) {
    const done = [];
    for (const a of actions) {
      const fn = RUN[a.do];
      if (!fn) { say(`⚠ I can't do "${a.do}".`); return false; }
      try {
        const out = await fn(a, answer);
        if (out) { done.push(out); say('✓ ' + out); }
      } catch (e) {
        say(`⚠ Stopped at "${a.label || a.do}": ${e.message}.${done.length ? ' Done before that: ' + done.join(' ') : ''}`);
        toast('Copilot step failed', e.message, 'bad', 9000);
        return false;
      }
    }
    return true;
  }
  return { run, known: name => name in RUN };
}
