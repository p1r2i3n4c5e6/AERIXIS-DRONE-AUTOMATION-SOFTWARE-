// Upload and start: send each drone its tree, the drone validates it onboard, then start it.
// The same calls and rules as GUI 1's Upload page (shared/ui/js/page-upload.js): the trees come
// from Plan (sessionStorage "as2gcs.assigned", shared with GUI 1 in the same tab) or an XML file,
// and Start is offered only when the onboard manager says the drone can fly.
import { useEffect, useReducer, useRef, useState } from 'react';
import { loadGui1 } from '../gui1.js';
import { usePoll } from '../api.js';
import { Chip, Skeleton, ServerDown, useToast, useConfirm } from '../ui.jsx';
import Icon from '../Icon.jsx';

const ENDED = ['SUCCESS', 'FAILURE', 'CANCELLED', 'ERROR', 'INTERRUPTED'];
const DONE_WORDS = { stage: 'tree validated onboard', start: 'mission started', cancel: 'cancel requested', reconcile: 'ground state verified' };

export default function Upload({ go }) {
  const [g, setG] = useState(null), [error, setError] = useState(null);
  useEffect(() => { loadGui1().then(setG, setError); }, []);
  if (error) return (
    <div className="page"><div className="state state--bad" role="alert">
      <b>The upload tools did not load.</b><span>GUI 3 uses GUI 1's files from the GCS server. Reload the page, or use Upload in GUI 1.</span>
      <span className="measured">{String(error.message || error)}</span><a className="btn" href="/#upload">Open Upload in GUI 1</a>
    </div></div>
  );
  if (!g) return <div className="page"><Skeleton rows={6} /></div>;
  return <UploadScreen g={g} go={go} />;
}

function UploadScreen({ g, go }) {
  const { core, preflight } = g;
  const { store } = core;
  const toast = useToast();
  const [confirm, confirmDialog] = useConfirm();
  const [, bump] = useReducer(x => x + 1, 0);
  const [busy, setBusy] = useState(() => new Set());
  const [blocked, setBlocked] = useState(null);            // Start all: who cannot start, and why
  const started = useRef(new Set());
  const forms = useRef(new Map());                         // per drone: {sha, payload: {checked, id, count}}

  const fleetPoll = usePoll('/api/fleet', 1000);
  const statePoll = usePoll('/api/state', 1500);
  const simPoll = usePoll('/api/sim/status', 5000);
  const fleet = fleetPoll.data?.drones || [];
  store.fleet = fleet; if (statePoll.data) { store.state = statePoll.data; store.stateOk = true; store.mode = statePoll.data.link_mode || store.mode; }
  const drone = id => fleet.find(d => d.drone_id === id);

  if (fleetPoll.loading && statePoll.loading) return <div className="page"><Skeleton rows={6} /></div>;
  if (!fleetPoll.data && fleetPoll.error) return <div className="page"><ServerDown error={fleetPoll.error} /></div>;

  const form = id => { if (!forms.current.has(id)) forms.current.set(id, { sha: null, shaOf: null, payload: { checked: false, id: '', count: 1 } }); return forms.current.get(id); };
  const validatedOf = d => {
    const a = store.assigned.get(d.drone_id), f = form(d.drone_id), m = d.data?.mission;
    return !!(m && a && f.sha && f.shaOf === a.xml && m.sha256 === f.sha);
  };

  /** Why an aircraft cannot start, in operator words ('' = it can). Same order as GUI 1. */
  const blocker = d => {
    const data = d.data || {}, r = core.rescueOf(d);
    if (!core.isFresh(d)) return `no onboard status (${d.error || d.connection})`;
    if (data.active) return 'already executing';
    if (!store.assigned.get(d.drone_id)) return 'no tree assigned';
    if (!validatedOf(d)) return 'tree not uploaded and validated';
    if (data.hold_lockout) return 'ground lockout after the last flight: reconcile on the ground';
    if (r?.flags?.AbortRequested) return `abort latched (${r.flags.reason || 'reason not reported'}): reconcile on the ground`;
    if (!data.flight_enabled) return 'flight not allowed by the onboard manager (observation only)';
    if (!data.can_start) return 'not on the ground, or not disarmed and still';
    return '';
  };

  const simCameras = ids => {
    if (simPoll.data?.settings?.engine === 'sih') return;             // light simulator: no camera images
    if (store.mode !== 'sim' || !(core.prefs.get('simArena', {}).cameraOnMission ?? true)) return;
    const camera = ids.some(id => { const a = store.assigned.get(id); return a && (a.usesCamera ?? a.template !== 'swarm_coverage'); });
    if (camera) core.api('/api/sim/cameras', {}).then(r => { if (r.result === 'opened') toast('Drone camera window', 'Opening in its own window for this camera mission.', 'ok'); }).catch(() => {});
  };
  const packageSpent = id => { form(id).payload.id = ''; bump(); };

  const act = async (id, action, { quiet = false } = {}) => {
    const d = drone(id); if (!d || busy.has(id)) return;
    const data = d.data || {}, body = { drone_id: id, action };
    try {
      if (action === 'stage') {
        const a = store.assigned.get(id); if (!a) throw new Error('No tree for this drone yet: plan one, or choose an XML file.');
        body.xml = a.xml; body.sha256 = await core.sha256(a.xml); body.gcs_label = a.label || '';
        if (a.bundle) body.route_bundle = a.bundle;
        if (a.emergency_action) body.emergency_action = a.emergency_action;
        if (dropsPayload(a)) {
          const p = form(id).payload, count = Math.round(+p.count), cap = core.payloadOf(d)?.capacity;
          if (!p.checked || !String(p.id).trim()) throw new Error('Confirm the loaded packages and enter a package ID first.');
          if (!(count >= 1 && count <= 20)) throw new Error('Packages loaded: 1 to 20.');
          if (cap != null && count > cap) throw new Error(`${d.label} has servo steps for ${cap} package${cap === 1 ? '' : 's'} (set on the drone's control panel).`);
          body.operator_payload = { confirmed_loaded: true, payload_id: String(p.id).trim(), count };
        }
      } else if (action === 'start') {
        if (!quiet && !(await confirm(`Start ${d.label}?`, 'The drone will arm, take off and fly its mission by itself. Make sure the area is clear.', 'Start mission'))) return;
        Object.assign(body, { mission_id: data.mission.id, revision: data.mission.revision, command_id: crypto.randomUUID() });
      } else if (action === 'cancel') {
        // No question first (as GUI 1): cancelling hands the drone to its recovery, so it must be quick.
        Object.assign(body, { mission_id: data.execution.mission_id, revision: data.execution.revision });
      }
      setBusy(b => new Set(b).add(id));
      await core.api('/api/fleet/command', body);
      if (!quiet) toast(`${d.label}: ${DONE_WORDS[action]}`, action === 'start' ? 'Follow it on Operations.' : '', 'ok');
      if (action === 'start') { started.current.add(id); packageSpent(id); if (!quiet) { simCameras([id]); setTimeout(() => go('operations'), 800); } }
      return true;
    } catch (e) { toast(`${d.label}: ${action} failed`, e.message, 'bad'); return false; }
    finally { setBusy(b => { const n = new Set(b); n.delete(id); return n; }); }
  };

  const uploadAll = async () => {
    const ids = fleet.map(d => d.drone_id).filter(id => store.assigned.has(id));
    if (!ids.length) return toast('Nothing to upload', 'Plan the trees first.', 'warn');
    for (const id of ids) await act(id, 'stage');
  };
  const startAll = async () => {
    const ids = fleet.filter(d => d.data?.can_start).map(d => d.drone_id);
    const notReady = fleet.filter(d => !d.data?.can_start).map(d => [d, blocker(d)]).filter(([, why]) => why);
    if (notReady.length) { setBlocked({ ids, items: notReady.map(([d, why]) => ({ id: d.drone_id, label: d.label, why })) }); return; }
    await startIds(ids);
  };
  const startIds = async ids => {
    if (!ids.length) return toast('No aircraft can start yet', '', 'warn');
    if (!(await confirm(`Start ${ids.length} drone${ids.length === 1 ? '' : 's'}?`, 'All of them arm, take off and fly by themselves. Make sure the area is clear.', 'Start all'))) return;
    for (const id of ids) if (await act(id, 'start', { quiet: true })) toast(`${drone(id)?.label || id}: started`, '', 'ok');
    simCameras(ids.filter(id => started.current.has(id)));
  };

  const assigned = fleet.filter(d => store.assigned.has(d.drone_id)).length;
  const staged = fleet.filter(validatedOf).length, running = fleet.filter(d => d.data?.active).length;

  return (
    <div className="page page--wide">
      <header className="page-head page-head--row">
        <div>
          <h1>Upload and start</h1>
          <p className="muted">Each drone checks its tree onboard before it may start. Start appears only when the drone says it can fly.</p>
        </div>
        <div className="row row--start">
          <button className="btn" onClick={uploadAll} disabled={!assigned}><Icon name="upload" size={16} />Upload all</button>
          <button className="btn btn--primary" onClick={startAll} disabled={!fleet.length}>Start all</button>
        </div>
      </header>
      <div className="row row--tight">
        <Chip kind={assigned ? 'cool' : ''}>{assigned} of {fleet.length} with a tree</Chip>
        <Chip kind={staged ? 'ok' : ''}>{staged} validated onboard</Chip>
        <Chip kind={running ? 'warn' : ''}>{running} running</Chip>
      </div>

      {!fleet.length ? (
        <div className="state"><b>No aircraft yet.</b><span>Add the drones on Connect, then plan their trees.</span><button className="btn" onClick={() => go('connect')}>Open Connect</button></div>
      ) : (
        <div className="drone-grid">
          {fleet.map((d, i) => (
            <DronePanel key={d.drone_id} g={g} d={d} i={i} form={form(d.drone_id)} busy={busy.has(d.drone_id)} validated={validatedOf(d)}
              ready={core.isFresh(d) && preflight.droneReady(d)} blocker={blocker(d)} baud={statePoll.data?.connection?.baud}
              onChange={bump} onAct={action => act(d.drone_id, action)} go={go} />
          ))}
        </div>
      )}

      {blocked ? (
        <BlockedDialog blocked={blocked} onClose={() => setBlocked(null)}
          onStart={async () => { const ids = blocked.ids; setBlocked(null); await startIds(ids); }}
          onReconcile={async () => { const ids = blocked.items.filter(x => x.why.includes('reconcile')).map(x => x.id); setBlocked(null); for (const id of ids) await act(id, 'reconcile'); }} />
      ) : null}
      {confirmDialog}
    </div>
  );
}

const dropsPayload = a => !!a && /<DropPayload|<ReleasePayload|<DropAtTarget/.test(a.xml);
const packageId = id => { const t = new Date(), p = n => String(n).padStart(2, '0'); return `kit_${id}_${t.getFullYear()}${p(t.getMonth() + 1)}${p(t.getDate())}_${p(t.getHours())}${p(t.getMinutes())}${p(t.getSeconds())}`; };

function DronePanel({ g, d, form, busy, validated, ready, blocker, baud, onChange, onAct, go }) {
  const { core, tree: T } = g;
  const { store } = core;
  const a = store.assigned.get(d.drone_id);
  const data = d.data || {}, mission = data.mission, exec = data.execution || {}, fresh = core.isFresh(d), r = core.rescueOf(d) || {};
  const fileInput = useRef(null);
  const [frames, setFrames] = useState(null);
  const [parsed, setParsed] = useState({ tree: null, error: '' });

  // A new tree: hash it (to recognise it onboard), parse it, count its radio frames, set up the payload form.
  useEffect(() => {
    let live = true;
    form.sha = null; form.shaOf = null; setFrames(null);
    if (!a) { setParsed({ tree: null, error: '' }); return; }
    try { setParsed({ tree: T.parseXml(a.xml), error: '' }); } catch (e) { setParsed({ tree: null, error: e.message }); }
    core.sha256(a.xml).then(v => { if (live) { form.sha = v; form.shaOf = a.xml; onChange(); } });
    core.radioFrames({ xml: a.xml, route_bundle: a.bundle || null }).then(n => live && setFrames(n));
    if (dropsPayload(a)) {
      const cap = core.payloadOf(d)?.capacity;
      if (!form.payload.id) form.payload.id = packageId(d.drone_id);
      if (cap) form.payload.count = Math.min(cap, Math.max(1, form.payload.count === 1 ? cap : form.payload.count));
    }
    return () => { live = false; };
  }, [a?.xml]);   // eslint-disable-line

  const chooseFile = async e => {
    const f = e.target.files[0]; if (!f) return;
    // Hand-written files lose comments and indentation: the same tree in fewer radio frames.
    const xml = (await f.text()).replace(/<!--[\s\S]*?-->/g, '').replace(/>\s+</g, '><').trim();
    store.assigned.set(d.drone_id, { xml, label: f.name, source: 'file' }); store.saveAssigned(); e.target.value = ''; onChange();
  };

  const thisRun = validated && exec.mission_id === mission?.id;
  const active = !!data.active && thisRun, done = thisRun && ENDED.includes(exec.state);
  const steps = [['Tree', a ? 'done' : 'now'], ['Validated onboard', validated ? 'done' : a ? 'now' : ''],
    ['Started', active || done ? 'done' : validated && data.can_start ? 'now' : ''], ['Finished', done ? 'done' : active ? 'now' : '']];
  const badge = active ? ['Running', 'warn'] : done ? [exec.state.toLowerCase(), exec.state === 'SUCCESS' ? 'ok' : 'bad']
    : fresh ? (ready ? ['Ready', 'ok'] : ['Checks open', 'warn']) : [String(d.connection || 'offline').toLowerCase(), 'bad'];
  const pay = core.payloadOf(d), showPayload = dropsPayload(a);
  const nodes = parsed.tree ? T.countNodes(parsed.tree) : 0;
  const lockout = data.hold_lockout || r.flags?.AbortRequested;

  return (
    <section className="panel drone-panel" aria-labelledby={`up-${d.drone_id}`}>
      <div className="panel-head">
        <h2 id={`up-${d.drone_id}`}>{d.label} <span className="measured sub-inline">{d.drone_id}</span></h2>
        <div className="row row--start">
          <Chip kind={badge[1]}>{badge[0]}</Chip>
          <button className="btn btn--sm btn--ghost" onClick={() => fileInput.current?.click()}>XML file</button>
          <input ref={fileInput} type="file" accept=".xml" hidden onChange={chooseFile} />
        </div>
      </div>

      <ol className="stepper" aria-label="Progress">
        {steps.map(([label, state], j) => (
          <li key={label} className={`step ${state ? 'step--' + state : ''}`} aria-current={state === 'now' ? 'step' : undefined}>
            <span className="step-n measured">{state === 'done' ? '✓' : j + 1}</span>{label}
          </li>
        ))}
      </ol>

      {a ? (
        <div className="tree-source">
          <Chip kind="cool">{a.source === 'plan' ? 'Planned' : 'XML file'}</Chip>
          <span className="tree-label">{a.label}</span>
          <span className="measured">{nodes} nodes, {(a.xml.length / 1024).toFixed(1)} kB{frames != null ? `, ${frames} radio frames` : ''}{frames != null && baud ? `, about ${Math.ceil(frames * 230 / (baud / 10)) + 1} s at ${baud} baud` : ''}</span>
        </div>
      ) : (
        <div className="state"><b>No tree for this drone.</b><span>Plan one, or choose an XML file.</span><button className="btn btn--sm" onClick={() => go('plan')}>Open Plan</button></div>
      )}
      {parsed.error ? <p className="hint is-bad">{d.label}: XML not valid ({parsed.error}).</p> : null}

      {showPayload ? (
        <div className="payload">
          <p className="hint is-warn">This tree releases packages. Confirm they are physically loaded: the servo command does not prove delivery.</p>
          <div className="fields fields--payload">
            <label className="check"><input type="checkbox" checked={form.payload.checked} onChange={e => { form.payload.checked = e.target.checked; onChange(); }} />Packages loaded</label>
            <label className="field"><span>How many</span><input inputMode="numeric" value={form.payload.count} onChange={e => { form.payload.count = e.target.value; onChange(); }} /></label>
            <label className="field"><span>Package ID, new for every load</span><input value={form.payload.id} onChange={e => { form.payload.id = e.target.value; onChange(); }} /></label>
          </div>
          <p className="hint">{pay ? (pay.capacity ? `Drone set-up: ${pay.capacity} package${pay.capacity === 1 ? '' : 's'} on ${pay.servos.length} servo${pay.servos.length === 1 ? '' : 's'}.` : 'This drone reports no payload servo: set one on its control panel.') : 'Payload set-up not reported by this drone yet.'}</p>
        </div>
      ) : null}

      <dl className="readings readings--compact">
        <div><dt>Onboard mission</dt><dd className="measured">{mission ? `${mission.id.slice(0, 8)}, ${mission.node_count} nodes, ${mission.state}` : 'none'}</dd></div>
        <div><dt>Execution</dt><dd className="measured">{exec.state ? `${exec.state}${exec.detail ? ', ' + exec.detail : ''}` : 'none'}</dd></div>
        <div><dt>Runtime</dt><dd>{r.active_operation || (r.flags?.VehicleHealthy ? 'Idle, healthy' : r.flags?.reason || 'Idle')}</dd></div>
      </dl>

      <div className="row">
        <button className="btn" onClick={() => onAct('stage')} disabled={busy || !fresh || !!data.active || !a}><Icon name="upload" size={16} />Upload and validate</button>
        <button className="btn btn--primary" onClick={() => onAct('start')} disabled={busy || !fresh || !data.can_start || !validated}
          title={!validated ? 'Upload and validate this tree first' : data.can_start ? '' : 'Needs the disarmed ground state and flight allowed onboard'}>Start</button>
        {data.active ? <button className="btn btn--danger" onClick={() => onAct('cancel')} disabled={busy}>Cancel mission</button> : null}
        {lockout ? <button className="btn" onClick={() => onAct('reconcile')} disabled={busy || !!data.active}>Reconcile on the ground</button> : null}
      </div>
      {busy ? <div className="progress" aria-hidden="true"><span /></div> : null}
      {!busy && blocker && a ? <p className="hint">Cannot start yet: {blocker}.</p> : null}

      {parsed.tree ? (
        <details className="tree-outline">
          <summary>Tree, {nodes} nodes</summary>
          <TreeNode node={parsed.tree} depth={0} />
        </details>
      ) : null}
    </section>
  );
}

/** The behaviour tree as a nested outline: type as the drone reads it, the node's name beside it. */
function TreeNode({ node, depth }) {
  const label = <><span className="measured">{node.type}</span>{node.name && node.name !== node.type ? <span className="tree-name">{node.name}</span> : null}</>;
  if (!node.children.length) return <div className="tree-leaf">{label}</div>;
  return (
    <details className="tree-branch" open={depth < 2}>
      <summary>{label}<span className="tree-count">{node.children.length}</span></summary>
      <div className="tree-kids">{node.children.map(c => <TreeNode key={c.uid} node={c} depth={depth + 1} />)}</div>
    </details>
  );
}

function BlockedDialog({ blocked, onClose, onStart, onReconcile }) {
  const ref = useRef(null);
  useEffect(() => { ref.current?.showModal(); }, []);
  const lock = blocked.items.filter(x => x.why.includes('reconcile')).length;
  const close = () => { ref.current?.close(); onClose(); };
  return (
    <dialog ref={ref} className="dialog" onCancel={e => { e.preventDefault(); close(); }} aria-labelledby="blocked-title">
      <h3 id="blocked-title">{blocked.ids.length ? `${blocked.items.length} aircraft cannot start` : 'No aircraft can start yet'}</h3>
      <p>{blocked.ids.length ? `${blocked.ids.length} aircraft ${blocked.ids.length === 1 ? 'is' : 'are'} ready; these are not:` : 'Fix these first:'}</p>
      <ul className="plain-list">{blocked.items.map(x => <li key={x.id}><b>{x.label}</b>: {x.why}</li>)}</ul>
      <div className="row row--end">
        <button className="btn" onClick={close}>Close</button>
        {lock ? <button className="btn" onClick={onReconcile}>Reconcile {lock} on the ground</button> : null}
        {blocked.ids.length ? <button className="btn btn--primary" onClick={onStart}>Start the {blocked.ids.length} ready</button> : null}
      </div>
    </dialog>
  );
}
