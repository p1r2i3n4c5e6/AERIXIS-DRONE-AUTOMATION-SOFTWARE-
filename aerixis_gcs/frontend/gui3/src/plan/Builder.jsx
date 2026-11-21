// "New mission": the same four steps and rules as GUI 1's builder (shared/ui/js/builder.js).
// The planner checks the choices and adds the safety parts, which are shown but cannot be removed.
import { useEffect, useRef, useState } from 'react';
import { useToast } from '../ui.jsx';

const STEPS = ['Aircraft carries', 'Mission type', 'When a person is found', 'Finish and safety'];
const ALWAYS = ['Wait until the vehicle is healthy', 'Health gate around the whole flight', 'Fleet: wait for the mesh, separation and peer gates',
  'Recovery branch: return or land, then hold', 'Return or land and disarm at the end'];

/** Make the choices consistent (same rules as the planner, applied as the operator clicks). */
function settle(f) {
  if (!f.camera) { f.detect = f.geotag = f.orbit = f.drop = false; if (f.type !== 'coverage') f.type = 'coverage'; }
  if (f.type === 'watch' || f.type === 'track') f.detect = true;
  if (!f.detect) f.geotag = f.orbit = f.drop = false;
  if (f.type === 'track') f.geotag = f.orbit = f.drop = false;
  if (!f.payload) f.drop = false;
  if (f.drop) f.geotag = true;
  return f;
}

function Choice({ label, sub, on, onClick, disabled }) {
  return (
    <button type="button" className={`choice ${on ? 'is-on' : ''}`} aria-pressed={on} disabled={!!disabled} onClick={onClick} title={disabled || ''}>
      <b>{label}</b><span>{disabled || sub}</span>
    </button>
  );
}

function Toggle({ label, sub, checked, disabled, onChange, children }) {
  return (
    <div className={`toggle ${checked ? 'is-on' : ''} ${disabled ? 'is-off' : ''}`}>
      <label>
        <input type="checkbox" checked={checked} disabled={!!disabled} onChange={e => onChange(e.target.checked)} />
        <span><b>{label}</b><small>{disabled || sub}</small></span>
      </label>
      {checked && children ? children : null}
    </div>
  );
}

export default function Builder({ g, spec, values, fleetSize, onClose, onSaved }) {
  const { copyOf = null, record = null, copy = false } = spec;
  const editing = record && !copy ? record : null;
  const toast = useToast();
  const ref = useRef(null);
  const [f, setF] = useState(() => settle({ ...(record ? record.features : copyOf ? g.missions.BUILTIN_FEATURES[copyOf.id]
    : { camera: true, payload: false, type: 'coverage', detect: true, geotag: true, orbit: false, drop: false, resume: true, finish: 'RTL', emergency: 'RTL' }) }));
  const [step, setStep] = useState(0);
  const [delivery, setDelivery] = useState(!!record?.delivery_drones);
  const [name, setName] = useState(editing ? record.name : record ? `${record.name} (copy)` : copyOf ? `${copyOf.title} (my copy)` : '');
  const [notes, setNotes] = useState(record?.notes || '');
  const [radius, setRadius] = useState(String(record?.options?.orbit_radius_m ?? values.orbit_radius_m ?? 10));
  const [laps, setLaps] = useState(String(record?.options?.orbit_laps ?? values.orbit_laps ?? 2));
  const [desc, setDesc] = useState({ loading: true });
  const [saving, setSaving] = useState(false);

  useEffect(() => { ref.current?.showModal(); }, []);
  useEffect(() => {
    let live = true;
    setDesc(d => ({ ...d, loading: true }));
    g.missions.describeMission(f, fleetSize).then(r => live && setDesc({ does: r.does, requires: r.requires }))
      .catch(e => live && setDesc({ error: e.message }));
    return () => { live = false; };
  }, [JSON.stringify(f), fleetSize]);   // eslint-disable-line

  const set = (key, value) => setF(prev => {
    const n = { ...prev, [key]: value };
    if (key === 'detect' && value && !n.geotag && !n.orbit && n.type !== 'track') n.geotag = true;
    if (key === 'drop' && value) n.payload = true;
    return settle(n);
  });
  const close = () => { ref.current?.close(); onClose(); };

  const save = async asNew => {
    const r = +radius, l = +laps;
    if (f.orbit && !(r >= 3 && r <= 100 && l >= 0.25 && l <= 20)) return toast('Orbit out of range', 'Radius 3 to 100 m, laps 0.25 to 20.', 'bad');
    if (!name.trim()) { setStep(3); return toast('Give the mission a name', '', 'warn'); }
    const options = { ...(record?.options || {}), ...values, ...(f.orbit ? { orbit_radius_m: r, orbit_laps: l } : {}) };
    setSaving(true);
    try {
      const rec = await g.missions.saveMission({ id: editing && !asNew ? record.id : undefined, name: name.trim(), features: f, options,
        notes: notes.trim(), based_on: copyOf?.id || record?.based_on || '', delivery_drones: delivery && f.type === 'coverage' && f.geotag });
      toast('Mission saved', `${rec.name}, selected in Plan.`, 'ok');
      close(); onSaved(rec);
    } catch (e) { toast('Not saved', e.message, 'bad'); } finally { setSaving(false); }
  };

  const track = f.type === 'track' ? 'Not combined with tracking' : '';
  const deliveryOff = f.type !== 'coverage' || !f.geotag ? 'Needs area coverage with geotag' : '';
  const panes = [
    <>
      <h3>Camera</h3>
      <div className="choices">
        <Choice label="A8 gimbal camera" sub="Person detection, tracking, geotag and orbit are possible" on={f.camera} onClick={() => set('camera', true)} />
        <Choice label="No camera" sub="Area coverage only; readiness does not check the camera" on={!f.camera} onClick={() => set('camera', false)} />
      </div>
      <h3>Payload</h3>
      <div className="choices">
        <Choice label="Payload servo" sub="A package can be released over a geotagged person" on={f.payload} onClick={() => set('payload', true)} disabled={f.camera ? '' : 'A drop needs the camera to find the person'} />
        <Choice label="No payload" sub="Nothing is released" on={!f.payload} onClick={() => set('payload', false)} />
      </div>
    </>,
    <div className="choices choices--col">
      <Choice label="Area coverage" sub="Survey lanes over each aircraft's share of the area" on={f.type === 'coverage'} onClick={() => set('type', 'coverage')} />
      <Choice label="Watch stations" sub="Each aircraft holds one station inside the area and sweeps yaw" on={f.type === 'watch'} onClick={() => set('type', 'watch')} disabled={f.camera ? '' : 'Needs the camera'} />
      <Choice label="Track person" sub="Survey until a person is found, then follow them with the camera" on={f.type === 'track'} onClick={() => set('type', 'track')} disabled={f.camera ? '' : 'Needs the camera'} />
    </div>,
    !f.camera ? <p className="muted">No camera on board: the aircraft only covers the area. Nothing to choose here.</p> : (
      <>
        <Toggle label="Human detection" sub="Only a person inside the search area counts" checked={f.detect} onChange={v => set('detect', v)} disabled={f.type !== 'coverage' ? 'Always on for this mission type' : ''} />
        <h3>Then</h3>
        <Toggle label="Geotag" sub="Fly overhead until the gimbal looks straight down; record latitude and longitude" checked={f.geotag} onChange={v => set('geotag', v)}
          disabled={!f.detect ? 'Needs detection' : track || (f.drop ? 'Needed for the payload drop' : '')} />
        <Toggle label="Payload drop" sub="Release once, overhead, when steady and in the drop height window" checked={f.drop} onChange={v => set('drop', v)}
          disabled={!f.detect ? 'Needs detection' : track || (!f.payload ? 'No payload servo (step 1)' : '')} />
        <Toggle label="Orbit the person" sub="Circle the person, camera kept on them" checked={f.orbit} onChange={v => set('orbit', v)} disabled={!f.detect ? 'Needs detection' : track}>
          <div className="fields fields--2">
            <label className="field"><span>Radius (m), 3 to 100</span><input inputMode="decimal" value={radius} onChange={e => setRadius(e.target.value)} /></label>
            <label className="field"><span>Laps, 0.25 to 20</span><input inputMode="decimal" value={laps} onChange={e => setLaps(e.target.value)} /></label>
          </div>
        </Toggle>
        <Toggle label="Continue searching" sub="After each person: release the lock and resume (otherwise the mission ends)" checked={f.resume} onChange={v => set('resume', v)} disabled={!f.detect ? 'Needs detection' : ''} />
        <h3>Fleet</h3>
        <Toggle label="Delivery drones" checked={delivery && !deliveryOff} onChange={setDelivery} disabled={deliveryOff}
          sub="Other aircraft wait with packages and fly to every geotag, one package per person, until their packages run out. You choose who searches and who delivers when planning." />
      </>
    ),
    <>
      <h3>When the mission ends</h3>
      <div className="choices">
        <Choice label="Return to launch" sub="Fly home and land" on={f.finish === 'RTL'} onClick={() => set('finish', 'RTL')} />
        <Choice label="Land in place" sub="Land where the mission ends" on={f.finish === 'LAND'} onClick={() => set('finish', 'LAND')} />
      </div>
      <h3>On an emergency</h3>
      <div className="choices">
        <Choice label="Return to launch" sub="Unhealthy vehicle, low battery or abort: fly home" on={f.emergency === 'RTL'} onClick={() => set('emergency', 'RTL')} />
        <Choice label="Land in place" sub="Land immediately where it is" on={f.emergency === 'LAND'} onClick={() => set('emergency', 'LAND')} />
      </div>
      <h3>Always included</h3>
      <ul className="plain-list">{ALWAYS.map(t => <li key={t}>{t}</li>)}</ul>
      <div className="fields fields--1">
        <label className="field"><span>Mission name</span><input maxLength={60} placeholder="For example: night coverage without camera" value={name} onChange={e => setName(e.target.value)} /></label>
        <label className="field"><span>Notes</span><input maxLength={500} placeholder="Optional: what this mission is for" value={notes} onChange={e => setNotes(e.target.value)} /></label>
      </div>
    </>,
  ];

  return (
    <dialog ref={ref} className="dialog dialog--wide" onCancel={e => { e.preventDefault(); close(); }} aria-labelledby="builder-title">
      <div className="panel-head">
        <h2 id="builder-title">{editing ? `Edit "${record.name}"` : copyOf ? `New mission from "${copyOf.title}"` : 'New mission'}</h2>
        <button className="btn btn--ghost btn--sm" onClick={close}>Close</button>
      </div>
      <div className="tabs" role="tablist">
        {STEPS.map((t, i) => (
          <button key={t} role="tab" aria-selected={i === step} className={i === step ? 'is-on' : ''} onClick={() => setStep(i)}>{i + 1}. {t}</button>
        ))}
      </div>
      <div className="builder">
        <div className="builder-pane">{panes[step]}</div>
        <aside className="builder-side" aria-live="polite">
          {desc.error ? <div className="state state--bad"><b>The planner does not accept this.</b><span>{desc.error}</span></div> : (
            <>
              <h3>What the aircraft will do</h3>
              {desc.does ? <ul className="plain-list">{desc.does.map(t => <li key={t}>{t}</li>)}</ul> : <span className="muted">Asking the planner</span>}
              <h3>Needs on board</h3>
              <div className="row row--tight">{(desc.requires?.length ? desc.requires : ['flight controller and GNSS only']).map(x => <span key={x} className="chip chip--cool">{x.replace('_', ' ')}</span>)}</div>
            </>
          )}
        </aside>
      </div>
      <div className="row row--end">
        <button className="btn" onClick={() => setStep(s => s - 1)} disabled={step === 0}>Back</button>
        {step < STEPS.length - 1 ? <button className="btn btn--primary" onClick={() => setStep(s => s + 1)}>Next</button> : (
          <>
            {editing ? <button className="btn" onClick={() => save(true)} disabled={saving || !!desc.error}>Save as new</button> : null}
            <button className="btn btn--primary" onClick={() => save(false)} disabled={saving || !!desc.error}>{editing ? 'Save changes' : 'Save mission'}</button>
          </>
        )}
      </div>
    </dialog>
  );
}
