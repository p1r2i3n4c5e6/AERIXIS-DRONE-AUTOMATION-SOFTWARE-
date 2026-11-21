// Flight controls at the bottom of the menu, on every page (as GUI 1's shared/ui/js/flightctl.js):
// safety switch, AI avoidance, flight mode, RTL, Land, Arm all, Disarm all, Disarm. Same server
// calls: RTL and Land go over the radio to each drone's FC guardian (PX4's own modes, they work
// with the AERIXIS core down); Disarm goes to PX4, which refuses it in flight; the safety switch
// lives in the GCS server, so SAFE blocks mission Start from every window, GUI 1 and 2 included.
import { useEffect, useRef, useState } from 'react';
import { api, usePoll, rescueOf, linksOf, isFresh } from './api.js';
import { useToast } from './ui.jsx';

const MODES = [
  { id: 'OFFBOARD', label: 'Offboard', nav: ['OFFBOARD'], hint: 'AERIXIS core flies: missions, go-to, hover.' },
  { id: 'POSCTL', label: 'Position hold', nav: ['POSCTL'], hint: 'PX4 holds position; RC sticks move it.' },
  { id: 'ALTCTL', label: 'Altitude hold', nav: ['ALTCTL'], hint: 'PX4 holds height; RC sticks fly it.' },
  { id: 'RTL', label: 'Return to launch', nav: ['RTL'], emergency: true, hint: 'Fly home and land (FC guardian).' },
  { id: 'LAND', label: 'Land', nav: ['LAND', 'DESCEND'], emergency: true, hint: 'Land where it is (FC guardian).' },
];
const ACTIONS = {
  RTL: { title: 'Return to launch', text: 'Each ticked drone flies home and lands (PX4 RTL through its FC guardian). The running mission stops.', kind: 'warn' },
  LAND: { title: 'Land now', text: 'Each ticked drone lands where it is (PX4 LAND through its FC guardian). The running mission stops.', kind: 'warn' },
  DISARM: { title: 'Disarm motors', text: 'Only for drones on the ground: PX4 refuses to disarm a flying drone. Use Land first.', kind: 'bad' },
};
const radio = fleet => fleet.filter(d => String(d.endpoint || '').startsWith('mavlink://'));
const systemOf = d => String(d.endpoint).slice('mavlink://'.length);
const navOf = d => linksOf(d).fc?.status?.nav || null;
const aiOn = d => rescueOf(d)?.avoidance?.enabled === true;
const armedOf = d => rescueOf(d)?.vehicle?.armed === true || linksOf(d).fc?.status?.arming === 'armed';
const dropsPackages = id => { try { return new Map(JSON.parse(sessionStorage.getItem('as2gcs.assigned') || '[]')).get(id)?.xml?.match(/<DropAtTarget|<DropPayload|<ReleasePayload/) != null; } catch { return false; } };
const hasTree = id => { try { return new Map(JSON.parse(sessionStorage.getItem('as2gcs.assigned') || '[]')).has(id); } catch { return false; } };
const sleep = ms => new Promise(r => setTimeout(r, ms));

export default function FlightControls({ go }) {
  const fleetPoll = usePoll('/api/fleet', 1000), statePoll = usePoll('/api/state', 1000);
  const fleet = fleetPoll.data?.drones || [], s = statePoll.data;
  const live = useRef({ fleet, s }); live.current = { fleet, s };
  const toast = useToast();
  const [dialog, setDialog] = useState(null);
  const drones = radio(fleet);
  const safe = s?.safety_safe !== false;
  const aiCount = drones.filter(aiOn).length, ai = !drones.length || !aiCount ? 'off' : aiCount === drones.length ? 'on' : 'mixed';
  const navs = [...new Set(drones.map(navOf).filter(Boolean))];
  const none = () => { toast('No aircraft', 'Add aircraft on Connect first.', 'warn'); return true; };

  const toggleSafety = () => {
    const run = async () => {
      try { const r = await api('/api/safety', { safe: !safe }); toast(r.safe ? 'Safety switch SAFE' : 'Safety switch READY', r.safe ? 'Mission Start is blocked.' : 'Mission Start is allowed.', r.safe ? 'ok' : 'warn'); }
      catch (e) { toast('Safety switch not changed', e.message, 'bad'); }
    };
    if (!safe) return run();
    setDialog({ kind: 'confirm', title: 'Switch to READY?', text: 'Mission Start becomes possible from every GCS window. RTL, Land and Disarm work in both positions.', ok: 'Switch to READY', onOk: run });
  };
  const send = action => {
    if (!drones.length && none()) return;
    const a = ACTIONS[action];
    setDialog({ kind: 'pick', title: a.title, text: a.text, ok: a.title, danger: a.kind === 'bad', drones, checked: drones.map(d => d.drone_id),
      onOk: async ids => {
        if (!ids.length) return;
        try { await api('/api/emergency', { drone_ids: ids, action, reason: 'menu button' }); toast(`${a.title}: sent`, `${ids.join(', ')}. The answer shows on each drone and in the log.`, 'warn'); }
        catch (e) { toast(`${a.title} failed`, e.message, 'bad'); }
      } });
  };
  const chooseAi = () => {
    if (!drones.length && none()) return;
    const payload = drones.filter(d => dropsPackages(d.drone_id)).map(d => d.drone_id);
    setDialog({ kind: 'ai', drones, payload, checked: aiCount ? drones.filter(aiOn).map(d => d.drone_id) : payload,
      onOk: async ids => {
        const on = drones.map(d => d.drone_id).filter(id => ids.includes(id)), off = drones.map(d => d.drone_id).filter(id => !ids.includes(id));
        try {
          const results = {};
          if (on.length) Object.assign(results, (await api('/api/avoidance', { enabled: true, drone_ids: on })).results || {});
          if (off.length) Object.assign(results, (await api('/api/avoidance', { enabled: false, drone_ids: off })).results || {});
          const failed = Object.entries(results).filter(([, v]) => v !== 'ok');
          toast(ids.length ? `AI avoidance on: ${ids.join(', ')}` : 'AI avoidance off on every drone',
            failed.length ? 'Not reached: ' + failed.map(([k, v]) => `${k} (${v})`).join(', ') : 'Each drone confirms in its status within a few seconds.', failed.length ? 'bad' : ids.length ? 'warn' : 'ok');
        } catch (e) { toast('AI avoidance not changed', e.message, 'bad'); }
      } });
  };
  const openModes = () => { if (!drones.length && none()) return; setDialog({ kind: 'mode', checked: drones.map(d => d.drone_id) }); };

  // Arm all / Disarm all: the same arming path a mission takes. Watch each drone's own armed flag
  // for up to 20 s; every drone that did not follow is listed with the reason (as GUI 1).
  const armAll = on => {
    if (!fleet.length && none()) return;
    const flying = fleet.filter(d => d.data?.active).map(d => d.label || d.drone_id);
    if (on && flying.length) return toast('Not while a mission runs', `${flying.join(', ')} ${flying.length > 1 ? 'are' : 'is'} flying a mission.`, 'bad');
    setDialog({ kind: 'confirm', title: on ? 'Arm all drones?' : 'Disarm all drones?', danger: on, ok: on ? 'Arm all' : 'Disarm all',
      text: on ? 'Arming test: every drone switches to Offboard and arms its motors, exactly as at the start of a mission. Take the propellers off or keep everyone clear. PX4 disarms by itself after a few seconds without take-off; Disarm all stops them at once.'
        : 'Every drone on the ground disarms its motors. A flying drone refuses (land it first).',
      onOk: async () => {
        const list = fleet;
        let r;
        try { r = await api('/api/arm', { drone_ids: list.map(d => d.drone_id), arm: on }); } catch (e) { return toast(on ? 'Arm all failed' : 'Disarm all failed', e.message, 'bad'); }
        toast(on ? 'Arming' : 'Disarming', `${Object.keys(r.drones || {}).length} drone(s); checking each one.`, on ? 'warn' : 'ok');
        const t0 = Date.now();
        const verdict = () => list.map(d0 => {
          const d = live.current.fleet.find(x => x.drone_id === d0.drone_id) || d0, sid = (r.drones || {})[d.drone_id];
          const entry = sid != null ? (live.current.s?.arm_cmds || {})[String(sid)] : null, cmd = entry && entry.t >= (r.t || 0) - 0.01 ? entry : null;
          return { d, done: armedOf(d) === on, cmd, skipped: (r.skipped || []).includes(d.drone_id) };
        });
        let rows = verdict();
        while (Date.now() - t0 < 20000 && (Date.now() - t0 < 1500 || rows.some(x => !x.done && !x.skipped && (!x.cmd || ['sending', 'accepted'].includes(x.cmd.state))))) { await sleep(500); rows = verdict(); }
        const failed = rows.filter(x => !x.done);
        if (!failed.length) return toast(on ? 'All drones armed' : 'All drones disarmed', rows.map(x => x.d.label || x.d.drone_id).join(', '), 'ok');
        setDialog({ kind: 'report', on, total: rows.length, failed: failed.map(x => ({ d: x.d, why: whyNot(on, x) })) });
      } });
  };

  return (
    <div className="fc" aria-label="Flight controls">
      <p className="nav-group">Flight controls</p>
      <div className="fc-grid">
        <button className={`fc-btn ${ai === 'on' ? 'fc-btn--cool' : ''}`} onClick={chooseAi}
          title={ai === 'on' ? 'AI avoidance on for every drone' : ai === 'mixed' ? `AI avoidance on ${aiCount} of ${drones.length} drones` : 'AI avoidance off: usual straight legs and stop rules'}>
          {ai === 'on' ? 'AI on' : ai === 'mixed' ? `AI ${aiCount}/${drones.length}` : 'AI off'}</button>
        <button className="fc-btn" onClick={openModes} title={drones.length ? `Flight mode (PX4): ${navs.join(', ') || 'unknown'}` : 'Flight mode'}>
          <span className="measured">{!drones.length ? 'Mode' : navs.length === 1 ? navs[0] : navs.length ? `${navs.length} modes` : 'Mode'}</span></button>
        <button className="fc-btn fc-btn--warn" onClick={() => send('RTL')} title="Return to launch">RTL</button>
        <button className="fc-btn fc-btn--warn" onClick={() => send('LAND')} title="Land now">Land</button>
        <button className={`fc-btn fc-btn--wide ${safe ? 'fc-btn--safe' : 'fc-btn--ready'}`} onClick={toggleSafety} aria-pressed={!safe}
          title={safe ? 'SAFE: mission Start is blocked. Click to switch to READY.' : 'READY: mission Start is allowed. Click to switch to SAFE.'}>
          {safe ? 'Safety: SAFE' : 'Safety: READY'}</button>
        <button className="fc-btn" onClick={() => armAll(true)} title="Arm all: test that every drone connects and arms (propellers off, area clear)">Arm all</button>
        <button className="fc-btn" onClick={() => armAll(false)} title="Disarm all drones on the ground">Disarm all</button>
        <button className="fc-btn fc-btn--wide fc-btn--bad" onClick={() => send('DISARM')} title="Disarm motors (ground only)">Disarm</button>
      </div>
      {dialog ? <FcDialog dialog={dialog} drones={drones} state={s} close={() => setDialog(null)} go={go} toast={toast} /> : null}
    </div>
  );
}

/** Plain-language reason a drone did not arm or disarm (GUI 1's list, minus the drone's own log lines). */
function whyNot(on, x) {
  const d = x.d, fc = linksOf(d).fc || {}, now = Date.now() / 1000, out = [];
  if (x.skipped) out.push('Not on the telemetry radio, so the GCS cannot send it the command.');
  else if ((!x.cmd || x.cmd.state === 'no-answer') && !isFresh(d)) out.push('No status from this drone (link down or onboard computer off).');
  else if (!x.cmd || x.cmd.state === 'no-answer' || x.cmd.state === 'sending') out.push('No answer to the command: radio link weak, or the AERIXIS core is not running on the drone.');
  else if (x.cmd.state === 'refused') out.push(on ? `The drone refused to arm (${x.cmd.reason || 'refused'}).` : `The drone refused to disarm (${x.cmd.reason || 'refused'}); it is probably still in the air: land it first.`);
  else if (x.cmd.state === 'accepted') out.push(on ? 'The command was accepted but PX4 did not arm (a pre-arm check failed).' : 'The command was accepted but the drone still reports armed.');
  if (on) {
    if (fc.status && !fc.status.preflight_ok) out.push('PX4 pre-flight checks are failing.');
    for (const name of fc.sensors || []) out.push(`${name} sensor unhealthy.`);
    for (const f of fc.faults || []) out.push(f);
    const v = rescueOf(d)?.vehicle || {};
    if (v.connected === false) out.push('The flight controller is not connected to the onboard computer.');
    if (v.battery != null && v.battery < 0.25) out.push(`Battery low (${Math.round(v.battery * 100)} %).`);
  }
  for (const m of (fc.messages || []).filter(m => now - m.time < 30).slice(-2)) out.push(`PX4 says: “${m.text}”`);
  return out.length ? out : ['No reason reported. Open Diagnosis for the full check.'];
}

function FcDialog({ dialog, drones, state, close: onClose, go, toast }) {
  const ref = useRef(null);
  const [checked, setChecked] = useState(() => new Set(dialog.checked || []));
  useEffect(() => { ref.current?.showModal(); }, []);
  const close = () => { ref.current?.close(); onClose(); };
  const toggle = id => setChecked(c => { const n = new Set(c); n.has(id) ? n.delete(id) : n.add(id); return n; });
  const ok = async () => { const ids = drones.map(d => d.drone_id).filter(id => checked.has(id)); close(); await dialog.onOk?.(ids); };
  const picks = sub => (
    <div className="fc-pick">{drones.map(d => (
      <label key={d.drone_id} className="check"><input type="checkbox" checked={checked.has(d.drone_id)} onChange={() => toggle(d.drone_id)} />
        <span><b>{d.label || d.drone_id}</b> <span className="muted">{sub(d)}</span></span></label>
    ))}</div>
  );
  const requestOf = d => {
    const r = (state?.mode_cmds || {})[systemOf(d)];
    if (!r || Date.now() / 1000 - r.t > 30) return null;
    const words = { sending: 'sending', sent: 'sent to PX4', accepted: 'accepted', refused: 'refused by PX4', 'no-answer': 'no answer' };
    return [`${r.mode} ${words[r.state] || r.state}`, r.state === 'accepted' ? 'ok' : r.state === 'refused' || r.state === 'no-answer' ? 'bad' : 'warn'];
  };
  const chosenNavs = new Set(drones.filter(d => checked.has(d.drone_id)).map(navOf).filter(Boolean));

  let body;
  if (dialog.kind === 'confirm') body = (<>
    <h3>{dialog.title}</h3><p>{dialog.text}</p>
    <div className="row row--end"><button className="btn" onClick={close}>Cancel</button>
      <button className={`btn ${dialog.danger ? 'btn--danger' : 'btn--primary'}`} onClick={ok} autoFocus>{dialog.ok}</button></div>
  </>);
  else if (dialog.kind === 'pick') body = (<>
    <h3>{dialog.title}</h3><p>{dialog.text}</p>{picks(d => `system ${systemOf(d)}`)}
    <div className="row row--end"><button className="btn" onClick={close}>Cancel</button>
      <button className={`btn ${dialog.danger ? 'btn--danger' : 'btn--primary'}`} onClick={ok} disabled={!checked.size}>{dialog.ok}</button></div>
  </>);
  else if (dialog.kind === 'ai') body = (<>
    <h3>AI avoidance: choose the drones</h3>
    <p>A ticked drone flies its legs with the learned avoidance brain and the ORCA shield: near another drone it bends its path and rejoins its line. Default: only the drones that drop packages in this mission. The separation stop, holds and return heights stay active. It takes effect from each drone’s next leg.</p>
    <div className="row row--tight">
      <button className="btn btn--sm" onClick={() => setChecked(new Set(dialog.payload))}>Package drones only</button>
      <button className="btn btn--sm" onClick={() => setChecked(new Set(drones.map(d => d.drone_id)))}>All</button>
      <button className="btn btn--sm" onClick={() => setChecked(new Set())}>None</button>
    </div>
    {picks(d => `${dialog.payload.includes(d.drone_id) ? 'drops packages' : hasTree(d.drone_id) ? 'search or other' : 'no tree'}, now ${aiOn(d) ? 'AI on' : 'off'}`)}
    <div className="row row--end"><button className="btn" onClick={close}>Cancel</button><button className="btn btn--primary" onClick={ok}>Apply</button></div>
  </>);
  else if (dialog.kind === 'mode') body = (<>
    <h3>Flight mode</h3><p>Tick the aircraft, then pick a mode. The marked mode is what PX4 reports now.</p>
    <div className="fc-pick">{drones.map(d => { const req = requestOf(d), nav = navOf(d); return (
      <label key={d.drone_id} className="check fc-mode-row"><input type="checkbox" checked={checked.has(d.drone_id)} onChange={() => toggle(d.drone_id)} />
        <span><b>{d.label || d.drone_id}</b> <span className="muted">system {systemOf(d)}</span></span>
        <span className="chip">{nav || 'no FC data'}</span>{req ? <span className={`chip chip--${req[1]}`}>{req[0]}</span> : null}</label>); })}</div>
    <div className="fc-modes">{MODES.map(m => (
      <button key={m.id} className={`choice ${m.nav.some(n => chosenNavs.has(n)) ? 'is-on' : ''}`} title={m.hint} onClick={async () => {
        const ids = drones.map(d => d.drone_id).filter(id => checked.has(id));
        if (!ids.length) return toast('No aircraft ticked', 'Tick at least one aircraft.', 'warn');
        try {
          if (m.emergency) await api('/api/emergency', { drone_ids: ids, action: m.id, reason: 'flight mode panel' });
          else await api('/api/mode', { drone_ids: ids, mode: m.id });
          toast(`${m.label}: sent`, `${ids.join(', ')}. PX4's answer shows here and in the log.`, m.emergency ? 'warn' : 'ok');
        } catch (e) { toast(`${m.label} not sent`, e.message, 'bad'); }
      }}><b>{m.label}</b><span>{m.hint}</span></button>))}</div>
    <div className="row row--end"><button className="btn" onClick={close}>Close</button></div>
  </>);
  else if (dialog.kind === 'report') body = (<>
    <h3>{dialog.failed.length} of {dialog.total} drone{dialog.total > 1 ? 's' : ''} did not {dialog.on ? 'arm' : 'disarm'}</h3>
    {dialog.failed.map(x => (
      <div key={x.d.drone_id} className="fc-report"><b>{x.d.label || x.d.drone_id}</b> <span className="measured muted">{x.d.drone_id}</span>
        <ul className="plain-list">{x.why.map(t => <li key={t}>{t}</li>)}</ul></div>
    ))}
    <div className="row row--end"><a className="btn" href="/#diagnosis" onClick={close}>Open Diagnosis (GUI 1)</a><button className="btn btn--primary" onClick={close}>OK</button></div>
  </>);

  return <dialog ref={ref} className={`dialog ${dialog.kind === 'mode' || dialog.kind === 'ai' ? 'dialog--mid' : ''}`} onCancel={e => { e.preventDefault(); close(); }}>{body}</dialog>;
}
