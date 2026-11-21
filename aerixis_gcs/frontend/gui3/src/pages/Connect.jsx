// Connect: the ground station's own link, the simulator, and the aircraft list. The same calls
// GUI 1's Connect page makes; the field radio (serial port, pairing tokens) is still set up there.
import { useEffect, useRef, useState } from 'react';
import { api, usePoll, isFresh } from '../api.js';
import { Chip, Skeleton, ServerDown, useToast, useConfirm } from '../ui.jsx';
import Icon from '../Icon.jsx';

// The simulated radio is UDP 14555 (launch/sim.sh). 14550 is PX4's own port (QGC): a link there shows
// PX4's heartbeat and looks fine, but no drone software answers. Same saved values as GUI 1.
const readPref = (key, fallback) => { try { const v = localStorage.getItem('as2gcs.' + key); return v === null ? fallback : JSON.parse(v); } catch { return fallback; } };
const SIM_LINK = () => ({ type: 'udp', host: '127.0.0.1', port: 14555, listen_port: +readPref('listenPort', 14551) || 14551 });

const SIM_WORDS = { idle: 'Stopped', starting: 'Starting', running: 'Running', stopping: 'Stopping', failed: 'Failed', adding: 'Adding a drone', unavailable: 'Not installed' };

export default function Connect({ go }) {
  const state = usePoll('/api/state', 1500);
  const simPoll = usePoll('/api/sim/status', 2000);
  const fleet = usePoll('/api/fleet', 2000);
  const toast = useToast();
  const [confirm, dialog] = useConfirm();
  const [busy, setBusy] = useState('');
  const [engine, setEngine] = useState(() => { try { return localStorage.getItem('gui3.engine') || 'sih'; } catch { return 'sih'; } });
  const [drones, setDrones] = useState(1);
  const [lat, setLat] = useState('');
  const [lon, setLon] = useState('');

  const s = state.data, sim = simPoll.data, list = fleet.data?.drones || [];

  // As GUI 1: once the simulation is ready, add its drones to the simulation list and open the
  // link on 14555, without any typing. Never while another window has the GCS in Field mode.
  const auto = useRef({ pairedAt: 0, linkedAt: 0 });
  useEffect(() => {
    const st = sim, c = st?.components || {};
    if (!s || !st || s.link_mode !== 'sim' || st.state !== 'running' || !c['sitl-onboard']) return;
    const ids = new Set(list.map(d => d.drone_id)), want = +(st.settings?.drones || 0);
    const wanted = new Set([...Array(want).keys()].map(i => 'drone' + i));
    const missing = !want || [...wanted].some(id => !ids.has(id)) || [...ids].some(id => !wanted.has(id));
    const now = Date.now(), a = auto.current;
    if (missing && now - a.pairedAt > 10000) {
      a.pairedAt = now;
      api('/api/sim/pair', {}).then(() => { if (!(s.pipeline?.link1_mavlink?.status === 'connected')) return api('/api/connect', SIM_LINK()); }).catch(() => {});
    } else if (!missing && now - a.linkedAt > 8000) {
      const wrong = s.connection?.type !== 'udp' || !/:14555$/.test(String(s.connection?.target || ''));
      const up = s.pipeline?.link1_mavlink?.status === 'connected' && s.heartbeat_age < 7;
      if (wrong || !up) { a.linkedAt = now; api('/api/connect', SIM_LINK()).catch(() => {}); }
    }
  }, [s, sim, fleet.data]);   // eslint-disable-line

  if (state.loading && simPoll.loading) return <div className="page"><Skeleton rows={6} /></div>;
  if (!s && state.error) return <div className="page"><ServerDown error={state.error} /></div>;

  const linkUp = s?.pipeline?.link1_mavlink?.status === 'connected' && s?.heartbeat_age < 7;
  const simState = sim?.state || 'idle', comps = sim?.components || {};
  const wrongPort = s?.link_mode === 'sim' && (s?.connection?.type !== 'udp' || !/:14555$/.test(String(s?.connection?.target || '')));
  const simBusy = ['starting', 'stopping', 'adding'].includes(simState);
  const engines = sim?.engines || {};
  const pickEngine = e => { setEngine(e); try { localStorage.setItem('gui3.engine', e); } catch { /* private window */ } };

  const run = async (key, fn) => { setBusy(key); try { await fn(); } catch (e) { toast('Not done', e.message, 'bad'); } finally { setBusy(''); } };

  const openLink = () => run('link', async () => {
    if (s?.link_mode !== 'sim') { toast('Field radio', 'Choose the serial port and baud rate on GUI 1 Connect.', 'warn'); return; }
    const body = SIM_LINK();
    await api('/api/connect', body); toast('Link opened', `UDP ${body.host}:${body.port}, listening on ${body.listen_port}.`, 'ok');
  });
  const closeLink = () => run('link', async () => { await api('/api/disconnect', {}); toast('Link closed'); });

  const startSim = () => run('sim', async () => {
    let la = parseFloat(lat), lo = parseFloat(lon);
    if (!Number.isFinite(la) || !Number.isFinite(lo)) { la = sim?.settings?.home?.[0] ?? 47.397742; lo = sim?.settings?.home?.[1] ?? 8.545594; }
    if (comps.px4 && !(await confirm('Restart the simulation?', `The running simulation stops and starts again with ${drones} drone(s) at ${la.toFixed(5)}, ${lo.toFixed(5)}.`, 'Restart'))) return;
    if (s?.link_mode !== 'sim') await api('/api/fleet/use', { mode: 'sim' });
    await api('/api/sim/start', { drones, home: [la, lo, 0], show3d: false, cameras: false, engine });
    toast('Starting the simulation', engine === 'sih' ? 'Light simulator, about 30 to 60 seconds.' : 'Gazebo, about 1 to 3 minutes.', 'ok');
  });
  const stopSim = () => run('sim', async () => {
    if (!(await confirm('Stop the simulation?', 'PX4, the simulator, the simulated onboard software and the camera window close.', 'Stop', true))) return;
    await api('/api/sim/stop', {}); toast('Stopping the simulation');
  });
  const pairSim = () => run('pair', async () => {
    const r = await api('/api/sim/pair', {});
    toast('Simulated drones added', `${(r.added || []).join(', ') || 'Already in the list'}, simulation list only.`, 'ok');
    if (!linkUp || wrongPort) await api('/api/connect', SIM_LINK());
  });

  const links = [
    ['GCS server', 'Running', 'ok'],
    ['Radio or UDP link', linkUp ? 'Connected' : (s?.pipeline?.link1_mavlink?.status || 'Closed'), linkUp ? 'ok' : 'bad'],
    ['AERIXIS gateway', s?.as2_link?.connected ? 'Connected' : (s?.as2_link?.detail || 'Offline'),
      s?.as2_link?.connected ? 'ok' : /waiting/i.test(s?.as2_link?.detail || '') ? 'warn' : 'bad'],
    ['PX4 flight controller', s?.px4_link?.connected ? 'Connected' : (s?.px4_link?.detail || 'Offline'), s?.px4_link?.connected ? 'ok' : 'bad'],
  ];

  return (
    <div className="page">
      <header className="page-head">
        <h1>Connect</h1>
        <p className="muted">Open the link to the drones, or start simulated drones on this computer.</p>
      </header>

      <div className="grid-2">
        <section className="panel" aria-labelledby="h-link">
          <div className="panel-head"><h2 id="h-link">Ground station link</h2><Chip kind={s?.link_mode === 'sim' ? 'cool' : ''}>{s?.link_mode === 'sim' ? 'Simulation' : 'Field'}</Chip></div>
          <table className="table">
            <tbody>
              {links.map(([k, v, kind]) => (
                <tr key={k}><th scope="row">{k}</th><td><Chip kind={kind}>{v}</Chip></td></tr>
              ))}
              <tr><th scope="row">Last heartbeat</th><td className="measured">{s?.heartbeat_age >= 999 ? 'never' : `${(s?.heartbeat_age ?? 0).toFixed(1)} s ago`}</td></tr>
              <tr><th scope="row">Received</th><td className="measured">{s?.traffic ? `${s.traffic.rx_kb} kB, ${s.traffic.rx_rate} kB/s` : '–'}</td></tr>
            </tbody>
          </table>
          <div className="row">
            {linkUp
              ? <button className="btn" onClick={closeLink} disabled={busy === 'link'}>Close link</button>
              : <button className="btn btn--primary" onClick={openLink} disabled={busy === 'link'}>{busy === 'link' ? 'Opening' : 'Open link'}</button>}
            <a className="btn btn--ghost" href="/#connect"><Icon name="external" size={16} />Field radio in GUI 1</a>
          </div>
        </section>

        <section className="panel" aria-labelledby="h-sim">
          <div className="panel-head">
            <h2 id="h-sim">Simulator</h2>
            <Chip kind={simState === 'running' ? 'ok' : simState === 'failed' ? 'bad' : simBusy ? 'warn' : ''}>{SIM_WORDS[simState] || simState}</Chip>
          </div>
          {s?.link_mode === 'real' && comps.px4 ? <p className="hint is-bad">The GCS is in Field mode (another window chose the field radio), so this page does not touch the link. Start or restart the simulation here to use Simulation again.</p> : null}
          {simPoll.error && !sim ? <ServerDown error={simPoll.error} /> : (
            <>
              <fieldset className="field">
                <legend>Engine</legend>
                <div className="segmented" role="radiogroup" aria-label="Simulator engine">
                  {[['sih', 'Light (PX4 SIH)'], ['gazebo', 'Gazebo 3D']].map(([id, t]) => (
                    <button key={id} role="radio" aria-checked={engine === id} className={engine === id ? 'is-on' : ''}
                      disabled={engines[id] === false} onClick={() => pickEngine(id)} title={engines[id] === false ? 'Not installed' : ''}>{t}</button>
                  ))}
                </div>
              </fieldset>
              <div className="fields">
                <label className="field"><span>Drones</span>
                  <input type="number" min="1" max="4" value={drones} onChange={e => setDrones(Math.max(1, Math.min(4, +e.target.value || 1)))} /></label>
                <label className="field"><span>Latitude</span>
                  <input inputMode="decimal" placeholder={String(sim?.settings?.home?.[0] ?? 'arena default')} value={lat} onChange={e => setLat(e.target.value)} /></label>
                <label className="field"><span>Longitude</span>
                  <input inputMode="decimal" placeholder={String(sim?.settings?.home?.[1] ?? 'arena default')} value={lon} onChange={e => setLon(e.target.value)} /></label>
              </div>
              <p className="hint">Leave latitude and longitude empty to use the last arena position.</p>
              <div className="row">
                <button className="btn btn--primary" onClick={startSim} disabled={simBusy || busy === 'sim'}>{comps.px4 ? 'Restart' : 'Start simulation'}</button>
                <button className="btn" onClick={stopSim} disabled={simBusy || busy === 'sim' || !(comps.px4 || simState === 'failed')}>Stop</button>
                <button className="btn" onClick={pairSim} disabled={busy === 'pair' || simState !== 'running' || !comps['sitl-onboard']}>Add drones to the list</button>
              </div>
              {sim?.message ? <p className="hint measured">{sim.message}</p> : null}
            </>
          )}
        </section>
      </div>

      <section className="panel" aria-labelledby="h-fleet">
        <div className="panel-head"><h2 id="h-fleet">Aircraft list</h2><span className="muted">{s?.link_mode === 'sim' ? 'Simulation list' : 'Field list'}</span></div>
        {fleet.loading ? <Skeleton rows={2} /> : !list.length ? (
          <div className="state"><b>No aircraft yet.</b><span>Start the simulation, then add its drones to the list.</span></div>
        ) : (
          <table className="table">
            <thead><tr><th scope="col">Drone</th><th scope="col">Endpoint</th><th scope="col">Onboard link</th><th scope="col" className="num">Last report</th></tr></thead>
            <tbody>
              {list.map(d => (
                <tr key={d.drone_id}>
                  <td><b>{d.label}</b><span className="measured sub">{d.drone_id}</span></td>
                  <td className="measured">{d.endpoint}</td>
                  <td><Chip kind={isFresh(d) ? 'ok' : 'bad'}>{isFresh(d) ? 'Connected' : (d.connection || 'Offline').toLowerCase()}</Chip>
                    {d.error ? <span className="hint">{d.error}</span> : null}</td>
                  <td className="num measured">{d.age_s == null ? 'never' : `${d.age_s.toFixed(1)} s ago`}</td>
                </tr>
              ))}
            </tbody>
          </table>
        )}
        <div className="row"><button className="btn" onClick={() => go('operations')}>Go to Operations</button></div>
      </section>
      {dialog}
    </div>
  );
}
