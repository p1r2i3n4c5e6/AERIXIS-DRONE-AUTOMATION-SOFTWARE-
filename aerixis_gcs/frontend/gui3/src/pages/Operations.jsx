// Operations: the arena in 3D (the screen's one object), the fleet as a table beside it, and the
// selected aircraft's readings under the table. Read-only: commands stay on GUI 1 until they move here.
import { lazy, Suspense, useMemo, useRef, useState } from 'react';
import { usePoll, rescueOf, linksOf, isFresh, toEnu, STEP_WORDS } from '../api.js';
import { Chip, Skeleton, ServerDown } from '../ui.jsx';
import Icon from '../Icon.jsx';

const Arena = lazy(() => import('../three/Arena.jsx'));

function droneState(d) {
  const data = d.data || {}, v = rescueOf(d)?.vehicle || {};
  if (!isFresh(d)) return [d.connection === 'CONNECTED' ? 'Stale' : (d.connection || 'Offline').toLowerCase().replace(/^./, c => c.toUpperCase()), 'bad'];
  if (data.active) return ['Flying mission', 'warn'];
  if (v.armed) return ['Armed', 'warn'];
  return ['On the ground', 'ok'];
}

const pct = v => (v == null ? null : Math.round(v * 100));

export default function Operations({ go }) {
  const fleet = usePoll('/api/fleet', 1000);
  const state = usePoll('/api/state', 1500);
  const arenaPoll = usePoll('/api/sim/arena', 10000);
  const [selected, setSelected] = useState(null);
  const [focus, setFocus] = useState(null);
  const trails = useRef({});

  const s = state.data, list = fleet.data?.drones || [];
  const arena = s?.link_mode === 'sim' ? arenaPoll.data?.arena : null;
  // In simulation the arena's own centre is the origin; wait for it rather than draw from the GCS default.
  const origin = arena ? { lat: arena.home.latitude_deg, lon: arena.home.longitude_deg }
    : s && (s.link_mode !== 'sim' || arenaPoll.error || (!arenaPoll.loading && !arenaPoll.data?.arena)) ? { lat: s.home_latitude, lon: s.home_longitude } : null;

  const view = useMemo(() => {
    if (!origin) return { drones: [], geotags: [], people: [], trailPts: {} };
    const drones = [], geotags = [];
    list.forEach(d => {
      const r = rescueOf(d) || {}, v = r.vehicle || {};
      (r.geotags || []).forEach(t => geotags.push({ enu: toEnu(origin, t.latitude, t.longitude), drone: d.label, label: t.label }));
      if (!r.gps) return;
      const enu = toEnu(origin, r.gps.latitude, r.gps.longitude), alt = v.position?.[2] ?? null;
      drones.push({ id: d.drone_id, label: d.label, enu, alt, yawDeg: (v.yaw || 0) * 180 / Math.PI, armed: !!v.armed, stale: !isFresh(d) });
      const tr = (trails.current[d.drone_id] ||= []), last = tr[tr.length - 1];
      const prev = last ? toEnu(origin, last.lat, last.lon) : null;
      const step = prev ? Math.hypot(prev[0] - enu[0], prev[1] - enu[1], (last.alt || 0) - (alt || 0)) : Infinity;
      if (prev && step > 40) tr.length = 0;      // a jump (simulator restart, new home): start a new trail
      if (step > 0.8) { tr.push({ lat: r.gps.latitude, lon: r.gps.longitude, alt: alt || 0 }); if (tr.length > 600) tr.shift(); }
    });
    const people = (arena?.humans || []).map(p => {
      const enu = toEnu(origin, p.latitude, p.longitude);
      return { name: p.name, enu, found: geotags.some(g => Math.hypot(g.enu[0] - enu[0], g.enu[1] - enu[1]) < 6) };
    });
    const trailPts = Object.fromEntries(Object.entries(trails.current).map(([id, tr]) => [id, tr.map(p => ({ enu: toEnu(origin, p.lat, p.lon), alt: p.alt }))]));
    return { drones, geotags, people, trailPts };
  }, [fleet.data, arenaPoll.data, arenaPoll.loading, s?.home_latitude, s?.home_longitude, s?.link_mode]);   // eslint-disable-line

  const sel = list.find(d => d.drone_id === selected) || null;
  const select = id => {
    setSelected(id);
    const d = view.drones.find(x => x.id === id);
    if (d) setFocus({ point: [d.enu[0], Math.max(0, d.alt || 0), -d.enu[1]], at: Date.now() });
  };
  const resetView = () => setFocus({ point: [0, 0, 0], at: Date.now() });
  const followFleet = () => {
    if (!view.drones.length) return resetView();
    const c = view.drones.reduce((a, d) => [a[0] + d.enu[0], a[1] + d.enu[1]], [0, 0]).map(v => v / view.drones.length);
    setFocus({ point: [c[0], 0, -c[1]], at: Date.now() });
  };

  if (fleet.loading && state.loading) return <div className="page"><Skeleton rows={6} /></div>;
  if (!s && state.error) return <div className="page"><ServerDown error={state.error} /></div>;

  const linkUp = s?.pipeline?.link1_mavlink?.status === 'connected' && s?.heartbeat_age < 7;
  const found = view.people.filter(p => p.found).length;

  return (
    <div className="ops">
      <section className="ops-stage" aria-label="Arena">
        <div className="ops-toolbar">
          <h1>Operations</h1>
          <Chip kind={linkUp ? 'cool' : 'bad'}>{linkUp ? 'Link up' : 'No link'}</Chip>
          <Chip kind={s?.link_mode === 'sim' ? 'cool' : ''}>{s?.link_mode === 'sim' ? 'Simulation' : 'Field'}</Chip>
          {view.people.length ? <Chip kind={found ? 'amber' : ''}>{found} of {view.people.length} people found</Chip> : null}
          <span className="spacer" />
          <button className="btn btn--sm" onClick={followFleet}><Icon name="focus" size={16} />Follow fleet</button>
          <button className="btn btn--sm" onClick={() => { trails.current = {}; resetView(); }}><Icon name="refresh" size={16} />Clear trails</button>
        </div>
        <div className="ops-canvas">
          <Suspense fallback={<div className="ops-canvas-wait"><Skeleton rows={2} /></div>}>
            <Arena size={arena?.size_m || 300} people={view.people} drones={view.drones} geotags={view.geotags}
              trails={view.trailPts} selected={selected} onSelect={select} focus={focus} />
          </Suspense>
          {!view.drones.length ? (
            <div className="ops-empty">
              <b>No aircraft position yet.</b>
              <span>{list.length ? 'The drones in the list have not reported a GPS fix.' : 'No drone is in the aircraft list.'} Start the simulator or open the radio link on Connect.</span>
              <button className="btn btn--primary" onClick={() => go('connect')}>Open Connect</button>
            </div>
          ) : null}
          <p className="ops-legend">Drag to turn, scroll to zoom, click a drone to follow it. Amber marks a person, blue a drone.</p>
        </div>
      </section>

      <aside className="ops-side" aria-label="Fleet">
        <div className="panel">
          <div className="panel-head"><h2>Fleet</h2><span className="muted">{list.length} aircraft</span></div>
          {fleet.error && !fleet.data ? <ServerDown error={fleet.error} /> : !list.length ? (
            <div className="state">
              <b>No aircraft in the list.</b>
              <span>Simulated drones are added from Connect; field drones with their pairing token in GUI 1.</span>
              <button className="btn" onClick={() => go('connect')}>Open Connect</button>
            </div>
          ) : (
            <table className="table">
              <thead><tr><th scope="col">Drone</th><th scope="col">State</th><th scope="col" className="num">Battery</th><th scope="col" className="num">Altitude</th></tr></thead>
              <tbody>
                {list.map(d => {
                  const v = rescueOf(d)?.vehicle || {}, [txt, kind] = droneState(d), b = pct(v.battery);
                  return (
                    <tr key={d.drone_id} className={d.drone_id === selected ? 'is-selected' : ''} onClick={() => select(d.drone_id)}
                      tabIndex={0} onKeyDown={e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); select(d.drone_id); } }} aria-selected={d.drone_id === selected}>
                      <td><b>{d.label}</b><span className="measured sub">{d.drone_id}</span></td>
                      <td><Chip kind={kind}>{txt}</Chip></td>
                      <td className={`num measured ${b != null && b < 25 ? 'is-bad' : ''}`}>{b == null ? '–' : `${b}%`}</td>
                      <td className="num measured">{v.position ? `${v.position[2].toFixed(1)} m` : '–'}</td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          )}
        </div>
        <Readings drone={sel} onClear={() => setSelected(null)} />
      </aside>
    </div>
  );
}

function Readings({ drone, onClear }) {
  if (!drone) {
    return (
      <div className="panel">
        <div className="state"><b>No drone selected.</b><span>Pick one in the table or in the arena to see its readings.</span></div>
      </div>
    );
  }
  const r = rescueOf(drone) || {}, v = r.vehicle || {}, data = drone.data || {}, fc = linksOf(drone).fc || {}, vis = linksOf(drone).vision || {};
  const op = r.active_operation;
  const g = fc.gps || {};
  const rows = [
    ['Now', op ? (STEP_WORDS[op] || op) : data.active ? 'Between operations' : 'Not flying', false],
    ['Speed', v.speed != null ? `${v.speed.toFixed(1)} m/s` : '–', true],
    ['Battery', v.battery != null ? `${Math.round(v.battery * 100)}%` : '–', true],
    ['Satellites', g.sats ?? '–', true],
    ['Gimbal pitch', vis.gimbal_pitch != null ? `${Math.round(vis.gimbal_pitch) || 0}°` : '–', true],
    ['People geotagged', (r.geotags || []).length, true],
    ['Position', r.gps ? `${r.gps.latitude.toFixed(6)}, ${r.gps.longitude.toFixed(6)}` : 'no fix', true],
  ];
  return (
    <div className="panel">
      <div className="panel-head">
        <h2>{drone.label}</h2>
        <button className="btn btn--sm btn--ghost" onClick={onClear} aria-label="Close readings"><Icon name="close" size={16} /></button>
      </div>
      <div className="reading-block">
        <span className="label">Altitude above take-off</span>
        <span className="reading">{v.position ? v.position[2].toFixed(1) : '–'}<small>m</small></span>
      </div>
      <dl className="readings">
        {rows.map(([k, val, measured]) => (
          <div key={k}><dt>{k}</dt><dd className={measured ? 'measured' : ''}>{val}</dd></div>
        ))}
      </dl>
    </div>
  );
}
