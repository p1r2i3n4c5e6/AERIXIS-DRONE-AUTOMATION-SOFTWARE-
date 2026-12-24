// Operations map on MapLibre GL (2026-12-05, user request): a 2D / 3D switchable map (3D = tilted view over
// real terrain), one world when zoomed out (no repeated copies), satellite imagery (Esri World Imagery, or
// Google satellite through Google's official Map Tiles API when the operator enters a Google API key), plus
// the plan, drones (smooth moves), trails, geotags and the simulation arena. Same functions as the Leaflet
// helper (mapview.js) that the Operations page calls. Tiles need internet; the library itself is local
// (/vendor/maplibre-gl.js), so the GCS starts offline too.
import { icon, prefs, toast } from './core.js';
import { features } from './features.js';
import { createDrones3d } from './drones3d.js';
import { arenaLatLon, nearestTruth } from './simarena.js';
import { enuToLatLon, laneColor, gcsPosition, startGeolocation, DRONE_COLORS, lastView } from './mapview.js';

const ESRI = 'https://server.arcgisonline.com/ArcGIS/rest/services/';
const EMPTY = { type: 'FeatureCollection', features: [] };
const BASES = { satellite: 'Satellite', hybrid: 'Hybrid', street: 'Street', google: 'Google satellite' };
const ll = latlon => [latlon[1], latlon[0]];

function style() {
  // maxzoom 17: Esri has no imagery beyond it in many rural areas ("Map data not yet available" tiles);
  // closer views stretch the level-17 tiles instead of showing placeholders.
  const raster = (tiles, extra = {}) => ({ type: 'raster', tiles: [tiles], tileSize: 256, maxzoom: 17, ...extra });
  return {
    version: 8,
    sources: {
      imagery: raster(ESRI + 'World_Imagery/MapServer/tile/{z}/{y}/{x}', { attribution: 'Imagery © Esri, Maxar, Earthstar Geographics' }),
      roads: raster(ESRI + 'Reference/World_Transportation/MapServer/tile/{z}/{y}/{x}'),
      places: raster(ESRI + 'Reference/World_Boundaries_and_Places/MapServer/tile/{z}/{y}/{x}'),
      street: raster('https://tile.openstreetmap.org/{z}/{x}/{y}.png', { attribution: '© OpenStreetMap contributors', maxzoom: 19 }),
      // Terrain for the 3D view: AWS open elevation tiles (Terrarium encoding), no key needed.
      dem: { type: 'raster-dem', tiles: ['https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png'], tileSize: 256, maxzoom: 14,
        encoding: 'terrarium', attribution: 'Terrain: Mapzen / AWS Open Data' },
      area: { type: 'geojson', data: EMPTY }, lanes: { type: 'geojson', data: EMPTY }, arena: { type: 'geojson', data: EMPTY },
      trails: { type: 'geojson', data: EMPTY }, geotags: { type: 'geojson', data: EMPTY }, me: { type: 'geojson', data: EMPTY },
    },
    layers: [
      { id: 'bg', type: 'background', paint: { 'background-color': '#0b1220' } },
      { id: 'street', type: 'raster', source: 'street', layout: { visibility: 'none' } },
      { id: 'imagery', type: 'raster', source: 'imagery' },
      { id: 'roads', type: 'raster', source: 'roads', layout: { visibility: 'none' } },
      { id: 'places', type: 'raster', source: 'places', layout: { visibility: 'none' } },
      { id: 'area-fill', type: 'fill', source: 'area', filter: ['==', ['get', 'kind'], 'area'], paint: { 'fill-color': '#38bdf8', 'fill-opacity': .07 } },
      { id: 'area-line', type: 'line', source: 'area', paint: { 'line-color': ['case', ['==', ['get', 'kind'], 'area'], '#38bdf8', '#ef4444'], 'line-width': 2, 'line-dasharray': [2, 1.5] } },
      { id: 'arena-line', type: 'line', source: 'arena', filter: ['==', ['geometry-type'], 'Polygon'], paint: { 'line-color': '#f0a12c', 'line-width': 2, 'line-dasharray': [3, 2] } },
      { id: 'arena-people', type: 'circle', source: 'arena', filter: ['==', ['geometry-type'], 'Point'],
        paint: { 'circle-radius': 4, 'circle-color': '#f0a12c', 'circle-stroke-color': '#fff', 'circle-stroke-width': 1 } },
      { id: 'lanes', type: 'line', source: 'lanes', paint: { 'line-color': ['get', 'color'], 'line-width': 2.5, 'line-opacity': .9 } },
      { id: 'trails', type: 'line', source: 'trails', layout: { 'line-cap': 'round', 'line-join': 'round' },
        paint: { 'line-color': ['get', 'color'], 'line-width': 2.5, 'line-opacity': .9 } },
      // Waiting people: red dots. People who got a package: a box marker (HTML, showGeotags), plus a faint ring.
      { id: 'geotags', type: 'circle', source: 'geotags',
        paint: { 'circle-radius': ['case', ['get', 'delivered'], 11, 7], 'circle-color': ['case', ['get', 'delivered'], 'rgba(245,158,11,.18)', '#ef4444'],
          'circle-stroke-color': ['case', ['get', 'delivered'], '#f59e0b', '#fff'], 'circle-stroke-width': 2 } },
      { id: 'me', type: 'circle', source: 'me', paint: { 'circle-radius': 6, 'circle-color': '#4f8df7', 'circle-stroke-color': '#fff', 'circle-stroke-width': 2 } },
    ],
  };
}

/** Google satellite through the official Map Tiles API (needs the operator's API key with that API enabled). */
async function googleSession(key) {
  const r = await fetch(`https://tile.googleapis.com/v1/createSession?key=${encodeURIComponent(key)}`, {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ mapType: 'satellite', language: 'en-US', region: 'IN' }) });
  if (!r.ok) throw new Error(`Google Map Tiles API: ${r.status} ${(await r.text()).slice(0, 160)}`);
  return (await r.json()).session;
}

export function createGlMap(element, { center } = {}) {
  if (!window.maplibregl) { element.textContent = 'Map library unavailable (vendor/maplibre-gl.js)'; return null; }
  const last = lastView();       // the last view (2026-12-13) before all of India
  const start = center || (gcsPosition.fix ? [gcsPosition.fix.lat, gcsPosition.fix.lon] : last ? last.c : [22.35, 78.67]);
  const map = new maplibregl.Map({ container: element, style: style(), center: ll(start), zoom: gcsPosition.fix ? 15 : last ? last.z : 4,
    renderWorldCopies: false, minZoom: 1.5, maxZoom: 21, maxPitch: 75, attributionControl: { compact: true }, dragRotate: true });
  window.__aerixisOpsMap = map;   // debugging handle (read-only use from the console)
  // Redraw when the container changes size (pane resized, panels opened), not only on window resize.
  // Debounced (2026-12-06): during the full-window animation the box changes every frame, and a resize per frame
  // (WebGL buffer re-allocation + full redraw) made the switch lag. One resize once the box has settled.
  let resizeTimer = null;
  if (window.ResizeObserver) new ResizeObserver(() => { clearTimeout(resizeTimer); resizeTimer = setTimeout(() => map.resize(), 90); }).observe(element);
  map.addControl(new maplibregl.ScaleControl({ unit: 'metric' }), 'bottom-left');
  let loaded = false;
  const pending = [];
  const whenLoaded = fn => (loaded ? fn() : pending.push(fn));
  map.on('load', () => { loaded = true; pending.splice(0).forEach(fn => fn()); setBase(prefs.get('glBase', 'satellite')); set3d(prefs.get('gl3d', false)); });
  const setData = (id, data) => whenLoaded(() => map.getSource(id)?.setData(data));

  let userMoved = false, view3d = false, base = 'satellite', tagKey = '', arenaKey = '';
  map.on('dragstart', e => { if (e.originalEvent) userMoved = true; });
  map.on('wheel', () => { userMoved = true; });

  // ---- base maps and 2D / 3D ----
  async function setBase(kind) {
    if (!loaded) return whenLoaded(() => setBase(kind));
    if (kind === 'google' && !map.getSource('google')) {
      let key = prefs.get('googleMapsKey', '');
      if (!key) key = (window.prompt('Google satellite uses Google\'s Map Tiles API.\nEnter your Google Maps Platform API key (Map Tiles API enabled). It stays in this browser only.') || '').trim();
      if (!key) { kind = 'satellite'; }
      else {
        try {
          const session = await googleSession(key);
          prefs.set('googleMapsKey', key);
          map.addSource('google', { type: 'raster', tileSize: 256, maxzoom: 21, attribution: 'Map data ©Google',
            tiles: [`https://tile.googleapis.com/v1/2dtiles/{z}/{x}/{y}?session=${session}&key=${encodeURIComponent(key)}`] });
          map.addLayer({ id: 'google', type: 'raster', source: 'google' }, 'roads');
        } catch (e) { toast('Google satellite unavailable', `${e.message}. Showing Esri satellite instead.`, 'warn', 9000); prefs.set('googleMapsKey', ''); kind = 'satellite'; }
      }
    }
    base = kind; prefs.set('glBase', kind);
    const show = (id, on) => map.getLayer(id) && map.setLayoutProperty(id, 'visibility', on ? 'visible' : 'none');
    show('street', kind === 'street');
    show('imagery', kind === 'satellite' || kind === 'hybrid');
    show('google', kind === 'google');
    show('roads', kind === 'hybrid' || kind === 'google');
    show('places', kind === 'hybrid' || kind === 'google');
    baseCtl?.sync();
  }
  function set3d(on) {
    if (!loaded) return whenLoaded(() => set3d(on));
    view3d = !!on; prefs.set('gl3d', view3d);
    // True-scale terrain; at most zoom 16.5 so the camera stays well above high ground (an area ~450 m above
    // sea level put the ground above a close camera and the view went black, 2026-12-05).
    // Instant camera moves: an animated move with terrain freezes the camera's ground height for the
    // animation, and an overlapping fit left it frozen at 0 m (camera under 780 m terrain = black view).
    if (view3d) { map.setTerrain({ source: 'dem', exaggeration: 1.0 }); map.jumpTo({ pitch: 60, zoom: Math.min(map.getZoom(), 16.5) }); }
    else { map.setTerrain(null); map.jumpTo({ pitch: 0, bearing: 0 }); }
    drones3d.setOn(view3d);      // 3D: quadcopter models at their real height; 2D: the flat icons
    viewCtl?.sync();
  }
  // Controls: 2D/3D toggle and base switch (glass buttons, top right).
  const ctl = (build) => ({ onAdd() { this._el = build(); return this._el; }, onRemove() { this._el.remove(); } });
  let viewCtl, baseCtl;
  viewCtl = Object.assign(ctl(() => {
    const el = document.createElement('div'); el.className = 'maplibregl-ctrl gl-seg'; el.dataset.needs = 'map3d';
    el.innerHTML = '<button data-v="2d">2D</button><button data-v="3d">3D</button>';
    el.addEventListener('click', e => { const v = e.target.dataset?.v; if (v) set3d(v === '3d'); });
    return el;
  }), { sync() { this._el?.querySelectorAll('button').forEach(b => b.classList.toggle('on', (b.dataset.v === '3d') === view3d)); } });
  baseCtl = Object.assign(ctl(() => {
    const el = document.createElement('div'); el.className = 'maplibregl-ctrl gl-seg gl-grid';
    el.innerHTML = Object.entries(BASES).map(([k, t]) => `<button data-b="${k}" title="${k === 'google' ? 'Google satellite (needs your Google Maps API key)' : t}">${t}</button>`).join('');
    el.addEventListener('click', e => { const b = e.target.dataset?.b; if (b) setBase(b); });
    return el;
  }), { sync() { this._el?.querySelectorAll('button').forEach(b => b.classList.toggle('on', b.dataset.b === base)); } });
  // Top right, fixed (2026-12-06): 2D/3D, the map style as a 2x2 box (Satellite | Hybrid / Street | Google
  // satellite), then the zoom / compass buttons under it.
  map.addControl(viewCtl, 'top-right');
  map.addControl(baseCtl, 'top-right');
  map.addControl(new maplibregl.NavigationControl({ visualizePitch: true }), 'top-right');
  viewCtl.sync(); baseCtl.sync();
  features.on(() => { if (!features.has('map3d') && view3d) set3d(false); });      // Settings -> Hardware: this computer draws the flat map only

  // ---- the operator (GCS) position ----
  const drawMe = () => { const f = gcsPosition.fix; setData('me', f ? { type: 'Feature', geometry: { type: 'Point', coordinates: [f.lon, f.lat] }, properties: {} } : EMPTY); };
  gcsPosition.listeners.add(drawMe); drawMe();
  if (prefs.get('locate', true)) startGeolocation();

  // ---- drones (HTML markers that rotate with the map) and trails ----
  const markers = new Map(), trails = new Map(), dropMarkers = [];
  let droneClick = null;
  const drones3d = createDrones3d(map, { onClick: id => droneClick?.(id) });
  let trailsDirty = false;
  const pushTrail = (id, latlon, color) => {
    const t = trails.get(id) || { color, pts: [] };
    const last = t.pts[t.pts.length - 1];
    if (!last || Math.hypot((last[0] - latlon[1]) * 111320 * Math.cos(latlon[0] * Math.PI / 180), (last[1] - latlon[0]) * 111320) > 2) {
      t.pts.push(ll(latlon)); if (t.pts.length > 400) t.pts.shift(); trailsDirty = true;
    }
    t.color = color; trails.set(id, t);
  };
  setInterval(() => {
    if (!trailsDirty) return; trailsDirty = false;
    setData('trails', { type: 'FeatureCollection', features: [...trails.values()].filter(t => t.pts.length > 1)
      .map(t => ({ type: 'Feature', geometry: { type: 'LineString', coordinates: t.pts }, properties: { color: t.color } })) });
  }, 400);

  const api = {
    map,
    resize() { setTimeout(() => map.resize(), 60); },
    set3d, setBase, is3d: () => view3d,
    showPlan(plan) {
      if (!plan?.origin) { setData('area', EMPTY); setData('lanes', EMPTY); return; }
      const o = plan.origin, ring = pts => [...pts.map(([e, n]) => ll(enuToLatLon(o, e, n))), ll(enuToLatLon(o, pts[0][0], pts[0][1]))];
      const shell = plan.region?.shell || [], f = [];
      if (shell.length) f.push({ type: 'Feature', geometry: { type: 'Polygon', coordinates: [ring(shell)] }, properties: { kind: 'area' } });
      for (const hole of [...(plan.region?.holes || []), ...(plan.region?.exclusions || [])])
        f.push({ type: 'Feature', geometry: { type: 'Polygon', coordinates: [ring(hole)] }, properties: { kind: 'nofly' } });
      setData('area', { type: 'FeatureCollection', features: f });
      setData('lanes', { type: 'FeatureCollection', features: (plan.bundles || []).map((b, i) => ({ type: 'Feature',
        geometry: { type: 'LineString', coordinates: (b.coverage?.waypoints || []).map(w => ll(enuToLatLon(o, w.pose[0], w.pose[1]))) },
        properties: { color: laneColor(i), drone: b.drone_id } })).filter(x => x.geometry.coordinates.length > 1) });
    },
    /** drones: [{id, label, index, latlon, yawDeg, alt, selected, stale}] — markers are moved, not rebuilt. */
    showDrones(drones, onClick) {
      if (onClick) droneClick = onClick;
      const seen = new Set(), bounds = [];
      for (const d of drones) {
        if (!d.latlon) continue;
        seen.add(d.id); bounds.push(d.latlon);
        const color = DRONE_COLORS[(d.index ?? 0) % DRONE_COLORS.length];
        let m = markers.get(d.id);
        if (!m) {
          const el = document.createElement('div');
          el.className = 'gl-drone';
          el.innerHTML = `<div class="gl-drone-icon">${icon('drone')}</div><div class="gl-drone-tag"></div>`;
          if (onClick) el.addEventListener('click', e => { e.stopPropagation(); onClick(d.id); });
          m = new maplibregl.Marker({ element: el, rotationAlignment: 'map', pitchAlignment: 'viewport' }).setLngLat(ll(d.latlon)).addTo(map);
          markers.set(d.id, m);
        }
        const el = m.getElement();
        el.style.setProperty('--dc', color);
        el.classList.toggle('sel', !!d.selected); el.classList.toggle('stale', !!d.stale);
        el.querySelector('.gl-drone-tag').textContent = `${d.label}${d.alt != null ? ' · ' + d.alt.toFixed(1) + ' m' : ''}`;
        drones3d.update(d.id, { lat: d.latlon[0], lon: d.latlon[1], alt: Number.isFinite(d.alt) ? d.alt : undefined,
          hdg: d.yawDeg != null ? 90 - d.yawDeg : undefined, color, text: el.querySelector('.gl-drone-tag').textContent,
          selected: !!d.selected, stale: !!d.stale });
        // A drone animated from fast fixes (Operations page) is positioned by moveDrone only.
        if (!d.animated || !m._placed) {
          m.setLngLat(ll(d.latlon)); m._placed = true;
          if (d.yawDeg != null) el.querySelector('.gl-drone-icon').style.transform = `rotate(${Math.round(-d.yawDeg + 90)}deg)`;
          pushTrail(d.id, d.latlon, color);
        } else if (!trails.has(d.id)) trails.set(d.id, { color, pts: [] });
      }
      for (const [id, m] of markers) if (!seen.has(id)) { m.remove(); markers.delete(id); trails.delete(id); trailsDirty = true; drones3d.remove(id); }
      return bounds;
    },
    moveDrone(id, latlon, yawDeg, trail = true) {
      const m = markers.get(id);
      if (!m || !latlon) return;
      m.setLngLat(ll(latlon));
      drones3d.update(id, { lat: latlon[0], lon: latlon[1], hdg: yawDeg != null ? 90 - yawDeg : undefined });
      if (yawDeg != null) m.getElement().querySelector('.gl-drone-icon').style.transform = `rotate(${Math.round(-yawDeg + 90)}deg)`;
      if (trail) { const t = trails.get(id); pushTrail(id, latlon, t?.color || '#4f8df7'); }
    },
    /** A real position fix for the trail (the animation itself never adds trail points). */
    addTrailPoint(id, latlon) { const t = trails.get(id); if (t) pushTrail(id, latlon, t.color); },
    clearTrails() { for (const t of trails.values()) t.pts = []; trailsDirty = true; },
    showGeotags(tags) {
      const key = tags.map(t => `${t.fid || t.id || `${t.latitude},${t.longitude}`}:${t.dropped_by || ''}`).join('|');
      if (key === tagKey) return; tagKey = key;
      // Package-drop markers (2026-12-05): a box where a package was released.
      for (const m of dropMarkers) m.remove();
      dropMarkers.length = 0;
      for (const t of tags.filter(x => x.dropped_by)) {
        const el = document.createElement('div');
        el.className = 'gl-drop';
        el.title = `Package dropped by ${t.dropped_by}${t.package ? ` (${t.package})` : ''}`;
        el.innerHTML = '<svg viewBox="0 0 24 24" width="18" height="18"><path d="M12 2 3 6.5v11L12 22l9-4.5v-11L12 2Z" fill="#f59e0b" stroke="#78350f" stroke-width="1.2"/>'
          + '<path d="M3 6.5 12 11l9-4.5M12 11v11" fill="none" stroke="#78350f" stroke-width="1.2"/><path d="m7.5 4.2 9 4.6" stroke="#fde68a" stroke-width="1.6"/></svg>';
        dropMarkers.push(new maplibregl.Marker({ element: el, anchor: 'center' }).setLngLat([t.longitude, t.latitude]).addTo(map));
      }
      setData('geotags', { type: 'FeatureCollection', features: tags.map(t => {
        const truth = nearestTruth(t.latitude, t.longitude);
        return { type: 'Feature', geometry: { type: 'Point', coordinates: [t.longitude, t.latitude] },
          properties: { delivered: !!t.dropped_by, name: t.fid || t.label || '', drone: t.drone || '', by: t.dropped_by || '', pkg: t.package || '',
            sigma: t.sigma_m, lat: t.latitude, lon: t.longitude, truth: truth ? `${truth.dist.toFixed(1)} m from ${truth.name}` : '' } };
      }) });
    },
    showArena(arena) {
      const key = arena ? `${arena.home.latitude_deg},${arena.home.longitude_deg},${arena.humans.length}` : '';
      if (key === arenaKey) return; arenaKey = key;
      if (!arena) { setData('arena', EMPTY); return; }
      const [[w, s], [e, n]] = arena.bounds_enu;
      const c = [[w, s], [e, s], [e, n], [w, n], [w, s]].map(([x, y]) => ll(arenaLatLon(arena, x, y)));
      setData('arena', { type: 'FeatureCollection', features: [{ type: 'Feature', geometry: { type: 'Polygon', coordinates: [c] }, properties: {} },
        ...arena.humans.map(p => ({ type: 'Feature', geometry: { type: 'Point', coordinates: [p.longitude, p.latitude] }, properties: { name: p.name } }))] });
      if (!userMoved && !markers.size) whenLoaded(() => { const cam = map.cameraForBounds([c[0], c[2]], { padding: 40 }); if (cam) map.jumpTo({ center: cam.center, zoom: cam.zoom }); });
    },
    follow(points, padding) {
      if (userMoved || !points.length) return;
      const lons = points.map(p => p[1]), lats = points.map(p => p[0]);
      const sw = [Math.min(...lons), Math.min(...lats)], ne = [Math.max(...lons), Math.max(...lats)];
      whenLoaded(() => {
        // Padding for the panels over the map, scaled to the map size (too much padding = no fit at all).
        const w = element.clientWidth || 800, hgt = element.clientHeight || 600;
        const pad = padding || { top: Math.round(hgt * .16), bottom: Math.round(hgt * .22), left: Math.round(w * .08), right: Math.round(w * .08) };
        // cameraForBounds + jumpTo, never fitBounds: with terrain an animated move freezes the camera's ground
        // height and a following move could leave it frozen at 0 m (camera under the terrain).
        const cam = map.cameraForBounds([sw, ne], { padding: pad, maxZoom: view3d ? 16.5 : 18 });
        map.jumpTo(cam ? { center: cam.center, zoom: cam.zoom, pitch: view3d ? 60 : 0 }
          : { center: [(sw[0] + ne[0]) / 2, (sw[1] + ne[1]) / 2], zoom: view3d ? 16.5 : 17 });
      });
    },
    focus(latlon) { if (latlon) { userMoved = true; map.jumpTo({ center: ll(latlon), zoom: view3d ? 16.5 : Math.max(map.getZoom(), 17.5) }); } },
    resetView() { userMoved = false; },
    /** True when latlon is on screen and the map is zoomed in to street level. */
    inView(latlon) { return map.getZoom() >= 13 && map.getBounds().contains(ll(latlon)); },
    /** Show these points now, even after the operator moved the map (auto zoom, mapview.js autoZoom). */
    autoFit(points) {
      if (!points.length) return;
      map.resize(); userMoved = false;
      if (points.length > 1) { api.follow(points); return; }
      whenLoaded(() => map.jumpTo({ center: ll(points[0]), zoom: view3d ? 16.5 : Math.min(Math.max(map.getZoom(), 17.5), 19), pitch: view3d ? 60 : 0 }));
    },
    showAllDrones() {
      const pts = [...markers.values()].map(m => { const p = m.getLngLat(); return [p.lat, p.lng]; });
      if (!pts.length) return false;
      userMoved = false; api.follow(pts); userMoved = true; return true;
    },
  };
  // Geotag details on click.
  map.on('click', 'geotags', e => {
    const p = e.features?.[0]?.properties; if (!p) return;
    new maplibregl.Popup({ closeButton: true, className: 'gl-pop' }).setLngLat(e.lngLat).setHTML(
      `<b>${p.name}</b> · tagged by ${p.drone}<br>${p.delivered ? `Package dropped by ${p.by}${p.pkg ? ` (${p.pkg})` : ''}` : 'No package yet'}`
      + `<br>${(+p.lat).toFixed(7)}, ${(+p.lon).toFixed(7)} · ±${p.sigma} m${p.truth ? `<br>Arena check: ${p.truth}` : ''}`).addTo(map);
  });
  map.on('mouseenter', 'geotags', () => { map.getCanvas().style.cursor = 'pointer'; });
  map.on('mouseleave', 'geotags', () => { map.getCanvas().style.cursor = ''; });
  map.on('moveend', () => { const c = map.getCenter(); prefs.set('mapCenter', [+c.lat.toFixed(7), +c.lng.toFixed(7)]); prefs.set('mapZoom', +map.getZoom().toFixed(2)); });
  /** fn() on a click on empty map (not a drone, a drop box, a geotag or a map control). */
  api.onBackgroundClick = fn => map.on('click', e => {
    if (e.originalEvent?.target?.closest?.('.gl-drone, .gl-drop, .maplibregl-ctrl')) return;
    if (map.getLayer('geotags') && map.queryRenderedFeatures(e.point, { layers: ['geotags'] }).length) return;
    fn();
  });
  return api;
}
