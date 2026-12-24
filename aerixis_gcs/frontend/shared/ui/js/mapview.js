// Leaflet map helper. Plan coordinates are metres east/north of the KML plan origin; the
// onboard AERIXIS earth frame uses the same origin once the plan is staged.
import { icon, prefs, toast } from './core.js';
import { arenaLatLon, nearestTruth } from './simarena.js';

const LANE_COLORS = ['#2f6aa8', '#b8501f', '#3d8b5a', '#7a4fa3', '#9a7b12', '#2a8a91'];
export const laneColor = i => LANE_COLORS[i % LANE_COLORS.length];

export function enuToLatLon(origin, east, north) {
  const lat = origin.latitude + north / 111320;
  const lon = origin.longitude + east / (111320 * Math.max(0.01, Math.cos(origin.latitude * Math.PI / 180)));
  return [lat, lon];
}

// Base maps. Satellite imagery: Esri World Imagery; labels for the hybrid view: Esri reference
// layers. Tiles need internet; the browser caches what was already viewed.
const ESRI = 'https://server.arcgisonline.com/ArcGIS/rest/services/';
function baseLayers() {
  const street = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',
    { maxZoom: 21, maxNativeZoom: 19, className: 'tiles-street', attribution: '© OpenStreetMap contributors' });
  const imagery = () => L.tileLayer(ESRI + 'World_Imagery/MapServer/tile/{z}/{y}/{x}',
    { maxZoom: 21, maxNativeZoom: 19, attribution: 'Imagery © Esri, Maxar, Earthstar Geographics' });
  const labels = () => [L.tileLayer(ESRI + 'Reference/World_Transportation/MapServer/tile/{z}/{y}/{x}', { maxZoom: 21, maxNativeZoom: 19 }),
    L.tileLayer(ESRI + 'Reference/World_Boundaries_and_Places/MapServer/tile/{z}/{y}/{x}', { maxZoom: 21, maxNativeZoom: 19 })];
  return { Street: street, Satellite: imagery(), Hybrid: L.layerGroup([imagery(), ...labels()]) };
}

// Where the operator (this GCS laptop) is: browser geolocation, shared by every map.
export const gcsPosition = { fix: prefs.get('gcsPos', null), listeners: new Set(), watching: false, error: '' };
export function startGeolocation() {
  if (gcsPosition.watching || !navigator.geolocation) return;
  gcsPosition.watching = true;
  navigator.geolocation.watchPosition(p => {
    gcsPosition.fix = { lat: p.coords.latitude, lon: p.coords.longitude, acc: p.coords.accuracy, t: Date.now() };
    gcsPosition.error = '';
    prefs.set('gcsPos', gcsPosition.fix);
    gcsPosition.listeners.forEach(fn => fn());
  }, e => { gcsPosition.error = e.message || 'location unavailable'; gcsPosition.watching = false; gcsPosition.listeners.forEach(fn => fn()); },
  { enableHighAccuracy: true, maximumAge: 10000, timeout: 20000 });
}
const INDIA = [22.35, 78.67];
/** The map view the operator left last time ({c: [lat, lon], z}), or null. */
export function lastView() {
  const c = prefs.get('mapCenter', null), z = prefs.get('mapZoom', null);
  return Array.isArray(c) && isFinite(c[0]) && isFinite(c[1]) && isFinite(z) ? { c, z: Math.max(3, Math.min(z, 19)) } : null;
}

/** Auto zoom (2026-12-13, user: "I have to zoom manually on the Plan and Operations windows"). Returns
 *  update(drones, {hold}) for the page's update loop, drones = [{id, latlon}]. The map goes to the drones the first
 *  time each drone reports a GPS position; with no drone position yet, to this laptop's location the first time it is
 *  known. Nothing moves if those are already on screen, while hold is set (drawing, a loaded area) or while the map
 *  is hidden (it is done when the page is shown). The operator's own moves are kept between these events. */
export function autoZoom(mapApi, element) {
  const seen = new Set();
  let gcsDone = false;
  return (drones, { hold = false } = {}) => {
    if (!mapApi?.autoFit || hold || !element.clientWidth || !element.clientHeight) return false;
    const located = drones.filter(d => d.latlon && isFinite(d.latlon[0]) && isFinite(d.latlon[1]) && (d.latlon[0] || d.latlon[1]));
    const fresh = located.filter(d => !seen.has(d.id));
    if (fresh.length) {
      fresh.forEach(d => seen.add(d.id)); gcsDone = true;
      const pts = located.map(d => d.latlon);
      if (!pts.every(p => mapApi.inView(p))) { mapApi.autoFit(pts); return true; }
      return false;
    }
    if (!gcsDone && !seen.size && gcsPosition.fix) {
      gcsDone = true;
      const me = [gcsPosition.fix.lat, gcsPosition.fix.lon];
      if (!mapApi.inView(me)) { mapApi.autoFit([me]); return true; }
    }
    return false;
  };
}
// Same order as the drone cards: drone 1 blue, 2 pink, 3 teal, 4 violet, 5 amber, 6 coral.
export const DRONE_COLORS = ['#4f8df7', '#ec5fa0', '#16a596', '#9b6cf6', '#f0a12c', '#f27a5e'];

export function createMap(element, { center, zoom } = {}) {
  if (!window.L) { element.textContent = 'Map library unavailable'; return null; }
  // Start where the operator was last seen (India by default), not at PX4's SITL home.
  // Then the last view (2026-12-13), not all of India, while neither the laptop nor a drone has a position yet.
  const last = lastView();
  const start = center || (gcsPosition.fix ? [gcsPosition.fix.lat, gcsPosition.fix.lon] : last ? last.c : INDIA);
  const map = L.map(element, { zoomControl: true, attributionControl: true, fadeAnimation: false, zoomAnimation: true, markerZoomAnimation: false })
    .setView(start, zoom || (gcsPosition.fix ? 16 : last ? last.z : 5));
  map.attributionControl.setPrefix('');
  const bases = baseLayers();
  const chosen = bases[prefs.get('mapBase', 'Hybrid')] ? prefs.get('mapBase', 'Hybrid') : 'Hybrid';
  bases[chosen].addTo(map);
  L.control.layers(bases, null, { position: 'topright', collapsed: false }).addTo(map);
  map.on('baselayerchange', e => prefs.set('mapBase', e.name));
  L.control.scale({ imperial: false, position: 'bottomleft' }).addTo(map);
  // "You are here": accuracy circle + dot, updated live.
  const me = L.layerGroup().addTo(map);
  let meCentered = false;
  const drawMe = () => {
    me.clearLayers();
    const f = gcsPosition.fix; if (!f) return;
    L.circle([f.lat, f.lon], { radius: Math.min(f.acc || 0, 2000), color: '#4f8df7', weight: 1, fillOpacity: .08, interactive: false }).addTo(me);
    L.marker([f.lat, f.lon], { icon: L.divIcon({ html: '<div class="gcs-dot"></div>', className: '', iconSize: [18, 18], iconAnchor: [9, 9] }), zIndexOffset: 500 })
      .addTo(me).bindTooltip(`You (GCS) · ±${Math.round(f.acc || 0)} m`, { direction: 'top', offset: [0, -8] });
  };
  gcsPosition.listeners.add(() => { drawMe(); if (!meCentered && !userMoved && gcsPosition.fix && !markers.size) { meCentered = true; map.setView([gcsPosition.fix.lat, gcsPosition.fix.lon], 16); } });
  drawMe();
  const Locate = L.Control.extend({ options: { position: 'topleft' }, onAdd() {
    const b = L.DomUtil.create('a', 'leaflet-bar-part locate-btn'); b.href = '#'; b.title = 'Show my location (GCS)'; b.innerHTML = icon('gps');
    L.DomEvent.on(b, 'click', e => { L.DomEvent.preventDefault(e); startGeolocation();
      if (gcsPosition.fix) { userMoved = true; map.setView([gcsPosition.fix.lat, gcsPosition.fix.lon], Math.max(map.getZoom(), 17)); } });
    const wrap = L.DomUtil.create('div', 'leaflet-bar'); wrap.append(b); return wrap; } });
  new Locate().addTo(map);
  // "Show the drones" (2026-11-19): jump to the aircraft icons; they appear once a drone has a GPS fix.
  const Drones = L.Control.extend({ options: { position: 'topleft' }, onAdd() {
    const b = L.DomUtil.create('a', 'leaflet-bar-part locate-btn'); b.href = '#'; b.title = 'Show the drones'; b.innerHTML = icon('drone');
    L.DomEvent.on(b, 'click', e => { L.DomEvent.preventDefault(e);
      if (api.showAllDrones()) userMoved = true;
      else toast('No drone position yet', 'A drone shows on the map once its GPS has a fix (outdoors, open sky). Indoors it has none.', 'warn', 7000); });
    const wrap = L.DomUtil.create('div', 'leaflet-bar'); wrap.append(b); return wrap; } });
  new Drones().addTo(map);
  if (prefs.get('locate', true)) startGeolocation();
  const layers = { arena: L.layerGroup().addTo(map), area: L.layerGroup().addTo(map), lanes: L.layerGroup().addTo(map), trails: L.layerGroup().addTo(map),
    drones: L.layerGroup().addTo(map), geotags: L.layerGroup().addTo(map) };
  // Remember where the operator looks: Connect -> Simulation uses it as the arena location.
  map.on('moveend', () => { const c = map.getCenter(); prefs.set('mapCenter', [+c.lat.toFixed(7), +c.lng.toFixed(7)]); prefs.set('mapZoom', map.getZoom()); });
  const markers = new Map(), trails = new Map();
  let userMoved = false, tagKey = '', arenaKey = '';
  map.on('dragstart', () => { userMoved = true; });
  map.on('zoomstart', e => { if (e.originalEvent) userMoved = true; });
  element.addEventListener('wheel', () => { userMoved = true; }, { passive: true });
  const api = {
    map, layers,
    resize() { setTimeout(() => map.invalidateSize(), 60); },
    showPlan(plan) {
      layers.area.clearLayers(); layers.lanes.clearLayers();
      if (!plan?.origin) return;
      const o = plan.origin, shell = plan.region?.shell || [];
      if (shell.length) {
        const poly = L.polygon(shell.map(([e, n]) => enuToLatLon(o, e, n)), { color: '#2f6aa8', weight: 2, fillColor: '#2f6aa8', fillOpacity: .07, dashArray: '5 4' }).addTo(layers.area);
        for (const hole of [...(plan.region.holes || []), ...(plan.region.exclusions || [])])
          L.polygon(hole.map(([e, n]) => enuToLatLon(o, e, n)), { color: '#c62828', weight: 1.5, fillOpacity: .15 }).addTo(layers.area);
        if (!userMoved) map.fitBounds(poly.getBounds(), { padding: [30, 30] });
      }
      (plan.bundles || []).forEach((b, i) => {
        const pts = (b.coverage?.waypoints || []).map(w => enuToLatLon(o, w.pose[0], w.pose[1]));
        if (!pts.length) return;
        if (plan.stations) {
          L.marker(pts[0], { icon: L.divIcon({ html: '<div class="station-marker"></div>', className: '', iconSize: [14, 14], iconAnchor: [7, 7] }) })
            .addTo(layers.lanes).bindTooltip(`${b.drone_id} watch station`, { permanent: true, direction: 'right', offset: [8, 0] });
        } else {
          L.polyline(pts, { color: laneColor(i), weight: 2.5, opacity: .9 }).addTo(layers.lanes).bindTooltip(b.drone_id, { sticky: true });
          L.circleMarker(pts[0], { radius: 4, color: '#fff', weight: 1.5, fillColor: laneColor(i), fillOpacity: 1 }).addTo(layers.lanes).bindTooltip(`${b.drone_id} start`);
        }
      });
    },
    /** drones: [{id, label, latlon, yawDeg, alt, selected, stale}] — markers are moved, not rebuilt. */
    showDrones(drones, onClick) {
      const seen = new Set(), bounds = [];
      for (const d of drones) {
        if (!d.latlon) continue;
        seen.add(d.id); bounds.push(d.latlon);
        const rot = Math.round((-(d.yawDeg || 0) + 90) / 3) * 3;
        const color = DRONE_COLORS[(d.index ?? 0) % DRONE_COLORS.length];
        const look = `${rot}|${d.selected}|${d.stale}|${color}`;
        let m = markers.get(d.id);
        if (!m) {
          m = L.marker(d.latlon, { zIndexOffset: 1000 }).addTo(layers.drones);
          m.bindTooltip('', { permanent: true, direction: 'top', offset: [0, -14] });
          if (onClick) m.on('click', () => onClick(d.id));
          markers.set(d.id, m);
          trails.set(d.id, L.polyline([], { color, weight: 2, opacity: .85 }).addTo(layers.trails));
        }
        m.setLatLng(d.latlon);
        if (m._look !== look) {
          m._look = look;
          m.setIcon(L.divIcon({ html: `<div class="drone-marker ${d.selected ? 'sel' : ''} ${d.stale ? 'stale' : ''}" style="transform:rotate(${rot}deg);--dc:${color}">${icon('drone')}</div>`,
            className: '', iconSize: [28, 28], iconAnchor: [14, 14] }));
        }
        const f = gcsPosition.fix, far = f ? map.distance([f.lat, f.lon], d.latlon) : null;
        m.setTooltipContent(`${d.label}${d.alt != null ? ' · ' + d.alt.toFixed(1) + ' m' : ''}${far != null ? ` · ${far < 1000 ? Math.round(far) + ' m' : (far / 1000).toFixed(1) + ' km'} from you` : ''}`);
        const trail = trails.get(d.id), pts = trail.getLatLngs(), last = pts[pts.length - 1];
        if (!last || map.distance(last, d.latlon) > 0.8) { pts.push(L.latLng(d.latlon)); if (pts.length > 300) pts.shift(); trail.setLatLngs(pts); }
      }
      for (const [id, m] of markers) if (!seen.has(id)) { layers.drones.removeLayer(m); markers.delete(id); layers.trails.removeLayer(trails.get(id)); trails.delete(id); }
      return bounds;
    },
    /** Smooth live position (2026-12-05): move an existing marker between status updates (no rebuild, no
     *  tooltip work); the trail grows every ~2 m. Called many times a second by the Operations page. */
    moveDrone(id, latlon, yawDeg) {
      const m = markers.get(id);
      if (!m || !latlon) return;
      m.setLatLng(latlon);
      if (yawDeg != null) {
        const el = m.getElement()?.querySelector('.drone-marker');
        if (el) el.style.transform = `rotate(${Math.round(-yawDeg + 90)}deg)`;
      }
      const trail = trails.get(id), pts = trail.getLatLngs(), last = pts[pts.length - 1];
      if (!last || map.distance(last, latlon) > 2.0) { pts.push(L.latLng(latlon)); if (pts.length > 300) pts.shift(); trail.setLatLngs(pts); }
    },
    clearTrails() { for (const t of trails.values()) t.setLatLngs([]); },
    showGeotags(tags) {
      const key = tags.map(t => `${t.fid || t.id || `${t.latitude},${t.longitude}`}:${t.dropped_by || ''}`).join('|') + '|' + arenaKey;
      if (key === tagKey) return; tagKey = key;
      layers.geotags.clearLayers();
      for (const t of tags) {
        // Simulation arena: how far the geotag is from the nearest real (ground-truth) person.
        const truth = nearestTruth(t.latitude, t.longitude);
        const check = truth ? `<br><span class="geo-truth">Arena check: ${truth.dist.toFixed(1)} m from ${truth.name}</span>` : '';
        // Fleet board (2026-12-03): green = a package was dropped here, red = not yet.
        const name = t.fid || t.label, drop = t.dropped_by ? `Package dropped by ${t.dropped_by}${t.package ? ` (${t.package})` : ''}` : 'No package yet';
        L.marker([t.latitude, t.longitude], { icon: L.divIcon({ html: `<div class="geo-marker${t.dropped_by ? ' geo-delivered' : ''}"></div>`, className: '', iconSize: [18, 18], iconAnchor: [9, 18] }) })
          .addTo(layers.geotags).bindTooltip(`${name}${t.dropped_by ? ' · package ✓' : ''}${truth ? ` · ${truth.dist.toFixed(1)} m off` : ''}`, { direction: 'right', offset: [8, -10] })
          .bindPopup(`<b>${name}</b> · tagged by ${t.drone || ''}<br>${drop}<br>${t.latitude.toFixed(7)}, ${t.longitude.toFixed(7)}<br>±${t.sigma_m} m${check}`);
      }
    },
    /** Simulation: the rescue arena outline and its ground-truth people (null clears it). */
    showArena(arena) {
      const key = arena ? `${arena.home.latitude_deg},${arena.home.longitude_deg},${arena.humans.length}` : '';
      if (key === arenaKey) return; arenaKey = key; tagKey = '';
      layers.arena.clearLayers();
      if (!arena) return;
      const [[w, s], [e, n]] = arena.bounds_enu;
      const outline = L.rectangle([arenaLatLon(arena, w, s), arenaLatLon(arena, e, n)],
        { color: '#f0a12c', weight: 2, dashArray: '8 6', fillColor: '#f0a12c', fillOpacity: .04, interactive: false }).addTo(layers.arena);
      L.marker(arenaLatLon(arena, w, n), { icon: L.divIcon({ html: '<div class="arena-tag">Simulation arena · 300 m</div>', className: '', iconSize: [150, 20], iconAnchor: [-4, -4] }), interactive: false }).addTo(layers.arena);
      for (const p of arena.humans)
        L.circleMarker([p.latitude, p.longitude], { radius: 4, color: '#fff', weight: 1, fillColor: '#f0a12c', fillOpacity: .95 })
          .addTo(layers.arena).bindTooltip(`${p.name} (ground truth)`, { direction: 'top' });
      if (!userMoved && !markers.size) map.fitBounds(outline.getBounds(), { padding: [20, 20] });
    },
    // maxZoom 18: satellite imagery has no tiles beyond it in many areas ("Map data not yet available").
    follow(points) { if (!userMoved && points.length) map.fitBounds(L.latLngBounds(points).pad(.6), { maxZoom: 18, animate: false }); },
    focus(latlon) { if (latlon) { userMoved = true; map.setView(latlon, Math.max(map.getZoom(), 19)); } },
    resetView() { userMoved = false; },
    /** True when latlon is on screen and the map is zoomed in to street level. */
    inView(latlon) { return map.getZoom() >= 13 && map.getBounds().contains(latlon); },
    /** Show these points now, even after the operator moved the map (auto zoom). */
    autoFit(points) {
      if (!points.length) return;
      map.invalidateSize(); userMoved = false;
      if (points.length === 1) map.setView(points[0], Math.max(map.getZoom(), 17), { animate: false });
      else map.fitBounds(L.latLngBounds(points).pad(.6), { maxZoom: 18, animate: false });
    },
    /** Centre on the drone icons (one: zoom 17, several: all in view). False when no drone has a position. */
    showAllDrones() {
      const pts = [...markers.values()].map(m => m.getLatLng());
      if (!pts.length) return false;
      if (pts.length === 1) map.setView(pts[0], Math.max(map.getZoom(), 17));
      else map.fitBounds(L.latLngBounds(pts).pad(.6), { maxZoom: 18 });
      return true;
    },
  };
  return api;
}
