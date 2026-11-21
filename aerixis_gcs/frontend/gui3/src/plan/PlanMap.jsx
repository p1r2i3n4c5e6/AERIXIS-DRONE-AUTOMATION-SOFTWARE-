// The Plan page's map: satellite or street map (GUI 1's createMap), the area drawer (GUI 1's
// createAreaDrawer: click corners, drag, right-click to remove, Enter to finish), and on top the
// search area, each drone's lanes or watch station, the simulator arena and the drones.
import { useEffect, useRef } from 'react';
import { tokenColor } from '../api.js';

export default function PlanMap({ g, view, arena, drones, onDraw, onFinish, drawerRef }) {
  const box = useRef(null), mapRef = useRef(null), layer = useRef(null), finish = useRef(onFinish), draw = useRef(onDraw);
  finish.current = onFinish; draw.current = onDraw;

  useEffect(() => {
    const api = g.mapview.createMap(box.current);
    if (!api) return;
    mapRef.current = api;
    layer.current = window.L.layerGroup().addTo(api.map);
    drawerRef.current = g.area.createAreaDrawer(api, { onChange: s => draw.current(s), onFinish: pts => finish.current(pts) });
    draw.current({ active: false, points: drawerRef.current.points, used: false });
    const ro = new ResizeObserver(() => api.map.invalidateSize());
    ro.observe(box.current);
    return () => { ro.disconnect(); drawerRef.current?.stop?.(); drawerRef.current = null; api.map.remove(); mapRef.current = null; };
  }, [g]);

  // Redraw the overlay when the plan, the arena or the drones change (markers are cheap at this size).
  const fitKey = useRef('');
  useEffect(() => {
    const L = window.L, api = mapRef.current, lg = layer.current;
    if (!api || !lg) return;
    lg.clearLayers();
    const amber = tokenColor('--color-accent'), rule2 = tokenColor('--color-rule-2'), bad = tokenColor('--color-bad'), cool = tokenColor('--color-cool');
    if (arena) {
      const o = arena.home, [[w, s], [e, n]] = arena.bounds_enu;
      const c = ([x, y]) => g.mapview.enuToLatLon({ latitude: o.latitude_deg, longitude: o.longitude_deg }, x, y);
      L.polygon([[w, s], [e, s], [e, n], [w, n]].map(c), { color: rule2, weight: 1.5, fill: false, dashArray: '2 6', interactive: false }).addTo(lg)
        .bindTooltip('Simulator arena', { sticky: true });
      (arena.humans || []).forEach(p => L.circleMarker([p.latitude, p.longitude], { radius: 3, weight: 0, fillColor: amber, fillOpacity: 0.8, interactive: false }).addTo(lg));
    }
    if (view?.shell?.length) {
      const poly = L.polygon(view.shell, { color: amber, weight: 2, fillColor: amber, fillOpacity: 0.06, dashArray: '6 4' }).addTo(lg);
      view.holes.forEach(h => L.polygon(h, { color: bad, weight: 1.5, fillColor: bad, fillOpacity: 0.12 }).addTo(lg));
      if (fitKey.current !== view.key) { fitKey.current = view.key; api.map.fitBounds(poly.getBounds(), { padding: [40, 40], maxZoom: 18 }); }
    }
    (view?.lanes || []).forEach(l => {
      if (!l.latlons.length) return;
      if (view.stations) {
        L.circleMarker(l.latlons[0], { radius: 7, color: l.color, weight: 2.5, fillColor: tokenColor('--color-paper'), fillOpacity: 1 }).addTo(lg)
          .bindTooltip(`${l.id} watch station`, { permanent: true, direction: 'right', offset: [8, 0], className: 'map-tag' });
      } else {
        L.polyline(l.latlons, { color: l.color, weight: 2.5, opacity: 0.95 }).addTo(lg).bindTooltip(l.id, { sticky: true, className: 'map-tag' });
        L.circleMarker(l.latlons[0], { radius: 5, color: tokenColor('--color-ink'), weight: 1.5, fillColor: l.color, fillOpacity: 1 }).addTo(lg)
          .bindTooltip(`${l.id} start`, { className: 'map-tag' });
      }
    });
    drones.forEach(d => L.circleMarker(d.latlon, { radius: 6, color: tokenColor('--color-paper-3'), weight: 2, fillColor: cool, fillOpacity: 1 }).addTo(lg)
      .bindTooltip(d.label, { permanent: true, direction: 'top', offset: [0, -8], className: 'map-tag' }));
  }, [view, arena, drones]);

  return <div ref={box} className="plan-map" aria-label="Map of the search area" />;
}
