// 3D drones in the MapLibre 3D view (2026-12-06, user): a quadcopter model per drone, flying at its real height over
// the terrain, instead of the flat icon. A MapLibre custom layer drawn with three.js (vendor/three.min.js, loaded only
// when 3D is first switched on).
//   * height: the ground under the drone where it was first seen (take-off) + its altitude above take-off; never drawn
//     below the terrain under it (a real map's hills vs the flat simulator ground);
//   * a thin line from the ground to the drone and a ring on the ground show the height at a glance;
//   * the model is drawn about MODEL_PX pixels across like the 2D icon (a 0.6 m drone would be one pixel), at least
//     true size up close;
//   * labels (name · altitude) float above each drone and are clickable like the 2D markers.
const THREE_URL = '/vendor/three.min.js';
const MODEL_PX = 34;
let threeLoading = null;
function loadThree() {
  if (window.THREE) return Promise.resolve(window.THREE);
  return threeLoading ||= new Promise((resolve, reject) => {
    const s = document.createElement('script');
    s.src = THREE_URL; s.onload = () => (window.THREE ? resolve(window.THREE) : reject(new Error('three.js did not load')));
    s.onerror = () => reject(new Error('three.js is missing from the GCS (vendor/three.min.js)'));
    document.head.append(s);
  });
}

export function createDrones3d(map, { onClick } = {}) {
  const drones = new Map();          // id -> state
  const labels = document.createElement('div');
  labels.className = 'gl3d-labels';
  map.getContainer().append(labels);
  let on = false, THREE = null, scene = null, camera = null, renderer = null, anchor = null, added = false;

  function buildModel(color) {
    const g = new THREE.Group(), rotors = [];
    const paint = new THREE.MeshStandardMaterial({ color, metalness: 0.35, roughness: 0.45 });
    const dark = new THREE.MeshStandardMaterial({ color: 0x1f2937, metalness: 0.4, roughness: 0.6 });
    const prop = new THREE.MeshStandardMaterial({ color, transparent: true, opacity: 0.45, metalness: 0.1, roughness: 0.8 });
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.32, 0.9), dark); g.add(body);
    const shell = new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.18, 0.7), paint); shell.position.y = 0.24; g.add(shell);
    for (const deg of [45, 135, 225, 315]) {
      const a = deg * Math.PI / 180, cx = Math.cos(a), cz = Math.sin(a);
      const arm = new THREE.Mesh(new THREE.BoxGeometry(1.5, 0.08, 0.12), dark);
      arm.position.set(cx * 0.75, 0.02, cz * 0.75); arm.rotation.y = -a; g.add(arm);
      const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.11, 0.18, 12), paint);
      motor.position.set(cx * 1.45, 0.1, cz * 1.45); g.add(motor);
      const disc = new THREE.Mesh(new THREE.CylinderGeometry(0.55, 0.55, 0.02, 24), prop);
      disc.position.set(cx * 1.45, 0.21, cz * 1.45); g.add(disc);
      const blade = new THREE.Mesh(new THREE.BoxGeometry(1.05, 0.02, 0.08), dark);
      blade.position.copy(disc.position); blade.position.y += 0.02; g.add(blade); rotors.push(blade);
    }
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.14, 0.4, 12), new THREE.MeshStandardMaterial({ color: 0xffffff }));
    nose.rotation.x = -Math.PI / 2; nose.position.set(0, 0.05, -0.62); g.add(nose);           // forward = -z = north at 0
    for (const x of [-0.35, 0.35]) {
      const leg = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.9), dark); leg.position.set(x, -0.32, 0); g.add(leg);
    }
    return { group: g, rotors };
  }

  function ensure(d) {
    if (d.model || !scene) return;
    d.model = buildModel(new THREE.Color(d.color));
    scene.add(d.model.group);
    const lineGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
    d.tether = new THREE.Line(lineGeo, new THREE.LineBasicMaterial({ color: d.color, transparent: true, opacity: 0.75 }));
    scene.add(d.tether);
    d.ring = new THREE.Mesh(new THREE.RingGeometry(0.8, 1.1, 32), new THREE.MeshBasicMaterial({ color: d.color, transparent: true, opacity: 0.55, side: THREE.DoubleSide }));
    d.ring.rotation.x = -Math.PI / 2; scene.add(d.ring);
  }

  const layer = {
    id: 'drones-3d', type: 'custom', renderingMode: '3d',
    onAdd(m, gl) {
      camera = new THREE.Camera(); scene = new THREE.Scene();
      scene.add(new THREE.AmbientLight(0xffffff, 0.75));
      const sun = new THREE.DirectionalLight(0xffffff, 0.9); sun.position.set(0.4, 1, 0.3); scene.add(sun);
      renderer = new THREE.WebGLRenderer({ canvas: m.getCanvas(), context: gl, antialias: true });
      renderer.autoClear = false;
      for (const d of drones.values()) ensure(d);
    },
    render(gl, matrix) {
      if (!on || !anchor || !renderer) return;
      const M = maplibregl.MercatorCoordinate;
      const a = M.fromLngLat(anchor, 0), s = a.meterInMercatorCoordinateUnits();
      const frame = new THREE.Matrix4().makeTranslation(a.x, a.y, a.z).scale(new THREE.Vector3(s, -s, s))
        .multiply(new THREE.Matrix4().makeRotationAxis(new THREE.Vector3(1, 0, 0), Math.PI / 2));
      camera.projectionMatrix = new THREE.Matrix4().fromArray(matrix).multiply(frame);
      // Visual size: about MODEL_PX screen pixels across (the model is ~3.5 m wide at k = 1), never below true size.
      const mpp = 78271.517 * Math.cos(anchor[1] * Math.PI / 180) / Math.pow(2, map.getZoom());
      const k = Math.max(1, MODEL_PX * mpp / 3.5);
      const spin = performance.now() / 1000 * 40;
      const canvas = map.getCanvas(), W = canvas.clientWidth, H = canvas.clientHeight;
      for (const d of drones.values()) {
        ensure(d);
        if (!d.model) continue;
        const p = M.fromLngLat([d.lon, d.lat], 0);
        const east = (p.x - a.x) / s, north = -(p.y - a.y) / s;
        const ground = map.queryTerrainElevation ? (map.queryTerrainElevation([d.lon, d.lat]) || 0) : 0;
        if (d.base == null) d.base = ground - Math.max(0, d.alt || 0);   // take-off ground (first seen)
        const up = Math.max(ground + 0.4 * k, d.base + (d.alt || 0));
        const g = d.model.group;
        g.visible = d.tether.visible = d.ring.visible = true;
        g.position.set(east, up, -north); g.scale.setScalar(k);
        g.rotation.y = -((d.hdg || 0) * Math.PI / 180);
        for (const r of d.model.rotors) r.rotation.y = spin;
        const pos = d.tether.geometry.attributes.position;
        pos.setXYZ(0, east, ground, -north); pos.setXYZ(1, east, up, -north); pos.needsUpdate = true;
        d.ring.position.set(east, ground + 0.05, -north); d.ring.scale.setScalar(k * (d.selected ? 1.6 : 1));
        // Label above the drone, placed by the same projection.
        const v = new THREE.Vector4(east, up + 1.6 * k, -north, 1).applyMatrix4(camera.projectionMatrix);
        if (v.w > 0) {
          d.label.style.display = '';
          d.label.style.transform = `translate(${((v.x / v.w) * 0.5 + 0.5) * W}px, ${(1 - ((v.y / v.w) * 0.5 + 0.5)) * H}px) translate(-50%, -100%)`;
        } else d.label.style.display = 'none';
      }
      renderer.resetState();
      renderer.render(scene, camera);
      map.triggerRepaint();     // rotors and smooth motion
    },
  };

  function addLayer() {
    if (added || !THREE) return;
    const go = () => { if (!map.getLayer('drones-3d')) map.addLayer(layer); added = true; };
    map.isStyleLoaded() ? go() : map.once('idle', go);
  }

  return {
    /** Show the 3D drones (true) or the flat icons (false). Resolves true when 3D drones are drawn. */
    async setOn(value) {
      on = !!value;
      if (on && !THREE) {
        try { THREE = await loadThree(); } catch (e) { console.warn(e); on = false; }
      }
      if (on) addLayer();
      map.getContainer().classList.toggle('gl-3d-drones', on);
      labels.style.display = on ? '' : 'none';
      map.triggerRepaint();
      return on;
    },
    /** state: {lat, lon, alt, hdg (compass deg), color, text, selected, stale} — partial updates allowed. */
    update(id, state) {
      let d = drones.get(id);
      if (!d) {
        d = { id, base: null };
        d.label = document.createElement('div'); d.label.className = 'gl3d-label';
        d.label.addEventListener('click', e => { e.stopPropagation(); onClick?.(id); });
        labels.append(d.label); drones.set(id, d);
      }
      Object.assign(d, Object.fromEntries(Object.entries(state).filter(([, v]) => v !== undefined)));
      if (!anchor && Number.isFinite(d.lat) && Number.isFinite(d.lon)) anchor = [d.lon, d.lat];
      d.label.textContent = d.text || id;
      d.label.style.setProperty('--dc', d.color || '#60a5fa');
      d.label.classList.toggle('sel', !!d.selected); d.label.classList.toggle('stale', !!d.stale);
    },
    remove(id) {
      const d = drones.get(id); if (!d) return;
      d.label.remove();
      if (d.model && scene) { scene.remove(d.model.group); scene.remove(d.tether); scene.remove(d.ring); }
      drones.delete(id);
    },
  };
}
