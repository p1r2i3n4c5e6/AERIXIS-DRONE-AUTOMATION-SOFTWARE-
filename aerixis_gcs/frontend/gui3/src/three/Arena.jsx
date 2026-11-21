// The rescue arena in 3D: the ground and its grid, the simulated people, each drone where it
// reports itself, its trail, and the geotags it recorded. Motion is state only: rotors turn while a
// drone is armed, and a drone glides to its newest reported position. Nothing moves on its own.
import { useEffect, useMemo, useRef } from 'react';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { Grid, Line, OrbitControls } from '@react-three/drei';
import * as THREE from 'three';
import { prefersReducedMotion, tokenColor } from '../api.js';

// ENU metres -> three.js: east = +x, north = -z, up = +y.
const toScene = ([e, n], up = 0) => [e, up, -n];

function Ground({ size, edge = true }) {
  const rule = tokenColor('--color-rule'), rule2 = tokenColor('--color-rule-2');
  const half = size / 2;
  const edgePts = [[-half, 0.05, -half], [half, 0.05, -half], [half, 0.05, half], [-half, 0.05, half], [-half, 0.05, -half]];
  return (
    <group>
      <mesh rotation-x={-Math.PI / 2} receiveShadow>
        <planeGeometry args={[size * 3, size * 3]} />
        <meshStandardMaterial color={tokenColor('--color-paper')} roughness={1} />
      </mesh>
      <Grid args={[size, size]} position={[0, 0.02, 0]} cellSize={10} sectionSize={50} cellThickness={0.6} sectionThickness={1}
        cellColor={rule} sectionColor={rule2} fadeDistance={size * 2.2} fadeStrength={1} infiniteGrid />
      {edge ? <Line points={edgePts} color={rule2} lineWidth={1.5} /> : null}
    </group>
  );
}

function Person({ position, found }) {
  const amber = tokenColor('--color-accent');
  return (
    <group position={position} scale={found ? 3 : 2.6}>
      <mesh position={[0, 0.9, 0]} castShadow><capsuleGeometry args={[0.35, 1, 4, 10]} /><meshStandardMaterial color={amber} roughness={0.7} /></mesh>
      <mesh position={[0, 2.05, 0]} castShadow><sphereGeometry args={[0.32, 14, 10]} /><meshStandardMaterial color={amber} roughness={0.7} /></mesh>
    </group>
  );
}

function Geotag({ position }) {
  const amber = tokenColor('--color-accent');
  return (
    <mesh position={[position[0], 0.08, position[2]]} rotation-x={-Math.PI / 2}>
      <ringGeometry args={[2.4, 3, 40]} />
      <meshBasicMaterial color={amber} transparent opacity={0.9} side={THREE.DoubleSide} />
    </mesh>
  );
}

function Drone({ drone, selected, onSelect, anchors }) {
  const group = useRef(), rotors = useRef([]), stalk = useRef(), shadow = useRef();
  const target = useMemo(() => new THREE.Vector3(), []);
  const cool = tokenColor(drone.stale ? '--color-muted' : '--color-cool');
  const body = tokenColor('--color-paper-2');
  const still = prefersReducedMotion();
  target.set(...toScene(drone.enu, Math.max(0, drone.alt || 0)));

  useEffect(() => {                                                  // first fix: no glide in from the origin
    group.current?.position.copy(target);
    anchors.current.set(drone.id, group.current);
    return () => anchors.current.delete(drone.id);
  }, []);
  useFrame((_, dt) => {
    const g = group.current; if (!g) return;
    const k = still ? 1 : 1 - Math.exp(-dt * 6);
    g.position.lerp(target, k);
    const yaw = (drone.yawDeg || 0) * Math.PI / 180;      // ENU yaw (0 = east, counter-clockwise); the nose is +x
    g.rotation.y += (Math.atan2(Math.sin(yaw - g.rotation.y), Math.cos(yaw - g.rotation.y))) * k;
    if (drone.armed && !still) rotors.current.forEach(r => r && (r.rotation.y += dt * 40));
    const h = g.position.y;
    if (stalk.current) { stalk.current.scale.y = Math.max(0.01, h); stalk.current.position.y = -h / 2; }
    if (shadow.current) shadow.current.position.y = -h + 0.06;
  });

  const arms = [[1, 1], [1, -1], [-1, 1], [-1, -1]];
  return (
    <group ref={group} onClick={e => { e.stopPropagation(); onSelect(drone.id); }}
      onPointerOver={() => { document.body.style.cursor = 'pointer'; }} onPointerOut={() => { document.body.style.cursor = ''; }}>
      <group scale={3}>
        <mesh castShadow><boxGeometry args={[0.9, 0.28, 0.9]} /><meshStandardMaterial color={body} roughness={0.5} metalness={0.2} /></mesh>
        <mesh position={[0.5, 0.02, 0]}><boxGeometry args={[0.2, 0.12, 0.3]} /><meshStandardMaterial color={cool} roughness={0.4} /></mesh>
        {arms.map(([x, z], i) => (
          <group key={i}>
            <mesh position={[x * 0.55, 0, z * 0.55]} rotation-y={Math.atan2(x, z)}><boxGeometry args={[0.12, 0.08, 1.4]} /><meshStandardMaterial color={body} roughness={0.6} /></mesh>
            <mesh ref={el => (rotors.current[i] = el)} position={[x * 1.05, 0.2, z * 1.05]}>
              <cylinderGeometry args={[0.55, 0.55, 0.03, 24]} />
              <meshStandardMaterial color={cool} transparent opacity={drone.armed ? 0.45 : 0.85} roughness={0.3} />
            </mesh>
          </group>
        ))}
      </group>
      <mesh ref={stalk}><cylinderGeometry args={[0.06, 0.06, 1, 6]} /><meshBasicMaterial color={cool} transparent opacity={0.45} /></mesh>
      <mesh ref={shadow} rotation-x={-Math.PI / 2}>
        <ringGeometry args={selected ? [3.4, 4.2, 40] : [2.2, 2.6, 32]} />
        <meshBasicMaterial color={cool} transparent opacity={selected ? 0.95 : 0.5} side={THREE.DoubleSide} />
      </mesh>
    </group>
  );
}

/** One drone's planned lanes, drawn once from start to end when the plan arrives (state, not decoration). */
function Lane({ points, color }) {
  const ref = useRef(), t = useRef(0);
  const segments = Math.max(1, points.length - 1);
  useEffect(() => { t.current = prefersReducedMotion() ? 1 : 0; }, [points]);
  useFrame((_, dt) => {
    const geo = ref.current?.geometry; if (!geo) return;
    if (t.current < 1) t.current = Math.min(1, t.current + dt / 1.4);
    geo.instanceCount = Math.max(1, Math.ceil(segments * t.current));
  });
  return <Line ref={ref} points={points} color={color} lineWidth={2.2} />;
}

function PlanOverlay({ plan }) {
  const amber = tokenColor('--color-accent'), bad = tokenColor('--color-bad');
  const loop = pts => [...pts, pts[0]].map(([e, n]) => [e, 0.25, -n]);
  return (
    <group>
      {plan.shell?.length > 2 ? <Line points={loop(plan.shell)} color={amber} lineWidth={2} dashed dashSize={4} gapSize={3} /> : null}
      {(plan.holes || []).map((h, i) => h.length > 2 ? <Line key={i} points={loop(h)} color={bad} lineWidth={1.6} /> : null)}
      {(plan.lanes || []).map(l => l.points.length > 1
        ? <Lane key={plan.key + l.id} points={l.points.map(([e, n]) => [e, l.alt, -n])} color={l.color} /> : null)}
      {(plan.stations || []).map(st => (
        <group key={st.id} position={[st.e, st.alt, -st.n]}>
          <mesh rotation-x={Math.PI / 4} rotation-z={Math.PI / 4}><boxGeometry args={[2.4, 2.4, 2.4]} /><meshStandardMaterial color={st.color} roughness={0.5} /></mesh>
          <Line points={[[0, 0, 0], [0, -st.alt, 0]]} color={st.color} lineWidth={1} dashed dashSize={1.5} gapSize={1.5} />
        </group>
      ))}
    </group>
  );
}

/** Moves each drone's name tag (plain DOM over the canvas) to where the drone is on screen. */
function LabelSync({ anchors, labels }) {
  const v = useMemo(() => new THREE.Vector3(), []);
  useFrame(({ camera, size }) => {
    labels.current.forEach((el, id) => {
      const obj = anchors.current.get(id);
      if (!el || !obj) return;
      v.copy(obj.position); v.y += 7; v.project(camera);
      const hidden = v.z > 1 || Math.abs(v.x) > 1.1 || Math.abs(v.y) > 1.1;
      el.style.visibility = hidden ? 'hidden' : 'visible';
      el.style.transform = `translate3d(${((v.x + 1) / 2) * size.width}px, ${((1 - v.y) / 2) * size.height}px, 0) translate(-50%, -100%)`;
    });
  });
  return null;
}

/** Keeps the camera's look-at point on the requested spot, gliding there once per request. */
function FocusRig({ focus }) {
  const controls = useThree(s => s.controls);
  const goal = useRef(null);
  useEffect(() => { if (focus) goal.current = new THREE.Vector3(...focus.point); }, [focus]);
  useFrame((_, dt) => {
    if (!controls || !goal.current) return;
    const k = prefersReducedMotion() ? 1 : 1 - Math.exp(-dt * 4);
    controls.target.lerp(goal.current, k);
    controls.update();
    if (controls.target.distanceTo(goal.current) < 0.05) goal.current = null;
  });
  return null;
}

export default function Arena({ size = 300, people = [], drones = [], geotags = [], trails = {}, selected, onSelect = () => {}, focus, plan = null, edge = true }) {
  const paper = tokenColor('--color-paper-3');
  const cool = tokenColor('--color-cool');
  const half = size / 2;
  const anchors = useRef(new Map()), labels = useRef(new Map());
  return (
    <div className="arena">
    <Canvas style={{ position: 'absolute', inset: 0 }} shadows dpr={[1, 2]} camera={{ position: [half * 0.95, half * 1.05, half * 1.35], fov: 42, near: 0.5, far: 5000 }}
      onPointerMissed={() => onSelect(null)} aria-label="3D view of the rescue arena">
      <color attach="background" args={[paper]} />
      <fog attach="fog" args={[paper, size * 1.6, size * 4]} />
      <hemisphereLight args={[tokenColor('--color-ink'), tokenColor('--color-paper'), 1.1]} />
      <directionalLight position={[120, 220, 80]} intensity={2.2} castShadow shadow-mapSize={[2048, 2048]}
        shadow-camera-left={-half} shadow-camera-right={half} shadow-camera-top={half} shadow-camera-bottom={-half} />
      <Ground size={size} edge={edge} />
      {plan ? <PlanOverlay plan={plan} /> : null}
      {people.map(p => <Person key={p.name} position={toScene(p.enu)} found={p.found} />)}
      {geotags.map((t, i) => <Geotag key={i} position={toScene(t.enu)} />)}
      {Object.entries(trails).map(([id, pts]) => pts.length > 1 ? (
        <Line key={id} points={pts.map(p => toScene(p.enu, Math.max(0.2, p.alt)))} color={cool} lineWidth={1.5} transparent opacity={0.7} />
      ) : null)}
      {drones.map(d => <Drone key={d.id} drone={d} selected={d.id === selected} onSelect={onSelect} anchors={anchors} />)}
      <LabelSync anchors={anchors} labels={labels} />
      <OrbitControls makeDefault enableDamping={!prefersReducedMotion()} maxPolarAngle={Math.PI / 2.08} minDistance={15} maxDistance={size * 3} />
      <FocusRig focus={focus} />
    </Canvas>
    <div className="arena-labels">
      {drones.map(d => (
        <button key={d.id} type="button" ref={el => { if (el) labels.current.set(d.id, el); else labels.current.delete(d.id); }}
          className={`arena-label ${d.id === selected ? 'is-selected' : ''}`} onClick={() => onSelect(d.id)}>
          <span>{d.label}</span>
          <span className="measured">{d.alt != null ? `${d.alt.toFixed(1)} m` : 'no altitude'}</span>
        </button>
      ))}
    </div>
    </div>
  );
}
