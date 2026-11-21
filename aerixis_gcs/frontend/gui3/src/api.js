// The same backend calls GUI 1 and GUI 2 make (backend/server.py); no flight logic lives here.
import { useEffect, useRef, useState } from 'react';

export async function api(path, body) {
  const options = body === undefined ? {} : {
    method: 'POST', headers: { 'Content-Type': 'application/json', 'X-AS2-GCS': '1' }, body: JSON.stringify(body) };
  const response = await fetch(path, options);
  let data = {};
  try { data = await response.json(); } catch { /* empty body */ }
  if (!response.ok || data.error) throw new Error(data.error || `${path}: HTTP ${response.status}`);
  return data;
}

/** Poll a GET endpoint. Returns {data, error, loading}: every region that loads data draws all three. */
export function usePoll(path, ms = 1000) {
  const [state, setState] = useState({ data: null, error: null, loading: true });
  const alive = useRef(true);
  useEffect(() => {
    alive.current = true;
    let timer;
    const tick = async () => {
      try {
        const data = await api(path);
        if (alive.current) setState({ data, error: null, loading: false });
      } catch (error) {
        if (alive.current) setState(s => ({ data: s.data, error, loading: false }));
      }
      if (alive.current) timer = setTimeout(tick, ms);
    };
    tick();
    return () => { alive.current = false; clearTimeout(timer); };
  }, [path, ms]);
  return state;
}

export const rescueOf = d => d?.data?.ros?.rescue?.data || null;
export const linksOf = d => d?.data?.ros?.links || {};
export const isFresh = d => d?.connection === 'CONNECTED' && !!d?.fresh;

/** Metres east/north of an origin, the flat-earth approximation the arena itself uses. */
export function toEnu(origin, lat, lon) {
  const k = 111320, c = Math.max(0.01, Math.cos(origin.lat * Math.PI / 180));
  return [(lon - origin.lon) * k * c, (lat - origin.lat) * k];
}

/** Resolve a CSS colour token (oklch included) to a hex string three.js understands. */
const tokenCache = new Map();
export function tokenColor(name) {
  if (tokenCache.has(name)) return tokenCache.get(name);
  const value = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const canvas = document.createElement('canvas'); canvas.width = canvas.height = 1;
  const ctx = canvas.getContext('2d', { willReadFrequently: true });
  ctx.fillStyle = value || 'grey'; ctx.fillRect(0, 0, 1, 1);
  const [r, g, b] = ctx.getImageData(0, 0, 1, 1).data;
  const hex = '#' + [r, g, b].map(v => v.toString(16).padStart(2, '0')).join('');
  tokenCache.set(name, hex);
  return hex;
}

export const prefersReducedMotion = () =>
  typeof window !== 'undefined' && window.matchMedia?.('(prefers-reduced-motion: reduce)').matches;

/** What each mission step means, in words (the same list GUI 1 uses on its Operations page). */
export const STEP_WORDS = {
  SurveyWaypoint: 'Flying survey lane', ApproachOverhead: 'Approaching person', GeotagOverhead: 'Geotagging person',
  DropPayload: 'Releasing payload', TrackTarget: 'Tracking person', OrbitTarget: 'Orbiting person', ReturnToLaunch: 'Returning to launch',
  ManagedTakeoff: 'Taking off', ManagedLand: 'Landing', PauseCoverage: 'Holding', ResumeCoverage: 'Resuming search', ScanArea: 'Watching area',
  SetSearchArea: 'Loading search area', SetGimbalSearch: 'Gimbal to search pose', ReleaseTargetLock: 'Releasing camera lock', RequestRecovery: 'Recovery hold',
};
