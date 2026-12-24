// App shell: workspace navigation (coloured icons), theme, notification bell, alert watcher,
// "before you continue" guard between steps, routing.
import { h, $, icon, store, prefs, startPolling, linkUp, isFresh, fill, notes, alertBox, lqClass, kbps } from './core.js';
import { page as connect } from './page-connect.js';
import { page as ready } from './page-readiness.js';
import { page as plan } from './page-plan.js';
import { page as upload } from './page-upload.js';
import { page as live } from './page-live.js';
import { page as logs } from './page-logs.js';
import { page as diagnosis } from './page-diagnosis.js';
import { page as networks } from './page-networks.js';
import { page as settings } from './page-settings.js';
import { page as updates } from './page-updates.js';
import { page as help } from './page-help.js';
import { session, refreshSession } from './session.js';
import { openPalette, setupPalette } from './palette.js';
import { watch, LOG_TOASTS, logToasts } from './alerts.js';
import { startMissionDone } from './missiondone.js';
import { watchEmergency, openEmergency, emergencyShown } from './emergency.js';
import { loadMissions, catalog } from './missions.js';
import { track } from './btlog.js';
import { watchReconcile, autoReconcile } from './autoreconcile.js';
import { mountFlightControls, update as updateFlightControls } from './flightctl.js';
import { onboardCalButton } from './onboardcal.js?v=14';
import { setupAppearance } from './appearance.js?v=1';
import { createAiPlanner } from './aiplanner.js';
import { features, startFeatures } from './features.js';
import { MISSIONS, OPTION_CATALOGUE } from './page-plan.js';

// Three groups in the menu (2026-12-24): the mission from left to right, the tools, and the ground station itself.
const PAGES = [connect, ready, plan, upload, live, logs, diagnosis, networks, settings, updates, help];
const MISSION = PAGES.filter(p => !p.free);
const groupOf = p => p.group || (p.free ? 'tools' : 'steps');
// Each workspace has its own colour (icon, active card, page accents, primary buttons).
const COLOR = { connect: '#4f8df7', ready: '#22b07d', plan: '#9b6cf6', upload: '#f0a12c', live: '#f2556b', logs: '#22b5c9', diagnosis: '#e5484d', networks: '#16a596', settings: '#7d8db0', updates: '#4f8df7', help: '#f0a12c' };
const ICON = { connect: 'link', ready: 'shield', plan: 'map', upload: 'upload', live: 'live', logs: 'doc', diagnosis: 'wave', networks: 'router', settings: 'settings', updates: 'update', help: 'help' };
const tabs = document.body.classList.contains('layout-next');      // GUI 2: tabs on top, no groups

function build() {
  const nav = { steps: $('#steps'), tools: $('#tools') || $('#steps'), system: $('#system') };
  PAGES.forEach((p, i) => {
    const group = groupOf(p);
    nav[group]?.append(h('button', { class: `step${p.free ? ' tool' : ''}`, 'data-page': p.id, style: { '--step': COLOR[p.id] }, title: p.free ? `${p.title}: ${p.sub}` : `Step ${i + 1}: ${p.title}, ${p.sub}`, onclick: () => { location.hash = '#' + p.id; } },
      h('span', { class: 'step-ic', html: icon(ICON[p.id]) }), h('span', {}, h('b', {}, p.title), h('small', {}, p.sub)), group === 'system' ? h('span', { class: 'nav-count' }) : h('span', { class: 'tick', html: icon('check') })));
    const next = PAGES[i + 1] && !PAGES[i + 1].free ? PAGES[i + 1] : null;
    const section = h('section', { class: `page ${p.full ? 'full' : ''}`, id: 'page-' + p.id, style: { '--accent': COLOR[p.id] } });
    if (!p.full && (p.intro || tabs)) section.append(h('div', { class: 'page-intro' }, h('div', { class: 'pi-ic', html: icon(ICON[p.id]) }),
      h('div', {}, h('h2', {}, p.title), p.intro ? h('p', {}, p.intro) : null)));
    const body = h('div');
    section.append(body);
    if (next && !p.full) section.append(p.nextBar = h('div', { class: 'next-bar' }, h('span', { class: 'muted' }, ''),
      h('button', { class: 'btn primary', style: { '--accent': COLOR[next.id] }, onclick: () => { location.hash = '#' + next.id; } }, `Next: ${next.title}`, h('span', { html: icon('arrow') }))));
    $('#pages').append(section);
    p.mount(body);
  });
  // The drone's onboard panel, full window (not a workflow step).
  nav.tools.append(onboardCalButton());
  mountFlightControls($('#flight-controls'));
  // AERIXIS Copilot (2026-11-01): the floating mission-planning chat, on every page.
  // Only when the chat model is installed and switched on (Settings -> Components, 2026-11-12).
  let copilot = null;
  features.on(() => {
    const want = features.active('copilot');
    if (want && !copilot) { copilot = createAiPlanner(plan, { MISSIONS, O: OPTION_CATALOGUE }); document.body.append(copilot.root); }
    else if (!want && copilot) { copilot.root.remove(); copilot = null; }
  });
  $('#foot').innerHTML = '';
  const foot = h('small', { id: 'foot-sub' }, 'Plan locally, execute onboard');
  // Two GUIs of the same app: GUI 1 = menu on the left (/), GUI 2 = tabs on top (/gui2/).
  if (tabs) $('#foot').append(foot, h('button', { class: 'side-btn', onclick: () => { location.hash = '#connect'; } }, 'Configure link ↗'),
    ...PAGES.filter(p => groupOf(p) === 'system').map(p => h('a', { href: '#' + p.id, class: 'side-link', 'data-page': p.id, title: p.sub }, p.title, h('span', { class: 'nav-count' }))));
  else $('#foot').append(foot, h('div', { class: 'side-links' },
    h('a', { href: '#connect', class: 'side-link', title: 'Telemetry link and aircraft' }, 'Configure link'),
    h('a', { href: '/gui2/', class: 'side-link', title: 'Same ground station with tabs on top' }, 'Tabs view')));
}

// ---------- marker of the current page, progress line of the mission ----------
const marker = tabs ? null : h('span', { class: 'nav-marker', 'aria-hidden': 'true' });
function placeMarker() {
  const box = marker?.parentNode, at = box?.querySelector('.step.active');
  if (!marker) return;
  const first = at && !marker.classList.contains('on');      // appears in its place, slides only from page to page
  if (first) marker.style.transition = 'none';
  marker.classList.toggle('on', !!at);
  if (at) marker.style.setProperty('--y', `${at.getBoundingClientRect().top - box.getBoundingClientRect().top + box.scrollTop}px`);
  if (first) { marker.getBoundingClientRect(); marker.style.transition = ''; }
}
function paintProgress() {
  let done = 0;
  while (done < MISSION.length - 1 && MISSION[done].done) done++;
  $('#steps').style.setProperty('--done', done / (MISSION.length - 1));
}

// ---------- routing with a "before you continue" check ----------
let current = null, bypass = false, guarding = false;
async function route() {
  if (guarding) { if (current) history.replaceState(null, '', '#' + current.id); return; }  // one guard pop-up at a time
  // '#settings/hardware' = page and a place inside it.
  const [id, ...rest] = (location.hash || '#connect').slice(1).split('/'), sub = rest.join('/');
  const target = PAGES.find(p => p.id === id) || PAGES[0];
  if (current === target && target.open) { target.open(sub); return; }
  // Never cover the emergency view with the step guard.
  // Diagnosis (free: a tool, not a workflow step) opens from anywhere without the step guard.
  if (current && target !== current && !target.free && !bypass && !emergencyShown() && PAGES.indexOf(target) > PAGES.indexOf(current) && current.leaveWarnings) {
    const items = current.leaveWarnings(store) || [];
    if (items.length) {
      const from = current;
      history.replaceState(null, '', '#' + from.id);           // stay until the operator decides
      guarding = true;
      const go = await alertBox(`Before you leave ${from.title}`, 'Some important items are not finished. You can continue, but check these first:',
        { kind: 'warn', items, ok: `Continue to ${target.title}`, cancel: 'Stay and fix' });
      guarding = false;
      if (go) { bypass = true; location.hash = '#' + target.id + (sub ? '/' + sub : ''); }
      return;
    }
  }
  bypass = false;
  current = target;
  document.querySelectorAll('.page').forEach(s => {
    const on = s.id === 'page-' + target.id;
    s.classList.toggle('active', on); s.classList.toggle('enter', on);
    if (on) setTimeout(() => s.classList.remove('enter'), 700);
  });
  document.querySelectorAll('.step').forEach(s => { const on = s.dataset.page === target.id; s.classList.toggle('active', on); on ? s.setAttribute('aria-current', 'page') : s.removeAttribute('aria-current'); });
  placeMarker();
  const i = PAGES.indexOf(target);
  document.documentElement.style.setProperty('--page', COLOR[target.id]);
  $('#page-wrap').classList.toggle('flush', !!target.full);
  $('#pages').style.height = target.full ? '100%' : '';
  $('#crumb-step').textContent = target.free ? target.sub : `Step ${i + 1} of ${MISSION.length}`;
  $('#crumb-title').textContent = target.title;
  $('#page-wrap').scrollTop = 0;
  window.__page = target.id;
  window.dispatchEvent(new CustomEvent('aerixis:page', { detail: target.id }));   // Operations full window (page-live.js)
  try { target.update?.(store); } catch (e) { console.error(e); }
  target.shown?.();
  target.open?.(sub);
}

const NEXT_TEXT = {
  connect: p => p.done ? 'Link and aircraft are live.' : 'Open the link and add at least one aircraft that answers.',
  ready: p => p.done ? 'Whole swarm is ready to fly.' : 'Some selected checks fail — the reason is shown next to each one.',
  plan: p => p.done ? 'Trees generated and assigned.' : 'Choose a mission, accept its conditions, load a KML area.',
  upload: p => p.done ? 'Mission running or finished.' : 'Upload & validate each tree, then Start.',
  live: () => 'Records, BT execution and geotags are in Logs & data.',
};

// ---------- notification bell ----------
function renderNotes() {
  const unread = notes.unread;
  $('#bell-count').textContent = unread ? (unread > 9 ? '9+' : unread) : '';
  $('#notif-sub').textContent = notes.list.length ? `${notes.list.length} messages` : '';
  if ($('#notif-panel').hidden) return;
  fill($('#notif-list'), notes.list.length ? notes.list.map(n => h('div', { class: `note ${n.kind}` },
    h('span', { class: 'n-dot' }), h('div', {}, h('b', {}, n.title, n.n > 1 ? h('span', { class: 'faint' }, ` ×${n.n}`) : null), n.text ? h('p', {}, n.text) : null),
    h('time', {}, new Date(n.t).toLocaleTimeString([], { hour12: false })))) : [h('p', { class: 'faint', style: { padding: '14px' } }, 'No notifications.')]);
}

// ---------- link state in the top bar: bars, percent, speed, aircraft; a click opens Connect ----------
let pill = null, wasUp = null;
function paintPill(s) {
  const box = $('#status-pill');
  if (!pill) {
    pill = { bars: h('span', { class: 'bars', 'aria-hidden': 'true' }, h('i'), h('i'), h('i'), h('i')), text: h('span'), more: h('span', { class: 'more' }), num: h('span', { class: 'num' }) };
    box.replaceChildren(pill.bars, pill.text, pill.more, pill.num);
    box.title = 'Telemetry link'; box.style.cursor = 'pointer'; box.onclick = () => { location.hash = '#connect'; };
  }
  const up = linkUp(), fresh = s.fleet.filter(isFresh).length, running = s.fleet.filter(d => d.data?.active).length;
  // Link quality % (MAVLink sequence gaps, weakest aircraft) and speed in the top bar (2026-11-19).
  const lq = s.state?.link_quality, tr = s.state?.traffic || {}, kind = !s.stateOk ? 'bad' : up ? lqClass(lq) || 'ok' : 'warn';
  const put = (el, text) => { if (el.textContent !== text) el.textContent = text; };
  pill.bars.dataset.n = !s.stateOk || !up ? 0 : lq == null ? 4 : lq >= 80 ? 4 : lq >= 60 ? 3 : lq >= 40 ? 2 : 1;
  pill.bars.style.setProperty('--b', `var(--color-${kind})`);
  put(pill.text, !s.stateOk ? 'GCS server offline' : up ? (lq != null ? `Link ${lq}%` : 'Link OK') : 'No link');
  put(pill.more, s.stateOk && up ? `↓${kbps(tr.rx_rate)} ↑${kbps(tr.tx_rate)} KB/s` : '');
  put(pill.num, s.stateOk && (up || s.fleet.length) ? `${fresh}/${s.fleet.length} aircraft${running ? `, ${running} flying` : ''}` : '');
  if (wasUp !== null && wasUp !== up) { box.classList.remove('flash'); void box.offsetWidth; box.classList.add('flash'); }
  wasUp = up;
  return running;
}

let ticks = 0;
function tick(s) {
  ticks++;
  try { track(s); } catch (e) { console.error('btlog', e); }
  try { watch(s); } catch (e) { console.error('alerts', e); }
  try { watchEmergency(s); } catch (e) { console.error('emergency', e); }
  try { watchReconcile(s); } catch (e) { console.error('auto reconcile', e); }
  for (const p of PAGES) {
    const visible = window.__page === p.id;
    if (visible || (!p.full && ticks % 5 === 0)) { try { p.update(s); } catch (e) { console.error(p.id, e); } }
    document.querySelector(`.step[data-page="${p.id}"]`)?.classList.toggle('done', !!p.done);
    if (p.nextBar && NEXT_TEXT[p.id]) p.nextBar.firstChild.textContent = NEXT_TEXT[p.id](p);
  }
  paintProgress();
  const running = paintPill(s);
  $('#mode-pill').textContent = store.mode === 'sim' ? 'Simulation' : 'Field operation';
  try { updateFlightControls(s); } catch (e) { console.error('flight controls', e); }
  const sub = document.getElementById('foot-sub');
  if (sub) sub.textContent = `${s.fleet.length} aircraft · ${running} flying · ${s.state?.gateway_detail || 'no link yet'}`;
}

// ---------- menu bar: hide / show ----------
// Wide screens: the menu collapses to an icon rail (choice remembered). Narrow screens (phone,
// tablet): the menu is a drawer over the page, closed after choosing a workspace.
// The menu button lives in the sidebar (next to the logo); the top-bar one is only for narrow
// screens, where the sidebar is hidden until opened.
function setupMenu() {
  const app = $('.app'), buttons = [$('#menu-btn'), $('#side-menu-btn')];
  const narrow = () => matchMedia('(max-width: 860px)').matches;
  const paint = () => {
    const shown = narrow() ? app.classList.contains('side-open') : !app.classList.contains('side-collapsed');
    for (const btn of buttons) { btn.innerHTML = icon('menu'); btn.title = shown ? 'Hide menu' : 'Show menu'; btn.setAttribute('aria-expanded', String(shown)); }
  };
  if (prefs.get('sideCollapsed', false)) app.classList.add('side-collapsed');
  for (const btn of buttons) btn.onclick = e => {
    e.stopPropagation();
    if (narrow()) app.classList.toggle('side-open');
    else { app.classList.toggle('side-collapsed'); prefs.set('sideCollapsed', app.classList.contains('side-collapsed')); }
    paint();
  };
  $('#side-scrim').onclick = () => { app.classList.remove('side-open'); paint(); };
  $('.side')?.addEventListener('click', e => { if (narrow() && e.target.closest('.step,.me,.side-link')) { app.classList.remove('side-open'); paint(); } });
  matchMedia('(max-width: 860px)').addEventListener('change', paint);
  paint();
}

// ---------- About (brand tile) ----------
function openAbout() {
  const dialog = h('dialog', { class: 'glass-dialog', style: { '--c': '#04A9B3' } },
    h('div', { style: { padding: '20px 22px 18px' } },
      h('img', { class: 'about-logo light', src: '/ui/brand/aerixis-logo.svg', alt: 'AERIXIS' }),
      h('img', { class: 'about-logo dark', src: '/ui/brand/aerixis-logo-dark.svg', alt: 'AERIXIS' }),
      h('p', {}, h('b', {}, 'AERIXIS Mission Control'), ' — ground control for flood-rescue drone swarms: plan on this laptop, execute onboard each aircraft.'),
      session.data?.version ? h('p', { class: 'mono' }, `Version ${session.data.version}`) : null,
      h('p', { class: 'muted', style: { fontSize: '12px' } }, 'Built on the open-source AeroStack2 framework (BSD licence) and PX4. Fonts: Host Grotesk and Atkinson Hyperlegible Mono (SIL Open Font License).'),
      h('div', { class: 'row end', style: { marginTop: '14px' } }, h('button', { class: 'btn', onclick: () => { dialog.close(); dialog.remove(); } }, 'Close'))));
  dialog.addEventListener('close', () => dialog.remove());
  document.body.append(dialog);
  dialog.showModal();
}

// ---------- loading splash (ui/js/splash.js): report the real loading steps ----------
const splash = window.AerixisSplash;
function splashSteps() {
  if (!splash) return;
  splash.step('ui', 'ok', `${PAGES.length} pages`);
  splash.step('server', 'run', location.host);
  let serverFails = 0, firstFleet = true, off = null;
  const onTick = s => {
    if (!splash.open) { off?.(); return; }
    if (s.stateOk) splash.step('server', 'ok', location.host);
    else if (session.data?.role === '') { splash.close(); off?.(); }        // another device: the sign-in window is up
    else if (++serverFails >= 8) splash.fail('Ground station server not answering', `${location.host}/api/state does not reply. Start it with start_gcs.sh, then Retry.`);
    else splash.step('server', 'run', 'retrying…');
    if (s.fleetOk && firstFleet) {
      firstFleet = false;
      const fresh = s.fleet.filter(isFresh).length;
      splash.step('fleet', 'ok', s.fleet.length ? `${fresh}/${s.fleet.length} answering · ${linkUp() ? 'link up' : 'no heartbeat'}` : `none added · ${linkUp() ? 'link up' : 'no heartbeat'}`);
    } else if (firstFleet && s.stateOk) splash.step('fleet', 'run', 'polling…');
  };
  off = store.on(onTick);
  splash.step('missions', 'run');
  catalog.listeners.add(function once() {
    catalog.listeners.delete(once);
    const n = catalog.builtin.size, c = catalog.custom.length;
    splash.step('missions', catalog.error ? 'warn' : 'ok', catalog.error ? 'built-in only (' + catalog.error.slice(0, 40) + ')' : `${n} built-in · ${c} custom`);
  });
  if (!window.L) { splash.step('maps', 'warn', 'map library missing'); return; }
  // One imagery tile tells whether online base maps load; offline the browser shows cached tiles only.
  splash.step('maps', 'run', 'checking tiles…');
  const views = document.querySelectorAll('.leaflet-container').length, img = new Image();
  const done = (state, text) => { clearTimeout(t); img.onload = img.onerror = null; splash.step('maps', state, `${views} map views · ${text}`); };
  const t = setTimeout(() => done('warn', 'offline, cached tiles only'), 5000);
  img.onload = () => done('ok', 'imagery online');
  img.onerror = () => done('warn', 'offline, cached tiles only');
  img.src = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/1/0/0?probe=' + Date.now();
}

/** First start on this computer: ask for the hardware, unless something is flying or a page was asked for. */
function firstStart(d) {
  if (d.hardware && !d.hardware.set_up && d.local && d.role === 'admin' && !d.flying?.length && !askedFor && !prefs.get('hardwareLater', false)) location.hash = '#settings/hardware';
}
const askedFor = location.hash.length > 1;

document.addEventListener('DOMContentLoaded', () => {
  setupAppearance({ onResize: () => PAGES.forEach(p => p.map?.resize?.()) });
  $('#bell').innerHTML = icon('bell') + '<span class="count" id="bell-count"></span>';
  $('#bell').onclick = e => { e.stopPropagation(); if ($('#ap-panel')) $('#ap-panel').hidden = true; const p = $('#notif-panel'); p.hidden = !p.hidden; if (!p.hidden) notes.unread = 0; renderNotes(); };
  $('#notif-clear').onclick = () => notes.clear();
  $('#em-btn').innerHTML = icon('warn') + '<span>Emergency</span>';
  $('#em-btn').onclick = () => openEmergency();
  const logSel = h('select', { onchange: e => logToasts.set(e.target.value) }, ...LOG_TOASTS.map(([v, t]) => h('option', { value: v, selected: logToasts.get() === v }, t)));
  $('#notif-set').append(h('span', {}, 'Onboard log lines as pop-ups'), logSel);
  const arSel = h('select', { onchange: e => autoReconcile.set(e.target.value === 'on') },
    h('option', { value: 'on', selected: autoReconcile.get() }, 'Automatic'), h('option', { value: 'off', selected: !autoReconcile.get() }, 'Manual (Reconcile button)'));
  $('#notif-set').after(h('div', { class: 'notif-set' }, h('span', {}, 'Reset after each flight'), arSel));
  $('#notif-panel').addEventListener('click', e => e.stopPropagation());
  document.addEventListener('click', () => { if (!$('#notif-panel').hidden) { $('#notif-panel').hidden = true; } });
  notes.listeners.add(renderNotes);
  build();
  if (marker) {
    $('.side-scroll').prepend(marker);
    new ResizeObserver(placeMarker).observe($('.side-scroll'));
    for (const id of ['#steps', '#tools', '#system']) new ResizeObserver(placeMarker).observe($(id));
  }
  setupMenu();
  const listed = PAGES.map(p => ({ id: p.id, title: p.title, sub: p.sub, ic: ICON[p.id] }));
  $('#brand').onclick = openAbout;
  if ($('#finder')) { $('#finder').append(h('span', { html: icon('search'), style: { display: 'contents' } }), h('span', {}, 'Search'), h('kbd', {}, /Mac/.test(navigator.platform) ? '⌘ K' : 'Ctrl K')); $('#finder').onclick = () => openPalette(listed); }
  setupPalette(listed);
  window.addEventListener('hashchange', route);
  store.on(tick);
  route();
  renderNotes();
  splashSteps();
  refreshSession().then(d => d && firstStart(d));   // account, hardware, update (session.js)
  startPolling();
  startFeatures();
  startMissionDone();   // mission completion pop-ups (missiondone.js)
  loadMissions();
});
