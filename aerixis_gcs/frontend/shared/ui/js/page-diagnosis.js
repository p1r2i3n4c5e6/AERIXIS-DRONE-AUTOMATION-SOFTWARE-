// Diagnosis (2026-11-12): every technical problem the GCS knows about, in plain words.
// One section for the ground station (server, telemetry radio, safety switch, Copilot model, the
// last commands sent) and one per drone. Each item says what is wrong in simple words, how to fix
// it, and underneath the technical detail (check, value, source) for whoever repairs it.
// Nothing here commands a drone, except the Arm test button (the same as the menu's Arm all).
import { h, icon, api, store, toast, fill, isFresh, linksOf, rescueOf, card, badge, linkUp } from './core.js';
import { flatChecks, errorsOf } from './preflight.js';
import { problems } from './dronecard.js';
import { armAll } from './flightctl.js';

// What a failing check means, in words a pilot understands (the fix comes from the check itself).
const PLAIN = {
  radio: 'The ground station hears nothing on the telemetry radio.',
  hb: 'This drone is not talking on the telemetry radio.',
  link: 'The drone\'s onboard computer is not answering.',
  lock: 'The drone is locked after its last flight and will not start a new mission.',
  flight: 'The drone is set to watch only: it will not fly missions.',
  motion: 'The drone is in bench mode: it will not move.',
  as2: 'Part of the drone software (AERIXIS core) is not running.',
  health: 'The drone software says the drone is not safe to fly.',
  xrce: 'The onboard computer gets no data from the flight controller.',
  pre: 'The flight controller will not arm: a pre-flight check fails.',
  sensors: 'A sensor on the flight controller is not healthy.',
  fs: 'The flight controller is in a failsafe.',
  bat: 'The battery is too low for a mission.',
  fix: 'The drone has no GPS position yet.',
  hdop: 'The GPS position is weak.',
  jam: 'The GPS signal is being jammed.',
  pos: 'The drone does not know where it is.',
  mesh: 'The drones cannot hear each other on the mesh radio.',
  sep: 'Two drones are standing too close together.',
  cam: 'The camera or the person tracker is not working.',
  gimbal: 'The gimbal does not report its angle.',
  servo: 'The payload release is not running.',
  payload_loaded: 'The package is not confirmed as loaded.',
  guardian: 'The emergency guardian (RTL / land without the drone software) is not ready.',
};
const SOURCE = { LINK: 'The link to this drone reports an error.', AERIXIS: 'The drone software reports a problem.',
  FC: 'The flight controller reports a problem.', GPS: 'GPS problem.', PX4: 'Message from the flight controller (PX4).' };
const RANK = { bad: 0, warn: 1, info: 2, ok: 3 };

export const page = {
  id: 'diagnosis', title: 'Diagnosis', sub: 'Problems in plain words', ic: 'shield', free: true,
  intro: 'Every problem the ground station can see, in simple words, with how to fix it. The technical detail is underneath each item.',
  mount(root) {
    this.root = root; this.filter = 'problems'; this.llm = null;
    this.hero = h('section', { class: 'dg-hero' });
    this.tabs = h('div', { class: 'tabs', style: { margin: 0 } }, ...[['problems', 'Problems only'], ['all', 'Everything checked']].map(([id, t]) =>
      h('button', { 'data-f': id, class: id === this.filter ? 'active' : '', onclick: () => { this.filter = id; this.paintTabs(); this.update(store); } }, t)));
    this.list = h('div', { class: 'dg-list' });
    root.append(this.hero, h('div', { class: 'row', style: { margin: '14px 0 10px', gap: '8px', flexWrap: 'wrap' } }, this.tabs, h('span', { style: { flex: 1 } }),
      h('button', { class: 'btn sm', title: 'Copy the whole report as text (to send to whoever repairs it)', onclick: () => this.copy() }, h('span', { html: icon('doc') }), 'Copy report'),
      h('button', { class: 'btn sm', title: 'Arm every drone to test that it connects and arms (asks first)', onclick: () => armAll(true) }, h('span', { html: icon('power') }), 'Arm test'),
      h('button', { class: 'btn sm primary', title: 'Ask the Copilot to explain the problems', onclick: () => this.askCopilot() }, h('span', { html: icon('ai') }), 'Explain with Copilot')),
      this.list);
  },
  paintTabs() { this.tabs.querySelectorAll('button').forEach(b => b.classList.toggle('active', b.dataset.f === this.filter)); },
  shown() { this.pollLlm(); },
  async pollLlm() {
    if (this.llmAt && Date.now() - this.llmAt < 15000) return;
    this.llmAt = Date.now();
    try { this.llm = await api('/api/llm/status'); } catch (e) { this.llm = { unreachable: e.message }; }
    this.update(store);
  },

  /** Ground-station items: [{state, title, fix, tech}] */
  gcsItems(s) {
    const out = [], st = s.state || {}, conn = st.connection || {};
    const add = (state, title, fix, tech) => out.push({ state, title, fix, tech });
    if (!s.stateOk) add('bad', 'The ground station server does not answer.', 'Start it again with start_gcs.sh (or the desktop icon), then reload this page.', '/api/state not answering');
    else add('ok', 'Ground station server is running.', '', `${location.host}`);
    if (s.stateOk) {
      if (!linkUp()) add('bad', 'No drone is heard on the telemetry radio.', 'Check that the radio is plugged in and powered, then open the link on the Connect page (port and baud).',
        `heartbeat age ${st.heartbeat_age != null ? Math.round(st.heartbeat_age) + ' s' : 'never'} · ${conn.type || 'no link'} ${conn.target || conn.listen_port || ''}`);
      else add('ok', 'The telemetry radio link is up.', '', st.gateway_detail || '');
    }
    if (!s.fleet.length) add('bad', 'No drone has been added yet.', 'Add the drones on the Connect page.', 'fleet empty');
    const offline = s.fleet.filter(d => !isFresh(d));
    if (offline.length) add('bad', `${offline.length === 1 ? 'One drone is' : offline.length + ' drones are'} not answering: ${offline.map(d => d.label || d.drone_id).join(', ')}.`,
      'Power on the drone and its onboard computer; check its radio. It is left out of new plans until it answers.', offline.map(d => `${d.drone_id}: ${d.connection}${d.error ? ' · ' + d.error : ''}`).join(' | '));
    if (st.safety_safe !== false) add('info', 'The Safety switch is SAFE: missions cannot start.', 'Switch it to READY in the menu when you want to start.', 'safety_safe = true');
    const now = Date.now() / 1000, names = sid => (s.fleet.find(d => String(d.endpoint || '') === 'mavlink://' + sid)?.label) || `system ${sid}`;
    for (const [sid, c] of Object.entries(st.arm_cmds || {})) {
      if (now - c.t > 300) continue;
      if (c.state === 'refused') add('bad', `${names(sid)} refused to ${c.action === 'ARM' ? 'arm' : 'disarm'} (${c.reason || 'refused'}).`,
        c.action === 'ARM' ? 'Look at the flight controller items of this drone below: a pre-flight check is failing.' : 'It is probably still flying: land it first.', `MAV_CMD_COMPONENT_ARM_DISARM result ${c.result}`);
      if (c.state === 'no-answer') add('bad', `${names(sid)} did not answer the ${c.action === 'ARM' ? 'arm' : 'disarm'} command.`, 'Weak radio link, or the drone software is not running.', `${c.attempts} attempts, no COMMAND_ACK`);
    }
    for (const [sid, c] of Object.entries(st.emergency || {})) {
      if (now - c.t > 600) continue;
      if (c.state === 'no-ack' || c.state === 'refused') add('bad', `${names(sid)}: the ${c.action} command was ${c.state === 'no-ack' ? 'not acknowledged' : 'refused'}.`,
        'Check the radio link; if the drone is flying, use the RC transmitter.', `command ${c.command} · ${c.state} · result ${c.result ?? '—'}`);
    }
    for (const [sid, c] of Object.entries(st.mode_cmds || {})) {
      if (now - c.t > 300 || !['refused', 'no-answer'].includes(c.state)) continue;
      add('warn', `${names(sid)}: flight mode ${c.mode} ${c.state === 'refused' ? 'was refused' : 'got no answer'}.`,
        c.mode === 'OFFBOARD' ? 'The drone software must be running to fly Offboard.' : 'Position and altitude hold need RC sticks (or a joystick) and a valid position.', `DO_SET_MODE · ${c.state} · result ${c.result ?? '—'}`);
    }
    const llm = this.llm;
    if (llm) {
      if (llm.unreachable) add('warn', 'The Copilot chat cannot be reached.', 'Instant plan still works. Restart the ground station if the chat is needed.', llm.unreachable);
      else if (!llm.installed) add('info', 'The Copilot chat model is not installed.', 'Instant plan and Step-by-step still work.', '~/aerixis_llm missing');
      else if (llm.error && !llm.ready) add('warn', 'The Copilot model had a problem starting.', 'Send the message again: it restarts by itself (on the CPU if the GPU is full).', llm.error);
      else if (llm.ready && llm.gpu_layers === 0) add('info', 'The Copilot runs on the CPU (the simulator uses the GPU memory).', 'Answers are slower; nothing to fix.', 'gpu_layers 0');
      else if (llm.ready) add('ok', 'Copilot chat model is ready.', '', `${llm.model || ''} ${llm.gpu_layers != null ? '· ' + llm.gpu_layers + ' GPU layers' : ''}`);
    }
    return out;
  },

  /** Items of one drone. */
  droneItems(d) {
    const out = [], seen = new Set();
    // A drone that does not answer fails every check behind the link: show the cause, not the echo.
    const silent = !isFresh(d), ROOT = new Set(['radio', 'hb', 'link']);
    let hidden = 0;
    for (const c of flatChecks(d)) {
      if (c.state === 'na') continue;
      if (silent && !ROOT.has(c.key)) { if (c.state !== 'ok') hidden += 1; continue; }
      const state = c.state === 'ok' ? 'ok' : c.need && c.state === 'bad' ? 'bad' : 'warn';
      out.push({ state, title: state === 'ok' ? `${c.label}: OK` : (PLAIN[c.key] || c.label), fix: c.why, tech: `${c.group} · ${c.label}: ${c.value ?? '—'}` });
      seen.add(c.why);
    }
    if (hidden) out.push({ state: 'info', title: `${hidden} more check${hidden > 1 ? 's' : ''} cannot be read until this drone answers.`,
      fix: 'Fix the link first; the rest is checked again by itself.', tech: 'no fresh status reply: flight controller, GPS, camera and software checks are unknown' });
    for (const [src, text, kind] of problems(d)) {
      if ([...seen].some(w => w && w.includes(text))) continue;
      out.push({ state: kind === 'bad' ? 'bad' : 'warn', title: SOURCE[src] || src, fix: src === 'PX4' ? `"${text}"` : text, tech: `${src}: ${text}` });
    }
    for (const e of errorsOf(d)) {
      const text = e.replace(/^\w+: /, '');
      if (!out.some(i => i.tech.includes(text) || (i.fix || '').includes(text))) out.push({ state: 'bad', title: 'Recent error', fix: e, tech: e });
    }
    const ex = d.data?.execution || {};
    if (ex.state && /FAIL|ABORT|CANCEL/i.test(ex.state)) out.push({ state: 'warn', title: `The last mission ended ${String(ex.state).toLowerCase()}.`,
      fix: ex.detail ? `Reason: ${ex.detail}` : 'See Logs & data for the behaviour-tree log of that flight.', tech: `execution ${ex.state}${ex.detail ? ' · ' + ex.detail : ''}` });
    const r = rescueOf(d) || {};
    if (r.vehicle?.armed) out.push({ state: 'info', title: 'The motors are armed.', fix: d.data?.active ? 'It is flying a mission.' : 'Disarm it (menu: Disarm all) if it should not be.', tech: 'vehicle.armed = true' });
    return out.sort((a, b) => RANK[a.state] - RANK[b.state]);
  },

  update(s) {
    if (!this.root || window.__page !== 'diagnosis') { this.done = true; return; }
    this.pollLlm();
    const sections = [{ id: 'gcs', title: 'Ground station', sub: 'server, radio, safety switch, Copilot', ic: 'link', items: this.gcsItems(s) },
      ...s.fleet.map(d => ({ id: d.drone_id, title: d.label || d.drone_id, sub: `${d.drone_id} · ${d.endpoint || ''}`, ic: 'drone', items: this.droneItems(d) }))];
    this.sections = sections;
    const count = k => sections.reduce((n, sec) => n + sec.items.filter(i => i.state === k).length, 0);
    const bad = count('bad'), warn = count('warn');
    fill(this.hero, [h('div', { class: `dg-ic ${bad ? 'bad' : warn ? 'warn' : 'ok'}`, html: icon(bad ? 'warn' : warn ? 'shield' : 'check') }),
      h('div', {}, h('h2', {}, bad ? `${bad} problem${bad > 1 ? 's' : ''} to fix` : warn ? 'No blocking problem' : 'Everything looks fine'),
        h('p', {}, bad ? `Fix the red items first. ${warn ? `${warn} warning${warn > 1 ? 's' : ''} too.` : ''}`
          : warn ? `${warn} warning${warn > 1 ? 's' : ''}: the drones can fly, but read them.` : 'No problem found on the ground station or any drone.'))]);
    fill(this.list, sections.map(sec => {
      const shown = this.filter === 'all' ? sec.items : sec.items.filter(i => i.state !== 'ok');
      const b = sec.items.filter(i => i.state === 'bad').length, w = sec.items.filter(i => i.state === 'warn').length;
      return card({ title: sec.title, sub: sec.sub, ic: sec.ic, accent: b ? 'coral' : w ? 'amber' : 'green',
        right: badge(b ? `${b} problem${b > 1 ? 's' : ''}` : w ? `${w} warning${w > 1 ? 's' : ''}` : 'OK', b ? 'bad' : w ? 'warn' : 'ok') },
      shown.length ? h('div', { class: 'dg-items' }, ...shown.map(i => h('div', { class: `dg-item ${i.state}` },
        h('span', { class: 'dg-dot' }),
        h('div', {}, h('b', {}, i.title), i.fix ? h('p', {}, i.fix) : null, i.tech ? h('small', { class: 'dg-tech' }, i.tech) : null))))
        : h('p', { class: 'faint', style: { margin: 0 } }, 'Nothing to report.'));
    }));
    this.done = !bad;
  },

  report() {
    const lines = [`AERIXIS diagnosis ${new Date().toLocaleString()}`];
    for (const sec of this.sections || []) {
      lines.push('', `## ${sec.title} (${sec.sub})`);
      for (const i of sec.items.filter(x => x.state !== 'ok')) lines.push(`- [${i.state.toUpperCase()}] ${i.title}${i.fix ? ' — ' + i.fix : ''}${i.tech ? ' (' + i.tech + ')' : ''}`);
      if (!sec.items.some(x => x.state !== 'ok')) lines.push('- OK');
    }
    return lines.join('\n');
  },
  async copy() {
    try { await navigator.clipboard.writeText(this.report()); toast('Report copied', 'Paste it in a message to whoever repairs the drone.', 'ok'); }
    catch { toast('Copy not allowed by the browser', 'Select the text on the page instead.', 'warn'); }
  },
  askCopilot() {
    const fab = document.querySelector('.copilot-fab');
    if (!document.querySelector('.copilot.open')) fab?.click();
    const box = document.querySelector('.copilot .ai-input');
    if (box) { box.value = 'Explain the problems on the Diagnosis page and how to fix each one.'; box.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true })); }
  },
};
