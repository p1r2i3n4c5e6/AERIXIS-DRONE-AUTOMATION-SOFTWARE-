// Networks (2026-12-24): the way from this computer to every drone, found by itself, in the order the data travels:
//   this computer  ->  its router (or cable)  ->  every MK15 and HM30 on it  ->  every address behind the chosen one
// The search runs in the GCS server (backend/netscan.py) while this page is open; while a drone is armed it stays silent.
// Green = answers, yellow = found but not ready yet, red = was here or should be here and does not answer.
import { h, icon, api, badge, toast, store, prefs, confirmDialog, fill } from './core.js';
import { page as connect } from './page-connect.js';
import { openRawFeed } from './detectview.js';
import { openOnboardCal } from './onboardcal.js?v=14';
import { session } from './session.js';

const ICONS = { mk15: 'controller', ground: 'controller', air: 'antenna', pi: 'chip', fc: 'drone', camera: 'camera', drone: 'drone', router: 'router', computer: 'laptop', this: 'laptop', phone: 'phone', device: 'help' };
const KINDS = [['mk15', 'SIYI MK15 controller'], ['ground', 'SIYI HM30 ground unit'], ['air', 'SIYI air unit'], ['pi', 'Drone computer'], ['fc', 'Flight controller'], ['camera', 'Camera'], ['router', 'Router'], ['computer', 'Computer'], ['phone', 'Phone or tablet'], ['device', 'Something else']];
const EQUIPMENT = ['mk15', 'ground', 'drone', 'air', 'pi', 'camera', 'fc'];
const HUBS = ['mk15', 'ground', 'drone'];             // everything else of a drone is behind one of these
const PARTS = ['air', 'pi', 'fc', 'camera'];
const STATUS = { on: ['ok live', 'Connected'], wait: ['wait', 'Connecting'], missing: ['bad', 'Missing'], unknown: ['off', 'Not known yet'] };
const EVERY_MS = 2000;

const dot = (status, quiet) => h('span', { class: `dot ${quiet && status === 'on' ? 'ok' : STATUS[status]?.[0] || 'off'}`, title: STATUS[status]?.[1] || '' });
const ago = s => s == null ? '' : s < 8 ? 'now' : s < 60 ? `${Math.round(s)} s ago` : s < 3600 ? `${Math.round(s / 60)} min ago` : s < 172800 ? `${Math.round(s / 3600)} h ago` : `${Math.round(s / 86400)} days ago`;
const netTitle = n => n.kind === 'siyi' ? 'HM30 cable' : n.type === 'wifi' ? n.ssid || 'Wi-Fi' : n.kind === 'hotspot' ? 'Hotspot of this computer' : /^(enx|usb)/.test(n.device) ? 'USB network' : 'Ethernet cable';
const still = () => document.documentElement.classList.contains('still') || matchMedia('(prefers-reduced-motion: reduce)').matches;

export const page = {
  id: 'networks', title: 'Networks', sub: 'Router, MK15, HM30 and drones', ic: 'router', free: true, group: 'system',
  intro: 'This computer, its router, and every MK15 and HM30 on it. Click one to see all addresses behind it.',
  mount(root) {
    this.net = this.dev = null; this.known = new Set();
    this.scanBtn = h('button', { class: 'btn', onclick: () => this.scan() }, h('span', { html: icon('refresh'), style: { display: 'contents' } }), 'Scan now');
    this.state = h('span', { class: 'nw-state' });
    this.notes = h('div', { class: 'nw-notes' });
    this.lines = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
    this.lines.setAttribute('class', 'nw-lines'); this.lines.setAttribute('aria-hidden', 'true');
    this.cols = ['pc', 'net', 'dev', 'part'].map(area => h('div', { class: `nw-col nw-${area}` }));
    this.rawBtn = h('button', { class: 'btn', 'data-needs': 'camera', title: 'Every drone camera in one window, straight from the cameras', onclick: () => openRawFeed() },
      h('span', { html: icon('camera'), style: { display: 'contents' } }), 'Raw feed');
    this.flow = h('div', { class: 'nw-flow' }, this.lines, ...this.cols);
    root.append(h('div', { class: 'nw-bar' }, this.scanBtn, this.rawBtn, this.state, h('span', { class: 'grow' }),
      h('span', { class: 'nw-legend' }, ...['on', 'wait', 'missing'].map(s => h('span', {}, h('span', { class: `dot ${s === 'on' ? 'ok' : s === 'wait' ? 'warn' : 'bad'}` }), STATUS[s][1])))), this.notes, this.flow);
    new ResizeObserver(() => this.draw()).observe(this.flow);
    document.fonts?.ready.then(() => this.draw());
  },
  shown() { this.at = 0; this.load(); },
  update() { if (window.__page === this.id && Date.now() - (this.at || 0) >= EVERY_MS) this.load(); },
  async scan() {
    this.scanBtn.classList.add('busy');
    try { await api('/api/net/scan', {}); this.at = 0; await this.load(); } catch (e) { toast('Scan not started', e.message, 'warn'); } finally { setTimeout(() => this.scanBtn.classList.remove('busy'), 800); }
  },
  async load() {
    this.at = Date.now();
    try { this.data = await api('/api/net'); } catch (e) { this.state.textContent = e.message; return; }
    this.render();
  },

  // ------------------------------------------------------------------------------------------ choice
  /** The chosen network and device, or the most useful ones: a network with drone equipment first. */
  choose() {
    const nets = this.data.networks, count = n => n.devices.filter(d => EQUIPMENT.includes(d.kind)).length;
    let net = nets.find(n => n.id === this.net);
    if (!net) { net = [...nets].sort((a, b) => count(b) - count(a))[0]; if (count(net || { devices: [] }) || !this.net) this.net = net?.id; }
    const devices = net?.devices || [];
    let dev = devices.find(d => d.id === this.dev) || devices.find(d => d.ip === this.devIp && d.kind !== 'router');
    if (!dev) dev = devices.find(d => EQUIPMENT.includes(d.kind) && d.status !== 'missing') || devices.find(d => EQUIPMENT.includes(d.kind));
    this.dev = dev?.id; this.devIp = dev?.ip;
    return [net, dev];
  },
  pickNet(id) { this.net = id; this.dev = this.devIp = null; this.render(true); },
  pickDev(d) { this.dev = d.id; this.devIp = d.ip; this.renaming = false; this.render(true); if (matchMedia('(max-width:1080px)').matches) this.cols[3].scrollIntoView({ behavior: 'smooth', block: 'start' }); },

  // ---------------------------------------------------------------------------------------- drawing
  render(force) {
    const data = this.data; if (!data) return;
    const [net, dev] = this.choose();
    const scanning = data.scanning || (net && net.scanned_at == null);
    this.scanBtn.classList.toggle('busy', !!data.scanning);
    this.state.textContent = data.paused ? '' : scanning ? 'Searching…' : net?.scanned_at ? `Searched ${ago(data.time - net.scanned_at)}` : '';
    const equipment = data.networks.flatMap(n => n.devices).filter(d => EQUIPMENT.includes(d.kind));
    const badgeEl = document.querySelector('[data-page="networks"] .nav-count');
    if (badgeEl) badgeEl.textContent = equipment.filter(d => d.status !== 'missing' && HUBS.includes(d.kind)).length || '';
    // Redraw only what changed, and never under the mouse button or while something is typed.
    const key = JSON.stringify([data.paused, data.idle, data.way, store.mode, this.net, this.dev, scanning, data.networks.map(n => [n.id, n.own_ip, n.drone_ip, n.clash, n.gateway, n.ssid, n.devices.map(d => [d.id, d.ip, d.kind, d.name, d.label, d.status, d.hint, d.host, d.behind?.map(b => ({ ...b, ms: 0 })), d.drone, d.app, Math.round((d.ms || 0) / 10)])])]);
    if (key === this.key && !force) return;
    const typing = this.cols[3].contains(document.activeElement) && document.activeElement.matches('input,select');
    this.key = typing && !force ? null : key;
    const focused = document.activeElement?.dataset?.key;
    this.renderNotes(data, net);
    this.cols[0].replaceChildren(...this.computer(data));
    this.cols[1].replaceChildren(...this.networks(data, net));
    this.cols[2].replaceChildren(...this.devices(net, dev, scanning));
    if (!typing || force) this.cols[3].replaceChildren(...this.behind(net, dev, scanning));
    if (focused) this.flow.querySelector(`[data-key="${CSS.escape(focused)}"]`)?.focus({ preventScroll: true });
    this.draw();
  },
  renderNotes(data, net) {
    const out = [];
    if (data.paused) out.push(h('div', { class: 'note-line warn' }, h('span', { html: icon('radio') }), h('span', {}, data.paused)));
    if (store.mode === 'sim') out.push(h('div', { class: 'note-line' }, h('span', { html: icon('sim') }), h('span', {}, 'The GCS is in Simulation mode: drones are listed here but not contacted.'),
      h('button', { class: 'btn sm', onclick: () => { connect.setMode('real'); this.render(true); } }, 'Switch to Field mode')));
    // A drone answers on this router, but this computer has no address on its network and could not take one by itself (Windows).
    if (data.way?.offer) out.push(h('div', { class: 'note-line warn' }, h('span', { html: icon('link') }), h('span', {}, 'An HM30 is on this router. This computer needs one more address to reach the drone behind it.'),
      session.data?.local ? h('button', { class: 'btn sm primary', title: 'Asks for administrator rights', onclick: e => this.way(true, e.currentTarget) }, 'Reach it') : null));
    // The operator took that address away here before: the way back.
    else if (data.way?.declined && net?.kind === 'router') out.push(h('div', { class: 'note-line' }, h('span', { html: icon('info') }), h('span', {}, 'Reaching an HM30 on this router is switched off: camera and drone behind it stay out of reach.'),
      session.data?.local ? h('button', { class: 'btn sm', onclick: e => this.way(true, e.currentTarget) }, 'Switch it on') : null));
    const hm30 = net?.devices.find(d => d.port === 'lan' && d.status !== 'missing'), pi = hm30?.behind.find(b => b.kind === 'pi');
    if (hm30 && net.network === '192.168.1.0/24' && prefs.get('nwRange', '') !== net.gateway + net.ssid) out.push(h('div', { class: 'note-line warn' }, h('span', { html: icon('warn') }),
      h('span', {}, h('b', {}, 'Before flying: '), 'this router can give a phone the address 192.168.1.10 or 192.168.1.50. The flight controller and the Raspberry Pi use them, and the drone would lose its flight controller. In the router, set the DHCP range to 192.168.1.100 – 200.'),
      h('button', { class: 'btn sm', onclick: () => { prefs.set('nwRange', net.gateway + net.ssid); this.render(true); } }, 'Done')));
    if (hm30 && net.clash && pi?.reach?.startsWith('192.168.144.')) out.push(h('div', { class: 'note-line warn' }, h('span', { html: icon('warn') }),
      h('span', {}, `The MK15s on this router use ${pi.ip} too, so this drone computer drops out now and then. Give it an address of its own on its onboard panel, for example 192.168.144.24.`)));
    if (net && net.kind === 'router' && net.scanned_at && !data.scanning) {
      const others = net.devices.filter(d => d.status !== 'missing' && d.ip !== net.gateway);
      if (!others.length) out.push(h('div', { class: 'note-line' }, h('span', { html: icon('help') }), h('span', {}, 'Only the router answers. If your MK15 is on this Wi-Fi, the router keeps its devices apart: switch off "client isolation" (or leave the guest network).'),
        h('button', { class: 'btn sm', onclick: () => { location.hash = '#help/mk15'; } }, 'Show how')));
    }
    fill(this.notes, out);
  },
  /** This computer with its address on every network. */
  computer(data) {
    const lines = data.networks.flatMap(n => [[n.own_ip, netTitle(n)], ...(n.drone_ip ? [[n.drone_ip, 'for the HM30 on it']] : [])]);
    return [h('h3', {}, 'This computer'), h('div', { class: 'nw-row nw-this' }, h('span', { class: 'nw-ic', html: icon('laptop') }),
      h('span', { class: 'nw-main' }, h('b', { title: data.computer || '' }, data.computer || 'This computer'),
        ...(lines.length ? lines.map(([ip, what]) => h('small', {}, h('span', { class: 'mono' }, ip), h('span', { class: 'nw-what' }, what))) : [h('small', {}, 'not connected')])))];
  },
  networks(data, net) {
    const items = data.networks.map(n => {
      const equipment = n.devices.filter(d => HUBS.includes(d.kind) && d.status !== 'missing').length;
      const router = n.kind === 'siyi' ? 'straight to this computer' : n.gateway ? `${n.router?.label || ''} ${n.gateway}`.trim() : 'No router';
      return h('button', { class: `nw-row nw-net${n === net ? ' on' : ''}`, 'data-key': 'net:' + n.id, 'data-line': 'net', 'data-status': 'on', 'aria-pressed': String(n === net), onclick: () => this.pickNet(n.id) },
        h('span', { class: 'nw-ic', html: icon(n.kind === 'router' ? 'router' : n.type === 'wifi' ? 'wifi' : 'cable') }),
        h('span', { class: 'nw-main' }, h('b', {}, netTitle(n)), h('small', { class: 'mono', title: n.router?.maker || '' }, router)),
        equipment ? h('span', { class: 'nav-count new', title: `${equipment} MK15 or HM30` }, equipment) : null, h('span', { class: 'dot ok' }));
    });
    const idle = (data.idle || []).map(a => h('div', { class: 'nw-row idle' }, h('span', { class: 'nw-ic', html: icon(a.type === 'wifi' ? 'wifi' : 'cable') }),
      h('span', { class: 'nw-main' }, h('b', {}, a.type === 'wifi' ? 'Wi-Fi' : 'Ethernet'), h('small', {}, a.up ? `${a.name}: no address yet` : a.type === 'wifi' ? 'not connected' : 'no cable')), h('span', { class: 'dot off' })));
    return [h('h3', {}, 'Router or cable'), ...(items.length ? items : [h('p', { class: 'nw-none' }, 'No network. Join the router\'s Wi-Fi or plug in the HM30 cable.')]), ...idle];
  },
  /** The parts behind an MK15 or HM30 at a glance: one small picture each, in the colour of its state. */
  strip(d) {
    const parts = PARTS.map(k => (d.behind || []).find(b => b.kind === k)).filter(Boolean);
    return parts.length ? h('span', { class: 'nw-strip' }, ...parts.map(b => h('span', { 'data-status': b.status, title: `${b.name}: ${(STATUS[b.status]?.[1] || '').toLowerCase()}`, html: icon(ICONS[b.kind]) }))) : null;
  },
  row(d, dev, small) {
    const drone = d.drone || {}, isNew = !this.known.has(d.id);
    this.known.add(d.id);
    const name = d.label || (d.kind === 'device' || d.kind === 'phone' || d.kind === 'computer' ? d.host || d.name : d.name);
    // An MK15 or HM30 shows its address only: beside the drone's badge there is no room for more.
    const info = HUBS.includes(d.kind) && d.status !== 'missing' ? d.ip : [d.ip, d.status === 'missing' ? `seen ${ago(d.age_s < 1e6 && d.seen_at ? this.data.time - d.seen_at : null) || 'never'}` : d.ms != null ? `${d.ms} ms` : ''].filter(Boolean).join(' · ');
    return h('button', { class: `nw-row${d === dev ? ' on' : ''}${small ? ' small' : ''}${isNew && !still() ? ' new' : ''}`, 'data-key': 'dev:' + d.id, 'data-status': d.status, 'data-line': small ? null : 'dev',
      'aria-pressed': String(d === dev), onclick: () => this.pickDev(d) },
      h('span', { class: 'nw-ic', html: icon(ICONS[d.kind] || 'help') }),
      h('span', { class: 'nw-main' }, h('b', {}, name), h('small', { class: 'mono' }, info), d.port === 'lan' ? h('small', {}, 'on the router\'s LAN port') : null, this.strip(d)),
      drone.mission ? badge('In mission', 'info') : drone.armed ? badge('Armed', 'warn') : drone.drone_id ? badge(drone.label || drone.drone_id, drone.heard ? 'ok' : '') : null, dot(d.status, small));
  },
  devices(net, dev, scanning) {
    if (!net) return [h('h3', {}, 'Devices'), h('p', { class: 'nw-none' }, 'Connect this computer to a network first.')];
    const list = net.devices.filter(d => d.kind !== 'this' && !(d.ip === net.gateway && d.kind === 'router'));
    const cable = net.kind === 'siyi', equipment = list.filter(d => EQUIPMENT.includes(d.kind)), ends = equipment.filter(d => HUBS.includes(d.kind));
    const hubs = cable && ends.length ? ends : equipment;      // on the cable the drone's parts are behind its end
    const rest = list.filter(d => !equipment.includes(d));
    const out = [h('h3', {}, cable ? 'On the HM30 cable' : `On ${netTitle(net)}`)];
    if (hubs.length) out.push(...hubs.map(d => this.row(d, dev)));
    else if (scanning) out.push(...[0, 1].map(() => h('div', { class: 'nw-row ghost' }, h('span', { class: 'nw-ic' }), h('span', { class: 'nw-main' }, h('b'), h('small')))));
    else out.push(h('div', { class: 'nw-none' }, h('b', {}, cable ? 'Nothing answers on the cable' : 'No MK15 or HM30 found here'),
      h('p', {}, cable ? 'Switch on the HM30 ground unit and the drone. They appear here by themselves.' : 'MK15: join it to this Wi-Fi, open AERIXIS Link on it and press Start. HM30: plug it into a LAN port of this router. They appear here by themselves.'),
      h('button', { class: 'btn sm', onclick: () => { location.hash = cable ? '#help/hm30' : '#help/mk15'; } }, 'Connection guide')));
    if (rest.length) {
      const box = h('details', { class: 'nw-rest', open: this.restOpen || rest.includes(dev), ontoggle: e => { this.restOpen = e.target.open; this.draw(); } },
        h('summary', {}, `${rest.length} other device${rest.length === 1 ? '' : 's'}`), ...rest.map(d => this.row(d, dev, true)));
      out.push(box);
    }
    return out;
  },

  // ----------------------------------------------------------------------------- what is behind a device
  behind(net, dev, scanning) {
    if (!dev) return [h('h3', {}, 'Behind it'), h('p', { class: 'nw-none' }, scanning ? 'Searching…' : 'Choose an MK15 or HM30 on the left to see every address behind it.')];
    const hub = HUBS.includes(dev.kind), title = dev.label || dev.name || 'Device';
    const head = h('div', { class: 'nw-head' },
      this.renaming ? this.renameForm(dev) : h('div', { class: 'nw-title' }, h('b', {}, title), h('button', { class: 'icon-btn sm', title: 'Give it a name', 'aria-label': 'Rename', onclick: () => { this.renaming = true; this.render(true); this.cols[3].querySelector('input')?.focus(); }, html: icon('pen') })),
      h('small', { class: 'mono' }, [dev.ip, dev.app ? `AERIXIS Link ${dev.app_version || 'running'}` : '', dev.ms != null ? `${dev.ms} ms` : ''].filter(Boolean).join(' · ')));
    const out = [h('h3', {}, hub ? `Everything behind ${title}` : 'This device'), head];
    if (dev.hint) out.push(h('div', { class: `note-line ${dev.status === 'missing' ? 'bad' : 'warn'}` }, h('span', { html: icon(dev.status === 'missing' ? 'warn' : 'info') }), h('span', {}, dev.hint),
      dev.kind === 'mk15' && !dev.app ? h('button', { class: 'btn sm', onclick: () => { location.hash = '#help/mk15'; } }, 'Show how') : null));
    out.push(...(dev.behind || []).map(b => h('div', { class: 'nw-row part', 'data-line': 'part', 'data-status': b.status },
      h('span', { class: 'nw-ic', html: icon(ICONS[b.kind] || 'help') }),
      h('span', { class: 'nw-main' }, h('b', {}, b.name), b.ip || b.detail ? h('small', { class: 'mono' }, [b.ip, b.ms != null ? `${b.ms} ms` : ''].filter(Boolean).join(' · ')) : null,
        b.detail ? h('small', {}, b.detail) : null, b.also?.length ? h('small', { class: 'mono nw-also', title: 'The same device answers here too' }, `also ${b.also.join(', ')}`) : null, b.hint && b.status !== 'on' ? h('small', { class: 'nw-hint' }, b.hint) : null),
      dot(b.status))));
    const actions = this.actions(net, dev);
    if (actions.length) out.push(h('div', { class: 'nw-actions' }, ...actions));
    out.push(this.pairing(dev), h('details', { class: 'nw-more', open: this.moreOpen || !hub, ontoggle: e => { this.moreOpen = e.target.open; } }, h('summary', {}, 'Details'), this.details(net, dev)));
    return out.filter(Boolean);
  },
  renameForm(dev) {
    const input = h('input', { value: dev.label || '', placeholder: dev.name, maxlength: 40, 'aria-label': 'Name' });
    const done = async save => {
      if (save) { try { await api('/api/net/name', { id: dev.id, label: input.value }); } catch (e) { toast('Name not saved', e.message, 'bad'); return; } }
      this.renaming = false; this.at = 0; await this.load(); this.render(true);
    };
    return h('form', { class: 'nw-title', onsubmit: e => { e.preventDefault(); done(true); } }, input, h('button', { class: 'btn sm primary' }, 'Save'), h('button', { class: 'btn sm ghost', type: 'button', onclick: () => done(false) }, 'Cancel'));
  },
  actions(net, dev) {
    const out = [], drone = dev.drone || {}, parts = dev.behind || [];
    const panel = parts.find(b => b.open)?.open || (dev.kind === 'pi' && dev.status === 'on' ? `http://${dev.ip}:8090/` : '');
    const video = parts.find(b => b.video)?.video || (dev.kind === 'camera' && dev.status === 'on' ? `rtsp://${dev.ip}:8554/main.264` : '');
    if (drone.status === 'available' && drone.key) out.push(h('button', { class: 'btn primary', onclick: e => this.connect(drone, e.currentTarget) }, h('span', { html: icon('link'), style: { display: 'contents' } }), `Connect ${drone.drone_id}`));
    if (panel) out.push(h('button', { class: 'btn', 'data-needs': 'onboard', onclick: () => openOnboardCal(new URL(panel).host, drone.drone_id) }, h('span', { html: icon('chip'), style: { display: 'contents' } }), 'Open its panel'));
    if (video) out.push(h('button', { class: 'btn', 'data-needs': 'camera', title: 'This camera, straight from the A8', onclick: () => openRawFeed(video) }, h('span', { html: icon('camera'), style: { display: 'contents' } }), 'Show video'));
    if (dev.kind === 'mk15' && dev.ip === net.gateway && session.data?.local) out.push(h('button', { class: 'btn', title: 'Asks for administrator rights', onclick: e => this.route(dev, e.currentTarget) }, 'Reach the drone\'s own addresses'));
    return out;
  },
  /** First time with a drone: its panel PIN, typed here once (the drone then knows this ground station). */
  pairing(dev) {
    const drone = dev.drone || {};
    if (drone.status !== 'not_paired') return null;
    const pin = h('input', { type: 'password', autocomplete: 'off', placeholder: 'Panel PIN', 'aria-label': 'Panel PIN', maxlength: 32 }), go = h('button', { class: 'btn primary' }, 'Pair');
    return h('form', { class: 'nw-pair', onsubmit: async e => {
      e.preventDefault(); if (!pin.value.trim()) return;
      go.classList.add('busy');
      try { await api('/api/pairing/pin', { pin: pin.value.trim() }); pin.value = ''; toast('Asked the drone', `${drone.drone_id} answers in a few seconds if the PIN is right.`, 'ok'); }
      catch (err) { toast('Not paired', err.message, 'bad'); } finally { go.classList.remove('busy'); }
    } }, h('p', {}, h('b', {}, `${drone.drone_id} does not know this ground station yet.`), ' Enter the PIN of its onboard panel once; after that it connects by itself.'), h('div', { class: 'row' }, pin, go));
  },
  details(net, dev) {
    const kv = [['Address', dev.ip], ['Network card', [dev.maker, dev.mac].filter(Boolean).join(' · ')], ['Name on the network', dev.host], ['Answers', (dev.services || []).join(', ')],
      ['On the drone\'s network', dev.kind === 'mk15' ? '192.168.144.20 (this MK15), 192.168.144.12 (its radio)' : ''], ['Last seen', dev.status === 'missing' ? ago(dev.seen_at ? this.data.time - dev.seen_at : null) || 'never' : 'now'], ['Drone', dev.drone?.drone_id ? `${dev.drone.drone_id}${dev.drone.system_id ? ` · system ${dev.drone.system_id}` : ''}${dev.drone.version ? ` · AERIXIS ${dev.drone.version}` : ''}` : '']].filter(([, v]) => v);
    const kind = h('select', { 'aria-label': 'What it is', onchange: async e => { try { await api('/api/net/name', { id: dev.id, kind: e.target.value }); this.at = 0; await this.load(); this.render(true); } catch (err) { toast('Not saved', err.message, 'bad'); } } },
      ...KINDS.map(([v, t]) => h('option', { value: v, selected: v === dev.kind }, t)));
    if (dev.chosen) kind.append(h('option', { value: 'auto' }, 'Let the scan decide'));
    if (!KINDS.some(([v]) => v === dev.kind)) kind.prepend(h('option', { value: dev.kind, selected: true }, dev.name));
    const mine = dev.port === 'lan' && this.data.way?.mine;
    return h('div', {}, h('dl', { class: 'kv' }, ...kv.flatMap(([k, v]) => [h('dt', {}, k), h('dd', {}, v)])), dev.kind === 'drone' ? null : h('label', { class: 'field' }, 'What it is', kind),
      mine ? h('p', { class: 'nw-mine' }, `To reach this drone, the program gave this computer a second address on ${mine.device}: ${mine.address}. `,
        session.data?.local ? h('button', { class: 'btn sm ghost', onclick: e => this.way(false, e.currentTarget) }, 'Take it away') : null) : null,
      dev.status === 'missing' ? h('button', { class: 'btn sm ghost', onclick: async () => { if (await confirmDialog(`Forget ${dev.label || dev.name}?`, 'It leaves this list. If it answers again it comes back.', { ok: 'Forget' })) { await api('/api/net/forget', { id: dev.id }).catch(e => toast('Not removed', e.message, 'bad')); this.dev = null; this.at = 0; this.load(); } } }, 'Forget this device') : null);
  },
  async connect(drone, button) {
    button.classList.add('busy');
    if (store.mode === 'sim') connect.setMode('real');
    await connect.connectFound({ key: drone.key, drone_id: drone.drone_id }, button);
    this.at = 0; this.load();
  },
  /** This computer's second address, on the drone's own network: only needed while the HM30 is on a router. */
  async way(on, button) {
    if (!on && !(await confirmDialog('Take the second address away?', 'The camera and everything else at 192.168.144.x behind the HM30 can then no longer be reached on this router.', { ok: 'Take it away' }))) return;
    button.classList.add('busy');
    try { const r = await api('/api/access/drone-net', { on }); toast(on ? 'Switched on' : 'Address taken away', r.text, 'ok'); this.at = 0; this.load(); }
    catch (e) { toast('Not changed', e.message, 'warn', 9000); } finally { button.classList.remove('busy'); }
  },
  async route(dev, button) {
    button.classList.add('busy');
    try { const r = await api('/api/access/route', { via: dev.ip }); toast('Route added', r.text, 'ok'); } catch (e) { toast('Not changed', e.message, 'warn', 9000); } finally { button.classList.remove('busy'); }
  },

  // ------------------------------------------------------------------------------------------- lines
  /** Lines along the way: this computer, its networks, the MK15s and HM30s on the chosen one, the parts behind the chosen one. */
  draw() {
    const NS = 'http://www.w3.org/2000/svg', out = [];
    if (!this.flow.offsetWidth || matchMedia('(max-width:1080px)').matches) { this.lines.replaceChildren(); return; }
    // Layout positions, not what is on screen: a row that is just sliding in must not bend the line.
    const at = (el, side) => {
      let x = side === 'r' ? el.offsetWidth : 0, y = Math.min(el.offsetHeight / 2, 28);
      for (let e = el; e && e !== this.flow; e = e.offsetParent) { x += e.offsetLeft; y += e.offsetTop; }
      return [x, y];
    };
    const line = (from, to, status, n) => {
      const [x1, y1] = at(from, 'r'), [x2, y2] = at(to, 'l'), mid = (x1 + x2) / 2;
      // A narrow window puts this computer above its networks: then the line goes down behind them.
      const d = x2 >= x1 ? `M${x1} ${y1} C${mid} ${y1} ${mid} ${y2} ${x2} ${y2}` : `M${x2 + 27} ${y1} L${x2 + 27} ${y2}`, path = document.createElementNS(NS, 'path');
      path.setAttribute('d', d); path.setAttribute('class', `l-${status}`); out.push(path);
      if (status === 'on' && !still()) {
        const p = document.createElementNS(NS, 'circle'), m = document.createElementNS(NS, 'animateMotion');
        p.setAttribute('r', '2.6'); m.setAttribute('dur', '2.4s'); m.setAttribute('repeatCount', 'indefinite'); m.setAttribute('begin', `${(n * 0.37) % 2.4}s`); m.setAttribute('path', d);
        p.append(m); out.push(p);
      }
    };
    const pc = this.cols[0].querySelector('.nw-this'), net = this.cols[1].querySelector('.nw-net.on'), dev = this.cols[2].querySelector('.nw-row.on');
    if (pc) this.cols[1].querySelectorAll('[data-line=net]').forEach((el, i) => line(pc, el, el.dataset.status, i + 5));
    if (net) this.cols[2].querySelectorAll('[data-line=dev]').forEach((el, i) => line(net, el, el.dataset.status, i));
    if (dev) this.cols[3].querySelectorAll('[data-line=part]').forEach((el, i) => line(dev, el, el.dataset.status, i + 3));
    this.lines.replaceChildren(...out);
  },
};
