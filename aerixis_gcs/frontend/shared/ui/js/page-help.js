// Help desk (2026-12-24): what is wrong with the connection right now, step-by-step guides per link, the two Android apps
// and a support report without secrets. The checks come from the server (backend/helpdesk.py) and only read.
import { h, icon, api, toast, store, fill } from './core.js';
import { page as connect } from './page-connect.js';
import { session } from './session.js';

const STATE = { ok: 'ok', wait: 'warn', bad: 'bad', info: 'off' };
// Measured on 2026-12-24: the open Wi-Fi settings of the computer let its Wi-Fi card search every 6 to 15 seconds, and the video stopped.
const STEADY = 'Video stops every few seconds? Close the Wi-Fi settings window of this computer: it searches for networks all the time. Best is a LAN cable from this computer to the router.';
// A guide: id, title, needs (hardware function), who it is for, the chain drawn on top, the steps, good to know.
const GUIDES = [
  { id: 'hm30', title: 'HM30 by cable', needs: 'hm30', ic: 'antenna', sub: 'Longest range, on this computer or your router', chain: [['laptop', 'This computer', '192.168.144.30'], ['cable', 'LAN cable'], ['antenna', 'HM30 ground unit', '.12'], ['radio'], ['antenna', 'Air unit', '.11'], ['chip', 'Drone computer', '.20'], ['camera', 'A8 mini', '.25']],
    steps: ['Switch on the drone and the HM30 ground unit, and wait until the ground unit shows its link.', 'Connect the LAN cable of the ground unit to this computer. A USB-to-LAN adapter works too.',
      ['Give this computer\'s Ethernet port a fixed address: ', h('code', {}, '192.168.144.30'), ', mask ', h('code', {}, '255.255.255.0'), ', gateway empty.'],
      { windows: 'Windows: Settings, Network & internet, Ethernet, IP assignment, Edit, Manual, IPv4 on.', linux: 'Ubuntu: Settings, Network, the gear beside the wired connection, IPv4, Manual.' },
      ['Open ', h('a', { href: '#networks' }, 'Networks'), '. The HM30 appears with the air unit, the drone computer and the camera behind it.'], 'Press Connect. The first time, enter the PIN of the drone\'s panel once.'],
    know: ['MK15s on a router? Plug the HM30 into a LAN port of the same router and skip step 3: the program gives this computer the drone address by itself (Windows asks once). The HM30 then appears beside the MK15s.', 'Wi-Fi may stay on for the internet. Only one adapter may use 192.168.144.x.', STEADY, 'Nothing appears? Try the cable in another port, then "Scan now".'] },
  { id: 'mk15', title: 'MK15 on your router', needs: 'mk15', ic: 'router', sub: 'Several drones, no cables', chain: [['laptop', 'This computer'], ['wifi', 'Wi-Fi or cable'], ['router', 'Your router'], ['wifi', 'Wi-Fi'], ['controller', 'MK15 with AERIXIS Link'], ['radio'], ['antenna', 'Air unit'], ['chip', 'Drone computer', '.21 to .23'], ['camera', 'Camera', '.26 to .28']],
    steps: ['Join this computer to the router, by Wi-Fi or cable.', 'On the MK15 open the Android settings and join the same Wi-Fi. Leave its own hotspot off and pull out any USB cable.',
      ['Install the app AERIXIS Link on the MK15: use ', h('b', {}, 'Offer it to the MK15'), ' below.'], ['Open AERIXIS Link, press ', h('b', {}, 'Find them for me'), ', then ', h('b', {}, 'Start'), '. Leave it running.'],
      ['Open ', h('a', { href: '#networks' }, 'Networks'), ', choose the router, then the MK15. Its dot turns green when the drone answers.'], 'Press Connect. The first time, enter the PIN of the drone\'s panel once.'],
    know: [STEADY, 'MK15 not in the list? Switch off "client isolation", "AP isolation" or the guest network in the router: it keeps devices apart.', 'Give every MK15 a fixed address in the router ("address reservation"), so it is always found again.',
      'The router must not use 192.168.144.x itself. With an HM30 plugged into it and 192.168.1.x, set its DHCP range to 192.168.1.100 – 200: the drone uses .10 and .50.', 'Behind an MK15 a drone computer must not use .11, .12 or .20: the radio uses them. Use .21, .22 or .23.', 'Everybody on this Wi-Fi reaches the drones: use a password that only your team has.'] },
  { id: 'hotspot', title: 'MK15 hotspot', needs: 'mk15', ic: 'wifi', sub: 'One drone, no router', chain: [['laptop', 'This computer'], ['wifi', 'Wi-Fi'], ['controller', 'MK15 hotspot', '192.168.43.1'], ['radio'], ['antenna', 'Air unit'], ['chip', 'Drone computer', '.21'], ['camera', 'Camera', '.26']],
    steps: ['On the MK15 switch on the hotspot in the Android settings, 2.4 GHz.', 'Join this computer to that Wi-Fi. It has no internet then, unless a phone is connected by USB.', 'Open AERIXIS Link on the MK15 and press Start.',
      ['Open ', h('a', { href: '#networks' }, 'Networks'), '. The MK15 appears as the router of this network, with the drone behind it.'], 'Press Connect.'],
    know: ['Good for one MK15. For two or more use a router.', 'Without the app: "Reach the drone\'s own addresses" on the Networks page sends everything for 192.168.144.x through the MK15. It asks for administrator rights and lasts until the Wi-Fi reconnects.'] },
  { id: 'mk15usb', title: 'MK15 by USB', needs: 'mk15', ic: 'cable', sub: 'Telemetry only, no video', chain: [['laptop', 'This computer'], ['cable', 'USB cable'], ['controller', 'MK15 upgrade port'], ['radio'], ['antenna', 'Air unit, UART'], ['chip', 'Drone computer']],
    steps: ['Connect the upgrade port of the MK15 to this computer by USB.', 'On the drone the UART of the air unit must be wired to the drone computer.', ['Open ', h('a', { href: '#connect' }, 'Connect'), ', choose the serial link and the port of the MK15, 230400 baud. The same baud rate must be set in the SIYI app and on the drone.'], 'Press Open link.'],
    know: ['While this cable is in, the MK15 switches off its network: no video and no AERIXIS Link.', 'On Ubuntu the port is /dev/ttyACM0, on Windows a COM port.'] },
  { id: 'radio', title: 'USB telemetry radio', needs: 'radio', ic: 'radio', sub: '433 or 915 MHz pair', chain: [['laptop', 'This computer'], ['cable', 'USB'], ['radio', 'Radio'], ['radio'], ['radio', 'Radio on the drone'], ['chip', 'Drone computer']],
    steps: ['Plug the radio into this computer.', ['Open ', h('a', { href: '#connect' }, 'Connect'), ', choose the serial link, the port of the radio and its baud rate, usually 57600.'], 'Press Open link. The heartbeat appears within a few seconds.'],
    know: ['Too slow for video. Missions and telemetry work.', { windows: 'No COM port? Install the driver of the USB chip (CP210x, CH340 or FTDI) from its maker\'s site.', linux: 'No access to the port? Press "Allow it" beside USB radio in the check above.' }] }];

export const page = {
  id: 'help', title: 'Help desk', sub: 'Connection check and guides', ic: 'help', free: true, group: 'system', intro: '',
  mount(root) {
    this.checks = h('div', { class: 'hd-checks' });
    this.again = h('button', { class: 'btn', onclick: () => this.scan() }, h('span', { html: icon('refresh'), style: { display: 'contents' } }), 'Check again');
    this.guideTabs = h('div', { class: 'hd-tabs', role: 'tablist' }); this.guide = h('div', { class: 'hd-guide' }); this.apps = h('div', { class: 'hd-apps' });
    root.append(h('section', { class: 'set-sec' }, h('div', { class: 'set-head row' }, h('div', {}, h('h3', {}, 'Connection check'), h('p', {}, 'From this computer to the drone, in the order the data travels.')), h('span', { class: 'grow' }), this.again), this.checks),
      h('section', { class: 'set-sec' }, h('div', { class: 'set-head' }, h('h3', {}, 'How to connect')), this.guideTabs, this.guide),
      h('section', { class: 'set-sec' }, h('div', { class: 'set-head' }, h('h3', {}, 'Apps')), this.apps),
      h('section', { class: 'set-sec' }, h('div', { class: 'set-head row' }, h('div', {}, h('h3', {}, 'Support report'), h('p', {}, 'One file with the checks above, the network list and the last messages. Passwords, tokens and full card numbers are left out.')), h('span', { class: 'grow' }),
        h('a', { class: 'btn', href: '/api/help/report', download: '' }, h('span', { html: icon('download'), style: { display: 'contents' } }), 'Save report'))));
    this.showGuide(GUIDES.find(g => session.has(g.needs))?.id || 'hm30');
    session.on(() => this.tabsPaint());
  },
  open(sub) { if (GUIDES.some(g => g.id === sub)) { this.showGuide(sub); requestAnimationFrame(() => this.guideTabs.scrollIntoView({ behavior: 'smooth', block: 'start' })); } },
  shown() { this.at = 0; this.load(); this.loadApps(); },
  update() { if (window.__page === this.id) { if (Date.now() - (this.at || 0) > 4000) this.load(); if (this.lan?.apps_open && Date.now() - (this.lanAt || 0) > 5000) this.loadApps(); } },
  async scan() { this.again.classList.add('busy'); await api('/api/net/scan', {}).catch(() => {}); this.at = 0; await this.load(); setTimeout(() => this.again.classList.remove('busy'), 1200); },

  // ---------------------------------------------------------------------------------------------- checks
  async load() {
    this.at = Date.now();
    let list; try { list = (await api('/api/help')).checks; } catch (e) { fill(this.checks, [h('p', { class: 'muted' }, e.message)]); return; }
    const key = JSON.stringify(list); if (key === this.key) return; this.key = key;
    this.checks.replaceChildren(...list.map(c => h('div', { class: `hd-check ${c.state}` }, h('span', { class: `dot ${STATE[c.state] || 'off'}` }), h('b', {}, c.title), h('span', {}, c.text),
      c.fix ? h('button', { class: 'btn sm', onclick: e => this.fix(c.fix.action, e.currentTarget) }, c.fix.label) : h('span'))));
  },
  async fix(action, button) {
    if (action.startsWith('guide:')) { location.hash = '#help/' + action.slice(6); return; }
    if (action === 'field') { connect.setMode('real'); this.at = 0; setTimeout(() => this.load(), 600); return; }
    if (['pair', 'connect', 'networks'].includes(action)) { location.hash = '#networks'; return; }
    button.classList.add('busy');
    try {
      if (action === 'scan') await api('/api/net/scan', {});
      else { const r = await api('/api/access/repair', { what: action }); toast('Allowed', r.text, 'ok', 9000); }
    } catch (e) { toast('Not changed', e.message, 'warn', 9000); } finally { button.classList.remove('busy'); this.key = null; this.at = 0; this.load(); }
  },

  // ---------------------------------------------------------------------------------------------- guides
  tabsPaint() {
    this.guideTabs.replaceChildren(...GUIDES.map(g => h('button', { class: `hd-tab${g.id === this.current ? ' on' : ''}`, 'data-needs': g.needs, role: 'tab', 'aria-selected': String(g.id === this.current), onclick: () => this.showGuide(g.id) },
      h('span', { html: icon(g.ic) }), h('b', {}, g.title), h('small', {}, g.sub))));
  },
  showGuide(id) {
    const g = GUIDES.find(x => x.id === id), system = /Windows/.test(navigator.userAgent) ? 'windows' : 'linux';
    const text = t => (t && !Array.isArray(t) && !(t instanceof Node) && typeof t === 'object') ? [t[system]] : Array.isArray(t) ? t.map(x => x instanceof Node ? x.cloneNode(true) : x) : [t];
    this.current = id; this.tabsPaint();
    this.guide.replaceChildren(h('div', { class: 'hd-chain', role: 'img', 'aria-label': g.chain.map(c => c[1]).filter(Boolean).join(', then ') }, ...g.chain.map(([ic, name, ip]) => name && !['cable', 'wifi'].includes(ic) ? h('div', { class: 'hd-node' }, h('span', { html: icon(ic) }), h('b', {}, name), ip ? h('small', { class: 'mono' }, ip) : null)
      : h('div', { class: `hd-link${name ? '' : ' air'}` }, h('span', {}, name || 'radio')))),
      h('div', { class: 'hd-cols' }, h('ol', {}, ...g.steps.map(s => h('li', {}, ...text(s)))), h('div', { class: 'hd-know' }, h('h4', {}, 'Good to know'), h('ul', {}, ...g.know.map(k => h('li', {}, ...text(k)))))));
  },

  // ------------------------------------------------------------------------------------------------ apps
  async loadApps() {
    this.lanAt = Date.now();
    try { this.lan = await api('/api/lan'); } catch (e) { fill(this.apps, [h('p', { class: 'muted' }, e.message)]); return; }
    const l = this.lan, key = JSON.stringify([l.apps, l.apps_open, Math.round(l.apps_left_s / 60), l.addresses, l.problem]); if (key === this.appsKey) return; this.appsKey = key;
    const here = session.data?.local !== false;
    const external = (address, text) => h('a', { class: 'btn ghost', href: address, target: '_blank', rel: 'noopener' }, text, h('span', { html: icon('external'), style: { display: 'contents' } }));
    this.apps.replaceChildren(...l.apps.map(a => h('div', { class: 'hd-app' }, h('span', { class: 'hd-app-ic', html: icon(a.id === 'ip-scanner' ? 'search' : 'controller') }),
      h('div', {}, h('b', {}, a.name, a.version ? h('span', { class: 'faint' }, ` ${a.version}`) : null), h('small', {}, `For ${a.for}`), h('p', {}, a.about)),
      h('div', { class: 'hd-app-do' }, a.ready ? h('button', { class: `btn${l.apps_open ? '' : ' primary'}`, disabled: !here, onclick: () => this.offer(!l.apps_open) }, l.apps_open ? 'Stop offering' : 'Offer it to the MK15') : h('a', { class: 'btn', href: '#networks' }, 'Open Networks'),
        a.source ? external(a.source, 'GitHub') : null))),
      /Windows/.test(navigator.userAgent) ? h('div', { class: 'hd-app' }, h('span', { class: 'hd-app-ic', html: icon('camera') }),
        h('div', {}, h('b', {}, 'VLC media player'), h('small', {}, 'For this computer'), h('p', {}, 'The Raw feed and the camera window need it. Live detection works without it.')),
        h('div', { class: 'hd-app-do' }, external('https://www.videolan.org/vlc/', 'videolan.org'))) : null,
      l.apps_open ? h('div', { class: 'hd-offer' }, h('b', {}, 'On the MK15 open the browser and type this address:'), ...l.addresses.map(x => h('p', {}, h('code', {}, `http://${x.ip}:${l.port}`), h('small', {}, x.name))),
        h('small', {}, `Then press Download, open the file and allow the installation. Open for ${Math.max(1, Math.round(l.apps_left_s / 60))} more minutes, only for this app.`)) : null, l.problem ? h('p', { class: 'form-error' }, l.problem) : null);
    for (const n of [...this.apps.childNodes]) if (n.nodeType === 3) n.remove();       // replaceChildren writes "null" for empty parts
  },
  async offer(on) { try { await api('/api/lan/apps', { on }); } catch (e) { toast('Not changed', e.message, 'warn', 9000); } this.appsKey = null; this.loadApps(); },
};
