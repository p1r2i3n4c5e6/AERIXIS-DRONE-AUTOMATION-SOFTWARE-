// Search and commands, Ctrl+K (2026-12-24): jump to any page, setting or drone from the keyboard.
// It opens things. It never flies: arming, modes, missions and the emergency actions keep their own buttons and questions.
import { h, icon, api, store, toast, isFresh } from './core.js';
import { toggleDark } from './appearance.js?v=1';
import { openEmergency } from './emergency.js';
import { openOnboardCal } from './onboardcal.js?v=14';
import { openDetectView, openRawFeed } from './detectview.js';
import { session, openSignIn, signOut } from './session.js';
import { voice } from './voice.js';

const go = hash => () => { location.hash = hash; };
/** group, title, hint, icon, action, extra words to find it by, hardware function it needs. */
function commands(pages) {
  const d = session.data || {}, list = pages.map(p => ['Pages', p.title, p.sub, p.ic, go('#' + p.id), p.id]);
  list.push(['Pages', 'Onboard panel', 'The drone\'s own set-up page', 'chip', () => openOnboardCal(), 'calibration sensors raspberry pi', 'onboard'],
    ['Pages', 'Live detection', 'Every drone camera with its detections', 'camera', () => openDetectView(), 'video person ai', 'camera'],
    ['Pages', 'Raw feed', 'Every A8 camera in one split screen, straight from the cameras', 'camera', () => openRawFeed(), 'video live rtsp a8 mini', 'camera'],
    ['Pages', 'Emergency view', 'Opens the page; nothing is sent', 'warn', () => openEmergency(), 'rtl land return stop']);
  for (const x of store.fleet) list.push(['Drones', x.label || x.drone_id, `${x.drone_id} · ${isFresh(x) ? 'connected' : 'not connected'}`, 'drone', () => { location.hash = '#live'; }, 'aircraft']);
  list.push(['Do', 'Search the networks now', 'Find routers, MK15s and drones', 'refresh', () => { api('/api/net/scan', {}).catch(e => toast('Scan not started', e.message, 'warn')); location.hash = '#networks'; }, 'scan ip mk15 hm30'],
    ['Do', 'Check for updates', '', 'update', () => { api('/api/updates/check', {}).catch(e => toast('Updates', e.message, 'warn')); location.hash = '#updates'; }, 'version release'],
    ['Do', 'Save a support report', 'One file without passwords or tokens', 'download', () => { const a = h('a', { href: '/api/help/report', download: '' }); document.body.append(a); a.click(); a.remove(); }, 'help log zip'],
    ['Do', 'Light or dark', 'Switch the colours', 'moon', () => toggleDark(), 'theme night day'],
    ['Do', voice.settings.on ? 'Turn the voice off' : 'Turn the voice on', 'Spoken warnings', 'speaker', () => { voice.set({ on: !voice.settings.on }); if (voice.settings.on) voice.say('Voice is on'); toast(voice.settings.on ? 'Voice is on' : 'Voice is off'); }, 'sound speak audio']);
  if (d.accounts) list.push(d.user ? ['Do', 'Sign out', d.user.full_name || d.user.name, 'out', () => signOut(), 'account'] : ['Do', 'Sign in', '', 'user', () => openSignIn(), 'account']);
  for (const [id, t, words, ic] of [['hardware', 'Hardware', 'mk15 hm30 camera pi specification', 'chip'], ['account', 'Account and people', 'user password role', 'user'], ['security', 'Security', 'firewall lock remote tablet', 'shield'],
    ['appearance', 'Appearance', 'theme colour', 'palette'], ['components', 'Components', 'copilot simulator', 'grid'], ['voice', 'Voice', 'speak sound', 'speaker']]) list.push(['Settings', t, '', ic, go('#settings/' + id), words]);
  for (const [id, t, words, ic] of [['hm30', 'Connect an HM30 by cable', 'ethernet lan', 'antenna'], ['mk15', 'Connect an MK15 through a router', 'aerixis link app wifi', 'router'], ['hotspot', 'Connect to the MK15 hotspot', 'wifi', 'wifi'],
    ['mk15usb', 'Connect an MK15 by USB', 'serial uart', 'cable'], ['radio', 'Connect a USB telemetry radio', 'serial', 'radio']]) list.push(['Guides', t, '', ic, go('#help/' + id), words]);
  return list.filter(c => !c[6] || session.has(c[6]));
}

/** Every typed word must occur; a hit at the start of the title counts most. */
export function search(list, text) {
  const words = text.toLowerCase().split(/\s+/).filter(Boolean);
  if (!words.length) return list.filter(c => c[0] === 'Pages' || c[0] === 'Drones' || c[0] === 'Do');
  return list.map(c => {
    const title = c[1].toLowerCase(), all = `${title} ${c[2]} ${c[5] || ''} ${c[0]}`.toLowerCase();
    if (!words.every(w => all.includes(w))) return null;
    return [words.reduce((s, w) => s + (title.startsWith(w) ? 4 : title.includes(' ' + w) ? 3 : title.includes(w) ? 2 : 0), 0), c];
  }).filter(Boolean).sort((a, b) => b[0] - a[0]).map(([, c]) => c).slice(0, 30);
}

let dialog = null;
export function openPalette(pages) {
  if (dialog) return;
  const all = commands(pages), input = h('input', { type: 'text', placeholder: 'Search pages, settings, drones, guides', 'aria-label': 'Search', role: 'combobox', 'aria-expanded': 'true', 'aria-controls': 'pal-list', autocomplete: 'off', spellcheck: 'false' });
  const list = h('div', { class: 'pal-list', id: 'pal-list', role: 'listbox' });
  let found = [], at = 0;
  const mark = scroll => list.querySelectorAll('.pal-item').forEach((el, i) => { el.classList.toggle('on', i === at); el.setAttribute('aria-selected', String(i === at)); if (i === at) { input.setAttribute('aria-activedescendant', el.id); if (scroll) el.scrollIntoView({ block: 'nearest' }); } });
  const draw = () => {
    found = search(all, input.value); at = 0;
    let group = ''; const typed = !!input.value.trim();
    list.replaceChildren(...found.flatMap((c, i) => {
      const head = !typed && c[0] !== group ? [h('h4', {}, group = c[0])] : [];
      return [...head, h('button', { class: 'pal-item', id: `pal-${i}`, role: 'option', tabindex: -1, onclick: () => run(i), onpointermove: () => { if (at !== i) { at = i; mark(); } } },
        h('span', { html: icon(c[3]) }), h('span', {}, h('b', {}, c[1]), c[2] ? h('small', {}, c[2]) : typed ? h('small', {}, c[0]) : null), h('kbd', {}, '↵'))];
    }), ...(found.length ? [] : [h('p', { class: 'pal-none' }, 'Nothing found. Try "MK15", "firewall" or a page name.')]));
    mark();
  };
  const run = i => { const c = found[i]; if (!c) return; close(); c[4](); };
  const close = () => { if (!dialog) return; dialog = null; el.close(); el.remove(); };
  const el = h('dialog', { class: 'pal', 'aria-label': 'Search and commands', onclick: e => { if (e.target === el) close(); } }, h('div', { class: 'pal-in' }, h('span', { html: icon('search') }), input, h('kbd', {}, 'Esc')), list);
  input.addEventListener('input', draw);
  el.addEventListener('keydown', e => {
    if (e.key === 'ArrowDown' || e.key === 'ArrowUp') { e.preventDefault(); if (found.length) { at = (at + (e.key === 'ArrowDown' ? 1 : -1) + found.length) % found.length; mark(true); } }
    else if (e.key === 'Enter') { e.preventDefault(); run(at); }
  });
  el.addEventListener('close', close);
  dialog = el; document.body.append(el); el.showModal(); draw(); input.focus();
}

export function setupPalette(pages) {
  addEventListener('keydown', e => {
    if ((e.ctrlKey || e.metaKey) && !e.altKey && !e.shiftKey && e.key.toLowerCase() === 'k') { e.preventDefault(); if (dialog) dialog.close(); else if (!document.querySelector('dialog[open]')) openPalette(pages); }
  });
}
