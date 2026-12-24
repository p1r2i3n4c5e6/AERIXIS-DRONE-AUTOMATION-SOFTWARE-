// Who sits here, what the chosen hardware has, and whether an update waits (2026-12-24). The server answers all of it in
// one short reply (/api/session); this file keeps the page in step with it:
//   * parts marked data-needs="camera" disappear when the hardware profile has no camera (css/pro.css, Settings -> Hardware)
//   * a device that may only watch gets a note instead of flight buttons that would be refused
//   * the account chip, the update chip and the sign-in window
import { h, $, icon, api, fill, prefs, toast } from './core.js';
import { features } from './features.js';

export const ROLES = { admin: 'Admin', pilot: 'Pilot', observer: 'Observer' };
export const ROLE_TEXT = { observer: 'Sees everything, commands nothing', pilot: 'Flies: links, missions, modes, emergency', admin: 'Everything, also accounts, updates and settings' };
const RANK = { observer: 1, pilot: 2, admin: 3 };
const COLOURS = ['#2C5AA0', '#0B7D86', '#7A4BB5', '#A8562A', '#2F7D4F', '#A33C5E'];
const EVERY_MS = 20000;

export const session = {
  data: null, listeners: new Set(),
  on(fn) { this.listeners.add(fn); if (this.data) fn(this.data); return () => this.listeners.delete(fn); },
  get role() { return this.data?.role ?? 'admin'; },             // unknown yet: show everything, the server decides anyway
  can(role) { return (RANK[this.role] || 0) >= RANK[role]; },
  has(fn) { return !(this.data?.hardware?.off || prefs.get('hardwareOff', []) || []).includes(fn); },
};

let timer = null;
export async function refreshSession() {
  clearTimeout(timer);
  try { set(await api('/api/session')); } catch { /* server restarting: keep the last answer */ }
  timer = setTimeout(refreshSession, document.hidden ? 60000 : EVERY_MS);
  return session.data;
}

function set(data) {
  const before = JSON.stringify(session.data);
  session.data = data;
  if (JSON.stringify(data) === before) return;
  const root = document.documentElement, off = data.hardware?.off || [];
  root.dataset.off = off.join(' ');
  root.dataset.role = data.role || 'none';
  root.classList.toggle('still', off.includes('motion'));
  prefs.set('hardwareOff', off);
  features.setOff(off);
  if (data.role === '') openSignIn({ must: true });
  paint();
  session.listeners.forEach(fn => { try { fn(data); } catch (e) { console.error('session', e); } });
}

// ---------- account picture: initials on the account's own colour ----------
export function avatar(user) {
  if (!user) return h('span', { class: 'avatar none', html: icon('user') });
  const words = String(user.full_name || user.name).trim().split(/\s+/);
  return h('span', { class: 'avatar', style: { '--av': COLOURS[(user.colour || 0) % COLOURS.length] } }, (words[0][0] + (words[1]?.[0] || '')).toUpperCase());
}

function paint() {
  const d = session.data, chip = $('#account-chip'), up = $('#update-chip'), note = $('#watch-note');
  if (chip) {
    const out = d.accounts && !d.user, open = () => { if (out) openSignIn(); else location.hash = '#settings/account'; };
    fill(chip, [h('button', { class: 'me', title: out ? 'Sign in' : 'Account', onclick: open }, avatar(d.user),
      h('span', {}, h('b', {}, d.user ? d.user.full_name || d.user.name : d.accounts ? 'Not signed in' : 'No account yet'),
        h('small', {}, d.user ? ROLES[d.user.role] : d.accounts ? (d.role === 'pilot' ? 'Flying is open here' : 'Watching only') : 'Create one to use other devices')),
      h('span', { html: icon('chevron') }))]);
  }
  if (up) {
    up.hidden = !d.update || d.update.skipped;
    if (d.update) { fill(up, [h('span', { html: icon('update'), style: { display: 'contents' } }), h('span', {}, `Update ${d.update.version}`)]); up.title = d.update.important ? 'An important update is ready' : 'A new version is ready'; up.onclick = () => { location.hash = '#updates'; }; }
  }
  const badge = document.querySelector('[data-page="updates"] .nav-count');
  if (badge) { badge.textContent = d.update && !d.update.skipped ? '1' : ''; badge.classList.add('new'); }
  if (note) fill(note, [h('span', { html: icon('eye'), style: { display: 'contents' } }),
    h('span', {}, d.accounts ? 'You are watching. Sign in as pilot to fly from here.' : 'This device can watch. To fly from here, create an account on the ground station computer first.'),
    d.accounts ? h('button', { class: 'btn sm primary', onclick: () => openSignIn() }, 'Sign in') : null]);
}

// ---------- sign-in window ----------
let dialog = null;
/** must: nothing can be shown without an account (another device), so the window has no way out. Resolves true when signed in. */
export function openSignIn({ must = false, text = '' } = {}) {
  if (dialog) return dialog.promise;
  let resolve;
  const promise = new Promise(r => { resolve = r; });
  const name = h('input', { name: 'username', autocomplete: 'username', autocapitalize: 'none', spellcheck: 'false', required: true, maxlength: 40 });
  const password = h('input', { name: 'password', type: 'password', autocomplete: 'current-password', required: true, maxlength: 200 });
  const error = h('p', { class: 'form-error', role: 'alert' }), go = h('button', { class: 'btn primary', type: 'submit' }, 'Sign in');
  const el = h('dialog', { class: `glass-dialog sign-in${must ? ' must' : ''}` },
    h('form', { onsubmit: async e => {
      e.preventDefault();
      error.textContent = ''; go.classList.add('busy');
      try {
        const answer = await api('/api/session/sign-in', { name: name.value.trim(), password: password.value });
        close(true); set(answer);
        toast(`Signed in as ${answer.user.full_name || answer.user.name}`, ROLE_TEXT[answer.user.role], 'ok');
      } catch (err) { error.textContent = err.message; password.value = ''; password.focus(); } finally { go.classList.remove('busy'); }
    } },
      h('img', { class: 'about-logo light', src: '/ui/brand/aerixis-logo.svg', alt: 'AERIXIS' }), h('img', { class: 'about-logo dark', src: '/ui/brand/aerixis-logo-dark.svg', alt: 'AERIXIS' }),
      h('h3', {}, 'Sign in to the ground station'), h('p', { class: 'muted' }, text || (must ? 'This device needs an account. An admin creates it on the ground station computer.' : 'Your account decides what you may do.')),
      h('label', { class: 'field' }, 'Name', name), h('label', { class: 'field' }, 'Password', password), error,
      h('div', { class: 'row end' }, must ? null : h('button', { class: 'btn', type: 'button', onclick: () => close(false) }, 'Cancel'), go)));
  const close = ok => { if (!dialog) return; dialog = null; el.close(); el.remove(); resolve(ok); };
  dialog = { promise, close };
  el.addEventListener('cancel', e => { e.preventDefault(); if (!must) close(false); });
  el.addEventListener('close', () => { if (dialog?.close === close) must ? el.showModal() : close(false); });
  document.body.append(el); el.showModal(); name.focus();
  return promise;
}

export async function signOut() {
  try { await api('/api/session/sign-out', {}); toast('Signed out'); } catch (e) { toast('Not signed out', e.message, 'bad'); }
  return refreshSession();
}

// A refused command asks for an account at once; a refused poll only when this device may see nothing at all.
addEventListener('aerixis:sign-in', e => { if (e.detail.command) openSignIn({ text: e.detail.message + '.' }); else refreshSession(); });
document.addEventListener('visibilitychange', () => { if (!document.hidden && session.data) refreshSession(); });
