// Settings (2026-12-24): hardware first (it decides what the other pages show), then account, security, look, parts, voice.
// Each section is a sub-address (#settings/hardware) and is drawn when it is opened.
import { h, $, icon, api, badge, toast, fill, confirmDialog, prefs, store } from './core.js';
import { session, refreshSession, openSignIn, signOut, avatar, ROLES, ROLE_TEXT } from './session.js';
import { appearanceBox } from './appearance.js?v=1';
import { componentsList } from './features.js';
import { COMPUTER, voice } from './voice.js';

const TABS = [['hardware', 'Hardware', 'chip'], ['account', 'Account', 'user'], ['security', 'Security', 'shield'], ['appearance', 'Appearance', 'palette'], ['components', 'Components', 'grid'], ['voice', 'Voice', 'speaker']];
const PART_ICON = { link: 'link', onboard: 'chip', camera: 'camera', payload: 'gift', fleet: 'drone', mesh: 'mesh', sim: 'sim', computer: 'laptop' };
const CHOICE_ICON = { 'link.mk15': 'controller', 'link.mk15_usb': 'cable', 'link.hm30': 'antenna', 'link.radio': 'radio', 'link.lan': 'wifi', 'onboard.none': 'stop', 'camera.none': 'stop', 'payload.none': 'stop' };
// What the operator calls the functions a part brings, in the order they are listed.
const FUNCTIONS = [['network', 'Links over the network'], ['serial', 'Links over USB'], ['mk15', 'MK15 controllers'], ['hm30', 'HM30'], ['radio', 'USB telemetry radio'], ['onboard', 'Onboard panel'],
  ['camera', 'Camera and live view'], ['gimbal', 'Gimbal'], ['ai', 'Person detection'], ['payload', 'Packages'], ['swarm', 'Swarm functions'], ['mesh', 'Drone-to-drone state'], ['lora', 'LoRa'],
  ['simulation', 'Simulation'], ['map3d', '3D map'], ['assistant', 'Copilot'], ['motion', 'Animations']];
const when = t => t ? new Date(t * 1000).toLocaleString([], { day: 'numeric', month: 'short', hour: '2-digit', minute: '2-digit', hour12: false }) : 'never';
const sec = (title, text, ...body) => h('section', { class: 'set-sec' }, h('div', { class: 'set-head' }, h('h3', {}, title), text ? h('p', {}, text) : null), ...body);
const sw = (label, text, checked, onchange, attrs = {}) => h('label', { class: 'set-row' }, h('span', {}, h('b', {}, label), text ? h('small', {}, text) : null),
  h('span', { class: 'switch' }, h('input', { type: 'checkbox', checked, ...attrs, onchange: e => onchange(e.target) }), h('span', { class: 'slider' })));

export const page = {
  id: 'settings', title: 'Settings', sub: 'Hardware, account, security', ic: 'settings', free: true, group: 'system', intro: '',
  mount(root) {
    this.tabs = h('nav', { class: 'set-tabs', 'aria-label': 'Settings' }, ...TABS.map(([id, t, ic]) =>
      h('button', { 'data-tab': id, onclick: () => { location.hash = `#settings/${id}`; } }, h('span', { html: icon(ic), style: { display: 'contents' } }), t)));
    this.body = h('div', { class: 'set-body' });
    root.append(h('div', { class: 'set' }, this.tabs, this.body));
    session.on(() => { if (window.__page === this.id && ['account', 'security'].includes(this.tab)) this.draw(); });
  },
  open(sub) { this.tab = TABS.some(([id]) => id === sub) ? sub : this.tab || 'hardware'; this.draw(); },
  update() {},
  async draw() {
    const tab = this.tab, run = this.run = (this.run || 0) + 1;
    this.tabs.querySelectorAll('button').forEach(b => { const on = b.dataset.tab === tab; b.classList.toggle('active', on); on ? b.setAttribute('aria-current', 'page') : b.removeAttribute('aria-current'); });
    let nodes;
    try { nodes = await this[tab](); } catch (e) {
      nodes = [sec(TABS.find(([id]) => id === tab)[1], '', h('p', { class: 'muted' }, e.message), e.code === 'sign-in' ? h('button', { class: 'btn primary', onclick: () => openSignIn().then(ok => ok && this.draw()) }, 'Sign in') : null)];
    }
    if (run === this.run) this.body.replaceChildren(...nodes.filter(Boolean));       // a later click may have won
  },

  // --------------------------------------------------------------------------------------------- hardware
  async hardware() {
    const data = await api('/api/hardware'), chosen = structuredClone(data.chosen), first = !data.set_up;
    let why = {};
    const name = h('input', { value: data.name, maxlength: 60, placeholder: 'e.g. Rescue team A', 'aria-label': 'Name of this set-up' });
    const functions = () => {                             // the same rules as backend/hardware.py functions()
      const on = new Set();
      for (const p of data.catalog) for (const c of p.choices) if (p.pick === 'many' ? chosen[p.id].includes(c.id) : chosen[p.id] === c.id) c.brings.forEach(f => on.add(f));
      if (!on.has('swarm')) { on.delete('mesh'); on.delete('lora'); }
      if (!on.has('onboard') || !on.has('camera')) on.delete('ai');
      return on;
    };
    const list = h('ul', { class: 'hw-list' }), save = h('button', { class: 'btn primary', onclick: () => store_() }, first ? 'Use this set-up' : 'Save'), sections = h('div', { class: 'hw-parts' });
    const paint = () => {
      const on = functions();
      sections.replaceChildren(...data.catalog.filter(p => !p.needs || on.has(p.needs)).map(p => h('section', { class: 'hw-part' },
        h('h4', {}, h('span', { html: icon(PART_ICON[p.id]) }), p.ask), h('div', { class: 'hw-tiles', role: p.pick === 'one' ? 'radiogroup' : 'group', 'aria-label': p.title }, ...p.choices.map(c => {
          const picked = p.pick === 'many' ? chosen[p.id].includes(c.id) : chosen[p.id] === c.id, found = why[p.pick === 'many' ? `${p.id}.${c.id}` : p.id];
          const tip = found && (p.pick === 'many' || this.found?.[p.id] === c.id) ? `Found: ${found}` : p.id === 'computer' && data.computer.recommended === c.id ? 'Suits this computer' : '';
          return h('button', { class: `hw-tile${picked ? ' on' : ''}`, 'data-key': `${p.id}.${c.id}`, role: p.pick === 'one' ? 'radio' : 'checkbox', 'aria-checked': String(picked), onclick: () => {
            if (p.pick === 'one') chosen[p.id] = c.id;
            else chosen[p.id] = picked ? chosen[p.id].filter(i => i !== c.id) : [...chosen[p.id], c.id];
            paint(); sections.querySelector(`[data-key="${p.id}.${c.id}"]`)?.focus();
          } }, h('span', { class: 'hw-tick', html: icon('check') }), CHOICE_ICON[`${p.id}.${c.id}`] ? h('span', { class: 'hw-ic', html: icon(CHOICE_ICON[`${p.id}.${c.id}`]) }) : null,
            h('b', {}, c.name), h('small', {}, c.about), tip ? h('em', {}, tip) : null);
        })))));
      list.replaceChildren(...FUNCTIONS.map(([f, t]) => h('li', { class: on.has(f) ? 'on' : '' }, h('span', { html: icon(on.has(f) ? 'check' : 'stop') }), t)));
      save.disabled = !chosen.link.length;
    };
    const store_ = async () => {
      save.classList.add('busy');
      try {
        await api('/api/hardware', { chosen, name: name.value }); await refreshSession();
        toast('Set-up saved', 'The pages now show what this hardware can do.', 'ok');
        if (first) location.hash = '#connect'; else this.draw();
      } catch (e) { toast('Not saved', e.message, 'bad'); } finally { save.classList.remove('busy'); }
    };
    const detect = async (button, quiet) => {
      button.classList.add('busy');
      try {
        let r;
        for (let i = 0; i < 12; i++) { r = await api('/api/hardware/detect'); if (!r.scanning) break; await new Promise(done => setTimeout(done, 1500)); if (!button.isConnected) return; }
        why = r.why; this.found = r.found;
        for (const [part, value] of Object.entries(r.found)) if (part !== 'computer') chosen[part] = Array.isArray(value) ? [...new Set([...(quiet ? [] : chosen[part] || []), ...value])] : value;
        chosen.computer = quiet || first ? r.found.computer : chosen.computer;
        paint();
        const parts = Object.keys(r.found).filter(k => k !== 'computer');
        if (!quiet) toast(parts.length ? 'Hardware found' : 'Nothing found on the network', parts.length ? 'The parts that answered are ticked. Check the rest yourself.' : 'Tick your parts by hand. Drones answer only while they are switched on.', parts.length ? 'ok' : 'info');
      } catch (e) { if (!quiet) toast('Search failed', e.message, 'warn'); } finally { button.classList.remove('busy'); }
    };
    paint();
    const find = h('button', { class: 'btn', onclick: e => detect(e.currentTarget) }, h('span', { html: icon('search'), style: { display: 'contents' } }), 'Find my hardware');
    const pc = data.computer, memory = pc.memory_gb ? `${pc.memory_gb} GB memory` : '';
    return [h('div', { class: 'set-head lead' }, h('h3', {}, first ? 'What hardware do you use?' : 'Hardware'),
      h('p', {}, 'Tick your parts once. The ground station then shows only what they can do. Flight controls, emergency, telemetry and warnings always stay.')),
      h('div', { class: 'hw-bar' }, find, h('label', { class: 'field inline' }, 'Name', name)),
      h('div', { class: 'hw' }, sections, h('aside', { class: 'hw-side' }, h('h4', {}, 'What you will see'), list,
        h('div', { class: 'hw-pc' }, h('h4', {}, 'This computer'), h('p', {}, pc.processor), h('p', {}, (pc.gpus || []).join(', ') || 'No separate graphics card'), h('p', {}, [memory, pc.system].filter(Boolean).join(' · '))),
        save, first ? h('button', { class: 'btn ghost', onclick: () => { prefs.set('hardwareLater', true); location.hash = '#connect'; } }, 'Later, show everything')
          : h('button', { class: 'btn ghost', onclick: async () => { if (await confirmDialog('Show everything again?', 'Your set-up is cleared and every function is shown, as before.', { ok: 'Show everything' })) { await api('/api/hardware', { reset: true }).catch(e => toast('Not changed', e.message, 'bad')); await refreshSession(); this.draw(); } } }, 'Show everything')))];
  },

  // ---------------------------------------------------------------------------------------------- account
  async account() {
    const d = session.data || await refreshSession();
    if (!d) return [sec('Account', '', h('p', { class: 'muted' }, 'The ground station does not answer.'))];
    if (!d.accounts) return this.firstAccount(d);
    if (!d.user) return [sec('Account', d.local && !d.lock ? 'Flying works here without signing in. Accounts, updates and settings need an admin.' : 'Sign in to fly from this device.',
      h('div', { class: 'row' }, h('button', { class: 'btn primary', onclick: () => openSignIn() }, 'Sign in')))];
    const admin = d.user.role === 'admin', out = [sec('You', '',
      h('div', { class: 'who' }, avatar(d.user), h('div', {}, h('b', {}, d.user.full_name || d.user.name), h('small', {}, `${d.user.name} · ${ROLES[d.user.role]}: ${ROLE_TEXT[d.user.role].toLowerCase()}`)),
        h('span', { class: 'grow' }), h('button', { class: 'btn', onclick: () => this.changePassword() }, 'Change password'), h('button', { class: 'btn', onclick: () => signOut() }, h('span', { html: icon('out'), style: { display: 'contents' } }), 'Sign out')))];
    if (admin) {
      const [list, log] = await Promise.all([api('/api/accounts'), api('/api/activity')]);
      out.push(sec('People', 'Give everybody their own account, so the activity list shows who did what.',
        h('div', { class: 'people' }, ...list.accounts.map(a => this.person(a, d.user, list.accounts))), this.addForm()), this.activityList(log.activity));
    }
    return out;
  },
  firstAccount(d) {
    if (!d.local) return [sec('Account', 'The first account is created on the ground station computer itself. This device can watch until then.')];
    return [sec('Create the first account', 'It becomes the admin. Without accounts, only this computer can fly and other devices can only watch.',
      this.form([['name', 'Name', 'text', 'username'], ['full_name', 'Full name (optional)', 'text', 'name'], ['password', 'Password, at least 8 characters', 'password', 'new-password'], ['again', 'Password again', 'password', 'new-password']], 'Create account', async v => {
        if (v.password !== v.again) throw new Error('The two passwords are not the same');
        await api('/api/accounts/create', { name: v.name, full_name: v.full_name, password: v.password, role: 'admin' });
        await refreshSession(); toast('Account created', 'You are signed in as admin.', 'ok'); this.draw();
      })), sec('What the roles may do', '', this.roles())];
  },
  roles() { return h('dl', { class: 'roles' }, ...['observer', 'pilot', 'admin'].flatMap(r => [h('dt', {}, ROLES[r]), h('dd', {}, ROLE_TEXT[r])])); },
  /** Labels above, one error line, one button. */
  form(fields, button, submit, extra = null) {
    const inputs = Object.fromEntries(fields.map(([id, , type, complete]) => [id, h('input', { type, autocomplete: complete, maxlength: type === 'password' ? 200 : 60, autocapitalize: type === 'text' && id === 'name' ? 'none' : null, required: !/optional/i.test(fields.find(f => f[0] === id)[1]) })]));
    const error = h('p', { class: 'form-error', role: 'alert' }), go = h('button', { class: 'btn primary', type: 'submit' }, button);
    return h('form', { class: 'set-form', onsubmit: async e => {
      e.preventDefault(); error.textContent = ''; go.classList.add('busy');
      try { await submit(Object.fromEntries(Object.entries(inputs).map(([k, el]) => [k, el.type === 'password' ? el.value : el.value.trim()]))); }
      catch (err) { error.textContent = err.message; } finally { go.classList.remove('busy'); }
    } }, ...fields.map(([id, label]) => h('label', { class: 'field' }, label, inputs[id])), extra, error, h('div', { class: 'row' }, go));
  },
  roleSelect(value, onchange, disabled) { return h('select', { onchange, disabled, 'aria-label': 'Role' }, ...Object.entries(ROLES).reverse().map(([v, t]) => h('option', { value: v, selected: v === value }, t))); },
  addForm() {
    const role = this.roleSelect('pilot'), box = h('details', { class: 'add-person' }, h('summary', {}, h('span', { html: icon('plus') }), 'Add a person'),
      this.form([['name', 'Name', 'text', 'off'], ['full_name', 'Full name (optional)', 'text', 'off'], ['password', 'First password, at least 8 characters', 'password', 'new-password']], 'Add', async v => {
        await api('/api/accounts/create', { ...v, role: role.value }); toast(`${v.name} added`, ROLE_TEXT[role.value], 'ok'); this.draw();
      }, h('label', { class: 'field' }, 'Role', role)));
    return box;
  },
  person(a, me, all) {
    const last = a.role === 'admin' && all.filter(x => x.role === 'admin').length === 1;
    const change = async body => { try { await api('/api/accounts/update', { name: a.name, ...body }); toast(`${a.name} changed`, '', 'ok'); } catch (e) { toast('Not changed', e.message, 'bad'); } this.draw(); };
    return h('div', { class: 'person' }, avatar(a), h('div', {}, h('b', {}, a.full_name || a.name, a.name === me.name ? h('span', { class: 'faint' }, ' (you)') : null), h('small', {}, `${a.name} · signed in ${when(a.last_sign_in)}${a.sessions ? ` · ${a.sessions} open` : ''}`)),
      this.roleSelect(a.role, e => change({ role: e.target.value }), last),
      a.name === me.name ? h('span') : h('button', { class: 'btn sm', onclick: () => this.newPassword(a) }, 'New password'),
      last ? h('span', { class: 'faint', title: 'There is always one admin' }, 'last admin') : h('button', { class: 'icon-btn sm', title: `Remove ${a.name}`, 'aria-label': `Remove ${a.name}`, html: icon('trash'), onclick: async () => {
        if (await confirmDialog(`Remove ${a.name}?`, 'The account is deleted and signed out everywhere.', { ok: 'Remove', kind: 'danger' })) { try { await api('/api/accounts/remove', { name: a.name }); } catch (e) { toast('Not removed', e.message, 'bad'); } await refreshSession(); this.draw(); }
      } }));
  },
  dialogForm(title, text, form) {
    const el = h('dialog', { class: 'glass-dialog' }, h('div', { class: 'dlg' }, h('h3', {}, title), h('p', { class: 'muted' }, text), form, h('button', { class: 'btn ghost dlg-x', onclick: () => shut() }, 'Cancel')));
    const shut = () => { el.close(); el.remove(); };
    el.addEventListener('cancel', shut); document.body.append(el); el.showModal();
    return shut;
  },
  changePassword() {
    const shut = this.dialogForm('Change your password', 'Your other devices are signed out.', this.form([['old', 'Password now', 'password', 'current-password'], ['fresh', 'New password, at least 8 characters', 'password', 'new-password'], ['again', 'New password again', 'password', 'new-password']], 'Change it', async v => {
      if (v.fresh !== v.again) throw new Error('The two new passwords are not the same');
      await api('/api/session/password', { old: v.old, new: v.fresh }); shut(); toast('Password changed', '', 'ok');
    }));
  },
  newPassword(a) {
    const shut = this.dialogForm(`New password for ${a.full_name || a.name}`, 'Tell it to them yourself. They are signed out everywhere.', this.form([['password', 'New password, at least 8 characters', 'password', 'new-password']], 'Set it', async v => {
      await api('/api/accounts/update', { name: a.name, password: v.password }); shut(); toast('Password set', '', 'ok'); this.draw();
    }));
  },
  activityList(items) {
    return sec('Activity', 'Commands and changes, newest first. Kept on this computer.', items.length ? h('div', { class: 'act' }, h('table', { class: 'table' }, h('thead', {}, h('tr', {}, ...['When', 'Who', 'What', 'From'].map(t => h('th', {}, t)))),
      h('tbody', {}, ...items.slice(0, 120).map(a => h('tr', {}, h('td', { class: 'mono' }, when(a.t)), h('td', {}, a.who || '—'), h('td', {}, a.what, a.detail ? h('span', { class: /^refused/.test(a.detail) ? 'bad-text' : 'faint' }, ` ${a.detail}`) : null), h('td', { class: 'mono faint' }, a.address === '127.0.0.1' ? 'here' : a.address || '')))))) : h('p', { class: 'muted' }, 'Nothing yet.'));
  },

  // --------------------------------------------------------------------------------------------- security
  async security() {
    const d = await api('/api/security'), admin = session.can('admin'), access = d.access, windows = d.system === 'windows';
    const change = async (path, body, el, ok) => {
      try { await api(path, body); if (ok) toast(ok, '', 'ok'); } catch (e) { toast('Not changed', e.message, 'bad', 9000); if (el) el.checked = !el.checked; }
      await refreshSession(); this.draw();
    };
    const hours = h('select', { disabled: !admin, onchange: e => change('/api/security', { idle_hours: +e.target.value }, null, 'Saved') }, ...[[1, '1 hour'], [4, '4 hours'], [12, '12 hours'], [24, '1 day'], [168, '7 days']].map(([v, t]) => h('option', { value: v, selected: v === d.settings.idle_hours }, t)));
    if (![1, 4, 12, 24, 168].includes(d.settings.idle_hours)) hours.prepend(h('option', { selected: true }, `${d.settings.idle_hours} hours`));
    const need = d.accounts ? null : h('p', { class: 'note-line' }, h('span', { html: icon('user') }), h('span', {}, 'Create an account first, then these can be switched on.'), h('button', { class: 'btn sm', onclick: () => { location.hash = '#settings/account'; } }, 'Create account'));
    const wall = access.firewall, repair = what => async e => {
      const b = e.currentTarget; b.classList.add('busy');
      try { const r = await api('/api/access/repair', { what }); toast('Allowed', r.text, 'ok', 9000); } catch (err) { toast('Not changed', err.message, 'warn', 9000); } finally { b.classList.remove('busy'); }
      this.draw();
    };
    return [need, sec('Signing in', '',
      sw('Ask for an account on this computer', 'Without one, this computer can only watch. Emergency always works here.', d.settings.lock_this_computer, el => change('/api/security', { lock_this_computer: el.checked }, el), { disabled: !admin || !d.accounts }),
      h('div', { class: 'set-row' }, h('span', {}, h('b', {}, 'Sign out when nothing happens for'), h('small', {}, 'Nobody is signed out while a drone is armed or on a mission.')), hours)),
      sec('Other devices', 'A tablet or second laptop on the same network can open this ground station in its browser.',
        sw('Let signed-in devices use this ground station', d.lan.remote ? 'Open now: the address is below. Each device needs an account.' : 'Closed. Only this computer reaches it.', d.lan.remote, el => change('/api/lan/remote', { on: el.checked }, el), { disabled: !admin || !d.accounts || !session.data?.local }),
        d.lan.remote_open ? h('p', { class: 'addr' }, ...d.lan.addresses.map(a => h('code', {}, `http://${a.ip}:${d.lan.port}/`))) : null, d.lan.problem ? h('p', { class: 'form-error' }, d.lan.problem) : null),
      sec(windows ? 'Windows' : 'This computer', '',
        h('div', { class: 'set-row' }, h('span', {}, h('b', {}, h('span', { class: `dot ${wall === 'allowed' ? 'ok' : wall === 'missing' ? 'bad' : 'warn'}` }), ' Firewall'), h('small', {}, wall === 'missing' ? 'Windows blocks the drones\' data for this program.' : access.text)),
          wall !== 'allowed' && access.can_repair && session.data?.local ? h('button', { class: 'btn', onclick: repair('firewall') }, 'Allow it') : h('span', { class: 'faint' }, wall === 'allowed' ? 'fine' : '')),
        windows ? null : h('div', { class: 'set-row' }, h('span', {}, h('b', {}, h('span', { class: `dot ${access.serial === 'allowed' ? 'ok' : 'bad'}` }), ' USB radios'), h('small', {}, access.serial === 'allowed' ? 'This user may open them.' : 'This user may not open them.')),
          access.serial === 'missing' && session.data?.local ? h('button', { class: 'btn', onclick: repair('serial') }, 'Allow it') : h('span', { class: 'faint' }, access.serial === 'allowed' ? 'fine' : ''))),
      sec('Always on', '', h('ul', { class: 'plain' }, ...['Commands are accepted from this ground station\'s own page only, never from another website.', 'Passwords are stored as slow one-way hashes, and wrong tries are slowed down.',
        'Updates install only when their signature and checksum are right, and never while a drone is armed.', 'Drones take missions only from a ground station they were paired with.'].map(t => h('li', {}, h('span', { html: icon('check') }), t))))];
  },

  // ---------------------------------------------------------------------------- appearance, parts, voice
  async appearance() { return [sec('Appearance', 'Saved in this browser.', appearanceBox())]; },
  async components() { return [sec('Software components', 'Optional parts of this ground station. A part that is not installed is added with the installer.', componentsList())]; },
  async voice() {
    if (!session.data) await refreshSession();
    const s = voice.settings;
    const level = h('select', { onchange: e => voice.set({ level: e.target.value }) }, ...[['important', 'Warnings and alarms'], ['all', 'Those, and what went well']].map(([v, t]) => h('option', { value: v, selected: v === s.level }, t)));
    const pick = h('select', { onchange: e => { voice.set({ voice: e.target.value }); voices(); test(); } });
    const hint = h('small');
    const voices = () => {
      const from = voice.source(), online = from && from !== COMPUTER && !from.localService, on = v => v === voice.settings.voice;
      pick.replaceChildren(h('option', { value: '' }, from ? 'Best one' : 'No voice found'), ...(voice.computer ? [h('option', { value: COMPUTER, selected: on(COMPUTER) }, 'This computer')] : []),
        ...voice.voices().map(v => h('option', { value: v.name, selected: on(v.name) }, v.name + (v.localService ? '' : ', needs internet'))));
      hint.textContent = online ? 'This voice needs the internet. In the field you may hear nothing.' : from ? 'Works without internet.'
        : /Windows/.test(navigator.userAgent) ? 'Add an English voice in Windows: Settings, Time and language, Speech.' : 'Install one: sudo apt install speech-dispatcher speech-dispatcher-espeak-ng';
    };
    voices(); if (voice.supported) speechSynthesis.onvoiceschanged = voices;
    const volume = h('input', { type: 'range', min: 0.1, max: 1, step: 0.1, value: s.volume, onchange: e => { voice.set({ volume: +e.target.value }); test(); } }), rate = h('input', { type: 'range', min: 0.7, max: 1.5, step: 0.1, value: s.rate, onchange: e => { voice.set({ rate: +e.target.value }); test(); } });
    const test = () => voice.say('Drone 1, battery 30 percent', true);
    return [sec('Voice', 'Says warnings aloud, so you can keep your eyes on the drone.',
      sw('Speak', 'Repeats a message after 20 seconds at the earliest.', s.on, el => { voice.set({ on: el.checked }); if (el.checked) voice.say('Voice is on'); }),
      h('label', { class: 'set-row' }, h('span', {}, h('b', {}, 'What to say')), level), h('label', { class: 'set-row' }, h('span', {}, h('b', {}, 'Voice'), hint), pick),
      h('label', { class: 'set-row' }, h('span', {}, h('b', {}, 'Volume')), volume), h('label', { class: 'set-row' }, h('span', {}, h('b', {}, 'Speed')), rate),
      h('div', { class: 'row' }, h('button', { class: 'btn', onclick: test }, h('span', { html: icon('speaker'), style: { display: 'contents' } }), 'Test')))];
  },
};
