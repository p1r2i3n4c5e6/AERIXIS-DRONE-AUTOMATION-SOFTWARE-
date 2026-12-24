// Updates (2026-12-24): which version runs here, what is new, and one button to install it. The server checks the signed
// list (backend/updater.py); nothing is installed while a drone is armed, and nothing whose signature is wrong.
import { h, icon, api, badge, toast, fill, confirmDialog } from './core.js';
import { session, refreshSession } from './session.js';

const KIND = { new: 'New', better: 'Better', fixed: 'Fixed', security: 'Security' };
const size = b => b ? b > 1e6 ? `${(b / 1e6).toFixed(b > 1e7 ? 0 : 1)} MB` : `${Math.ceil(b / 1e3)} KB` : '';
const day = d => { const t = new Date(d); return isNaN(t) ? d || '' : t.toLocaleDateString([], { day: 'numeric', month: 'long', year: 'numeric' }); };
const ago = t => { if (!t) return 'never'; const s = Date.now() / 1000 - t; return s < 90 ? 'just now' : s < 3600 ? `${Math.round(s / 60)} min ago` : s < 129600 ? `${Math.round(s / 3600)} h ago` : `${Math.round(s / 86400)} days ago`; };
const level = r => r.channel === 'stable' ? badge('Stable', 'ok') : badge('Test version', 'warn');

export const page = {
  id: 'updates', title: 'Updates', sub: 'Version and what is new', ic: 'update', free: true, group: 'system', intro: '',
  mount(root) { this.box = h('div', { class: 'up' }); root.append(this.box); },
  shown() { this.at = 0; this.load(); },
  update() { if (window.__page === this.id && Date.now() - (this.at || 0) > (this.data?.busy ? 900 : 15000)) this.load(); },
  async load() {
    this.at = Date.now();
    try { this.data = await api('/api/updates'); } catch (e) { fill(this.box, [h('p', { class: 'muted' }, e.message)]); return; }
    const key = JSON.stringify({ ...this.data, progress: null });
    if (key !== this.key) { this.key = key; this.render(); }
    this.progress();
  },
  async post(path, body, ok) {
    try { const r = await api(path, body); if (ok) toast(ok, '', 'ok'); this.at = 0; await this.load(); refreshSession(); return r; }
    catch (e) { toast('Updates', e.message, 'warn', 9000); this.at = 0; this.load(); return null; }
  },
  progress() {
    const p = this.data.progress;
    if (!this.bar) return;
    this.bar.closest('.up-bar').hidden = !p;
    if (p) { this.bar.style.width = p.size ? `${Math.min(100, 100 * p.done / p.size)}%` : '8%'; this.barText.textContent = `${size(p.done) || '0'} of ${size(p.size) || '?'}`; }
  },
  features(r) {
    const list = r.features || [];
    return h('div', { class: 'up-list' }, ...Object.entries(KIND).filter(([k]) => list.some(f => f.kind === k)).map(([k, name]) => h('section', {}, h('h4', {}, name),
      h('ul', {}, ...list.filter(f => f.kind === k).map(f => h('li', {}, h('b', {}, f.title), f.text ? h('span', {}, f.text) : null))))));
  },
  render() {
    const d = this.data, a = d.available, admin = session.can('admin'), local = session.data?.local !== false, flying = (d.flying || []).length;
    const check = h('button', { class: `btn${d.busy === 'checking' ? ' busy' : ''}`, onclick: () => this.post('/api/updates/check', {}) }, h('span', { html: icon('refresh'), style: { display: 'contents' } }), 'Check now');
    const now = h('div', { class: 'up-now' }, h('div', { class: `up-mark${a ? ' has' : ''}`, html: icon(a ? 'update' : 'check') }), h('div', {}, h('h3', {}, a ? `Version ${a.version} is ready` : d.checked && !d.problem ? 'You have the newest version' : `Version ${d.version}`),
      h('p', {}, `Installed: ${d.version} · checked ${ago(d.checked)}`)), h('span', { class: 'grow' }), check);
    const out = [now];
    if (d.problem) out.push(h('div', { class: 'note-line' }, h('span', { html: icon('info') }), h('span', {}, d.problem)));
    this.bar = null;
    if (a) {
      const folder = d.kind === 'folder', ready = d.ready === a.version;
      const install = h('button', { class: `btn primary${d.busy && d.busy !== 'checking' ? ' busy' : ''}`, disabled: !admin || !local || folder || flying > 0 || !a.size, onclick: () => this.install(a, ready) }, ready ? 'Install now' : `Download and install${a.size ? ` · ${size(a.size)}` : ''}`);
      this.bar = h('i'); this.barText = h('small', { class: 'mono' });
      out.push(h('section', { class: 'up-new' },
        h('div', { class: 'up-title' }, h('h3', {}, a.title || `Version ${a.version}`), level(a), a.important ? badge('Important', 'bad') : null, h('span', { class: 'faint' }, day(a.date))),
        a.summary ? h('p', {}, a.summary) : null,
        h('div', { class: 'row' }, install, a.skipped ? h('button', { class: 'btn ghost', disabled: !admin, onclick: () => this.post('/api/updates/settings', { skipped: '' }) }, 'Remind me again')
          : h('button', { class: 'btn ghost', disabled: !admin, onclick: () => this.post('/api/updates/settings', { skipped: a.version }, `Version ${a.version} skipped`) }, 'Skip this version'),
          h('span', { class: 'up-bar', hidden: true }, h('span', {}, this.bar), this.barText)),
        flying ? h('p', { class: 'form-error' }, `${d.flying.join(', ')} ${flying === 1 ? 'is' : 'are'} armed or on a mission: install after landing.`)
          : folder ? h('p', { class: 'muted' }, 'This copy runs from a source folder, so it is not replaced. Installed copies (Windows set-up or Ubuntu package) update themselves with this button.')
            : !local ? h('p', { class: 'muted' }, 'Installing works on the ground station computer itself.') : !admin ? h('p', { class: 'muted' }, 'An admin installs updates.') : null,
        this.features(a), a.tested ? h('p', { class: 'up-tested' }, h('b', {}, 'Tested: '), a.tested) : null));
    }
    if (d.try_out) out.push(h('div', { class: 'note-line' }, h('span', { html: icon('star') }), h('span', {}, h('b', {}, `Test version ${d.try_out.version} is out. `), d.try_out.summary || 'For trying out new functions on the bench, not for real missions.'),
      h('button', { class: 'btn sm', disabled: !admin, onclick: () => this.channel('beta') }, 'Get test versions')));
    out.push(h('section', { class: 'set-sec' }, h('div', { class: 'set-head' }, h('h3', {}, 'Which versions')),
      h('div', { class: 'hw-tiles two', role: 'radiogroup', 'aria-label': 'Which versions' }, ...[['stable', 'Stable', 'Tested releases. Use these for real missions.'], ['beta', 'Test versions', 'Every new version as soon as it is built. For the bench.']].map(([id, t, text]) =>
        h('button', { class: `hw-tile${d.channel === id ? ' on' : ''}`, role: 'radio', 'aria-checked': String(d.channel === id), disabled: !admin, onclick: () => this.channel(id) }, h('span', { class: 'hw-tick', html: icon('check') }), h('b', {}, t), h('small', {}, text)))),
      h('label', { class: 'set-row' }, h('span', {}, h('b', {}, 'Look for updates by itself'), h('small', {}, 'A few times a day, only while no drone is armed. Installing always waits for you.')),
        h('span', { class: 'switch' }, h('input', { type: 'checkbox', checked: d.auto, disabled: !admin, onchange: e => this.post('/api/updates/settings', { auto: e.target.checked }) }), h('span', { class: 'slider' })))));
    if (d.releases.length) out.push(h('section', { class: 'set-sec' }, h('div', { class: 'set-head' }, h('h3', {}, 'All versions')), ...d.releases.map((r, i) => h('details', { class: 'up-old', open: i === 0 && !a },
      h('summary', {}, h('b', { class: 'mono' }, r.version), h('span', {}, r.title || ''), level(r), r.installed ? badge('Installed', 'info') : null, h('span', { class: 'faint' }, day(r.date))),
      r.summary ? h('p', {}, r.summary) : null, this.features(r), r.tested ? h('p', { class: 'up-tested' }, h('b', {}, 'Tested: '), r.tested) : null))));
    this.box.replaceChildren(...out);
  },
  async channel(id) {
    if (id === this.data.channel) return;
    if (id === 'beta' && !(await confirmDialog('Get test versions?', 'They are built from every change and are checked by the automatic tests only, not by a flight. Use them on the bench. You can go back to Stable at any time; the next stable version then replaces the test version.', { ok: 'Get test versions' }))) return;
    this.post('/api/updates/settings', { channel: id }, id === 'beta' ? 'Test versions are offered now' : 'Only stable versions are offered now');
  },
  async install(a, ready) {
    if (!(await confirmDialog(`Install version ${a.version}?`, 'The ground station closes, installs the update and opens again. That takes about a minute. Links to drones are closed during that time.', { ok: 'Install' }))) return;
    if (!ready) {
      if (!(await this.post('/api/updates/download', { version: a.version }))) return;
      const wait = async () => { for (;;) { await new Promise(r => setTimeout(r, 700)); this.at = 0; await this.load(); if (!this.data.busy) return this.data.ready === a.version; } };
      if (!(await wait())) { toast('Not downloaded', this.data.problem || 'Try again.', 'bad', 9000); return; }
    }
    const r = await this.post('/api/updates/install', { version: a.version });
    if (r) toast('Installing', r.text || 'The ground station opens again by itself.', 'ok', 0);
  },
};
