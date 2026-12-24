// Optional parts of the GCS (2026-11-12): Copilot chat model, light simulator (PX4 SIH), 3D simulator
// (Gazebo). The GCS server says what is installed and switched on (/api/features, components.py);
// pages listen here and hide what is not active, so a GCS without a simulator or without the
// Copilot shows no trace of them. Settings -> Components switches installed parts on or off.
import { h, icon, api, toast, fill } from './core.js';

export const features = {
  data: null,                       // last /api/features reply
  listeners: new Set(),
  on(fn) { this.listeners.add(fn); if (this.data) fn(this.data); },
  off: new Set(),                   // functions the chosen hardware does not have (Settings -> Hardware, session.js)
  has(fn) { return !this.off.has(fn); },
  setOff(list) {
    const next = new Set(list || []);
    if ([...next].sort().join() === [...this.off].sort().join()) return;
    this.off = next;
    this.listeners.forEach(fn => { try { fn(this.data); } catch (e) { console.error('features', e); } });
  },
  active(name) { return (name === 'copilot' ? this.has('assistant') : this.has('simulation')) && (!this.data || !!this.data.components?.[name]?.active); },   // unknown yet = keep showing
  get simulation() { return this.has('simulation') && (!this.data || !!this.data.simulation); },
  set(data) {
    const before = JSON.stringify(this.data);
    this.data = data;
    if (JSON.stringify(data) !== before) this.listeners.forEach(fn => { try { fn(data); } catch (e) { console.error('features', e); } });
  },
};

export async function refreshFeatures() {
  try { features.set(await api('/api/features')); } catch { /* server restarting: keep the last answer */ }
}

export function startFeatures() {
  refreshFeatures();
  setInterval(refreshFeatures, 15000);
}

const ICONS = { copilot: 'ai', sim_light: 'sim', sim_3d: 'grid' };

/** Settings -> Components: what is installed, switch installed parts on or off. Returns the list element. */
export function componentsList() {
  const list = h('div', { class: 'cmp-list' });
  const draw = data => fill(list, Object.entries(data.components || {}).map(([name, c]) => {
    const toggle = h('input', { type: 'checkbox', checked: c.enabled, disabled: !c.installed, 'aria-label': c.label, onchange: async e => {
      e.target.disabled = true;
      try {
        const r = await api('/api/components', { name, enabled: e.target.checked });
        features.set(r); draw(r);
        toast(`${c.label}: ${e.target.checked ? 'on' : 'off'}`, e.target.checked ? 'Available in the GCS now.' : 'Hidden from the GCS; it stays installed.', 'ok');
      } catch (err) { toast('Not changed', err.message, 'bad'); e.target.checked = !e.target.checked; e.target.disabled = false; }
    } });
    return h('div', { class: `cmp-item${c.active ? ' on' : ''}` },
      h('span', { class: 'cmp-ic', html: icon(ICONS[name] || 'grid') }),
      h('div', {}, h('b', {}, c.label), h('p', {}, c.what),
        h('small', { class: 'faint' }, c.installed ? `Installed · ${c.size}` : `Not installed (${c.size}). Add it with the installer: `,
          c.installed ? null : h('code', {}, `aerixis-setup --add ${name}`))),
      h('label', { class: 'switch', title: c.installed ? 'Switch on or off' : 'Not installed' }, toggle, h('span', { class: 'slider' })));
  }).concat(data.version ? [h('small', { class: 'faint', style: { display: 'block', marginTop: '8px' } },
    `AERIXIS Mission Control ${data.version} · settings in ${data.config_dir}`)] : []));
  draw(features.data || { components: {} });
  refreshFeatures().then(() => features.data && draw(features.data));
  return list;
}

/** The same list in a dialog (Appearance panel -> Components). */
export function openComponents() {
  const dialog = h('dialog', { class: 'glass-dialog cmp-dialog' },
    h('div', { class: 'card-head' }, h('div', { class: 'card-icon', html: icon('grid') }), h('h3', {}, 'Software components')),
    h('p', { class: 'muted' }, 'The ground station is always installed. Switch the optional parts on or off here; a part that is not installed is added with the installer.'),
    componentsList(),
    h('div', { class: 'row end', style: { marginTop: '16px' } }, h('button', { class: 'btn primary', onclick: () => close() }, 'Done')));
  const close = () => { dialog.close(); dialog.remove(); };
  dialog.addEventListener('cancel', close);
  document.body.append(dialog); dialog.showModal();
}
