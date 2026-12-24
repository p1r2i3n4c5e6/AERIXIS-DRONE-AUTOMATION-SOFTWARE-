// More drone links (2026-12-23): one MK15 per drone beside the main link, all open at the same time
// (GCS server: as2_link/extra_links.py). Card on the Connect page, Field mode only.
import { h, icon, card, badge, hint, api, store, toast, fill, refreshPorts, confirmDialog, kbps } from './core.js';

const BAUDS = [57600, 115200, 230400, 460800, 921600];

export function linksCard() {
  const type = h('select', { onchange: () => syncForm() }, h('option', { value: 'serial' }, 'USB cable (MK15 upgrade port)'), h('option', { value: 'udp' }, 'Network (MK15 hotspot, HM30)'));
  const port = h('select'), baud = h('select', {}, ...BAUDS.map(b => h('option', { value: b }, b)));
  baud.value = 230400;
  const host = h('input', { placeholder: '192.168.144.21' }), udpPort = h('input', { type: 'number', value: 14550 });
  const name = h('input', { placeholder: 'MK15 no. 2', maxlength: 40 });
  const usbFields = [h('label', { class: 'field' }, 'USB port', port), h('label', { class: 'field' }, 'Baud rate', baud, h('small', {}, 'same in SIYI TX and on the Pi'))];
  const netFields = [h('label', { class: 'field' }, 'Drone IP address', host, h('small', {}, 'the Pi of that drone')), h('label', { class: 'field' }, 'Drone port', udpPort)];
  const addBtn = h('button', { class: 'btn primary', onclick: () => add() }, h('span', { html: icon('plus') }), 'Add link');
  const warn = h('div'), list = h('div', { style: { marginBottom: '10px' } });
  const tbody = h('tbody');
  const table = h('div', { style: { overflowX: 'auto' } }, h('table', { class: 'table' },
    h('thead', {}, h('tr', {}, ...['Link', 'Drone', 'Status', 'Quality', 'Reply', '↓ / ↑ KB/s', ''].map(x => h('th', {}, x)))), tbody));
  const none = h('p', { class: 'faint', style: { margin: '4px 0' } }, 'None yet. Keep the HM30 as the main link above and add one link here for each MK15.');
  const rows = new Map();
  let portsKey = null;

  const el = card({ title: 'More drone links', sub: 'one MK15 per drone, all open at the same time as the main link', ic: 'radio', accent: 'cyan', cls: 'span-all',
    right: h('button', { class: 'btn sm ghost', title: 'Rescan USB ports', onclick: () => refreshPorts(), html: icon('refresh') }) },
    warn, list,
    h('div', { class: 'fields' }, h('label', { class: 'field' }, 'Connection', type), ...usbFields, ...netFields, h('label', { class: 'field' }, 'Name', name)),
    h('div', { class: 'row', style: { marginTop: '8px' } }, addBtn));

  function syncForm() {
    const usb = type.value === 'serial';
    for (const e of usbFields) e.style.display = usb ? '' : 'none';
    for (const e of netFields) e.style.display = usb ? 'none' : '';
  }
  function fillPorts() {
    const key = store.ports.map(p => p.device).join();
    if (key === portsKey) return;
    portsKey = key;
    const keep = port.value;
    port.replaceChildren(...(store.ports.length
      ? store.ports.map(p => h('option', { value: p.device }, `${p.device}${p.description && p.description !== 'n/a' ? ' — ' + p.description : ''}`))
      : [h('option', { value: '' }, 'no USB port found')]));
    if (keep && [...port.options].some(o => o.value === keep)) port.value = keep;
  }
  async function add() {
    addBtn.classList.add('busy');
    try {
      const label = name.value.trim();
      const r = await api('/api/links/add', type.value === 'serial' ? { type: 'serial', port: port.value, baud: +baud.value, label }
        : { type: 'udp', host: host.value.trim(), port: +udpPort.value, label });
      name.value = '';
      toast('Link added', `${r.label}: its drone appears here within a few seconds.`, 'ok');
    } catch (e) { toast('Link not added', e.message, 'bad', 9000); } finally { addBtn.classList.remove('busy'); }
  }
  async function remove(l) {
    if (!(await confirmDialog(`Remove ${l.label}?`, 'The GCS closes this link. Its drone can no longer be reached from here until you add the link again.', { ok: 'Remove', kind: 'danger' }))) return;
    try { await api('/api/links/remove', { id: l.id }); toast(`${l.label} removed`); } catch (e) { toast('Remove failed', e.message, 'bad'); }
  }

  el.update = st => {
    const field = store.mode !== 'sim';
    el.style.display = field ? '' : 'none';
    if (!field) return;
    fillPorts();
    fill(warn, Object.entries(st.link_conflicts || {}).map(([sid, names]) => hint(h('span', {}, h('b', {}, `System ID ${sid} is on two links: ${names.join(' and ')}. `),
      'Only the first is used. If these are two drones, give each its own system ID. If it is one drone, remove one of the links.'), 'bad')));
    const links = st.links || [], sys = st.systems || {};
    const drone = sid => store.fleet.find(d => String(d.endpoint || '').endsWith('//' + sid))?.label || `system ${sid}`;
    // Rows are kept per link and only their cells refreshed, so the remove button never moves under the mouse.
    const shown = links.map(l => {
      let row = rows.get(l.id);
      if (!row) {
        row = h('tr'); row._cells = [0, 1, 2, 3, 4, 5].map(() => h('td'));
        row.append(...row._cells, h('td', {}, h('button', { class: 'btn sm ghost', title: 'Remove this link', onclick: () => remove(row._link) }, '✕')));
        rows.set(l.id, row);
      }
      row._link = l;
      const c = row._cells, values = key => l.systems.map(s => sys[s]?.[key]).filter(v => v != null), pct = values('link_pct'), ms = values('reply_ms');
      fill(c[0], [h('b', {}, l.label), h('div', { class: 'faint mono', style: { fontSize: '11px', overflowWrap: 'anywhere' } }, l.target)]);
      c[1].textContent = l.systems.length ? l.systems.map(drone).join(', ') : '—';
      fill(c[2], [badge(l.alive ? 'CONNECTED' : l.open ? 'no drone heard' : l.error || 'closed', l.alive ? 'ok' : l.open ? 'warn' : 'bad')]);
      c[3].className = c[4].className = 'mono'; c[5].className = 'mono faint';
      c[3].textContent = pct.length ? Math.min(...pct) + '%' : '—';
      c[4].textContent = ms.length ? Math.max(...ms) + ' ms' : '—';
      c[5].textContent = `${kbps(l.rx_rate)} / ${kbps(l.tx_rate)}`;
      return row;
    });
    for (const id of [...rows.keys()]) if (!links.some(l => l.id === id)) rows.delete(id);
    if (shown.length) fill(tbody, shown);
    fill(list, [shown.length ? table : none]);
  };
  syncForm(); fillPorts();
  return el;
}
