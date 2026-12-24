"""Help desk (2026-12-24): what is wrong with the connection, in plain words, and a support report without secrets.

The checks follow the path of the data: this computer -> network -> MK15 or HM30 -> drone computer -> pairing -> heartbeat.
Each one says what was found and, where the GCS can repair it itself, which button does so. Reading only: no check sends a
command to a drone.
"""
import io
import json
import platform
import re
import time
import zipfile

SECRET = re.compile(r'(?i)("?(?:token|password|passphrase|pin|secret|hash|salt|key)"?\s*[:=]\s*"?)([^",\s}]{4,})')
LONG = re.compile(r'\b[A-Za-z0-9_\-]{40,}\b')
MAC = re.compile(r'\b((?:[0-9a-fA-F]{2}:){3})(?:[0-9a-fA-F]{2}:){2}[0-9a-fA-F]{2}\b')


def scrub(text):
    """Text that may be shown to someone helping: no tokens, passwords, hashes or full network card numbers."""
    text = SECRET.sub(lambda m: m.group(1) + '(removed)', str(text))
    return MAC.sub(lambda m: m.group(1) + 'xx:xx:xx', LONG.sub('(removed)', text))


def item(key, title, state, text, fix=None):
    return dict(id=key, title=title, state=state, text=text, fix=fix)


def checks(facts):
    """[{id, title, state: ok | wait | bad | info, text, fix}] from a snapshot of everything (see server.help_facts)."""
    out = []
    net, state, access, drones = facts['net'], facts['state'], facts['access'], facts['drones']
    networks = net.get('networks') or []
    # 1. Simulation mode hides every real drone: the most common "nothing connects".
    if facts['mode'] == 'sim':
        out.append(item('mode', 'Mode', 'bad', 'The GCS is in Simulation mode, so real drones are not contacted.', dict(label='Switch to Field mode', action='field')))
    else:
        out.append(item('mode', 'Mode', 'ok', 'Field mode: real drones.'))
    # 2. This computer's networks.
    if networks:
        names = ', '.join(f"{n['ssid'] or n['adapter']} ({n['own_ip']})" for n in networks)
        out.append(item('network', 'This computer', 'ok', f'Connected: {names}.'))
    else:
        out.append(item('network', 'This computer', 'bad', 'No network. Join the router\'s Wi-Fi, or plug in the HM30 cable.'))
    same = [n for n in networks if n['network'] == '192.168.144.0/24' or n.get('drone_ip')]
    if len(same) > 1:
        out.append(item('twice', 'Two paths to 192.168.144.x', 'bad', 'Two adapters are on the drone network at once, so data may leave by the wrong one. Unplug one of them.'))
    if (net.get('way') or {}).get('offer'):
        out.append(item('way', 'HM30 on the router', 'bad', 'A drone answers on this router, but this computer has no address on the drone\'s network yet.',
                        dict(label='Open Networks', action='networks')))
    # 3. The operating system.
    if access['firewall'] == 'missing':
        out.append(item('firewall', 'Firewall', 'bad', 'Windows blocks the drone\'s data for this program.', dict(label='Allow it', action='firewall')))
    elif access['firewall'] in ('check', 'unknown'):
        out.append(item('firewall', 'Firewall', 'wait', access['text'] if access['firewall'] == 'check' else 'The firewall could not be read.',
                        dict(label='Allow it', action='firewall') if access['can_repair'] else None))
    else:
        out.append(item('firewall', 'Firewall', 'ok', access['text']))
    if access['serial'] == 'missing':
        out.append(item('serial', 'USB radio', 'bad', 'This user may not open USB radios.', dict(label='Allow it', action='serial')))
    # 4. MK15 / HM30.
    hubs = [d for n in networks for d in n['devices'] if d['kind'] in ('mk15', 'ground', 'drone')]
    here = [d for d in hubs if d['status'] != 'missing']
    serial = (state.get('connection') or {}).get('type') == 'serial' or any(k.get('type') == 'serial' for k in state.get('links') or [])
    if here:
        out.append(item('hub', 'MK15 / HM30', 'ok', ', '.join(f"{d['label'] or d['name']} at {d['ip']}" for d in here) + '.'))
        for d in here:
            if d['kind'] == 'mk15' and not d['app']:
                out.append(item('app-' + d['ip'], f"AERIXIS Link on {d['ip']}", 'bad', 'The app is not running on this MK15, so the drone behind it cannot be reached. Open it and press Start.',
                                dict(label='How to', action='guide:mk15')))
    elif serial:
        out.append(item('hub', 'Radio', 'ok', 'A USB radio is used instead of the network.'))
    elif hubs:
        out.append(item('hub', 'MK15 / HM30', 'bad', ', '.join(f"{d['label'] or d['name']} ({d['ip']})" for d in hubs) + ' was here before but does not answer now.',
                        dict(label='Search again', action='scan')))
    elif networks:
        lonely = all(len([d for d in n['devices'] if d['status'] != 'missing']) <= 1 for n in networks) and all(n['scanned_at'] for n in networks)
        out.append(item('hub', 'MK15 / HM30', 'bad', 'None found.' + (' Only the router answers: it may keep Wi-Fi devices apart ("client isolation" or a guest network). Switch that off in the router.'
                                                                    if lonely else ' Is the MK15 on the same router, with AERIXIS Link running?'), dict(label='Search again', action='scan')))
    # 5. The drone computer.
    computers = [(d, b) for d in here for b in d['behind'] if b['kind'] == 'pi'] + [(d, d) for n in networks for d in n['devices'] if d['kind'] == 'pi' and not any(h['kind'] in ('ground', 'drone') for h in here)]
    up = [b for _, b in computers if b['status'] == 'on']
    if up:
        out.append(item('pi', 'Drone computer', 'ok', f'{len(up)} answer{"s" if len(up) == 1 else ""}.'))
    elif here:
        out.append(item('pi', 'Drone computer', 'bad', 'No drone computer answers behind it. Is the drone on, and are its Pi and air unit on the same switch? '
                                                       'Behind an MK15 the Pi must not use 192.168.144.20.'))
    # 6. Pairing and heartbeat.
    waiting = [d for d in drones if d.get('status') == 'not_paired']
    ready = [d for d in drones if d.get('status') == 'available' and not d.get('listed')]
    if waiting:
        out.append(item('pair', 'Pairing', 'wait', ', '.join(d['drone_id'] for d in waiting) + ' answers but does not know this ground station yet. Enter its panel PIN once.',
                        dict(label='Enter PIN', action='pair')))
    if ready:
        out.append(item('ready', 'Ready to connect', 'wait', ', '.join(d['drone_id'] for d in ready) + ' is paired and waiting.', dict(label='Connect', action='connect')))
    heard = [d for d in drones if d.get('heard')]
    if heard:
        out.append(item('heartbeat', 'Telemetry', 'ok', ', '.join(d['drone_id'] for d in heard) + (' sends' if len(heard) == 1 else ' send') + ' data.'))
    elif facts['mode'] != 'sim':
        listed = [d for d in drones if d.get('listed')]
        out.append(item('heartbeat', 'Telemetry', 'bad' if listed else 'info', (', '.join(d['drone_id'] for d in listed) + ' is on the aircraft list but silent.') if listed else
                        'No drone is on the aircraft list yet.'))
    for sid, links in (state.get('link_conflicts') or {}).items():
        out.append(item(f'twin-{sid}', 'Two drones with one number', 'bad', f'System ID {sid} is heard on {" and ".join(map(str, links))}. Give each drone its own number on its onboard panel.'))
    if facts.get('other_programs'):
        out.append(item('ports', 'Other programs', 'info', facts['other_programs']))
    return out


def report(facts, logs):
    """The support report as zip bytes. Everything passes scrub()."""
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, 'w', zipfile.ZIP_DEFLATED) as pack:
        def add(name, value):
            pack.writestr(name, scrub(value if isinstance(value, str) else json.dumps(value, indent=1, default=str)))
        add('summary.txt', '\n'.join([f"AERIXIS ground station {facts['version']}", f'{platform.platform()}, Python {platform.python_version()}',
                                      time.strftime('%Y-%m-%d %H:%M:%S %z'), ''] + [f"[{c['state']:4}] {c['title']}: {c['text']}" for c in checks(facts)]))
        add('network.json', facts['net'])
        add('link.json', {k: v for k, v in facts['state'].items() if k not in ('logs', 'trajectory', 'mission_steps')})
        add('drones.json', facts['drones'])
        add('computer.json', dict(facts.get('specs') or {}, access=facts['access'], hardware=facts.get('hardware')))
        add('messages.txt', '\n'.join(f"{e.get('time', '')} {e.get('severity', '')} {e.get('message', '')}" for e in facts['state'].get('logs') or [] if isinstance(e, dict)))
        for name, text in logs.items():
            add(name, text[-200_000:])
    return buffer.getvalue()
