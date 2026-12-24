"""The operator's hardware, and what the GCS shows for it (2026-12-24).

Settings -> Hardware: pick the parts once and the pages show only what these parts can do. A drone without a camera has no
detection picture, a fleet without LoRa no LoRa state. Nothing is removed: a part picked later brings its functions back.

Two rules keep this safe:
  * flight controls, emergency, telemetry and warnings belong to no part, so they can never be hidden;
  * the profile only changes what is shown. The drones' own settings and limits are not touched.
"""
import json
import os
import platform
import re
import shutil
import sys
import threading
import time
from pathlib import Path

import osnet
from accounts import private_write

# part -> (title, "one" or "many", choices). A choice: id, name, what it is, functions it brings.
CATALOG = [
    dict(id='link', title='Link to the drones', pick='many', ask='How does this computer reach the drones?', choices=[
        dict(id='mk15', name='SIYI MK15 on a router', about='Controllers join your router; AERIXIS Link passes each drone on', brings=['network', 'mk15']),
        dict(id='mk15_usb', name='SIYI MK15 by USB cable', about='The upgrade port of the MK15, one cable per drone', brings=['serial', 'mk15']),
        dict(id='hm30', name='SIYI HM30 by LAN cable', about='Ground unit on this computer\'s Ethernet port or on a LAN port of your router', brings=['network', 'hm30']),
        dict(id='radio', name='Telemetry radio on USB', about='433 / 915 MHz radio pair (telemetry only, no video)', brings=['serial', 'radio']),
        dict(id='lan', name='Same Wi-Fi or LAN', about='Drone computer directly on this network, bench tests', brings=['network'])]),
    dict(id='onboard', title='Drone computer', pick='one', ask='Which computer flies on the drone?', choices=[
        dict(id='pi5_hailo', name='Raspberry Pi 5 with AI HAT', about='Hailo accelerator: person detection and tracking on board', brings=['onboard', 'ai']),
        dict(id='pi5', name='Raspberry Pi 5', about='No accelerator: detection runs slowly on its CPU', brings=['onboard', 'ai']),
        dict(id='jetson', name='NVIDIA Jetson', about='Orin Nano / NX', brings=['onboard', 'ai']),
        dict(id='none', name='No drone computer', about='Flight controller and radio only', brings=[])]),
    dict(id='camera', title='Camera', pick='one', ask='Which camera is on the drone?', choices=[
        dict(id='a8mini', name='SIYI A8 mini', about='3-axis gimbal, video over the network', brings=['camera', 'gimbal']),
        dict(id='rtsp', name='Other network camera', about='Fixed camera with an RTSP address', brings=['camera']),
        dict(id='none', name='No camera', about='Hides detection, tracking and camera windows', brings=[])]),
    dict(id='payload', title='Payload', pick='one', ask='What does the drone carry?', choices=[
        dict(id='servo', name='Servo drop', about='One or more packages released by servos', brings=['payload']),
        dict(id='none', name='Nothing to drop', about='Hides packages and deliveries', brings=[])]),
    dict(id='fleet', title='Fleet', pick='one', ask='How many drones fly together?', choices=[
        dict(id='one', name='One drone', about='Hides swarm and drone-to-drone functions', brings=[]),
        dict(id='few', name='2 to 4 drones', about='Separate areas, drone-to-drone messages', brings=['swarm']),
        dict(id='many', name='5 or more drones', about='The same, with compact lists', brings=['swarm', 'compact'])]),
    dict(id='mesh', title='Drone to drone', pick='many', ask='How do the drones talk to each other?', needs='swarm', choices=[
        dict(id='ip', name='Through the ground station', about='HM30 / MK15 network, relayed by this computer', brings=['mesh']),
        dict(id='lora', name='LoRa modem', about='E22 modem on each drone, also without the network', brings=['mesh', 'lora'])]),
    dict(id='sim', title='Simulation', pick='one', ask='Do you want to practise with simulated drones?', choices=[
        dict(id='on', name='Show simulation', about='Needs the simulator parts (Linux)', brings=['simulation']),
        dict(id='off', name='Real drones only', about='Hides Simulation mode everywhere', brings=[])]),
    dict(id='computer', title='This computer', pick='one', ask='How strong is this computer?', choices=[
        dict(id='full', name='Everything on', about='Satellite and 3D map, animations', brings=['map3d', 'motion', 'assistant']),
        dict(id='balanced', name='Balanced', about='Fewer animations, 3D map on request', brings=['map3d', 'assistant']),
        dict(id='light', name='Light', about='Flat map, no animations: for old or small laptops and long battery life', brings=[])])]
FUNCTIONS = sorted({f for part in CATALOG for c in part['choices'] for f in c['brings']})
# What everybody had before this file existed: every function.
ALL_ON = dict(link=['mk15', 'mk15_usb', 'hm30', 'radio', 'lan'], onboard='pi5_hailo', camera='a8mini', payload='servo', fleet='few', mesh=['ip', 'lora'],
              sim='on', computer='full')
_specs = None
_specs_lock = threading.Lock()


def clean(chosen):
    """A complete, valid selection from whatever was sent or saved."""
    out = {}
    for part in CATALOG:
        ids = [c['id'] for c in part['choices']]
        value = (chosen or {}).get(part['id'], ALL_ON[part['id']])
        if part['pick'] == 'many':
            value = value if isinstance(value, list) else [value]
            out[part['id']] = [i for i in ids if i in value]
        else:
            out[part['id']] = value if value in ids else ALL_ON[part['id']]
    if not out['link']:
        raise ValueError('Choose at least one link to the drones')
    return out


def functions(chosen):
    """The functions a selection brings, sorted."""
    on = set()
    for part in CATALOG:
        value = chosen[part['id']]
        for c in part['choices']:
            if c['id'] == value or (isinstance(value, list) and c['id'] in value):
                on.update(c['brings'])
    if 'swarm' not in on:
        on -= {'mesh', 'lora'}
    if 'onboard' not in on:
        on -= {'ai'}
    if 'camera' not in on:
        on -= {'ai'}
    return sorted(on)


# ------------------------------------------------------------------------------------------ this computer
def _gpus():
    """Names of the graphics cards, best effort."""
    if osnet.WINDOWS:
        shell = os.path.join(os.environ.get('SystemRoot', r'C:\Windows'), r'System32\WindowsPowerShell\v1.0\powershell.exe')
        text = osnet.run([shell, '-NoProfile', '-NonInteractive', '-Command', 'Get-CimInstance Win32_VideoController | % { $_.Name }'], timeout=15)
        return [line.strip() for line in text.splitlines() if line.strip()][:4]
    names = []
    for line in osnet.run(['lspci', '-mm'], timeout=4).splitlines():
        part = re.findall(r'"([^"]*)"', line)
        if len(part) >= 3 and re.search(r'VGA|3D|Display', part[0]):
            brand = 'NVIDIA' if 'NVIDIA' in part[1] else 'AMD' if re.search(r'AMD|ATI|Advanced Micro', part[1]) else 'Intel' if 'Intel' in part[1] else part[1]
            model = re.search(r'\[([^\]]+)\]', part[2])
            names.append(f'{brand} {model.group(1) if model else part[2]}'[:70])
    if any(n.startswith('NVIDIA') for n in names):           # its own tool knows cards newer than the PCI list
        own = [line.strip() for line in osnet.run(['nvidia-smi', '--query-gpu=name', '--format=csv,noheader'], timeout=6).splitlines() if line.strip()]
        names = own + [n for n in names if not n.startswith('NVIDIA')] if own else names
    return names[:4]


def _memory_gb():
    try:
        if osnet.WINDOWS:
            import ctypes

            class Status(ctypes.Structure):
                _fields_ = [('length', ctypes.c_ulong), ('load', ctypes.c_ulong)] + [(n, ctypes.c_ulonglong) for n in
                            ('total', 'free', 'page_total', 'page_free', 'virtual_total', 'virtual_free', 'extended')]
            status = Status()
            status.length = ctypes.sizeof(Status)
            ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(status))
            return round(status.total / 2 ** 30)
        return round(os.sysconf('SC_PAGE_SIZE') * os.sysconf('SC_PHYS_PAGES') / 2 ** 30)
    except (OSError, ValueError, AttributeError):
        return None


def _processor():
    if osnet.WINDOWS:
        try:
            import winreg
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'HARDWARE\DESCRIPTION\System\CentralProcessor\0') as key:
                return winreg.QueryValueEx(key, 'ProcessorNameString')[0].strip()
        except (OSError, ImportError):
            return platform.processor()
    try:
        with open('/proc/cpuinfo', encoding='utf-8', errors='replace') as stream:
            return next(line.split(':', 1)[1].strip() for line in stream if line.startswith('model name'))
    except (OSError, StopIteration):
        return platform.processor() or platform.machine()


def recommend(cores, memory_gb, gpus):
    """full / balanced / light from what the computer has."""
    strong = any(re.search(r'NVIDIA|GeForce|RTX|GTX|Radeon (RX|Pro)|Arc', g, re.I) for g in gpus)
    if (memory_gb or 8) < 6 or (cores or 4) <= 2:
        return 'light'
    return 'full' if strong or ((memory_gb or 0) >= 12 and (cores or 0) >= 8) else 'balanced'


def specs():
    """This computer: processor, graphics, memory, system and the display setting that suits it."""
    global _specs
    with _specs_lock:
        if _specs is None:
            cores, memory, gpus = os.cpu_count(), _memory_gb(), _gpus()
            system = platform.platform(terse=True)
            if sys.platform.startswith('linux'):
                try:
                    system = platform.freedesktop_os_release().get('PRETTY_NAME', system)
                except (OSError, AttributeError):
                    pass
            _specs = dict(processor=re.sub(r'\s+', ' ', _processor()), cores=cores, memory_gb=memory, gpus=gpus, system=system,
                          recommended=recommend(cores, memory, gpus))
        out = dict(_specs)
    try:
        out['free_gb'] = round(shutil.disk_usage(Path.home()).free / 1e9)
    except OSError:
        out['free_gb'] = None
    return out


def detect(networks=None, serial_ports=(), panels=()):
    """What is plugged in or answering right now -> {part: choice(s)} with the reason for each, to start the selection from."""
    found, why = {'link': []}, {}

    def link(choice, reason):
        if choice not in found['link']:
            found['link'].append(choice)
            why[f'link.{choice}'] = reason
    for net in (networks or {}).get('networks', []):
        for d in net['devices']:
            if d['status'] == 'missing':
                continue
            if d['kind'] == 'mk15':
                link('mk15', f"MK15 at {d['ip']}")
            elif d['kind'] == 'ground' or (net['kind'] == 'siyi' and d['kind'] in ('air', 'pi')):
                link('hm30', f"HM30 network on {net['adapter'] or net['device']}" if net['kind'] == 'siyi' else f"HM30 on the router {net['ssid'] or net['gateway']}")
            elif d['kind'] in ('pi', 'drone'):
                link('lan', f"drone computer at {d['ip']}")
            drone = d.get('drone') or {}
            if d['kind'] == 'camera' or any(b['kind'] == 'camera' and b['status'] == 'on' for b in d.get('behind') or []):
                found['camera'], why['camera'] = 'a8mini', 'its video server answers'
            if drone.get('version'):
                found.setdefault('onboard', 'pi5_hailo')
                why['onboard'] = f"{drone.get('host') or 'drone computer'} runs AERIXIS {drone['version']}"
    for port in serial_ports or ():
        text = f"{port.get('description', '')} {port.get('hwid', '')}"
        if port.get('is_usb') and re.search(r'CP210|CH340|CH34|FT23|0403|10C4|1A86', text, re.I):
            link('radio', f"radio on {port.get('device')}")
    drones = {(d.get('drone') or {}).get('drone_id') for n in (networks or {}).get('networks', []) for d in n['devices']} - {None, ''}
    if len(drones) > 1:
        found['fleet'], why['fleet'] = 'few', f'{len(drones)} drones answer'
    mine = specs()
    found['computer'] = mine['recommended']
    why['computer'] = f"{mine['cores']} cores, {mine['memory_gb'] or '?'} GB memory" + (f", {mine['gpus'][0]}" if mine['gpus'] else '')
    if not found['link']:
        found.pop('link')
    return dict(found=found, why=why)


class HardwareProfile:
    def __init__(self, config_dir):
        self.path = Path(config_dir) / 'hardware.json'
        self.lock = threading.Lock()
        self.saved = None
        try:
            data = json.loads(self.path.read_text(encoding='utf-8'))
            self.saved = dict(chosen=clean(data.get('chosen')), name=str(data.get('name') or '')[:60], at=data.get('at'))
        except (OSError, ValueError, AttributeError):
            pass

    def snapshot(self):
        with self.lock:
            chosen = self.saved['chosen'] if self.saved else clean({})
            on = functions(chosen)
            return dict(set_up=self.saved is not None, name=(self.saved or {}).get('name', ''), chosen=chosen, catalog=CATALOG, on=on,
                        off=[f for f in FUNCTIONS if f not in on])

    def save(self, chosen, name=''):
        chosen = clean(chosen)
        with self.lock:
            self.saved = dict(chosen=chosen, name=' '.join(str(name or '').split())[:60], at=round(time.time()))
            private_write(self.path, json.dumps(self.saved, indent=1))
        return self.snapshot()

    def reset(self):
        """Back to "everything shown"."""
        with self.lock:
            self.saved = None
            try:
                self.path.unlink()
            except FileNotFoundError:
                pass
        return self.snapshot()
