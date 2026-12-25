"""The real installer on a real Windows (2026-12-24). GitHub runs it on every push (tools/github/aerixis-gcs.yml); it needs
administrator rights and a computer that nobody uses, because it installs, updates and removes AERIXIS Mission Control.

    python tests/windows_check.py AERIXIS-Mission-Control-Setup-1.5.0-beta.7.exe [folder for pictures and logs]
    python tests/windows_check.py --running http://127.0.0.1:8765 14551        only the checks of a running ground station (any system)

One line per check; the exit code is the number of failed ones.
"""
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

from fake_camera import check_raw_feed

NAME = 'AERIXIS Mission Control'
failed = []


def check(what, ok, detail=''):
    print(f"{'ok    ' if ok else 'FAILED'} {what}{f' ({detail})' if detail != '' else ''}", flush=True)
    if not ok:
        failed.append(what)
    return bool(ok)


def until(what, seconds, every=0.5):
    """The first true answer of what(), or its last one."""
    end, value = time.monotonic() + seconds, None
    while time.monotonic() < end:
        try:
            value = what()
        except (OSError, ValueError) as exc:
            value = None if not isinstance(exc, ValueError) else value
        if value:
            return value
        time.sleep(every)
    return value


def ask(url, path, body=None, timeout=20):
    request = urllib.request.Request(url + path, data=None if body is None else json.dumps(body).encode(),
                                     headers={'X-AS2-GCS': '1', 'Content-Type': 'application/json'})
    with urllib.request.urlopen(request, timeout=timeout) as reply:
        data = reply.read()
        return json.loads(data) if 'json' in reply.headers.get('Content-Type', '') else data


def own_address():
    """The address other computers know this one by (nothing is sent)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(('192.0.2.1', 9))
            return s.getsockname()[0]
        except OSError:
            return '127.0.0.1'


# ----------------------------------------------------------------------------------- a running ground station
def heartbeat(number):
    """A MAVLink 2 heartbeat of a drone (system 2) that stands disarmed on the ground, written out byte by byte."""
    body = bytes([0, 0, 0, 0, 2, 12, 0, 3, 3])                            # custom mode, quadrotor, PX4, base mode 0 = disarmed, standby, v2
    head = bytes([len(body), 0, 0, number & 255, 2, 1, 0, 0, 0])
    crc = 0xffff
    for byte in head + body + bytes([50]):                                 # 50: the extra byte of the heartbeat message
        part = byte ^ (crc & 0xff)
        part = (part ^ (part << 4)) & 0xff
        crc = ((crc >> 8) ^ (part << 8) ^ (part << 3) ^ (part >> 4)) & 0xffff
    return b'\xfd' + head + body + crc.to_bytes(2, 'little')


def check_running(url, listen_port):
    page = ask(url, '/').decode('utf-8', 'replace')
    files = re.findall(r'(?:src|href)="(/[^"]+)"', page)
    bad = []
    for path in files:
        try:
            ask(url, path)
        except OSError as exc:
            bad.append(f'{path}: {exc}')
    check('the page and all its files load', files and not bad, bad or f'{len(files)} files')
    for path in ('/api/state', '/api/session', '/api/net', '/api/hardware', '/api/updates', '/api/help', '/api/access', '/api/security', '/api/lan'):
        try:
            answer = ask(url, path)
            check(f'{path} answers', isinstance(answer, dict) and answer, answer.get('error') or '')
        except OSError as exc:
            check(f'{path} answers', False, exc)

    # The fault of 1.4.5: a drone on UDP was never heard on Windows. The drone uses this computer's network address, not 127.0.0.1.
    address = own_address()
    drone = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    drone.bind((address, 0))
    drone.settimeout(0.2)
    got = []
    ask(url, '/api/connect', dict(type='udp', host=address, port=drone.getsockname()[1], listen_port=listen_port))

    def beat(count=[0]):
        count[0] += 1
        drone.sendto(heartbeat(count[0]), (address, listen_port))
        try:
            got.append(drone.recv(2048))
        except OSError:
            pass
        return ask(url, '/api/state').get('connected') and got
    until(beat, 20, 0.2)
    state = ask(url, '/api/state')
    check('a drone on UDP is heard', state.get('connected'), address)
    check('and gets an answer', bool(got), f'{len(got)} packets')
    check('it is shown disarmed', not state.get('armed'))
    ask(url, '/api/disconnect', {})
    drone.close()

    ask(url, '/api/net/scan', {})
    net = until(lambda: (lambda n: n if n['networks'] and not n['scanning'] and all(x['scanned_at'] for x in n['networks']) else None)(ask(url, '/api/net')), 45, 1.0)
    found = [f"{n['own_ip']} on {n.get('label') or n['device']}: {len(n['devices'])} devices" for n in (net or ask(url, '/api/net'))['networks']]
    check('the network scanner finishes, on the network of this computer', net and any(address == n['own_ip'] for n in net['networks']), found)
    return state


# ------------------------------------------------------------------------------------------- the installation
def run(command, seconds=300):
    done = subprocess.run(command, capture_output=True, timeout=seconds, stdin=subprocess.DEVNULL)
    return done.returncode, (done.stdout + done.stderr).decode('utf-8', 'replace')


def netsh(line):
    return run(f'netsh advfirewall {line}')


def picture(folder, name):
    """What is on the screen now, for people who look at the build later. Never a reason to fail."""
    target = str(folder / f'{name}.png').replace("'", "''")
    script = ("Add-Type -AssemblyName System.Windows.Forms,System.Drawing; $b=[System.Windows.Forms.SystemInformation]::VirtualScreen; "
              "$p=New-Object System.Drawing.Bitmap $b.Width,$b.Height; $g=[System.Drawing.Graphics]::FromImage($p); "
              f"$g.CopyFromScreen($b.Left,$b.Top,0,0,$p.Size); $p.Save('{target}')")
    try:
        code, text = run(['powershell', '-NoProfile', '-NonInteractive', '-Command', script], 60)
        print(f'       picture {name}: {"saved" if code == 0 else text.strip()[:200]}', flush=True)
    except (OSError, subprocess.SubprocessError) as exc:
        print(f'       picture {name}: {exc}', flush=True)


def installed_programs(folder):
    """Process ids that run from the installation (through the installer's own tool)."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'installer' / 'windows'))
    import windows_setup
    return windows_setup.processes(folder / 'python')


def registry(name):
    import winreg
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'Software\Microsoft\Windows\CurrentVersion\Uninstall\AERIXIS-Mission-Control', 0,
                            winreg.KEY_READ | winreg.KEY_WOW64_64KEY) as key:
            return winreg.QueryValueEx(key, name)[0]
    except OSError:
        return None


def why_no_picture(folder):
    """The Raw feed failed: VLC again, as the program uses it and in a few other ways at the same time, and everything it says, for
    whoever reads this log."""
    sys.path[:0] = [str(folder / 'gcs' / 'backend'), str(folder / 'gcs' / 'as2_link')]
    import raw_video
    from fake_camera import FakeCamera
    ways = {'as the program does it': lambda x: x,
            'the same, with its log': lambda x: x,
            'without strict': lambda x: x.replace(',venc=avcodec{strict=-1}', ''),
            'strict=1': lambda x: x.replace('strict=-1', 'strict=1'),
            'in the size of the camera': lambda x: re.sub(r',width=\d+,height=\d+', '', x),
            'with more patience': lambda x: re.sub(r'caching=\d+$', 'caching=1500', x)}
    told, log, door = dict.fromkeys(ways, 'nothing'), Path(tempfile.mkdtemp()) / 'vlc.txt', free_port()

    def one(way):
        with FakeCamera() as camera:
            command, port = raw_video.program(camera.url, (1280, 720), 'H265/96')
            command = [ways[way](x) for x in command]
            if 'log' in way:                          # the remote control ends it properly: killed, it loses the end of its log
                command += ['--file-logging', f'--logfile={log}', '--verbose=2', '--extraintf=rc', '--rc-quiet', f'--rc-host=127.0.0.1:{door}']
            began, times, size = time.monotonic(), [], 0
            proc = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            while time.monotonic() < began + 20 and proc.poll() is None and len(times) < 50:
                try:
                    with socket.create_connection(('127.0.0.1', port), 2) as link, link.makefile('rb') as stream:
                        link.settimeout(max(0.5, began + 20 - time.monotonic()))
                        link.sendall(b'GET / HTTP/1.0\r\n\r\n')
                        for data in raw_video.pictures(stream):
                            times.append(time.monotonic() - began); size = len(data)
                            if len(times) == 50:
                                break
                except OSError:
                    time.sleep(0.3)
            told[way] = (f'{len(times)} pictures' + (f', the first after {times[0]:.1f} s, the last {size} bytes' if times else '')
                         + ('' if proc.poll() is None else f', it ended by itself with {proc.poll()}') + f', {camera.opened} connection(s) to the camera')
            if 'log' in way:
                try:
                    with socket.create_connection(('127.0.0.1', door), 2) as link:
                        link.sendall(b'shutdown\r\n'); proc.wait(5)
                except (OSError, subprocess.TimeoutExpired):
                    pass
            proc.kill(); proc.wait(10)
    threads = [threading.Thread(target=one, args=(way,)) for way in ways]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(45)
    for way, text in told.items():
        print(f'       VLC {way}: {text}', flush=True)
    if log.is_file():
        lines = [x for x in log.read_text(encoding='utf-8', errors='replace').splitlines() if not re.search(r'lua|art finder|meta|hotkeys|playlist|interface', x, re.I)]
        print('\n'.join('       | ' + x[:220] for x in lines[:220]), flush=True)


def free_port():
    with socket.socket() as free:
        free.bind(('127.0.0.1', 0))
        return free.getsockname()[1]


def corner_colour(path):
    """What the corner of a picture looks like to Windows, as (red, green, blue), or ()."""
    script = ("Add-Type -AssemblyName System.Drawing; $c = (New-Object System.Drawing.Bitmap '%s').GetPixel(10, 10); "
              "Write-Output ('{0} {1} {2}' -f $c.R, $c.G, $c.B)" % str(path.resolve()).replace("'", "''"))
    try:
        return tuple(int(x) for x in run(['powershell', '-NoProfile', '-NonInteractive', '-Command', script], 60)[1].split()[:3])
    except (OSError, ValueError, subprocess.SubprocessError):
        return ()


def check_second_address(folder):
    """The second address for an HM30 on the router. Tried on the adapter of the containers: this server needs its real one."""
    def addresses(name):
        return run(['powershell', '-NoProfile', '-NonInteractive', '-Command', f'(Get-NetIPAddress -AddressFamily IPv4 -InterfaceAlias "{name}").IPAddress'], 60)[1].split()
    name = next((n for n in ('vEthernet (nat)', 'vEthernet (Default Switch)') if addresses(n) and '.' in addresses(n)[0]), None)
    if name is None:
        print('       no spare network adapter here: the second address was not tried', flush=True)
        return
    before = addresses(name)
    code, text = run([str(folder / 'python' / 'python.exe'), str(folder / 'installer' / 'windows_setup.py'), 'address', name, '192.168.144.30'])
    after = until(lambda: (lambda a: a if '192.168.144.30' in a else None)(addresses(name)), 15, 1.0) or addresses(name)
    check('an adapter gets the second address and keeps its first', code == 0 and set(before) < set(after) and '192.168.144.30' in after, f'exit code {code} {text.strip()[:200]}, {before} -> {after}')
    netsh_ip = run(f'netsh interface ipv4 delete address name="{name}" address=192.168.144.30')
    check('and loses it again', until(lambda: '192.168.144.30' not in addresses(name), 15, 1.0), netsh_ip[1].strip()[:200])


def press_install(folder, python, settings, setup):
    """What the button "Install" on the Updates page does, by a program of the installed copy: the installer is started by it."""
    code = ('import sys, time; from pathlib import Path; sys.path[:0] = %r; from updater import Updater; '
            'Updater(Path(%r), "0")._start_installer(Path(%r)); time.sleep(600)'
            % ([str(folder / 'gcs' / part) for part in ('backend', 'as2_link')] + [str(folder / 'lib')], str(settings), str(setup)))
    subprocess.Popen([str(python), '-X', 'utf8', '-c', code], cwd=str(folder))


def check_installer(setup, results):
    url, version = 'http://127.0.0.1:8765', re.search(r'Setup-(.+)\.exe$', setup.name).group(1)
    folder, settings = Path(os.environ['PROGRAMFILES']) / NAME, Path(os.environ['APPDATA']) / 'AERIXIS'
    python = folder / 'python' / 'pythonw.exe'
    state_before = netsh('show allprofiles state')[1]
    code, _ = run([str(setup), '/S'])
    check('installs without a question', code == 0 and python.is_file(), f'exit code {code}')
    check('is listed in Settings > Apps', registry('DisplayVersion') == version, registry('DisplayVersion'))
    rules = {name: netsh(f'firewall show rule name="{NAME} {name}" verbose') for name in ('data', 'phones', 'out')}
    check('the firewall rules are there', all(code == 0 for code, _ in rules.values()), {n: c for n, (c, _) in rules.items()})
    text = rules['data'][1]
    check('only for this program, only from private networks', str(python).lower() in text.lower() and '192.168.0.0/16' in text and '10.0.0.0/8' in text)
    check('the firewall itself is as it was', netsh('show allprofiles state')[1] == state_before)

    def start():
        subprocess.Popen([str(python), '-X', 'utf8', str(folder / 'AERIXIS.pyw')], cwd=str(folder))
    start()
    if not check('the program opens', until(lambda: ask(url, '/api/state', timeout=3), 60)):
        return
    check_running(url, 14551)
    access = ask(url, '/api/access')
    check('it sees its own firewall rule', access.get('firewall') == 'allowed', access)
    check('it can install updates', ask(url, '/api/updates').get('kind') == 'windows')
    time.sleep(6)
    picture(results, 'program')
    if (Path(os.environ['PROGRAMFILES']) / 'VideoLAN' / 'VLC' / 'vlc.exe').is_file():
        before, shot = len(failed), results / 'raw_feed.jpg'
        said = check_raw_feed(url, check, shot)
        if len(failed) > before:
            why_no_picture(folder)
        else:
            colour = corner_colour(shot)
            if said.get('flat'):                       # what the page does with it: SPREAD in rawfeed.js
                colour = tuple(round((c - 127.5) * 1.164 + 127.5) for c in colour)
            check('its colours are right', len(colour) == 3 and all(abs(c - right) < 8 for c, right in zip(colour, (9, 33, 67))), f"{colour}, flat: {said.get('flat')}")
    else:
        print('       VLC is not installed here: the Raw feed was not tried', flush=True)

    check_second_address(folder)

    # An update, as from the Updates page: over the running program, with every setting kept.
    (settings / 'components.json').write_text('{"components": {"copilot": true}}')
    before = set(installed_programs(folder))
    check('window and server run', len(before) >= 2, len(before))
    code, _ = run([str(setup), '/S', '/UPDATE=1'])
    check('updates over the running program', code == 0, f'exit code {code}')
    check('the old program was closed', not before & set(installed_programs(folder)))
    check('settings are kept', 'true' in (settings / 'components.json').read_text())
    if not until(lambda: ask(url, '/api/state', timeout=3), 45):
        print('       it did not open again by itself: no desktop on this build server?', flush=True)
        start()
    check('it runs after the update', until(lambda: ask(url, '/api/state', timeout=3), 60))
    time.sleep(3)
    picture(results, 'after_update')

    # The same from the Updates page: now the program itself starts the installer, which has to close the program, but not itself.
    before, proof = set(installed_programs(folder)), folder / 'INSTALL.txt'
    proof.unlink()
    press_install(folder, python, settings, setup)
    check('an update started by the program itself is installed', until(proof.is_file, 90))
    check('the old program was closed for it', until(lambda: not before & set(installed_programs(folder)), 20))
    if not until(lambda: ask(url, '/api/state', timeout=3), 45):
        print('       it did not open again by itself: no desktop on this build server?', flush=True)
        start()
    check('it runs after that update too', until(lambda: ask(url, '/api/state', timeout=3), 60))

    run([str(folder / 'Uninstall.exe'), '/S'])
    check('uninstalls', until(lambda: not python.exists(), 60) and until(lambda: registry('DisplayVersion') is None, 20))
    check('takes its firewall rules away', netsh(f'firewall show rule name="{NAME} data"')[0] != 0)
    check('nothing of it runs any more', not installed_programs(folder))
    check('settings stay for the next time', (settings / 'components.json').is_file())
    log = Path(os.environ['LOCALAPPDATA']) / 'AERIXIS' / 'gcs.log'
    if log.is_file():
        shutil.copy(log, results / 'gcs.log')
        text = log.read_text(encoding='utf-8', errors='replace')
        check('no error in its log', 'Traceback' not in text, text[text.find('Traceback'):][:1500] if 'Traceback' in text else '')


if __name__ == '__main__':
    if sys.argv[1:2] == ['--running'] and len(sys.argv) == 4:
        check_running(sys.argv[2].rstrip('/'), int(sys.argv[3]))
    elif len(sys.argv) in (2, 3) and sys.argv[1].endswith('.exe') and os.name == 'nt':
        folder = Path(sys.argv[2] if len(sys.argv) == 3 else 'windows_check')
        folder.mkdir(parents=True, exist_ok=True)
        check_installer(Path(sys.argv[1]).resolve(), folder.resolve())
    else:
        sys.exit(__doc__)
    print(f'{len(failed)} failed' + (': ' + '; '.join(failed) if failed else ''))
    sys.exit(min(len(failed), 100))
