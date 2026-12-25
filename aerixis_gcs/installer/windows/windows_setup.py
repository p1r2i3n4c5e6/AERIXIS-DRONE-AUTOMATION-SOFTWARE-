"""AERIXIS Mission Control: what Windows has to allow (2026-12-24). Needs administrator rights.

    windows_setup.py allow                    let this program receive the drones' data
    windows_setup.py remove                   take every rule away again
    windows_setup.py route 192.168.43.1       reach the drone's network through an MK15 hotspot, until Windows restarts
    windows_setup.py address "Wi-Fi" 192.168.144.30    one more address on an adapter: an HM30 is plugged into its router
    windows_setup.py stop                     close the running ground station of this folder (before an update)

Used by the installer, the uninstaller and the program's own "Allow it" button. Only Python's own library and Windows' own
tools, no PowerShell: company policies and a 32-bit PowerShell broke the earlier scripts.

Windows Firewall stays ON. The rules let only THIS program receive data, and only from private networks (the drone's, your
router's, a hotspot's). Until 1.4.5 the rule ended at the own subnet, so a drone behind a router or an MK15 was dropped.
"""
import ipaddress
import os
import subprocess
import sys
import time
from pathlib import Path

NAME = 'AERIXIS Mission Control'
OLD_NAMES = (NAME, f'{NAME} data', f'{NAME} phones', f'{NAME} out')
PRIVATE = '10.0.0.0/8,172.16.0.0/12,192.168.0.0/16,169.254.0.0/16'
PHONE_PORT = 8767                       # backend/lan_door.py: other devices, only when it is switched on
DRONE_NET = ('192.168.144.0', '255.255.255.0')
PROGRAMS = ('pythonw.exe', 'python.exe')
NO_WINDOW = getattr(subprocess, 'CREATE_NO_WINDOW', 0)


def windows_tool(name, line):
    """Runs a tool of Windows itself. One written-out command line, because netsh wants name="..." quoted exactly so."""
    exe = os.path.join(os.environ.get('SystemRoot', r'C:\Windows'), 'System32', name)
    done = subprocess.run(f'"{exe}" {line}', capture_output=True, creationflags=NO_WINDOW, stdin=subprocess.DEVNULL, timeout=60)
    return done.returncode


def firewall(line):
    return windows_tool('netsh.exe', 'advfirewall firewall ' + line)


def remove():
    for name in OLD_NAMES:
        firewall(f'delete rule name="{name}"')
    return 0


def allow(folder, run=None):
    """The rules for both programs in this folder. Returns how many could not be set."""
    run = run or firewall
    failed = 0
    for name in OLD_NAMES:
        run(f'delete rule name="{name}"')
    for exe in PROGRAMS:
        program = str(folder).rstrip('\\') + '\\' + exe
        # A cancelled "Allow access?" question leaves a block rule, and a block rule beats every allow rule.
        run(f'delete rule name=all dir=in program="{program}"')
        for name, what in ((f'{NAME} data', f'dir=in protocol=UDP remoteip={PRIVATE}'),
                           (f'{NAME} phones', f'dir=in protocol=TCP localport={PHONE_PORT} remoteip={PRIVATE}'),
                           (f'{NAME} out', 'dir=out')):
            if run(f'add rule name="{name}" action=allow {what} program="{program}" profile=any enable=yes'):
                failed += 1
                print(f'Not set: {name} for {exe}')
    print(f'Windows Firewall stays on. {NAME} may receive data from private networks ({6 - failed} of 6 rules set).')
    return failed


def route(gateway):
    """192.168.144.x through this gateway. Windows forgets it at the next start."""
    address = ipaddress.ip_address(gateway)
    if address.version != 4 or not address.is_private or address.is_loopback or address.is_link_local:
        print('Not a private address:', gateway)
        return 2
    net, mask = DRONE_NET
    windows_tool('route.exe', f'DELETE {net}')
    return windows_tool('route.exe', f'ADD {net} MASK {mask} {address}')


def address(adapter, ip, run=None):
    """A second address on the drone's network, beside the one from the router. Gone at the next start of Windows."""
    run = run or (lambda line: windows_tool('netsh.exe', line))
    if '"' in adapter or ipaddress.ip_address(ip) not in ipaddress.ip_network('/'.join(DRONE_NET)):
        print('Not an address of the drone network:', ip)
        return 2
    # Without this Windows would give up the router's address (and the internet) for the new one.
    if run(f'interface ipv4 set interface interface="{adapter}" dhcpstaticipcoexistence=enabled store=active'):
        return 1
    return run(f'interface ipv4 add address name="{adapter}" address={ip} mask={DRONE_NET[1]} store=active')


# ------------------------------------------------------------------------------------ the running program
def processes(folder):
    """{process id: program} of everything that runs from this folder, without this very process."""
    import ctypes
    from ctypes import wintypes
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
    kernel.CloseHandle.argtypes = [wintypes.HANDLE]
    kernel.QueryFullProcessImageNameW.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.LPWSTR, ctypes.POINTER(wintypes.DWORD)]
    kernel.K32EnumProcesses.argtypes = [ctypes.POINTER(wintypes.DWORD), wintypes.DWORD, ctypes.POINTER(wintypes.DWORD)]
    ids, used = (wintypes.DWORD * 8192)(), wintypes.DWORD()
    if not kernel.K32EnumProcesses(ids, ctypes.sizeof(ids), ctypes.byref(used)):
        return {}
    wanted = os.path.normcase(os.path.abspath(str(folder))) + os.sep
    found = {}
    for pid in ids[:used.value // ctypes.sizeof(wintypes.DWORD)]:
        if pid in (0, os.getpid()):
            continue
        handle = kernel.OpenProcess(0x1000, False, pid)              # PROCESS_QUERY_LIMITED_INFORMATION
        if not handle:
            continue
        try:
            text, size = ctypes.create_unicode_buffer(1024), wintypes.DWORD(1024)
            if kernel.QueryFullProcessImageNameW(handle, 0, text, ctypes.byref(size)) and os.path.normcase(text.value).startswith(wanted):
                found[pid] = text.value
        finally:
            kernel.CloseHandle(handle)
    return found


def started_by():
    """{process id: (the one that started it, when it was started)} of everything that runs."""
    import ctypes
    from ctypes import wintypes

    class Entry(ctypes.Structure):
        _fields_ = [('size', wintypes.DWORD), ('usage', wintypes.DWORD), ('id', wintypes.DWORD), ('heap', ctypes.c_size_t), ('module', wintypes.DWORD),
                    ('threads', wintypes.DWORD), ('parent', wintypes.DWORD), ('priority', wintypes.LONG), ('flags', wintypes.DWORD), ('name', wintypes.WCHAR * 260)]
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.CreateToolhelp32Snapshot.restype = kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.CreateToolhelp32Snapshot.argtypes = [wintypes.DWORD, wintypes.DWORD]
    kernel.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
    kernel.CloseHandle.argtypes = [wintypes.HANDLE]
    kernel.Process32FirstW.argtypes = kernel.Process32NextW.argtypes = [wintypes.HANDLE, ctypes.POINTER(Entry)]
    kernel.GetProcessTimes.argtypes = [wintypes.HANDLE] + [ctypes.POINTER(ctypes.c_ulonglong)] * 4
    listing = kernel.CreateToolhelp32Snapshot(2, 0)                  # TH32CS_SNAPPROCESS
    if listing in (None, wintypes.HANDLE(-1).value):
        return {}
    found, entry = {}, Entry(size=ctypes.sizeof(Entry))
    try:
        more = kernel.Process32FirstW(listing, ctypes.byref(entry))
        while more:
            born, *others = [ctypes.c_ulonglong() for _ in range(4)]
            handle = kernel.OpenProcess(0x1000, False, entry.id)     # PROCESS_QUERY_LIMITED_INFORMATION
            if handle:
                kernel.GetProcessTimes(handle, ctypes.byref(born), *[ctypes.byref(o) for o in others])
                kernel.CloseHandle(handle)
            found[entry.id] = (entry.parent, born.value)
            more = kernel.Process32NextW(listing, ctypes.byref(entry))
    finally:
        kernel.CloseHandle(listing)
    return found


def to_close(running, family, me):
    """The running program and what it started (video program, chat model), but never this installer: "Install" on the Updates page
    is pressed in the program, so the installer is one of the programs it started. "taskkill /T" closed the installer too, and the
    update ended with the old version and no program (seen on 2026-12-25)."""
    spared, pid = {me}, me
    while pid in family and family[pid][0] not in running and family[pid][0] not in spared:
        pid = family[pid][0]
        spared.add(pid)
    closing, before = set(running), 0
    while len(closing) != before:
        before = len(closing)
        for pid, (parent, born) in family.items():
            # Windows gives the number of an ended program to a new one: a child is younger than the one that started it.
            if parent in closing and pid not in spared and born >= family.get(parent, (0, 0))[1]:
                closing.add(pid)
    return sorted(closing)


def stop(folder, timeout_s=15.0, look=processes, family=started_by):
    """Closes the window and the server that run from <folder>\\python. 0 = nothing of it runs any more."""
    python = Path(folder) / 'python'
    end = time.monotonic() + timeout_s
    running = look(python)
    for pid in running:
        print(f'Closing process {pid}')
    while running and time.monotonic() < end:
        windows_tool('taskkill.exe', '/F ' + ' '.join(f'/PID {pid}' for pid in to_close(running, family(), os.getpid())))
        time.sleep(0.5)
        running = look(python)
    return 1 if running else 0


def main(words):
    here = Path(sys.executable).parent
    if words[:1] == ['allow']:
        return allow(Path(words[1]) if len(words) > 1 else here)
    if words == ['remove']:
        return remove()
    if words[:1] == ['route'] and len(words) == 2:
        try:
            return route(words[1])
        except ValueError:
            print('Not an address:', words[1])
            return 2
    if words[:1] == ['address'] and len(words) == 3:
        try:
            return address(words[1], words[2])
        except ValueError:
            print('Not an address:', words[2])
            return 2
    if words[:1] == ['stop']:
        return stop(Path(words[1]) if len(words) > 1 else here.parent)
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
