"""AERIXIS Mission Control - Windows launcher (desktop icon / Start menu). 2026-11-12.

Starts the ground-station server with the bundled Python (no console window) if it is not running,
then opens the GCS in an app window (Edge or Chrome, else the default browser).
Settings: %APPDATA%\\AERIXIS (drone lists, missions, components.json). Chat model: %LOCALAPPDATA%\\AERIXIS\\llm.
Server log: %LOCALAPPDATA%\\AERIXIS\\gcs.log
"""
import os
import subprocess
import sys
import time
import urllib.request
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent                       # the installation folder
CONFIG = Path(os.environ.get('APPDATA', Path.home())) / 'AERIXIS'
LOCAL = Path(os.environ.get('LOCALAPPDATA', Path.home())) / 'AERIXIS'
PORT = int(os.environ.get('AERIXIS_PORT', '8765'))
URL = 'http://localhost:%d/' % PORT


def up():
    try:
        with urllib.request.urlopen('http://127.0.0.1:%d/api/state' % PORT, timeout=1):
            return True
    except OSError:
        return False


def message(text):
    try:
        import ctypes
        ctypes.windll.user32.MessageBoxW(None, text, 'AERIXIS Mission Control', 0x10)
    except Exception:
        pass


SERVER = None


def start_server():
    global SERVER
    CONFIG.mkdir(parents=True, exist_ok=True)
    LOCAL.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, AERIXIS_CONFIG_DIR=str(CONFIG), AERIXIS_PYLIB=str(ROOT / 'lib'), AERIXIS_GCS_DIR=str(ROOT / 'gcs'))
    if (LOCAL / 'llm').is_dir():
        env['AERIXIS_LLM_DIR'] = str(LOCAL / 'llm')
    python = ROOT / 'python' / 'pythonw.exe'
    path = LOCAL / 'gcs.log'
    try:                                                      # one old log is kept, so the file cannot grow for ever
        if path.stat().st_size > 5_000_000:
            os.replace(path, LOCAL / 'gcs.log.1')
    except OSError:
        pass
    log = open(path, 'a', encoding='utf-8')
    flags = getattr(subprocess, 'DETACHED_PROCESS', 0) | getattr(subprocess, 'CREATE_NO_WINDOW', 0) | \
        getattr(subprocess, 'CREATE_NEW_PROCESS_GROUP', 0)
    # -X utf8: Windows reads text files in its old code page otherwise, and a name in Hindi or a "°" breaks a page.
    SERVER = subprocess.Popen([str(python), '-X', 'utf8', '-u', str(ROOT / 'gcs' / 'backend' / 'server.py'), '--web-host', '127.0.0.1', '--web-port', str(PORT),
                      '--gateway-host', '127.0.0.1', '--gateway-port', '14550', '--listen-host', '0.0.0.0',
                      '--listen-port', '14551', '--diagnostics-port', '14552'],
                     cwd=str(ROOT / 'gcs' / 'backend'), env=env, stdout=log, stderr=subprocess.STDOUT, creationflags=flags, close_fds=True)
    for _ in range(60):
        if up():
            return True
        time.sleep(0.5)
    return False


def open_window():
    candidates = [Path(os.environ.get(v, '')) / p for v in ('PROGRAMFILES(X86)', 'PROGRAMFILES', 'LOCALAPPDATA')
                  for p in (r'Microsoft\Edge\Application\msedge.exe', r'Google\Chrome\Application\chrome.exe')]
    for exe in candidates:
        if exe.is_file():
            subprocess.Popen([str(exe), '--app=' + URL, '--new-window'], creationflags=getattr(subprocess, 'DETACHED_PROCESS', 0))
            return
    webbrowser.open(URL)


if __name__ == '__main__':
    if not up() and not start_server():
        message('The ground station did not start.\n\nLog: %s' % (LOCAL / 'gcs.log'))
        sys.exit(1)
    # Native application window (Edge WebView2 through pywebview): no browser, no address bar.
    # Closing it quits the server this launch started. Without WebView2: an Edge app window.
    os.environ['AERIXIS_CONFIG_DIR'] = str(CONFIG)
    sys.path.insert(0, str(ROOT / 'gcs' / 'frontend'))
    try:
        import app_window
        opened = app_window.run(URL.replace('localhost', '127.0.0.1'), SERVER.pid if SERVER else None)
    except Exception:
        opened = False
    if not opened:
        open_window()
