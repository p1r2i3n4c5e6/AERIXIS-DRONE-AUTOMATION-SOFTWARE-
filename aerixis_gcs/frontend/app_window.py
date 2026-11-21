#!/usr/bin/env python3
"""AERIXIS Mission Control as a desktop application window (2026-11-12).

The ground station's pages (HTML/CSS/JS, unchanged) are shown in a native window: its own title,
icon and taskbar/dock entry, no browser and no address bar. The pages still come from the GCS server
on this computer (127.0.0.1), which the window talks to like the browser did.

  Linux    GTK 3 + WebKit2GTK (system packages python3-gi, gir1.2-webkit2-4.1 or -4.0)
  Windows  Microsoft Edge WebView2 (built into Windows 10/11) through pythonnet

pywebview and its small helpers are bundled with the installers (AERIXIS_PYLIB). If the native
window cannot open (library missing), the GCS opens in an app-style browser window instead.

  app_window.py [--url URL] [--server-pid PID]

--server-pid: the server this launch started; closing the window then stops it (and a simulation
it is running), as quitting an application does. A server that was already running stays.
Browser data (the pages' saved preferences) is kept in the settings folder (webview/).
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent           # frontend/
ROOT = HERE.parent                               # the ground-station folder
if os.environ.get('AERIXIS_PYLIB'):
    sys.path.append(os.environ['AERIXIS_PYLIB'])
TITLE = 'AERIXIS Mission Control'
CONFIG = Path(os.environ.get('AERIXIS_CONFIG_DIR') or ROOT / 'config')
ICON_PNG = HERE / 'shared/ui/brand/aerixis-icon-512.png'


def api(url, path, body=None, timeout=3):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url.rstrip('/') + path, data=data,
                                 headers={'Content-Type': 'application/json', 'X-AS2-GCS': '1'})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read() or b'{}')


def stop_server(url, pid):
    """Quit: stop a simulation this server runs, then the server itself."""
    try:
        if (api(url, '/api/sim/status').get('components') or {}).get('px4'):
            api(url, '/api/sim/stop', {}, timeout=10)
    except OSError:
        pass
    try:
        if os.name == 'nt':
            subprocess.run(['taskkill', '/PID', str(pid), '/T', '/F'], capture_output=True,
                           creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        else:
            os.kill(pid, signal.SIGTERM)
    except OSError:
        pass


def windows_identity(window):
    """Windows: own taskbar group and the AERIXIS icon (not Python's)."""
    try:
        import ctypes
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID('AERIXIS.MissionControl')
    except Exception:
        pass

    def set_icon():
        try:
            import clr  # noqa: F401  (pythonnet, loaded by pywebview)
            from System.Drawing import Icon
            ico = next((d / 'aerixis.ico' for d in (ROOT, ROOT.parent) if (d / 'aerixis.ico').is_file()), ROOT / 'aerixis.ico')
            if ico.is_file() and window.native is not None:
                window.native.Icon = Icon(str(ico))
        except Exception:
            pass
    window.events.shown += set_icon


def run(url, server_pid=None):
    try:
        import webview
    except ImportError:
        return False
    webview.settings['ALLOW_DOWNLOADS'] = True              # "Save .kml", "Copy report", geotag export
    webview.settings['OPEN_EXTERNAL_LINKS_IN_BROWSER'] = True
    gui = None
    if sys.platform.startswith('linux'):
        gui = 'gtk'
        try:   # the dock / alt-tab entry matches the menu entry (StartupWMClass=aerixis-gcs)
            import gi
            from gi.repository import GLib
            GLib.set_prgname('aerixis-gcs')
            GLib.set_application_name(TITLE)
        except Exception:
            pass
    window = webview.create_window(TITLE, url, width=1440, height=900, min_size=(1000, 660),
                                   background_color='#0f1729', text_select=True)
    if os.name == 'nt':
        windows_identity(window)
    storage = CONFIG / 'webview'
    storage.mkdir(parents=True, exist_ok=True)
    try:
        webview.start(gui=gui, private_mode=False, storage_path=str(storage),
                      icon=str(ICON_PNG) if ICON_PNG.is_file() else None)
    except Exception as exc:   # no WebKitGTK / WebView2 on this computer
        print('Native window not available (%s): opening the app window of a browser instead' % exc, file=sys.stderr)
        return False
    if server_pid:
        stop_server(url, server_pid)
    return True


def browser_fallback(url):
    """App-style browser window (no address bar) when no native web view is available."""
    script = HERE / 'open_browser_window.sh'
    if os.name != 'nt' and script.is_file():
        subprocess.Popen(['bash', str(script), url], start_new_session=True)
        return
    candidates = [Path(os.environ.get(v, '')) / p for v in ('PROGRAMFILES(X86)', 'PROGRAMFILES', 'LOCALAPPDATA')
                  for p in (r'Microsoft\Edge\Application\msedge.exe', r'Google\Chrome\Application\chrome.exe')]
    for exe in candidates:
        if exe.is_file():
            subprocess.Popen([str(exe), '--app=' + url, '--new-window'])
            return
    import webbrowser
    webbrowser.open(url)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--url', default='http://127.0.0.1:%s/' % os.environ.get('AERIXIS_PORT', '8765'))
    p.add_argument('--server-pid', type=int, default=0)
    a = p.parse_args()
    if not run(a.url, a.server_pid or None):
        browser_fallback(a.url)


if __name__ == '__main__':
    main()
