"""The door to other devices on the network, closed unless someone opens it (2026-12-24).

The GCS itself listens on this computer only. On one extra port (8767) it can offer, separately:
  * apps     the AERIXIS Link app for an MK15, to install without a cable or an account. Closes itself after 30 minutes.
  * remote   the whole ground station for phones and laptops, with sign-in (needs an account; see gatekeeper.py).
"""
import hashlib
import html
import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import osnet
from accounts import private_write

PORT = 8767
APPS_OPEN_S = 1800.0
APPS = Path(__file__).resolve().parents[1] / 'apps'


def app_list(folder=APPS):
    """The apps on offer; ``ready`` only when the file is here and unchanged."""
    try:
        rows = json.loads((Path(folder) / 'apps.json').read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return []
    out = []
    for row in rows if isinstance(rows, list) else []:
        file = str(row.get('file') or '')
        path = Path(folder) / file
        ready = bool(re.fullmatch(r'[\w.\-]+', file)) and path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == row.get('sha256')
        out.append(dict({k: str(row.get(k) or '') for k in ('id', 'name', 'for', 'version', 'about', 'source', 'sha256')}, file=file if ready else '', ready=ready,
                        size=path.stat().st_size if ready else 0))
    return out


class LanDoor:
    def __init__(self, config_dir, accounts, port=PORT, apps=APPS, clock=time.monotonic):
        self.path, self.accounts, self.port, self.folder, self.clock = Path(config_dir) / 'lan.json', accounts, port, Path(apps), clock
        self.lock = threading.RLock()
        self.apps_until = 0.0
        self.remote = False
        self.server = None
        self.error = ''
        self.handler = None                  # the GCS's own request handler (server.make_handler)
        try:
            self.remote = json.loads(self.path.read_text(encoding='utf-8')).get('remote') is True
        except (OSError, ValueError, AttributeError):
            pass

    def start(self, handler):
        self.handler = handler
        self._apply()
        return self

    @property
    def apps_open(self):
        return self.clock() < self.apps_until

    @property
    def remote_open(self):
        return self.remote and self.accounts.exist

    def open_apps(self, on=True):
        self.apps_until = self.clock() + APPS_OPEN_S if on else 0.0
        self._apply()
        if on:
            timer = threading.Timer(APPS_OPEN_S + 1, self._apply)
            timer.daemon = True
            timer.start()
        return self.snapshot()

    def set_remote(self, on):
        if on and not self.accounts.exist:
            raise ValueError('Create an account first: other devices must sign in')
        self.remote = bool(on)
        private_write(self.path, json.dumps(dict(remote=self.remote)))
        self._apply()
        return self.snapshot()

    def _apply(self):
        with self.lock:
            wanted = self.apps_open or self.remote_open
            if wanted and self.server is None:
                self.error = ''
                try:
                    self.server = Server(('0.0.0.0', self.port), self._make_handler())
                except OSError as exc:
                    self.error = f'Port {self.port} is not free ({exc.strerror or exc})'
                    return
                self.port = self.server.server_port
                threading.Thread(target=self.server.serve_forever, name='lan-door', daemon=True).start()
            elif not wanted and self.server is not None:
                server, self.server = self.server, None
                threading.Thread(target=lambda: (server.shutdown(), server.server_close()), daemon=True).start()

    def close(self):
        """The GCS is quitting; the saved choice stays for the next start."""
        self.apps_until, self.remote = 0.0, False
        self._apply()

    def snapshot(self):
        addresses = [dict(ip=str(ip), name=a['ssid'] or a['connection'] or a['name'], type=a['type']) for _, ip, a in osnet.local_networks()]
        return dict(port=self.port, problem=self.error, apps=app_list(self.folder), apps_open=self.apps_open, apps_left_s=max(0, round(self.apps_until - self.clock())),
                    remote=self.remote, remote_open=self.remote_open and self.server is not None, addresses=addresses)

    def _make_handler(door):
        Base = door.handler or BaseHTTPRequestHandler

        class Handler(Base):
            timeout = 30

            def log_message(self, *args):
                pass

            def _plain(self, status, body, kind='text/html; charset=utf-8', name=None):
                self.send_response(status)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.send_header('Cache-Control', 'no-store')
                if name:
                    self.send_header('Content-Disposition', f'attachment; filename="{name}"')
                self.end_headers()
                if self.command != 'HEAD':
                    self.wfile.write(body)

            def do_GET(self):
                path = self.path.split('?')[0]
                if path == '/get' or path.startswith('/get/'):
                    if not door.apps_open:
                        return self._plain(403, page('Closed', '<p>Open Help desk &rarr; Apps on the ground station and press "Offer it to the MK15".</p>'))
                    if path in ('/get', '/get/'):
                        return self._plain(200, page('AERIXIS apps', ''.join(
                            f'<h2>{html.escape(a["name"])} {html.escape(a["version"])}</h2><p>{html.escape(a["for"])}</p>'
                            f'<a href="/get/{html.escape(a["file"])}">Download</a>' for a in app_list(door.folder) if a['ready'])))
                    app = next((a for a in app_list(door.folder) if a['ready'] and path == '/get/' + a['file']), None)
                    if app is None:
                        return self._plain(404, page('Not found', ''))
                    return self._plain(200, (door.folder / app['file']).read_bytes(), 'application/vnd.android.package-archive', app['file'])
                if door.remote_open and door.handler:
                    return super().do_GET()
                if path == '/':
                    self.send_response(302)
                    self.send_header('Location', '/get')
                    self.send_header('Content-Length', '0')
                    return self.end_headers()
                return self._plain(404, page('Not found', ''))

            def do_HEAD(self):
                return self.do_GET() if self.path.startswith('/get') else self._plain(404, b'')

            def do_POST(self):
                if door.remote_open and door.handler:
                    return super().do_POST()
                return self._plain(403, b'{"error": "Closed"}', 'application/json')
        return Handler


class Server(ThreadingHTTPServer):
    daemon_threads = True
    # On Windows "reuse" means two programs may share the port; there it must stay off.
    allow_reuse_address = not osnet.WINDOWS


def page(title, body):
    return ('<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>' + html.escape(title) + '</title><style>'
            'body{background:#0b1a33;color:#e9eff8;font:18px/1.5 sans-serif;margin:0;padding:32px 24px}h1{font-size:24px;margin:0 0 20px}h2{font-size:20px;margin:28px 0 0}'
            'p{color:#a9b8d0;margin:6px 0 16px}a{display:inline-block;background:#1bb8bf;color:#04222a;padding:16px 32px;border-radius:10px;font-weight:700;text-decoration:none}'
            '</style><h1>' + html.escape(title) + '</h1>' + body).encode('utf-8')
