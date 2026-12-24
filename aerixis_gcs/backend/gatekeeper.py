"""Who may ask the GCS server for what (2026-12-24). One place, checked before every request.

The server listens on this computer; other web pages open in the same browser, and devices on the same Wi-Fi when it is
opened to them, must not be able to command drones:

  Host      only this computer's own names and addresses (stops "DNS rebinding" by a foreign web page)
  Origin    a command must come from the GCS's own page, with its X-AS2-GCS header (stops cross-site requests)
  Sign-in   other devices need an account; this computer needs one only when it is set to
  Role      observer = look, pilot = fly, admin = settings

Emergency commands and "abort mission" sent from the GCS computer itself always pass.
"""
import ipaddress
import os
import socket

import osnet
from accounts import RANK

LOOPBACK = ('127.0.0.1', '::1', '::ffff:127.0.0.1')
OPEN_POST = ('/api/session/sign-in', '/api/session/sign-out')
OPEN_GET = ('/api/session',)
ADMIN_GET = ('/api/accounts', '/api/activity')
ADMIN_POST = ('/api/accounts/', '/api/security', '/api/updates/', '/api/components', '/api/hardware', '/api/access/', '/api/lan/')
OBSERVER_POST = ('/api/session/password', '/api/tree/check', '/api/net/scan', '/api/pairing/discover', '/api/updates/check', '/api/speak')
LOCAL_ONLY = ('/api/updates/install', '/api/updates/download', '/api/access/', '/api/lan/', '/api/archive/open', '/api/speak')
# Written to the activity list, with what is worth knowing about them.
LOGGED = {'/api/arm': lambda r: ('arm ' if r.get('arm') else 'disarm ') + _names(r.get('drone_ids')),
          '/api/emergency': lambda r: f"emergency {str(r.get('action', '')).upper()} {_names(r.get('drone_ids'))}",
          '/api/safety': lambda r: 'safety switch ' + ('SAFE' if r.get('safe', True) else 'READY'),
          '/api/mode': lambda r: f"flight mode {r.get('mode', '')} {_names(r.get('drone_ids'))}",
          '/api/connect': lambda r: 'open link ' + str(r.get('port') if r.get('type') == 'serial' else r.get('host', '')),
          '/api/links/add': lambda r: 'add link ' + str(r.get('host') or r.get('port') or ''),
          '/api/fleet/profile': lambda r: 'add aircraft ' + str(r.get('drone_id', '')),
          '/api/fleet/remove': lambda r: 'remove aircraft ' + str(r.get('drone_id', '')),
          '/api/pairing/connect': lambda r: 'connect ' + str(r.get('key', '')).split('#')[0],
          '/api/updates/install': lambda r: 'install update ' + str(r.get('version', ''))}
MISSION = {'start': 'start mission', 'stage': 'upload mission', 'cancel': 'abort mission'}


def _names(ids):
    return 'all drones' if ids == 'all' else ', '.join(map(str, ids)) if isinstance(ids, list) else ''


def logged(path, request):
    """What the activity list says about this command, '' = nothing."""
    if path == '/api/fleet/command':
        action = MISSION.get(request.get('action'))
        return f"{action} {request.get('drone_id', '')}" if action else ''
    return LOGGED[path](request).strip() if path in LOGGED else ''


def emergency(path, request):
    return path == '/api/emergency' or (path == '/api/fleet/command' and request.get('action') == 'cancel')


class Refused(Exception):
    def __init__(self, status, message, code=''):
        super().__init__(message)
        self.status, self.code = status, code


class Gatekeeper:
    def __init__(self, accounts, own_addresses=osnet.own_addresses):
        self.accounts, self.own_addresses = accounts, own_addresses
        name = socket.gethostname().lower()
        self.names = {'localhost', name, name + '.local', name + '.lan'} | \
            {h.strip().lower() for h in os.environ.get('AERIXIS_ALLOWED_HOSTS', '').split(',') if h.strip()}

    @staticmethod
    def _host(value):
        """'192.168.1.5:8765' / '[::1]:8765' / 'localhost' -> the name without its port, lower case."""
        value = str(value or '').strip().lower()
        if value.startswith('['):
            return value[1:].split(']')[0]
        return value.rsplit(':', 1)[0] if value.count(':') == 1 else value

    def host_ok(self, header):
        host = self._host(header)
        if host in self.names:
            return True
        try:
            address = ipaddress.ip_address(host)
        except ValueError:
            return False
        return address.is_loopback or str(address) in self.own_addresses()

    def check(self, method, path, headers, client, token='', request=None):
        """{'name', 'role', 'local'} of whoever asks, or Refused. ``request`` = the parsed body of a POST."""
        path = path.split('?')[0]
        local = client in LOOPBACK
        if not self.host_ok(headers.get('Host')):
            raise Refused(403, 'This address is not the ground station. Open it as http://localhost or by its IP address.', 'host')
        if not path.startswith('/api/'):
            return dict(name='', role='observer', local=local)         # pages, icons, fonts: no secrets in them
        if headers.get('Sec-Fetch-Site') == 'cross-site':
            raise Refused(403, 'Requests from other web sites are refused', 'site')
        origin = headers.get('Origin')
        if method != 'GET':
            if headers.get('X-AS2-GCS') != '1':
                raise Refused(403, 'Missing GCS request header', 'header')
            if origin and self._host(origin.split('://', 1)[-1]) != self._host(headers.get('Host')):
                raise Refused(403, 'Commands are accepted from the ground station page only', 'origin')
        who = self.accounts.who(token) if self.accounts.exist else None
        if who:
            who = dict(who, local=local)
        elif not self.accounts.exist:
            who = dict(name='', role='admin' if local else 'observer', local=local)
        elif local:
            # Accounts exist, nobody signed in here: fly as before, but the admin pages want a sign-in.
            who = dict(name='', role='observer' if self.accounts.settings['lock_this_computer'] else 'pilot', local=True)
        else:
            who = dict(name='', role='', local=False)
        if path in (OPEN_GET if method == 'GET' else OPEN_POST):
            return who
        if method != 'GET' and local and emergency(path, request or {}):
            return who
        if not local and path.startswith(LOCAL_ONLY):
            raise Refused(403, 'This works on the ground station computer only', 'local')
        if method == 'GET':
            need = 'admin' if path in ADMIN_GET else 'observer'
        else:
            need = 'observer' if path in OBSERVER_POST else 'admin' if path.startswith(ADMIN_POST) else 'pilot'
        if RANK.get(who['role'], 0) < RANK[need]:
            if who['name']:
                raise Refused(403, f"Your account ({who['role']}) may not do this: it needs {need} rights", 'role')
            if not self.accounts.exist:
                raise Refused(403, 'Another device can watch, but not command. Create an account on the ground station computer '
                                   '(Settings -> Account) and sign in here.', 'account')
            raise Refused(401, 'Sign in as admin to change this' if need == 'admin' and local else 'Please sign in', 'sign-in')
        return who


# Applied to every page and answer of the server.
def security_headers(page=False):
    head = {'X-Content-Type-Options': 'nosniff', 'Referrer-Policy': 'no-referrer', 'X-Frame-Options': 'SAMEORIGIN',
            'Cross-Origin-Opener-Policy': 'same-origin', 'Cross-Origin-Resource-Policy': 'same-origin',
            'Permissions-Policy': 'camera=(), microphone=(self), geolocation=(self), payment=(), usb=()'}
    if page:
        head['Content-Security-Policy'] = (
            "default-src 'self'; script-src 'self' blob:; worker-src 'self' blob:; style-src 'self' 'unsafe-inline'; font-src 'self' data:; "
            "img-src 'self' data: blob: http: https:; media-src 'self' blob: http:; connect-src 'self' data: blob: http: https:; "
            "frame-src 'self' http: https:; object-src 'none'; base-uri 'self'; form-action 'self'; frame-ancestors 'self'")
    return head
