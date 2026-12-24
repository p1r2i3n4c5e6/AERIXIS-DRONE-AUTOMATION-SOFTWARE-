"""The parts of the ground station beside flying (2026-12-24): accounts, security, networks, hardware, updates, help desk.

server.py asks this object first: admit() before every request, then get() / post() for the paths in GET and POST below.
Everything that flies (links, missions, modes, emergency) stays in server.py.
"""
import os
import subprocess
import sys
import time
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import drone_net
import gatekeeper
import hardware
import helpdesk
import osnet
import speech
import system_access
from accounts import KEEP_SESSION_S, Accounts, SignInRefused
from drone_net import DroneNet
from gatekeeper import Gatekeeper, Refused
from lan_door import LanDoor
from netscan import Scanner
from raw_video import RawVideo
from swarm_facts import SwarmFacts
from updater import Updater

ROOT = Path(__file__).resolve().parents[1]
COOKIE = 'aerixis_session'


class Reply:
    """An answer that is more than JSON with status 200."""
    def __init__(self, value, status=200, headers=(), kind='application/json', data=None):
        self.value, self.status, self.headers, self.kind, self.data = value, status, list(headers), kind, data


def open_folder(folder):
    """Show a folder in the file manager of this computer."""
    if osnet.WINDOWS:
        os.startfile(str(folder))                                     # noqa: only exists on Windows
    else:
        subprocess.Popen(['xdg-open', str(folder)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def log_files():
    """The server's own log, wherever this kind of installation keeps it."""
    places = [Path(os.environ[v]) / 'AERIXIS' / 'gcs.log' for v in ('LOCALAPPDATA',) if os.environ.get(v)]
    places.append(Path(os.environ.get('XDG_STATE_HOME') or Path.home() / '.local' / 'state') / 'aerixis' / 'gcs.log')
    out = {}
    for path in places:
        try:
            with open(path, 'rb') as stream:
                stream.seek(0, 2)
                stream.seek(max(0, stream.tell() - 200_000))
                out[path.name] = stream.read().decode('utf-8', 'replace')
        except OSError:
            continue
    return out


class Services:
    def __init__(self, config_dir, bridge=None, fleet=None, pairing=None, version='', ports=None, **parts):
        """``ports()`` lists the serial ports. ``parts`` replaces single services in tests."""
        config_dir = Path(config_dir)
        self.bridge, self.fleet, self.pairing, self.version, self.ports = bridge, fleet, pairing, version, ports or (lambda: [])
        self.facts = parts.get('facts') or SwarmFacts(bridge, fleet, pairing)
        self.accounts = parts.get('accounts') or Accounts(config_dir, self.facts.flying)
        self.gate = parts.get('gate') or Gatekeeper(self.accounts)
        self.way = parts.get('way') or DroneNet(config_dir)
        self.scanner = parts.get('scanner') or Scanner(config_dir, busy=self.facts.busy, drones=self.facts.drones, way=self.way,
                                                       on_found=pairing.set_auto if pairing is not None else None)
        self.raw = parts.get('raw') or RawVideo(self.scanner.cameras)
        self.hardware = parts.get('hardware') or hardware.HardwareProfile(config_dir)
        self.updates = parts.get('updates') or Updater(config_dir, version, self.facts.flying, self.accounts.log)
        self.door = parts.get('door') or LanDoor(config_dir, self.accounts)
        self.GET = {
            '/api/session': self._session, '/api/accounts': self._accounts, '/api/activity': lambda who, q: dict(activity=self.accounts.activity(300)),
            '/api/security': self._security, '/api/net': lambda who, q: self.scanner.snapshot(),
            '/api/hardware': self._hardware, '/api/hardware/detect': self._detect, '/api/updates': lambda who, q: self.updates.snapshot(),
            '/api/help': lambda who, q: dict(checks=helpdesk.checks(self.help_facts())), '/api/help/report': self._report,
            '/api/lan': lambda who, q: self.door.snapshot(), '/api/access': lambda who, q: system_access.status()}
        self.POST = {
            '/api/session/sign-in': self._sign_in, '/api/session/sign-out': self._sign_out, '/api/session/password': self._password,
            '/api/accounts/create': self._create, '/api/accounts/update': self._update, '/api/accounts/remove': self._remove,
            '/api/security': self._set_security,
            '/api/net/scan': lambda who, r, h: self.scanner.scan_now(),
            '/api/net/name': lambda who, r, h: self.scanner.name(str(r.get('id') or ''), r.get('label'), r.get('kind')),
            '/api/net/forget': lambda who, r, h: self.scanner.forget(str(r.get('id') or '')),
            '/api/hardware': self._set_hardware,
            '/api/updates/check': lambda who, r, h: self.updates.check(),
            '/api/updates/settings': lambda who, r, h: self.updates.set_settings(r.get('channel'), r.get('auto'), r.get('skipped')),
            '/api/updates/download': lambda who, r, h: self.updates.download(str(r.get('version') or '')),
            '/api/updates/install': lambda who, r, h: self.updates.install(str(r.get('version') or '')),
            '/api/speak': lambda who, r, h: speech.say(r.get('text'), r.get('volume', 1), r.get('rate', 1), bool(r.get('urgent'))),
            '/api/access/repair': lambda who, r, h: system_access.repair(str(r.get('what') or 'firewall')),
            '/api/access/route': lambda who, r, h: system_access.add_route(str(r.get('via') or '')),
            '/api/access/drone-net': self._drone_net,
            '/api/lan/apps': lambda who, r, h: self.door.open_apps(bool(r.get('on', True))),
            '/api/lan/remote': lambda who, r, h: self.door.set_remote(bool(r.get('on')))}

    def start(self, handler):
        """Background work: the network scan, the update check and, if someone switched it on, the LAN door."""
        self.scanner.start()
        self.updates.start()
        self.door.start(handler)
        return self

    def close(self):
        self.raw.close()
        self.scanner.close()
        self.way.close()
        self.updates.close()
        self.door.close()

    # ----------------------------------------------------------------------------------------------- gate
    @staticmethod
    def token(headers):
        """The session cookie; other programs on "localhost" share the cookie header, so only ours is read."""
        for part in str(headers.get('Cookie') or '').split(';'):
            name, _, value = part.strip().partition('=')
            if name == COOKIE and value:
                return value[:200]
        return ''

    def admit(self, handler, request=None):
        """{'name', 'role', 'local'} of whoever sent this request, or gatekeeper.Refused."""
        return self.gate.check(handler.command, handler.path, handler.headers, handler.client_address[0], self.token(handler.headers), request)

    @staticmethod
    def _cookie(token, seconds):
        return ('Set-Cookie', f'{COOKIE}={token}; Path=/; Max-Age={int(seconds)}; HttpOnly; SameSite=Strict')

    # ----------------------------------------------------------------------------------------------- read
    def get(self, handler, who):
        """The answer of one of the paths above (value or Reply), or None when it is not ours."""
        url = urlparse(handler.path)
        call = self.GET.get(url.path)
        return None if call is None else call(who, parse_qs(url.query))

    def post(self, handler, who, request):
        call = self.POST.get(handler.path.split('?')[0])
        return None if call is None else call(who, request, handler)

    def session(self, who):
        """What every page needs at its start: who is here, what may be shown, is there an update."""
        account = next((a for a in self.accounts.list() if a['name'] == who['name']), None) if who['name'] else None
        update, profile = self.updates.offered(), self.hardware.snapshot()
        return dict(version=self.version, accounts=self.accounts.exist, damaged=self.accounts.damaged, role=who['role'], local=who['local'],
                    user=dict(name=account['name'], role=account['role'], full_name=account['full_name'], colour=account['colour']) if account else None,
                    lock=self.accounts.settings['lock_this_computer'], flying=self.facts.flying(), speech=who['local'] and speech.available(),
                    hardware=dict(set_up=profile['set_up'], name=profile['name'], on=profile['on'], off=profile['off'], chosen=profile['chosen']),
                    update=dict(version=update['version'], channel=update['channel'], important=update['important'],
                                skipped=update['version'] == self.updates.settings['skipped']) if update else None)

    def _session(self, who, query):
        return self.session(who)

    def _accounts(self, who, query):
        return dict(accounts=self.accounts.list(), settings=self.accounts.settings)

    def _security(self, who, query):
        return dict(settings=self.accounts.settings, accounts=len(self.accounts.users), lan=self.door.snapshot(), access=system_access.status(),
                    system='windows' if osnet.WINDOWS else 'linux')

    def _hardware(self, who, query):
        return dict(self.hardware.snapshot(), computer=hardware.specs())

    def _detect(self, who, query):
        net = self.scanner.snapshot()
        waiting = net['scanning'] or any(n['scanned_at'] is None for n in net['networks'])
        return dict(hardware.detect(net, self.ports()), scanning=waiting)

    def help_facts(self):
        return dict(net=self.scanner.snapshot(), state=self.bridge.state_snapshot() if self.bridge is not None else {}, access=system_access.status(),
                    drones=self.facts.drones(), mode='sim' if getattr(self.bridge, 'mode', None) == 'sim' else 'real', version=self.version,
                    specs=hardware.specs(), hardware=self.hardware.snapshot()['chosen'])

    def _report(self, who, query):
        if not who['local'] and who['role'] not in ('pilot', 'admin'):
            raise Refused(403, 'Sign in to save a support report', 'sign-in')
        name = time.strftime('AERIXIS-report-%Y%m%d-%H%M.zip')
        return Reply(None, kind='application/zip', data=helpdesk.report(self.help_facts(), log_files()),
                     headers=[('Content-Disposition', f'attachment; filename="{name}"')])

    # --------------------------------------------------------------------------------------------- change
    def _sign_in(self, who, request, handler):
        try:
            token = self.accounts.sign_in(request.get('name'), request.get('password'), handler.client_address[0],
                                          handler.headers.get('User-Agent') or '')
        except SignInRefused as exc:
            return Reply(dict(error=str(exc)), 401)
        user = self.accounts.who(token)
        return Reply(self.session(dict(name=user['name'], role=user['role'], local=who['local'])), headers=[self._cookie(token, KEEP_SESSION_S)])

    def _sign_out(self, who, request, handler):
        self.accounts.sign_out(self.token(handler.headers))
        return Reply(dict(ok=True), headers=[self._cookie('', 0)])

    def _password(self, who, request, handler):
        if not who['name']:
            raise Refused(401, 'Please sign in', 'sign-in')
        self.accounts.change_password(who['name'], request.get('old'), request.get('new'), self.token(handler.headers))
        self.accounts.log('password changed', who['name'])
        return dict(ok=True)

    def _create(self, who, request, handler):
        first = not self.accounts.exist
        made = self.accounts.create(request.get('name'), request.get('password'), request.get('role') or 'pilot', request.get('full_name') or '')
        self.accounts.log('account created', who['name'], f"{made['name']} ({made['role']})")
        if not first:
            return dict(ok=True, **made)
        # Whoever makes the first account is signed in with it at once: from now on the admin pages ask for it.
        token = self.accounts.sign_in(made['name'], request.get('password'), handler.client_address[0], handler.headers.get('User-Agent') or '')
        return Reply(dict(ok=True, first=True, **made), headers=[self._cookie(token, KEEP_SESSION_S)])

    def _update(self, who, request, handler):
        self.accounts.update(request.get('name'), request.get('role'), request.get('password'), request.get('full_name'))
        self.accounts.log('account changed', who['name'], str(request.get('name') or ''))
        return dict(ok=True)

    def _remove(self, who, request, handler):
        self.accounts.remove(request.get('name'))
        self.accounts.log('account removed', who['name'], str(request.get('name') or ''))
        if not self.accounts.exist and self.door.remote:
            self.door.set_remote(False)
        return dict(ok=True)

    def _set_security(self, who, request, handler):
        self.accounts.set_settings(request.get('lock_this_computer'), request.get('idle_hours'))
        self.accounts.log('security settings changed', who['name'])
        return self._security(who, {})

    def _drone_net(self, who, request, handler):
        """This computer's second address, on the network of a drone whose HM30 is on a router."""
        if not request.get('on', True):
            return self.way.switch_off()
        state = self.way.state()
        offer = state['offer']
        if offer is None and state['declined']:
            out = self.way.wanted(state['declined']['router'])
            self.scanner.scan_now()
            return out
        if offer is None:
            raise ValueError('No drone is waiting for it on this network')
        address = self.way.free(offer['device'])
        if address is None:
            raise ValueError(drone_net.TAKEN)
        system_access.add_address(offer['device'], address)
        self.way.done_by_admin(offer['device'], address, offer['router'])
        self.scanner.scan_now()
        return dict(ok=True, text=f'This computer now also has the address {address}, until it restarts.')

    def _set_hardware(self, who, request, handler):
        out = self.hardware.reset() if request.get('reset') else self.hardware.save(request.get('chosen') or {}, request.get('name') or '')
        self.accounts.log('hardware profile changed', who['name'], out['name'])
        return dict(out, computer=hardware.specs())

    # -------------------------------------------------------------------------------------------- activity
    def note(self, handler, who, request):
        """What the activity list will say about this command once its result is known, or None."""
        text = gatekeeper.logged(handler.path.split('?')[0], request)
        return (text, who['name'] or ('this computer' if who['local'] else 'another device'), handler.client_address[0]) if text else None

    def noted(self, note, error=''):
        text, name, address = note
        self.accounts.log(text, name, f'refused: {error}' if error else '', address)


if __name__ == '__main__':
    sys.exit('This module is part of backend/server.py')
