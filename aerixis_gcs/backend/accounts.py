"""User accounts of this ground station, kept on this computer only (2026-12-24).

No account is needed to use the GCS. Once one exists:
  * a phone, tablet or second laptop must sign in before it can send anything;
  * "Ask for sign-in on this computer" (Settings -> Security) locks this screen too, until someone signs in;
  * what a person did is written to the activity list with their name.

    observer   sees everything, sends nothing
    pilot      connects, plans, uploads, starts and flies
    admin      also changes accounts, security, hardware, components and updates

Emergency RTL, Land, Kill and Abort on the GCS computer are never behind a sign-in (gatekeeper.py), and nobody is signed
out for being idle while a drone is flying. Passwords are stored only as salted scrypt hashes, sessions only as hashes.

Forgot the last admin password? On the GCS computer:  python3 backend/accounts.py reset
"""
import hashlib
import hmac
import json
import os
import re
import secrets
import sys
import threading
import time
from pathlib import Path

ROLES = ('observer', 'pilot', 'admin')
RANK = {role: n for n, role in enumerate(ROLES, 1)}
NAME = re.compile(r'[^\W_](?:[\w .\-]{0,30}[\w.])?')
MIN_PASSWORD = 8
COMMON = {'password', 'password1', '12345678', '123456789', '1234567890', 'qwertyui', 'qwerty123', 'aerixis1', 'aerixis123', 'admin123',
          'administrator', 'iloveyou', '11111111', '00000000', 'drone123', 'raspberry', 'letmein1'}
FREE_TRIES, FIRST_WAIT_S, LONGEST_WAIT_S = 5, 30.0, 900.0
KEEP_SESSION_S = 30 * 86400.0
MAX_SESSIONS = 40
MAX_LOG = 1_000_000


def _derive(password, salt, kind):
    data = password.encode('utf-8')
    if kind == 'scrypt':
        return hashlib.scrypt(data, salt=salt, n=2 ** 15, r=8, p=1, maxmem=80 * 1024 * 1024, dklen=32)
    if kind == 'pbkdf2':
        return hashlib.pbkdf2_hmac('sha256', data, salt, 600_000, 32)
    raise ValueError('Unknown password format')


def hash_password(password):
    kind, salt = ('scrypt' if hasattr(hashlib, 'scrypt') else 'pbkdf2'), secrets.token_bytes(16)
    return dict(kind=kind, salt=salt.hex(), hash=_derive(password, salt, kind).hex())


def check_password(password, stored):
    try:
        return hmac.compare_digest(_derive(password, bytes.fromhex(stored['salt']), stored['kind']), bytes.fromhex(stored['hash']))
    except (KeyError, ValueError, TypeError):
        return False


def private_write(path, text):
    """Write a file only its owner can read, all or nothing."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + '.tmp')
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'w', encoding='utf-8') as stream:
        stream.write(text)
    os.replace(tmp, path)


class SignInRefused(ValueError):
    pass


class Accounts:
    def __init__(self, config_dir, flying=None, clock=time.time):
        folder = Path(config_dir)
        self.path, self.sessions_path, self.log_path = folder / 'accounts.json', folder / 'sessions.json', folder / 'activity.jsonl'
        self.flying, self.clock = flying or (lambda: []), clock
        self.lock = threading.RLock()
        self.tries = {}                                # name or address -> [failures, wait until]
        self.damaged = False
        data = self._read(self.path)
        self.users = {k: v for k, v in (data.get('users') or {}).items() if isinstance(v, dict) and v.get('role') in ROLES}
        self.settings = dict(lock_this_computer=False, idle_hours=12.0)
        self.settings.update({k: v for k, v in (data.get('settings') or {}).items() if k in self.settings and type(v) in (bool, int, float)})
        self.sessions = {k: v for k, v in self._read(self.sessions_path).items() if isinstance(v, dict) and v.get('user') in self.users}
        self._dummy = None

    def _read(self, path):
        try:
            data = json.loads(path.read_text(encoding='utf-8'))
            if isinstance(data, dict):
                return data
        except FileNotFoundError:
            return {}
        except (OSError, ValueError):
            pass
        if path == self.path:                          # never fall back to "no accounts" when the file is broken
            self.damaged = True
        return {}

    def _save(self):
        private_write(self.path, json.dumps(dict(users=self.users, settings=self.settings), indent=1))

    def _save_sessions(self):
        private_write(self.sessions_path, json.dumps(self.sessions))

    # --------------------------------------------------------------------------------------------- facts
    @property
    def exist(self):
        return bool(self.users) or self.damaged

    def list(self):
        with self.lock:
            active = {}
            for s in self.sessions.values():
                active[s['user']] = active.get(s['user'], 0) + 1
            return [dict(name=u['name'], role=u['role'], created=u.get('created'), last_sign_in=u.get('last'), sessions=active.get(k, 0),
                         full_name=u.get('full_name', ''), colour=u.get('colour', 0)) for k, u in sorted(self.users.items())]

    @staticmethod
    def _password_ok(password, name):
        if not isinstance(password, str) or len(password) < MIN_PASSWORD:
            raise ValueError(f'Use at least {MIN_PASSWORD} characters for the password')
        if len(password) > 200:
            raise ValueError('The password is too long')
        if password.lower() in COMMON or password.lower() == name.lower() or len(set(password)) < 3:
            raise ValueError('That password is too easy to guess')

    def _admins(self):
        return [k for k, u in self.users.items() if u['role'] == 'admin']

    # ------------------------------------------------------------------------------------------- accounts
    def create(self, name, password, role='pilot', full_name=''):
        name = ' '.join(str(name or '').split())
        if not NAME.fullmatch(name):
            raise ValueError('User name: letters, numbers, space, dot or dash, up to 32 characters')
        self._password_ok(password, name)
        with self.lock:
            if self.damaged:
                raise ValueError('The account file is damaged: see Help desk -> "Sign-in problems"')
            if not self.users:
                role = 'admin'                         # someone must be able to manage the rest
            if role not in ROLES:
                raise ValueError('Role must be observer, pilot or admin')
            if name.lower() in self.users:
                raise ValueError(f'{name} already exists')
            if len(self.users) >= 50:
                raise ValueError('Up to 50 accounts')
            self.users[name.lower()] = dict(name=name, role=role, full_name=' '.join(str(full_name or '').split())[:60], colour=len(self.users) % 6,
                                            password=hash_password(password), created=round(self.clock()), last=None)
            self._save()
        return dict(name=name, role=role)

    def update(self, name, role=None, password=None, full_name=None, keep=None):
        """An admin changes someone's role or sets a new password (their other devices are signed out)."""
        key = str(name or '').lower()
        with self.lock:
            user = self.users.get(key)
            if user is None:
                raise ValueError('No such account')
            if role is not None and role != user['role']:
                if role not in ROLES:
                    raise ValueError('Role must be observer, pilot or admin')
                if user['role'] == 'admin' and len(self._admins()) == 1:
                    raise ValueError('This is the only admin: make someone else admin first')
                user['role'] = role
            if password is not None:
                self._password_ok(password, user['name'])
                user['password'] = hash_password(password)
                self.end_sessions(key, keep)
            if full_name is not None:
                user['full_name'] = ' '.join(str(full_name).split())[:60]
            self._save()

    def remove(self, name):
        key = str(name or '').lower()
        with self.lock:
            if key not in self.users:
                raise ValueError('No such account')
            if self.users[key]['role'] == 'admin' and len(self._admins()) == 1 and len(self.users) > 1:
                raise ValueError('This is the only admin: make someone else admin first')
            self.users.pop(key)
            self.end_sessions(key)
            if not self.users:
                self.settings['lock_this_computer'] = False    # nobody could open it again
            self._save()

    def change_password(self, name, old, new, token=None):
        user = self.users.get(str(name or '').lower())
        if user is None or not check_password(str(old or ''), user['password']):
            raise ValueError('The current password is not right')
        self.update(name, password=new, keep=self._digest(token) if token else None)

    def set_settings(self, lock_this_computer=None, idle_hours=None):
        with self.lock:
            if lock_this_computer is not None:
                if lock_this_computer and not self.users:
                    raise ValueError('Create an account first')
                self.settings['lock_this_computer'] = bool(lock_this_computer)
            if idle_hours is not None:
                hours = float(idle_hours)
                if not 0.25 <= hours <= 720:
                    raise ValueError('Sign out after: 15 minutes to 30 days')
                self.settings['idle_hours'] = hours
            self._save()
        return dict(self.settings)

    # -------------------------------------------------------------------------------------------- sign-in
    @staticmethod
    def _digest(token):
        return hashlib.sha256(str(token).encode()).hexdigest()

    def _wait(self, key):
        failures, until = self.tries.get(key, (0, 0.0))
        return max(0.0, until - self.clock())

    def _failed(self, key):
        failures = self.tries.get(key, (0, 0.0))[0] + 1
        wait = min(LONGEST_WAIT_S, FIRST_WAIT_S * 2 ** (failures - FREE_TRIES)) if failures >= FREE_TRIES else 0.0
        self.tries[key] = (failures, self.clock() + wait)
        if len(self.tries) > 500:
            self.tries = {k: v for k, v in self.tries.items() if v[1] > self.clock()}

    def sign_in(self, name, password, address='', device=''):
        """A new session token. Wrong passwords make the next try wait: 30 s, 1 min, 2 min ... 15 min."""
        key = ' '.join(str(name or '').split()).lower()
        keys = ('name:' + key, 'from:' + address)
        with self.lock:
            wait = max(self._wait(k) for k in keys)
            if wait > 0:
                raise SignInRefused(f'Too many wrong passwords. Try again in {int(wait) + 1} s.')
            user = self.users.get(key)
            if self._dummy is None:
                self._dummy = hash_password(secrets.token_hex(8))
        # The same work for a name that does not exist, so the time taken tells nothing.
        good = check_password(str(password or ''), user['password'] if user else self._dummy) and user is not None
        with self.lock:
            if not good:
                for k in keys:
                    self._failed(k)
                self.log('sign-in refused', str(name or '')[:32], address=address)
                raise SignInRefused('User name or password is not right')
            for k in keys:
                self.tries.pop(k, None)
            token, now = secrets.token_urlsafe(32), self.clock()
            user['last'] = round(now)
            if len(self.sessions) >= MAX_SESSIONS:
                for old in sorted(self.sessions, key=lambda s: self.sessions[s]['seen'])[:len(self.sessions) - MAX_SESSIONS + 1]:
                    self.sessions.pop(old)
            self.sessions[self._digest(token)] = dict(user=key, made=now, seen=now, address=address, device=str(device)[:80])
            self._save()
            self._save_sessions()
            self.log('signed in', user['name'], address=address)
        return token

    def who(self, token):
        """{'name', 'role'} of a session, or None. Never ends a session while a drone is flying."""
        if not token:
            return None
        digest = self._digest(token)
        with self.lock:
            session = self.sessions.get(digest)
            user = self.users.get(session['user']) if session else None
            if user is None:
                return None
            now = self.clock()
            idle, age = now - session['seen'], now - session['made']
            if (idle > self.settings['idle_hours'] * 3600 or age > KEEP_SESSION_S) and not self.flying():
                self.sessions.pop(digest)
                self._save_sessions()
                return None
            if idle > 60:
                session['seen'] = now
                self._save_sessions()
            return dict(name=user['name'], role=user['role'], full_name=user.get('full_name', ''), colour=user.get('colour', 0))

    def sign_out(self, token):
        with self.lock:
            session = self.sessions.pop(self._digest(token), None)
            if session:
                self._save_sessions()
                self.log('signed out', self.users.get(session['user'], {}).get('name', ''))

    def end_sessions(self, name, keep=None):
        key = str(name).lower()
        with self.lock:
            for digest in [d for d, s in self.sessions.items() if s['user'] == key and d != keep]:
                self.sessions.pop(digest)
            self._save_sessions()

    # ------------------------------------------------------------------------------------------- activity
    def log(self, what, who='', detail='', address=''):
        """One line in the activity list. A full disk must never stop a command, so errors are ignored."""
        try:
            if self.log_path.exists() and self.log_path.stat().st_size > MAX_LOG:
                os.replace(self.log_path, self.log_path.with_suffix('.old.jsonl'))
            fd = os.open(self.log_path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
            with os.fdopen(fd, 'a', encoding='utf-8') as stream:
                stream.write(json.dumps(dict(t=round(self.clock(), 1), what=what, who=who, detail=str(detail)[:300], address=address)) + '\n')
        except OSError:
            pass

    def activity(self, limit=200):
        try:
            with open(self.log_path, encoding='utf-8') as stream:
                lines = stream.readlines()[-limit:]
        except OSError:
            return []
        out = []
        for line in reversed(lines):
            try:
                out.append(json.loads(line))
            except ValueError:
                continue
        return out


def main():
    if sys.argv[1:] != ['reset']:
        print(__doc__)
        return 1
    folder = os.environ.get('AERIXIS_CONFIG_DIR') or (Path(os.environ['APPDATA']) / 'AERIXIS' if os.environ.get('APPDATA')
                                                      else Path(__file__).resolve().parents[1] / 'config')
    path = Path(folder) / 'accounts.json'
    if not path.exists():
        print(f'No accounts in {folder}')
        return 1
    kept = path.with_name(f'accounts.before_reset_{int(time.time())}.json')
    path.replace(kept)
    print(f'Accounts removed (kept in {kept}). Restart the GCS and create a new admin in Settings -> Account.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
