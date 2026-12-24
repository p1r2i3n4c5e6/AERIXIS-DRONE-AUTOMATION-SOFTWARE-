"""Updates of the ground station (2026-12-24).

The maker publishes one small signed list (feed.json + feed.json.sig) with every release: its version, features, whether
it is a stable or a test release, and the installer files with their checksums. This module reads that list, says what is
new, downloads the right installer and starts it.

There are two lists, each with its own key. The stable one is signed only on the maker's computer. The test one is signed by
the build server on every push, and whatever it says, its versions count as test versions: someone who breaks into the build
server still cannot offer anything to people on Stable.

What it will not do:
  * install anything not signed with the AERIXIS key, or whose checksum differs;
  * go back to an older list (an old, weaker version cannot be offered again);
  * install while a drone is armed or on a mission, or without someone pressing Install;
  * send anything about this computer: it only fetches two public files.
"""
import base64
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import ed25519
import osnet
from accounts import private_write

ROOT = Path(__file__).resolve().parents[1]
KEY_FILE = ROOT / 'backend' / 'data' / 'update_key.txt'        # "stable <64 hex digits>" and "test <64 hex digits>"
FEED_FILE = ROOT / 'backend' / 'data' / 'update_feed.txt'      # "stable <address of feed.json>" and "test <address>"
CHANNELS = {'stable': 'Stable: tested releases, for flying', 'beta': 'Test: every new version at once, for trying out'}
KINDS = ('new', 'better', 'fixed', 'security')
CHECK_EVERY_S = 6 * 3600.0
MAX_FEED = 2_000_000
MAX_FILE = 1_500_000_000
VERSION = re.compile(r'(\d+)\.(\d+)\.(\d+)(?:-beta\.(\d+))?')


def version_key(text):
    """'1.5.0' > '1.5.0-beta.4' > '1.4.9'. ValueError for anything else."""
    match = VERSION.fullmatch(str(text or '').strip().lstrip('v'))
    if not match:
        raise ValueError(f'Not a version number: {text}')
    major, minor, patch, beta = match.groups()
    return int(major), int(minor), int(patch), 1 if beta is None else 0, int(beta or 0)


def newer(a, b):
    try:
        return version_key(a) > version_key(b)
    except ValueError:
        return False


def read_feed(data, signature, key, test=False):
    """The checked list, or ValueError. Every field is copied, never passed on as it came. test: everything is a test version."""
    if not key:
        raise ValueError('This copy has no update key: updates are switched off')
    try:
        sig = base64.b64decode(signature.strip(), validate=True)
    except ValueError:
        raise ValueError('The update list is not signed correctly')
    if not ed25519.verify(key, data, sig):
        raise ValueError('The update list is not signed by AERIXIS. Nothing was installed.')
    try:
        feed = json.loads(data.decode('utf-8'))
        if feed.get('product') != 'aerixis-gcs' or feed.get('format') != 1:
            raise ValueError('The update list is for another program or a newer updater')
        releases = []
        for r in feed['releases'][:100]:
            version_key(r['version'])
            files = {}
            for system, f in (r.get('files') or {}).items():
                if system in ('windows', 'linux') and re.fullmatch(r'[\w.\-]{1,120}', f['name']) and re.fullmatch(r'[0-9a-f]{64}', f['sha256']) \
                        and str(f['url']).startswith('https://') and 0 < int(f['size']) < MAX_FILE:
                    files[system] = dict(name=f['name'], sha256=f['sha256'], url=f['url'], size=int(f['size']))
            releases.append(dict(version=str(r['version']), channel='stable' if r.get('channel') == 'stable' and not test else 'beta', date=str(r.get('date') or '')[:20],
                                 title=str(r.get('title') or '')[:120], summary=str(r.get('summary') or '')[:600], tested=str(r.get('tested') or '')[:400],
                                 important=bool(r.get('important')), files=files,
                                 features=[dict(kind=f.get('kind') if f.get('kind') in KINDS else 'better', title=str(f.get('title') or '')[:140],
                                                text=str(f.get('text') or '')[:600]) for f in (r.get('features') or [])[:60]]))
        return dict(made=int(feed['made']), releases=sorted(releases, key=lambda r: version_key(r['version']), reverse=True))
    except (KeyError, TypeError, AttributeError) as exc:
        raise ValueError(f'The update list is damaged ({exc!r})')


class Http:
    """Downloads, replaceable in tests."""
    @staticmethod
    def open(url, start=0, timeout=20):
        if not url.startswith('https://'):
            raise ValueError('Updates are only fetched over HTTPS')
        head = {'User-Agent': 'AERIXIS-GCS'}
        if start:
            head['Range'] = f'bytes={start}-'
        return urllib.request.urlopen(urllib.request.Request(url, headers=head), timeout=timeout)

    def get(self, url, limit=MAX_FEED):
        with self.open(url) as reply:
            data = reply.read(limit + 1)
        if len(data) > limit:
            raise ValueError('The update list is too large')
        return data


def installed_as():
    """'windows' (installer), 'deb' (package) or 'folder' (a source copy, which updates never touch)."""
    if osnet.WINDOWS:
        return 'windows' if (ROOT.parent / 'Uninstall.exe').is_file() else 'folder'
    if str(ROOT).startswith('/opt/aerixis') and shutil.which('dpkg'):
        return 'deb'
    return 'folder'


class Updater:
    RETRY_S = 4.0

    def __init__(self, config_dir, version, flying=None, log=None, http=None, key=None, feed=None, kind=None, clock=time.time, downloads=None,
                 test_key=None, test_feed=None):
        self.path = Path(config_dir) / 'updates.json'
        self.folder = Path(downloads) if downloads else Path(os.environ.get('LOCALAPPDATA') or Path(config_dir)) / ('AERIXIS' if os.environ.get('LOCALAPPDATA') else '') / 'updates'
        self.version, self.flying, self.log = version, flying or (lambda: []), log or (lambda *a, **k: None)
        self.http, self.clock, self.kind = http or Http(), clock, kind or installed_as()
        keys, feeds = self._read_named(KEY_FILE), self._read_named(FEED_FILE)
        self.key = key if key is not None else self._key(keys.get('stable'))
        self.feed_url = feed if feed is not None else feeds.get('stable', '')
        self.test_key = test_key if test_key is not None else self._key(keys.get('test')) if key is None else b''
        self.test_url = test_feed if test_feed is not None else feeds.get('test', '') if feed is None else ''
        self.lock = threading.RLock()
        self.settings = dict(channel='stable', auto=True, skipped='', newest_list=0, newest_test=0, checked=None)
        try:
            saved = json.loads(self.path.read_text(encoding='utf-8'))
            self.settings.update({k: v for k, v in saved.items() if k in self.settings})
        except (OSError, ValueError, AttributeError):
            pass
        if self.settings['channel'] not in CHANNELS:
            self.settings['channel'] = 'stable'
        self.releases = []
        self.busy = ''                    # '', 'checking', 'downloading', 'installing'
        self.done = self.size = 0         # bytes of the running download
        self.error = ''
        self.ready = None                 # (version, path) of a checked download
        self.running = False

    @staticmethod
    def _read_named(path):
        """{'stable': ..., 'test': ...} from a small text file; lines starting with # are notes."""
        try:
            lines = [line.split() for line in Path(path).read_text(encoding='utf-8').splitlines() if not line.startswith('#')]
        except OSError:
            return {}
        return {words[0]: words[1] for words in lines if len(words) == 2}

    @staticmethod
    def _key(text):
        try:
            key = bytes.fromhex(text or '')
            return key if len(key) == 32 else b''
        except ValueError:
            return b''

    def _save(self):
        try:
            private_write(self.path, json.dumps(self.settings, indent=1))
        except OSError:
            pass

    # --------------------------------------------------------------------------------------------- check
    @property
    def system(self):
        return 'windows' if osnet.WINDOWS else 'linux'

    def offered(self):
        """The newest release of the chosen channel that is newer than this one, or None."""
        for r in self.releases:
            if (r['channel'] == 'stable' or self.settings['channel'] == 'beta') and newer(r['version'], self.version):
                return r
        return None

    def try_out(self):
        """People on Stable: the newest test version, if it is newer than what they have and what Stable offers. Shown, never pushed."""
        if self.settings['channel'] == 'beta':
            return None
        best = (self.offered() or {}).get('version') or self.version
        return next((r for r in self.releases if r['channel'] == 'beta' and newer(r['version'], best)), None)

    def _fetch(self, url, key, mark, test):
        for last in (False, True):
            try:
                feed = read_feed(self.http.get(url), self.http.get(url + '.sig', 1000), key, test)
                break
            except (ValueError, urllib.error.HTTPError) as exc:
                if last or isinstance(exc, urllib.error.HTTPError) and not (exc.code == 404 and self.settings[mark]):
                    raise
                time.sleep(self.RETRY_S)     # the list and its signature are two files: the maker may be replacing them right now
        if feed['made'] < (self.settings[mark] or 0):
            raise ValueError('The server sent an older update list than before. It was ignored.')
        self.settings[mark] = feed['made']
        return feed['releases']

    @staticmethod
    def _why(exc):
        if isinstance(exc, urllib.error.HTTPError):
            return 'No update list was found: nothing is published yet, or the GitHub repository is private' if exc.code == 404 else f'The update server answered {exc.code}'
        if 'CERTIFICATE' in str(getattr(exc, 'reason', '')).upper():
            return 'The update server could not be verified. Is the date of this computer right?'
        return 'No internet connection to the update server' if isinstance(exc, OSError) and not isinstance(exc, ValueError) else str(exc)

    def check(self):
        with self.lock:
            if self.busy:
                return self.snapshot()
            self.busy, self.error = 'checking', ''
        try:
            if not self.feed_url:
                raise ValueError('No update address is set in this copy')
            found, wrong = {}, []
            for url, key, mark, test in ((self.test_url, self.test_key, 'newest_test', True), (self.feed_url, self.key, 'newest_list', False)):
                if not url:
                    continue
                try:
                    found.update({r['version']: r for r in self._fetch(url, key, mark, test)})      # the stable list has the last word
                except (OSError, ValueError) as exc:
                    if not (test and isinstance(exc, urllib.error.HTTPError)):                      # no test versions yet: normal
                        wrong.append(self._why(exc))
            with self.lock:
                if found:
                    self.releases = sorted(found.values(), key=lambda r: version_key(r['version']), reverse=True)
                    self.settings['checked'] = round(self.clock())
                    self._save()
                if wrong:
                    self.error = wrong[-1]
        except ValueError as exc:
            self.error = str(exc)
        finally:
            with self.lock:
                self.busy = ''
        return self.snapshot()

    def set_settings(self, channel=None, auto=None, skipped=None):
        with self.lock:
            if channel is not None:
                if channel not in CHANNELS:
                    raise ValueError('Choose stable or beta')
                self.settings['channel'] = channel
            if auto is not None:
                self.settings['auto'] = bool(auto)
            if skipped is not None:
                self.settings['skipped'] = str(skipped)[:40]
            self._save()
        return self.snapshot()

    # ------------------------------------------------------------------------------------------ download
    def download(self, version):
        """Fetch and check the installer in the background; a broken connection continues where it stopped."""
        release = next((r for r in self.releases if r['version'] == version), None)
        if release is None:
            raise ValueError('That version is not on the update list')
        if self.kind == 'folder':
            raise ValueError('This copy runs from a source folder, so it is not replaced by updates')
        file = release['files'].get(self.system)
        if file is None:
            raise ValueError(f'Version {version} has no installer for {"Windows" if self.system == "windows" else "Linux"}')
        with self.lock:
            if self.busy:
                raise ValueError('Busy: ' + self.busy)
            self.busy, self.done, self.size, self.error, self.ready = 'downloading', 0, file['size'], '', None
        threading.Thread(target=self._download, args=(version, file), name='update-download', daemon=True).start()
        return self.snapshot()

    def _download(self, version, file):
        target, part = self.folder / file['name'], self.folder / (file['name'] + '.part')
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            for old in self.folder.iterdir():                 # earlier installers are not kept
                if old.is_file() and old.name not in (target.name, part.name):
                    old.unlink(missing_ok=True)
            if shutil.disk_usage(self.folder).free < file['size'] * 3:
                raise ValueError('Not enough free disk space for the update')
            if not (target.is_file() and self._digest(target) == file['sha256']):
                for attempt in range(4):
                    start = part.stat().st_size if part.exists() else 0
                    if start >= file['size']:
                        break
                    try:
                        with self.http.open(file['url'], start) as reply, open(part, 'ab' if start and reply.status == 206 else 'wb') as out:
                            self.done = out.tell()
                            while True:
                                block = reply.read(1 << 18)
                                if not block:
                                    break
                                out.write(block)
                                self.done += len(block)
                                if self.done > file['size']:
                                    raise ValueError('The download is larger than announced')
                    except OSError:
                        if attempt == 3:
                            raise
                        time.sleep(1.5 * (attempt + 1))
                if self._digest(part) != file['sha256']:
                    part.unlink(missing_ok=True)
                    raise ValueError('The downloaded file is damaged or was changed. It was deleted.')
                os.replace(part, target)
            self.done, self.ready = file['size'], (version, target)
            self.log('update downloaded', detail=version)
        except ValueError as exc:
            self.error = str(exc)
        except OSError:
            self.error = 'The download stopped. Press Download again to continue it.'
        finally:
            with self.lock:
                self.busy = ''

    @staticmethod
    def _digest(path):
        digest = hashlib.sha256()
        with open(path, 'rb') as stream:
            for block in iter(lambda: stream.read(1 << 20), b''):
                digest.update(block)
        return digest.hexdigest()

    # ------------------------------------------------------------------------------------------- install
    def install(self, version):
        flying = self.flying()
        if flying:
            raise ValueError(f"{', '.join(flying)}: armed or on a mission. Install after landing.")
        if self.ready is None or self.ready[0] != version or not self.ready[1].is_file():
            raise ValueError('Download the update first')
        file = next((r['files'].get(self.system) for r in self.releases if r['version'] == version), None)
        if file is None or self._digest(self.ready[1]) != file['sha256']:        # changed since the download?
            self.ready = None
            raise ValueError('The installer changed after the download. Download it again.')
        with self.lock:
            if self.busy:
                raise ValueError('Busy: ' + self.busy)
            self.busy = 'installing'
        try:
            self._start_installer(self.ready[1])
            self.log('update started', detail=version)
        except (OSError, ValueError) as exc:
            self.error = str(exc)
            raise ValueError(self.error)
        finally:
            with self.lock:
                self.busy = ''
        return dict(ok=True, version=version, restarts=True)

    def _start_installer(self, path):
        """The installer asks for administrator rights itself, closes this program and opens it again when done."""
        if self.kind == 'windows':
            import ctypes
            answer = ctypes.windll.shell32.ShellExecuteW(None, 'runas', str(path), '/S /UPDATE=1', str(path.parent), 1)
            if answer <= 32:
                raise ValueError('Windows did not start the installer (administrator question answered with No?)')
        elif self.kind == 'deb':
            if not shutil.which('pkexec'):
                raise ValueError(f'Install it in a terminal: sudo apt install {path}')
            # The package stops this server while it installs, so a small shell of its own waits for it and opens the program again.
            script = ('pkexec sh -c \'dpkg -i "$1" || apt-get -y -f install\' sh "$1" || exit 1; shift; '
                      'kill "$@" 2>/dev/null; sleep 2; exec aerixis-gcs')
            job = subprocess.Popen(['sh', '-c', script, 'sh', str(path), str(os.getpid()), *self._own_window()], start_new_session=True,
                                   stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            threading.Thread(target=self._installer_ended, args=(job,), name='update-install', daemon=True).start()
        else:
            raise ValueError('This copy runs from a source folder, so it is not replaced by updates')

    @staticmethod
    def _own_window():
        """The program's window on Linux started this server (installer/linux/aerixis-gcs): it is opened anew after an update."""
        parent = os.getppid()
        try:
            return [str(parent)] if b'app_window.py' in Path(f'/proc/{parent}/cmdline').read_bytes() else []
        except OSError:
            return []

    def _installer_ended(self, job):
        if job.wait():                       # still here, so nothing was installed
            self.error = 'Not installed: the password question was cancelled, or Ubuntu refused the package.'
            self.log('update not installed', detail=self.ready[0] if self.ready else '')

    # -------------------------------------------------------------------------------------------- running
    def _loop(self):
        time.sleep(20)                       # let the GCS start and the link open first
        while self.running:
            if self.settings['auto'] and self.feed_url and self.key and not self.flying():
                self.check()
            for _ in range(int(CHECK_EVERY_S / 5)):
                if not self.running:
                    return
                time.sleep(5)

    def start(self):
        if not self.running:
            self.running = True
            threading.Thread(target=self._loop, name='updates', daemon=True).start()
        return self

    def close(self):
        self.running = False

    def snapshot(self):
        """What the Updates page shows. "problem", not "error": the pages take an answer with "error" for a refused request, and the
        whole page was empty whenever the list could not be reached (2026-12-25)."""
        with self.lock:
            offer = self.offered()
            size = ((offer or {}).get('files', {}).get(self.system) or {}).get('size')
            return dict(version=self.version, kind=self.kind, system=self.system, channel=self.settings['channel'], channels=CHANNELS, auto=self.settings['auto'],
                        checked=self.settings['checked'], busy=self.busy, problem=self.error, on=bool(self.key and self.feed_url),
                        available=dict(offer, size=size, skipped=offer['version'] == self.settings['skipped']) if offer else None,
                        try_out=self.try_out(), progress=dict(done=self.done, size=self.size) if self.busy == 'downloading' else None,
                        ready=self.ready[0] if self.ready else None, flying=self.flying(),
                        releases=[dict({k: v for k, v in r.items() if k != 'files'}, installed=r['version'] == self.version, has_file=self.system in r['files'])
                                  for r in self.releases[:40]])


if __name__ == '__main__':
    print(json.dumps(Updater(os.environ.get('AERIXIS_CONFIG_DIR') or ROOT / 'config', (ROOT / 'VERSION').read_text().strip()).check(), indent=1))
    sys.exit(0)
