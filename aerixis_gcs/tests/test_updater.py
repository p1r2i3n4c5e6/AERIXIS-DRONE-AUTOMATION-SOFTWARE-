"""Updates (2026-12-24): only signed lists and unchanged installers, never in flight, and it says what is stable."""
import base64
import hashlib
import io
import json
import os
import subprocess
import time

import pytest

import ed25519
import updater as up

SEED = bytes(range(32))
KEY = ed25519.public_key(SEED)
FILE = os.urandom(700_000)
URL = 'https://example.org/feed.json'


def release(version, channel='stable', **extra):
    f = dict(name=f'aerixis-{version}.bin', sha256=hashlib.sha256(FILE).hexdigest(), url=f'https://example.org/{version}', size=len(FILE))
    return dict(version=version, channel=channel, date='2026-12-24', title='T', features=[dict(kind='new', title='Networks page', text='Finds MK15s')],
                files=dict(windows=f, linux=f), **extra)


class Net:
    def __init__(self, releases, made=100, seed=SEED):
        self.data = json.dumps(dict(format=1, product='aerixis-gcs', made=made, releases=releases)).encode()
        self.sig, self.calls, self.cut, self.file = base64.b64encode(ed25519.sign(seed, self.data)), [], 0, FILE

    def get(self, url, limit=0): return self.sig if url.endswith('.sig') else self.data

    def open(self, url, start=0, timeout=0):
        self.calls.append((url, start)); body = self.file[start:]
        if self.cut: body, self.cut = body[:self.cut], 0; failing = True
        else: failing = False

        class Reply(io.BytesIO):
            status = 206 if start else 200
            def read(self, n=-1):
                block = io.BytesIO.read(self, n)
                if failing and not block: raise ConnectionResetError('link lost')
                return block
        return Reply(body)


@pytest.fixture
def make(tmp_path, monkeypatch):
    monkeypatch.setattr(up.Updater, 'RETRY_S', 0.0)
    def build(net, version='1.4.5', kind='deb', flying=()):
        return up.Updater(tmp_path, version, flying=lambda: list(flying), http=net, key=KEY, feed=URL, kind=kind, downloads=tmp_path / 'updates')
    return build


def finish(u):
    end = time.monotonic() + 12
    while u.busy and time.monotonic() < end: time.sleep(0.01)
    return u.snapshot()


def test_signatures_match_a_proven_library():
    crypto = pytest.importorskip('cryptography.hazmat.primitives.asymmetric.ed25519')
    from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat
    for n in range(6):
        seed, message = os.urandom(32), os.urandom(n * 37)
        private = crypto.Ed25519PrivateKey.from_private_bytes(seed); public = private.public_key().public_bytes(Encoding.Raw, PublicFormat.Raw)
        assert ed25519.public_key(seed) == public and ed25519.sign(seed, message) == private.sign(message)
        good = private.sign(message); assert ed25519.verify(public, message, good)
        for i in (0, 31, 32, 63):
            bad = bytearray(good); bad[i] ^= 1; assert not ed25519.verify(public, message, bytes(bad))
        assert not ed25519.verify(public, message + b'x', good) and not ed25519.verify(ed25519.public_key(os.urandom(32)), message, good)


def test_rfc8032_vector():
    seed = bytes.fromhex('4ccd089b28ff96da9db6c346ec114e0f5b8a319f35aba624da8cf6ed4fb8a6fb')
    assert ed25519.public_key(seed).hex() == '3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c'
    assert ed25519.sign(seed, b'\x72').hex().startswith('92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da')


def test_version_order():
    order = ['1.4.5', '1.5.0-beta.2', '1.5.0-beta.10', '1.5.0', '1.10.0', '2.0.0-beta.1']
    assert sorted(reversed(order), key=up.version_key) == order and not up.newer('latest', '1.0.0')
    with pytest.raises(ValueError): up.version_key('1.5')


def test_stable_users_see_stable_only_and_beta_users_both(make):
    u = make(Net([release('1.4.5'), release('1.6.0-beta.3', 'beta', tested='130 tests'), release('1.5.0', important=True)]))
    s = u.check()
    assert s['available']['version'] == '1.5.0' and s['available']['channel'] == 'stable' and s['available']['important'] and not s['problem']
    assert s['available']['features'][0]['title'] == 'Networks page' and [r['version'] for r in s['releases']] == ['1.6.0-beta.3', '1.5.0', '1.4.5']
    assert s['try_out']['version'] == '1.6.0-beta.3' and s['releases'][0]['channel'] == 'beta'       # shown, but not offered
    assert u.set_settings(channel='beta')['available']['version'] == '1.6.0-beta.3' and u.snapshot()['available']['tested'] == '130 tests'
    assert u.set_settings(skipped='1.6.0-beta.3')['available']['skipped'] is True
    assert make(Net([release('1.4.5')])).check()['available'] is None


def test_the_build_server_can_only_add_test_versions(tmp_path):
    robot = bytes(range(1, 33)); stable = Net([release('1.5.0', tested='flown')]); test = Net([release('9.0.0', 'stable'), release('1.5.0')], seed=robot)

    class Both(Net):
        def get(self, url, limit=0): return (test if 'test' in url else stable).get(url)
    both = Both([]); u = up.Updater(tmp_path, '1.4.5', http=both, key=KEY, feed=URL, kind='deb', downloads=tmp_path / 'u',
                                    test_key=ed25519.public_key(robot), test_feed='https://example.org/feed-test.json')
    s = u.check(); assert not s['problem'] and s['available']['version'] == '1.5.0' and s['available']['tested'] == 'flown'   # not the 9.0.0
    assert s['try_out']['version'] == '9.0.0' and s['try_out']['channel'] == 'beta'
    u.set_settings(channel='beta'); assert u.snapshot()['available']['version'] == '9.0.0' and u.snapshot()['try_out'] is None
    test.sig = Net([release('9.0.0')], seed=SEED).sig; s = u.check()                       # signed with the wrong key: refused, stable still read
    assert 'not signed' in s['problem'] and [r['version'] for r in s['releases']] == ['1.5.0']


def test_nothing_published_yet_is_no_error_for_test_versions(tmp_path):
    import urllib.error

    class Gone(Net):
        def get(self, url, limit=0):
            if 'test' in url: raise urllib.error.HTTPError(url, 404, 'x', {}, None)
            return Net.get(self, url)
    u = up.Updater(tmp_path, '1.4.5', http=Gone([release('1.5.0')]), key=KEY, feed=URL, kind='deb', test_key=KEY, test_feed='https://example.org/test.json')
    assert u.check()['problem'] == '' and u.snapshot()['available']['version'] == '1.5.0'


def test_a_forged_or_older_list_is_ignored(make):
    for net, text in ((Net([release('9.9.9')], seed=bytes(32)), 'not signed by AERIXIS'), (Net([release('9.9.9')], made=50), 'older update list')):
        u = make(Net([release('1.4.5')])); u.check(); u.http = net; s = u.check()
        assert text in s['problem'] and s['available'] is None
    net = Net([release('1.5.0')]); net.data = net.data.replace(b'1.5.0', b'1.5.1'); assert 'not signed' in make(net).check()['problem']
    u = make(Net([release('1.5.0')])); u.key = b''; assert 'switched off' in u.check()['problem'] and u.snapshot()['on'] is False


def test_only_safe_files_are_taken_from_the_list():
    bad = release('1.5.0'); bad['files']['linux'] = dict(bad['files']['linux'], name='../../evil.sh'); bad['files']['windows'] = dict(bad['files']['windows'], url='http://plain')
    net = Net([bad]); assert up.read_feed(net.data, net.sig, KEY)['releases'][0]['files'] == {}


def test_download_continues_after_a_break_and_is_checked(make, monkeypatch):
    monkeypatch.setattr(up.time, 'sleep', lambda s: None)
    net = Net([release('1.5.0')]); u = make(net); u.check(); net.cut = 300_000
    u.download('1.5.0'); monkeypatch.undo(); s = finish(u)
    assert s['ready'] == '1.5.0' and not s['problem'] and [c[1] for c in net.calls] == [0, 300_000]
    assert u.ready[1].read_bytes() == FILE


def test_a_changed_installer_is_deleted(make):
    net = Net([release('1.5.0')]); net.file = FILE[:-1] + bytes([FILE[-1] ^ 1]); u = make(net); u.check(); u.download('1.5.0'); s = finish(u)
    assert s['ready'] is None and 'damaged or was changed' in s['problem'] and not list(u.folder.iterdir())


def test_install_only_on_the_ground_and_unchanged(make, monkeypatch):
    u = make(Net([release('1.5.0')])); started = []; monkeypatch.setattr(u, '_start_installer', started.append)
    u.check()
    with pytest.raises(ValueError, match='Download'): u.install('1.5.0')
    u.download('1.5.0'); finish(u); u.flying = lambda: ['drone0']
    with pytest.raises(ValueError, match='after landing'): u.install('1.5.0')
    u.flying = lambda: []; assert u.install('1.5.0')['ok'] and len(started) == 1
    u.ready[1].write_bytes(b'swapped')
    with pytest.raises(ValueError, match='changed after the download'): u.install('1.5.0')
    assert len(started) == 1


def test_half_replaced_lists_are_read_again(make):
    net = Net([release('1.5.0')]); u = make(net); right, answers = net.sig, [b'AAAA', None]
    net.get = lambda url, limit=0: (answers.pop(0) or right) if url.endswith('.sig') else net.data       # the old signature first
    s = u.check(); assert s['available']['version'] == '1.5.0' and not s['problem'] and not answers


@pytest.mark.parametrize('installed', [True, False])
def test_ubuntu_opens_again_only_after_a_real_install(make, tmp_path, monkeypatch, installed):
    """Real shell, played pkexec: with "No" to the password nothing is closed or opened, and the page says so."""
    tools = tmp_path / 'bin'; tools.mkdir(); done = tmp_path / 'done'
    for name, text in (('pkexec', f'echo "installed $5" >> {done}; exit {0 if installed else 126}'), ('aerixis-gcs', f'echo opened >> {done}'), ('sleep', 'exit 0')):
        (tools / name).write_text('#!/bin/sh\n' + text + '\n'); (tools / name).chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    class Server:                       # stands for this server: the script stops it after the install
        pid = subprocess.Popen(['tail', '-f', '/dev/null'])
    monkeypatch.setattr(up.os, 'getpid', lambda: Server.pid.pid)
    u = make(Net([release('1.5.0')])); u.check(); u.download('1.5.0'); finish(u)
    try:
        assert u.install('1.5.0')['ok']
        end = time.monotonic() + 8
        while time.monotonic() < end and not (u.error or (done.exists() and 'opened' in done.read_text())): time.sleep(0.02)
        if installed:
            assert Server.pid.wait(5) and done.read_text().splitlines() == [f'installed {u.ready[1]}', 'opened'] and not u.error
        else:
            assert Server.pid.poll() is None and 'opened' not in done.read_text() and 'Not installed' in u.snapshot()['problem']
    finally:
        Server.pid.kill()


def test_a_source_folder_is_never_replaced(make):
    u = make(Net([release('1.5.0')]), kind='folder'); assert u.check()['available']['version'] == '1.5.0'
    with pytest.raises(ValueError, match='source folder'): u.download('1.5.0')


def test_no_internet_is_said_plainly(make):
    class Off(Net):
        def get(self, url, limit=0): raise OSError('unreachable')
    assert make(Off([])).check()['problem'] == 'No internet connection to the update server'
    with pytest.raises(ValueError, match='HTTPS'): up.Http().open('http://example.org/x')
