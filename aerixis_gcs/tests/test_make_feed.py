"""The release tool (2026-12-24): what it signs is what an installed GCS accepts, and nothing else."""
import json
import os
import stat
import subprocess
import sys
from pathlib import Path

import pytest

import updater as up

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / 'tools' / 'make_feed.py'


@pytest.fixture
def maker(tmp_path):
    """The tool in its own copy of the GCS folder with its own keys."""
    root = tmp_path / 'gcs'
    for folder in ('backend/data', 'as2_link', 'tools'): (root / folder).mkdir(parents=True)
    for f in ('backend/ed25519.py', 'backend/updater.py', 'backend/accounts.py', 'as2_link/osnet.py', 'tools/make_feed.py'): (root / f).write_bytes((ROOT / f).read_bytes())
    (root / 'CHANGELOG.md').write_text('# Versions\n\n## Next\n- New: Something coming\n\n## 1.5.0 (2026-12-24) New look\nEverything in one place.\n\n- New: Networks page. Finds every MK15.\n'
                                       '- Fixed: Windows receives drone data\n- docs: nobody sees this\nTested: 200 tests\nImportant: yes\n')
    (root / 'dist').mkdir(); (root / 'dist/AERIXIS-Mission-Control-Setup-1.5.0.exe').write_bytes(b'win'); (root / 'dist/aerixis-gcs_1.5.0_all.deb').write_bytes(b'deb')
    (root / 'dist/aerixis-gcs_1.5.1~beta.7_all.deb').write_bytes(b'deb7')

    def run(*args, ok=True, **env):
        done = subprocess.run([sys.executable, str(root / 'tools/make_feed.py'), *args], capture_output=True, text=True, env=dict(os.environ, AERIXIS_KEYS=str(tmp_path / 'keys'), **env), cwd=root)
        assert (done.returncode == 0) is ok, done.stdout + done.stderr
        return done.stdout + done.stderr
    run.root, run.keys = root, tmp_path / 'keys'
    return run


def public(run, name): return up.Updater._key(up.Updater._read_named(run.root / 'backend/data/update_key.txt')[name])


def test_keys_are_private_and_made_once(maker):
    out = maker('keys'); secret = (maker.keys / 'aerixis_update_stable.key').read_text().strip()
    assert stat.S_IMODE((maker.keys / 'aerixis_update_stable.key').stat().st_mode) == 0o600 and secret not in out
    assert secret not in (maker.root / 'backend/data/update_key.txt').read_text() and public(maker, 'stable') != public(maker, 'test')
    before = public(maker, 'stable'); assert 'kept' in maker('keys') and public(maker, 'stable') == before


def test_a_stable_release_is_read_by_an_installed_copy(maker):
    maker('keys'); feed = maker.root / 'feed.json'
    maker('add', '--channel', 'stable', '--version', '1.5.0', '--files', 'dist', '--url', 'https://example.org/v1.5.0', '--feed', 'feed.json')
    r = up.read_feed(feed.read_bytes(), Path(str(feed) + '.sig').read_bytes(), public(maker, 'stable'))['releases'][0]
    assert r['version'] == '1.5.0' and r['important'] and r['tested'] == '200 tests' and r['summary'] == 'Everything in one place.' and r['date'] == '2026-12-24'
    assert [(f['kind'], f['title'], f['text']) for f in r['features']] == [('new', 'Networks page', 'Finds every MK15.'), ('fixed', 'Windows receives drone data', '')]
    assert r['files']['windows']['url'] == 'https://example.org/v1.5.0/AERIXIS-Mission-Control-Setup-1.5.0.exe' and r['files']['linux']['size'] == 3
    assert 'Signed with the stable key' in maker('check', 'feed.json')
    feed.write_bytes(feed.read_bytes().replace(b'1.5.0', b'1.5.9')); assert 'not signed' in maker('check', 'feed.json', ok=False)
    maker('add', '--channel', 'stable', '--version', '1.5.0', '--files', 'dist', '--url', 'https://e.org', '--feed', 'new.json', '--old', 'feed.json', ok=False)


def test_a_push_makes_a_test_version_from_the_commits(maker, tmp_path):
    maker('keys'); (maker.root / 'commits').write_text('fix: Map zoom on small screens\nchore: tidy\nMerge branch x\nFaster start\n')
    maker('add', '--channel', 'beta', '--version', '1.5.1-beta.7', '--files', 'dist', '--url', 'https://e.org', '--feed', 'feed-test.json', '--commits', 'commits',
          AERIXIS_TEST_KEY=(maker.keys / 'aerixis_update_test.key').read_text())
    r = json.loads((maker.root / 'feed-test.json').read_text())['releases'][0]
    assert [f['title'] for f in r['features']] == ['Map zoom on small screens', 'Faster start', 'Something coming'] and list(r['files']) == ['linux']
    assert 'Signed with the test key' in maker('check', 'feed-test.json')


def test_wrong_names_and_missing_notes_stop_the_release(maker):
    maker('keys'); base = ('--files', 'dist', '--url', 'https://e.org', '--feed', 'f.json')
    assert 'called like' in maker('add', '--channel', 'stable', '--version', '1.5.1-beta.7', *base, ok=False)
    assert 'says nothing about' in maker('add', '--channel', 'stable', '--version', '1.6.0', *base, ok=False)
    assert 'No installer' in maker('add', '--channel', 'beta', '--version', '1.9.0-beta.1', *base, ok=False) and not (maker.root / 'f.json').exists()
