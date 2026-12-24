"""Publishing (2026-12-24): push -> GitHub -> test version, and stable from this computer. Played with a local repository, a fake
"gh" that keeps releases in a folder, and test keys: nothing here reaches the internet."""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / d) for d in ('backend', 'as2_link')]
import ed25519  # noqa: E402
import updater  # noqa: E402

STABLE, TEST = '11' * 32, '22' * 32
# Written in two halves: publish.sh reads this file too, and stops at everything that looks like one of these.
TOKEN, PIN, KEY = '{"tok' + 'en": "abcdefgh12345678"}', 'AS2_PANEL_' + 'PIN=987654', '-----BEGIN ' + 'PRIVATE KEY-----'
GH = r'''#!/bin/bash
# releases are folders in $HUB; every call is written down
printf '%s\n' "$*" >> "$HUB/calls"
[ "$1" = release ] || { [ "$1" = secret ] && cat > "$HUB/secret"; [ "$1" = api ] && { [ -e "$HUB/private" ] && echo true || echo false; }; exit 0; }
what=$2; tag=$3; shift 3
files=(); dir=.; pattern='*'
while [ $# -gt 0 ]; do case "$1" in
  -R|--title|--target) shift 2 ;; --notes-file) cp "$2" "$HUB/notes"; shift 2 ;; --notes) shift 2 ;; -p) pattern=$2; shift 2 ;; -D) dir=$2; shift 2 ;;
  --prerelease) pre=1; shift ;; --clobber) shift ;; *) files+=("$1"); shift ;; esac; done
case "$what" in
  view) [ -d "$HUB/$tag" ] ;;
  create) mkdir "$HUB/$tag" && { [ -z "$pre" ] || touch "$HUB/$tag/.prerelease"; } && { [ ${#files[@]} = 0 ] || cp "${files[@]}" "$HUB/$tag/"; } ;;
  upload) [ -d "$HUB/$tag" ] && cp "${files[@]}" "$HUB/$tag/" ;;
  download) ls "$HUB/$tag"/$pattern >/dev/null 2>&1 && cp "$HUB/$tag"/$pattern "$dir/" ;;
esac
'''
CURL = r'''#!/bin/bash
while [ $# -gt 0 ]; do case "$1" in -o) out=$2; shift 2 ;; --retry) shift 2 ;; -*) shift ;; *) url=$1; shift ;; esac; done
cp "$HUB/${url#*/releases/download/}" "$out"
'''


@pytest.fixture
def world(tmp_path):
    """A small copy of the ground station, the repository folder with its GitHub side, keys and tools."""
    gcs, home, tools, hub = (tmp_path / n for n in ('gcs', 'home', 'bin', 'hub'))
    for folder in (home, tools, hub, tmp_path / 'keys'):
        folder.mkdir()
    for part in ('tools', 'backend', 'as2_link'):
        shutil.copytree(ROOT / part, gcs / part, ignore=shutil.ignore_patterns('__pycache__'))
    for part in ('VERSION', 'CHANGELOG.md', '.gitignore'):
        shutil.copy(ROOT / part, gcs / part)
    (gcs / 'tools/run_tests.sh').write_text('echo tests ran\n')
    for name, key in (('stable', STABLE), ('test', TEST)):
        (tmp_path / 'keys' / f'aerixis_update_{name}.key').write_text(key + '\n')
    (gcs / 'backend/data/update_key.txt').write_text(''.join(f'{n} {ed25519.public_key(bytes.fromhex(k)).hex()}\n' for n, k in (('stable', STABLE), ('test', TEST))))
    for name, text in (('gh', GH), ('curl', CURL), ('sleep', '#!/bin/sh\n')):
        (tools / name).write_text(text); (tools / name).chmod(0o755)
    env = dict(os.environ, HOME=str(home), HUB=str(hub), AERIXIS_REPO=str(tmp_path / 'repo'), AERIXIS_KEYS=str(tmp_path / 'keys'), AERIXIS_BACKUPS=str(tmp_path / 'backups'),
               PATH=f'{tools}:{os.environ["PATH"]}', GIT_AUTHOR_NAME='t', GIT_AUTHOR_EMAIL='t@t', GIT_COMMITTER_NAME='t', GIT_COMMITTER_EMAIL='t@t', GIT_CONFIG_GLOBAL='/dev/null')
    env.pop('AERIXIS_TEST_KEY', None)

    def git(*words, cwd=tmp_path / 'repo'):
        return subprocess.run(['git', *words], cwd=cwd, env=env, check=True, capture_output=True, text=True).stdout.strip()
    git('init', '-q', '--bare', '-b', 'main', str(tmp_path / 'origin.git'), cwd=tmp_path)
    git('clone', '-q', str(tmp_path / 'origin.git'), 'repo', cwd=tmp_path)
    (tmp_path / 'repo/aerixis_gcs').mkdir(); (tmp_path / 'repo/aerixis_gcs/old_page.js').write_text('x'); (tmp_path / 'repo/README.md').write_text('hello')
    git('checkout', '-q', '-B', 'main'); git('add', '-A'); git('commit', '-q', '-m', 'first'); git('push', '-q', '-u', 'origin', 'main')

    def run(*words, script=None, ok=True, **more):
        done = subprocess.run(['bash', str(script or gcs / 'tools/publish.sh'), *words], env=dict(env, **more), capture_output=True, text=True, timeout=60)
        assert (done.returncode == 0) == ok, done.stdout + done.stderr
        return done.stdout + done.stderr

    class World:
        pass
    w = World(); w.gcs, w.hub, w.repo, w.run, w.git, w.path = gcs, hub, tmp_path / 'repo', run, git, tmp_path
    w.calls = lambda: (hub / 'calls').read_text().splitlines() if (hub / 'calls').exists() else []
    return w


def installers(folder, version):
    folder.mkdir(parents=True, exist_ok=True)
    for name in (f'AERIXIS-Mission-Control-Setup-{version}.exe', f'aerixis-gcs_{version}_all.deb'):
        (folder / name).write_bytes(os.urandom(2000))
    return folder


def listed(world, name, seed, test=False):
    data = (world.hub / 'updates' / name).read_bytes()
    return updater.read_feed(data, (world.hub / 'updates' / f'{name}.sig').read_bytes(), ed25519.public_key(bytes.fromhex(seed)), test)['releases']


def test_push_sends_the_program_and_nothing_private(world):
    (world.gcs / 'config').mkdir(); (world.gcs / 'config/fleet.json').write_text(TOKEN); (world.gcs / 'run.log').write_text('x')
    world.run('push', 'New: a test', '--dry-run')
    assert world.git('rev-list', '--count', 'origin/main') == '1' and not world.git('diff', '--cached', '--name-only'), 'a dry run changes nothing'
    world.run('push', 'New: a test\nFixed: another', '--yes')
    files = world.git('ls-tree', '-r', '--name-only', 'origin/main').splitlines()
    assert 'aerixis_gcs/tools/publish.sh' in files and 'README.md' in files and 'aerixis_gcs/old_page.js' not in files
    assert not [f for f in files if 'config/' in f or f.endswith('.log')]
    assert world.git('log', '-1', '--format=%B', 'origin/main') == 'New: a test\nFixed: another'


@pytest.mark.parametrize('name, text', [('backend/data/x.key', 'something secret'), ('tools/fleet_old.json', '{}'), ('backend/notes.txt', TOKEN), ('backend/notes.txt', PIN), ('backend/notes.txt', KEY)])
def test_push_stops_at_private_things(world, name, text):
    (world.gcs / '.gitignore').write_text('/config/\n__pycache__/\n')          # even when somebody breaks the ignore list
    (world.gcs / name).write_text(text)
    said = world.run('push', 'New: a test', '--yes', ok=False)
    assert 'private' in said and f'aerixis_gcs/{name}' in said and text not in said, 'names the file and does not repeat what is in it'
    assert world.git('rev-list', '--count', 'origin/main') == '1' and not world.git('diff', '--cached', '--name-only')


def test_push_also_stops_at_an_older_commit_that_was_never_sent(world):
    note = world.repo / 'notes.txt'
    note.write_text(PIN); world.git('add', '-A'); world.git('commit', '-q', '-m', 'oops')
    note.write_text('AS2_PANEL_' + 'PIN=change-me'); world.git('commit', '-q', '-a', '-m', 'the example value again')
    assert 'notes.txt' in world.run('push', 'New: a test', '--yes', ok=False), 'the PIN is gone from the file, but not from the history'
    world.git('reset', '-q', '--hard', 'origin/main')
    note.write_text('AS2_PANEL_' + 'PIN=change-me'); world.git('add', '-A'); world.git('commit', '-q', '-m', 'an example')
    world.run('push', 'New: a test', '--yes')
    assert world.git('rev-list', '--count', 'origin/main') == '3'


def test_the_repository_holds_exactly_the_program(world):
    old = world.repo / 'aerixis_gcs'
    for name in ('config/simulation.json', 'server.py.before_x', 'frontend/gui3/dist/index.html', 'config/mine.json'):
        (old / name).parent.mkdir(parents=True, exist_ok=True); (old / name).write_text('{}')
    (world.repo / '.gitignore').write_text('*.zip\nlog/\n')
    world.git('add', '-A'); world.git('rm', '-q', '--cached', 'aerixis_gcs/config/mine.json'); world.git('commit', '-q', '-m', 'old times'); world.git('push', '-q')
    (old / 'my notes.txt').write_text('mine'); (old / 'old_page.js').write_text('changed by hand')
    (world.gcs / 'simulation').mkdir(); (world.gcs / 'simulation/arena.zip').write_bytes(b'zip'); (world.gcs / 'backend/log').mkdir(); (world.gcs / 'backend/log/view.py').write_text('x\n')

    def folder():
        return {str(f.relative_to(world.repo)): f.read_bytes() for f in world.repo.rglob('*') if f.is_file() and '.git/' not in str(f)}
    before, state = folder(), world.git('status', '--short', '--ignored')
    said = world.run('push', 'New: a test', '--dry-run')
    assert 'would run: git commit' in said and folder() == before and world.git('status', '--short', '--ignored') == state, 'a trial leaves the folder alone'
    world.run('push', 'New: a test', '--yes')
    files = {f for f in world.git('ls-tree', '-r', '--name-only', 'origin/main').splitlines() if f.startswith('aerixis_gcs/')}
    here = {f'aerixis_gcs/{f.relative_to(world.gcs)}' for f in world.gcs.rglob('*') if f.is_file() and '__pycache__' not in str(f) and '.before_' not in f.name}
    assert files == here and {'aerixis_gcs/simulation/arena.zip', 'aerixis_gcs/backend/log/view.py'} <= files
    assert not (old / 'frontend/gui3').exists() and not (old / 'server.py.before_x').exists()
    assert (old / 'config/mine.json').read_text() == '{}' and (old / 'my notes.txt').read_text() == 'mine', 'what git cannot bring back stays on the disk'
    assert (old / 'old_page.js').read_text() == 'changed by hand'


def test_this_program_passes_its_own_check(world):
    subprocess.run(['rsync', '-a', '--filter=:- .gitignore', '--exclude', '.git/', f'{ROOT}/', f'{world.gcs}/'], check=True)
    assert 'would run: git commit' in world.run('push', 'New: a test', '--dry-run')


def test_setup_then_test_versions_then_a_stable_one(world):
    world.run('setup', '--yes')
    assert (world.repo / '.github/workflows/aerixis-gcs.yml').is_file() and (world.hub / 'updates/.prerelease').exists()
    assert (world.hub / 'secret').read_text().strip() == TEST, 'only the test key goes to GitHub'
    world.run('push', 'New: smoke test', '--yes')

    # What the build server does, in its own checkout with the test key as a secret.
    script = world.repo / 'aerixis_gcs/tools/publish.sh'
    assert 'No secret' in world.run('ci', str(world.path), '1.5.0-beta.1', '--yes', script=script)
    world.run('ci', str(installers(world.path / 'a', '1.5.0-beta.1')), '1.5.0-beta.1', '--yes', script=script, AERIXIS_TEST_KEY=TEST)
    world.git('tag', 'v1.5.0-beta.1'); world.git('push', '-q', '--tags')
    (world.gcs / 'backend/note.py').write_text('# x\n')
    world.run('push', 'Fixed: the map jumped. It stays now.\nchore: tidy up', '--yes')
    out = world.run('ci', str(installers(world.path / 'b', '1.5.0-beta.2')), '1.5.0-beta.2', '--yes', script=script, AERIXIS_TEST_KEY=TEST)
    tests = listed(world, 'feed-test.json', TEST, test=True)
    assert [r['version'] for r in tests] == ['1.5.0-beta.2', '1.5.0-beta.1'] and all(r['channel'] == 'beta' for r in tests) and 'Signed with the test key' in out
    first = tests[0]['features'][0]
    assert (first['kind'], first['title'], first['text']) == ('fixed', 'the map jumped', 'It stays now.'), 'the commit message is what people read'
    assert 'tidy' not in str(tests[0]['features']) and 'smoke' not in str(tests[0]['features'])
    assert (world.hub / 'v1.5.0-beta.2/.prerelease').exists() and set(tests[0]['files']) == {'windows', 'linux'}

    (world.gcs / 'VERSION').write_text('1.5.0\n'); installers(world.path / 'backups/releases/v1.5.0', '1.5.0')
    before = len(world.calls())
    assert 'would run: gh release create v1.5.0' in world.run('stable', '--dry-run')
    assert not [c for c in world.calls()[before:] if c.split()[1] in ('create', 'upload')] and not (world.hub / 'v1.5.0').exists()
    world.run('stable', '--yes')
    stable = listed(world, 'feed.json', STABLE)
    assert [(r['version'], r['channel']) for r in stable] == [('1.5.0', 'stable')] and not (world.hub / 'v1.5.0/.prerelease').exists()
    assert stable[0]['files']['windows']['url'].endswith('/releases/download/v1.5.0/AERIXIS-Mission-Control-Setup-1.5.0.exe')
    order = [c for c in world.calls() if ' create v1.5.0 ' in f' {c} ' or 'upload updates' in c]
    assert order[-1].startswith('release upload updates') and 'create v1.5.0 ' in order[-2], 'the files first, then the list'
    assert 'published already' in world.run('stable', '--yes', ok=False)


def test_a_private_repository_is_said_and_no_stable_version_goes_there(world):
    """2026-12-24: the repository was made private; installed copies could never have read the list."""
    (world.hub / 'private').touch()
    assert 'is private' in world.run('push', 'New: a test', '--yes') and world.git('rev-list', '--count', 'origin/main') == '2', 'the source still goes there'
    (world.gcs / 'VERSION').write_text('1.5.0\n'); installers(world.path / 'backups/releases/v1.5.0', '1.5.0')
    assert 'nothing was published' in world.run('stable', '--yes', ok=False) and not (world.hub / 'v1.5.0').exists() and not (world.hub / 'updates').exists()
    assert 'is private' in world.run('status')


def test_test_numbers_go_on_after_a_stable_version():
    sys.path.insert(0, str(ROOT / 'tools'))
    import make_feed
    assert make_feed.next_test('1.5.0', 7, []) == '1.5.0-beta.7' and make_feed.next_test('1.5.0', 8, ['v1.5.0', 'v1.5.1']) == '1.5.2-beta.8'
    assert updater.newer('1.5.1-beta.8', '1.5.0') and updater.newer('1.5.1', '1.5.1-beta.99')


def test_the_workflow_never_holds_the_stable_key_and_pins_what_it_runs():
    text = (ROOT / 'tools/github/aerixis-gcs.yml').read_text()
    uses = [line.split('uses:')[1].split('#')[0].strip() for line in text.splitlines() if 'uses:' in line]
    assert uses and all(len(u.split('@')[1]) == 40 for u in uses), 'a moved tag could bring in foreign code'
    assert text.count('secrets.') == 1 and 'secrets.AERIXIS_TEST_KEY' in text and 'pull_request' not in text and 'needs: [build, ubuntu, windows]' in text
    assert json.dumps(uses)
