#!/usr/bin/env python3
"""The signed list of versions that every installed AERIXIS reads (2026-12-24). Used by tools/publish.sh and by GitHub.

  make_feed.py keys                       make the signing keys once (~/AERIXIS_backups/keys) and put their public halves into the GCS
  make_feed.py notes 1.5.0                show what users will read about a version (from CHANGELOG.md)
  make_feed.py add --channel stable --version 1.5.0 --files dist --url https://.../download/v1.5.0 --feed feed.json [--old feed.json] [--commits file]
  make_feed.py check feed.json            check a finished list like an installed GCS would
  make_feed.py next 1.5.0 --build 12 --released v1.4.5 v1.5.0      the number of a test build: 1.5.1-beta.12

Two keys: "stable" stays on the maker's computer; "test" may also be a GitHub secret (AERIXIS_TEST_KEY). Lose the stable key and
installed copies can never be updated again, so keep a second copy of it somewhere safe. Never commit either.
"""
import argparse
import base64
import datetime
import hashlib
import json
import os
import re
import secrets
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'backend'), str(ROOT / 'as2_link')]
import ed25519          # noqa: E402
import updater          # noqa: E402

KEYS = Path(os.environ.get('AERIXIS_KEYS') or Path.home() / 'AERIXIS_backups' / 'keys')
KINDS = {'new': 'new', 'feat': 'new', 'feature': 'new', 'fixed': 'fixed', 'fix': 'fixed', 'better': 'better', 'improved': 'better', 'security': 'security'}
QUIET = ('chore', 'ci', 'docs', 'test', 'tests', 'merge', 'wip', 'style', 'refactor')


def key_file(name):
    return KEYS / f'aerixis_update_{name}.key'


def seed(channel):
    """The secret half: an environment variable on the build server, a file on the maker's computer."""
    name = 'stable' if channel == 'stable' else 'test'
    text = os.environ.get('AERIXIS_TEST_KEY', '') if name == 'test' else ''
    if not text:
        path = key_file(name)
        if not path.is_file():
            sys.exit(f'No {name} signing key ({path}). Make the keys once: tools/make_feed.py keys')
        text = path.read_text()
    try:
        raw = bytes.fromhex(text.strip())
    except ValueError:
        raw = b''
    if len(raw) != 32:
        sys.exit(f'The {name} signing key is damaged')
    return raw


def make_keys():
    KEYS.mkdir(parents=True, exist_ok=True)
    os.chmod(KEYS, 0o700)
    lines = ['# Public halves of the AERIXIS update keys (tools/make_feed.py keys). Not secret.']
    for name in ('stable', 'test'):
        path = key_file(name)
        if path.exists():
            print(f'{name}: kept (already there)')
        else:
            with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'w') as out:
                out.write(secrets.token_hex(32) + '\n')
            print(f'{name}: made')
        lines.append(f'{name} {ed25519.public_key(bytes.fromhex(path.read_text().strip())).hex()}')
    updater.KEY_FILE.write_text('\n'.join(lines) + '\n')
    print(f'Public halves written to {updater.KEY_FILE.relative_to(ROOT)}')


def feature(line):
    """'- New: Networks page. Finds every MK15.' -> kind, title, text; None for work nobody using the program sees."""
    head, colon, rest = line.partition(':')
    word = re.sub(r'\(.*\)', '', head).strip(' -*!').lower()
    if colon and word in QUIET or line.lower().startswith('merge '):
        return None
    kind, text = (KINDS[word], rest) if colon and word in KINDS else ('better', line.lstrip('-* '))
    title, _, more = text.strip().partition('. ')
    return dict(kind=kind, title=title.strip().rstrip('.')[:140], text=more.strip()[:600])


def notes(version, commits=()):
    """What CHANGELOG.md says about a version. A test version without its own part uses "Next" and the commit messages."""
    text = (ROOT / 'CHANGELOG.md').read_text(encoding='utf-8')
    parts = {}
    for block in re.split(r'^## ', text, flags=re.M)[1:]:
        first, _, body = block.partition('\n')
        parts[first.split()[0].strip('v')] = (first, body)
    found = parts.get(version)
    if found is None and '-beta' in version:
        found = parts.get(version.split('-')[0]) or parts.get('Next') or ('Test version', '')
    if found is None:
        sys.exit(f'CHANGELOG.md says nothing about {version}. Add a part "## {version} (date) Title" first.')
    first, body = found
    date = re.search(r'\((\d{4}-\d\d-\d\d)\)', first)
    title = re.sub(r'^\S+\s*(\([^)]*\))?\s*', '', first).strip()
    out = dict(title=title or f'Version {version}', date=date.group(1) if date else datetime.date.today().isoformat(), summary='', tested='', important=False, features=[])
    for line in (part.strip() for part in body.splitlines()):
        if line.startswith(('- ', '* ')):
            item = feature(line)
            if item:
                out['features'].append(item)
        elif line.lower().startswith('tested:'):
            out['tested'] = line[7:].strip()
        elif line.lower().startswith('important:'):
            out['important'] = 'yes' in line.lower()
        elif line and not line.startswith('#'):
            out['summary'] = (out['summary'] + ' ' + line).strip()
    seen = {f['title'].lower() for f in out['features']} | {out['title'].lower()}      # the first line of a commit is often the title
    out['features'] = [f for f in (feature(c) for c in commits) if f and f['title'].lower() not in seen][:20] + out['features']
    return out


def installers(folder, version, url):
    """The installers of this version with size and checksum. One file per system."""
    out = {}
    for system, pattern in (('windows', '*Setup-*.exe'), ('linux', '*.deb')):
        files = [p for p in Path(folder).glob(pattern) if version in p.name or version.replace('-', '~') in p.name or version.replace('-', '.') in p.name]
        if len(files) > 1:
            sys.exit(f'More than one {system} installer for {version} in {folder}')
        if files:
            data = files[0].read_bytes()
            out[system] = dict(name=files[0].name, sha256=hashlib.sha256(data).hexdigest(), size=len(data), url=f'{url.rstrip("/")}/{files[0].name}')
    if not out:
        sys.exit(f'No installer of version {version} in {folder}')
    return out


def add(args):
    updater.version_key(args.version)
    if (args.channel == 'stable') == ('-beta' in args.version):
        sys.exit('A stable version is called like 1.5.0, a test version like 1.5.0-beta.3')
    secret = seed(args.channel)
    public = ed25519.public_key(secret)
    releases, made = [], int(time.time())
    if args.old and Path(args.old).is_file():
        data = Path(args.old).read_bytes()
        updater.read_feed(data, Path(args.old + '.sig').read_bytes(), public)          # never build on a list somebody changed
        old = json.loads(data)
        releases, made = old['releases'], max(made, old['made'] + 1)
    commits = Path(args.commits).read_text(encoding='utf-8').splitlines() if args.commits else ()
    new = dict(version=args.version, channel=args.channel, **notes(args.version, commits), files=installers(args.files, args.version, args.url))
    releases = [new] + [r for r in releases if r['version'] != args.version]
    data = json.dumps(dict(format=1, product='aerixis-gcs', made=made, releases=releases[:25]), indent=1, ensure_ascii=False).encode()
    signature = base64.b64encode(ed25519.sign(secret, data))
    updater.read_feed(data, signature, public)
    Path(args.feed).write_bytes(data)
    Path(args.feed + '.sig').write_bytes(signature + b'\n')
    print(f'{args.feed}: {args.version} ({args.channel}), {", ".join(new["files"])}, {len(new["features"])} features, {len(releases[:25])} versions')


def next_test(version, build, released):
    """The number of a test build: the version being worked on, or the one after it once that is out as a stable version."""
    major, minor, patch = updater.version_key(version)[:3]
    out = {str(r).strip().lstrip('v') for r in released}
    while f'{major}.{minor}.{patch}' in out:
        patch += 1
    return f'{major}.{minor}.{patch}-beta.{int(build)}'


def text(version, commits=()):
    """The same notes as plain text, for the release page on GitHub."""
    n = notes(version, commits)
    names = dict(new='New', better='Better', fixed='Fixed', security='Security')
    lines = [n['summary'], ''] if n['summary'] else []
    for kind in updater.KINDS:
        of = [f for f in n['features'] if f['kind'] == kind]
        lines += [f'### {names[kind]}', *(f"- **{f['title']}**{'. ' + f['text'] if f['text'] else ''}" for f in of), ''] if of else []
    lines += [f"Tested: {n['tested']}" if n['tested'] else '', '', 'Installed copies offer this version by themselves on their Updates page.']
    return n['title'], '\n'.join(lines).strip() + '\n'


def check(path):
    keys = updater.Updater._read_named(updater.KEY_FILE)
    for name in ('stable', 'test'):
        try:
            feed = updater.read_feed(Path(path).read_bytes(), Path(path + '.sig').read_bytes(), updater.Updater._key(keys.get(name)), name == 'test')
        except ValueError as exc:
            reason = exc
            continue
        for r in feed['releases']:
            print(f"{r['version']:16} {r['channel']:7} {r['date']:11} {', '.join(r['files']) or 'no installer':16} {r['title']}")
        print(f'Signed with the {name} key.')
        return 0
    print(reason)
    return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='what', required=True)
    sub.add_parser('keys')
    p = sub.add_parser('notes')
    p.add_argument('version')
    p.add_argument('--commits')
    p.add_argument('--text', action='store_true', help='first line the title, then the text for the release page')
    p = sub.add_parser('next')
    p.add_argument('version')
    p.add_argument('--build', required=True)
    p.add_argument('--released', nargs='*', default=[])
    sub.add_parser('check').add_argument('feed')
    p = sub.add_parser('add')
    for name in ('channel', 'version', 'files', 'url', 'feed'):
        p.add_argument('--' + name, required=True, **(dict(choices=('stable', 'beta')) if name == 'channel' else {}))
    p.add_argument('--old')
    p.add_argument('--commits')
    args = parser.parse_args()
    if args.what == 'keys':
        make_keys()
    elif args.what == 'notes':
        commits = Path(args.commits).read_text(encoding='utf-8').splitlines() if args.commits else ()
        print('\n'.join(text(args.version, commits)) if args.text else json.dumps(notes(args.version, commits), indent=1, ensure_ascii=False))
    elif args.what == 'next':
        print(next_test(args.version, args.build, args.released))
    elif args.what == 'check':
        return check(args.feed)
    else:
        add(args)
    return 0


if __name__ == '__main__':
    sys.exit(main())
