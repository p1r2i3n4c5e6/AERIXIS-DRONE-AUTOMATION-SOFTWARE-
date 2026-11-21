#!/usr/bin/env python3
"""Install the AERIXIS Copilot chat model (llama.cpp server + Qwen3-4B, ~2.5 GB). 2026-11-12.

Used by the Linux setup wizard and the Windows installer; Python standard library only.

  fetch_copilot.py --dest DIR [--platform linux|windows] [--from EXISTING_DIR]

DIR gets runtime/<kind>/... (llama-server) and models/*.gguf, the layout llm_planner.py expects
(AERIXIS_LLM_DIR). --from copies an existing installation instead of downloading. Progress lines
("PROGRESS 37 Downloading the model ...") let an installer show a progress bar. Files with a known
sha256 are checked; a mismatch deletes the file and fails.
"""
import argparse
import hashlib
import os
import shutil
import sys
import tarfile
import urllib.request
import zipfile
from pathlib import Path

RELEASE = 'b12024'
RUNTIME = {
    'linux': (f'https://github.com/ggml-org/llama.cpp/releases/download/{RELEASE}/llama-{RELEASE}-bin-ubuntu-vulkan-x64.tar.gz',
              '4148fac07cca21f43846edf047d8e87bf610a19d1b9e3a3bc2838188fd727b11'),
    'windows': (f'https://github.com/ggml-org/llama.cpp/releases/download/{RELEASE}/llama-{RELEASE}-bin-win-vulkan-x64.zip', None),
}
MODEL = ('https://huggingface.co/unsloth/Qwen3-4B-Instruct-2507-GGUF/resolve/main/Qwen3-4B-Instruct-2507-Q4_K_M.gguf',
         '3605803b982cb64aead44f6c1b2ae36e3acdb41d8e46c8a94c6533bc4c67e597')


def say(pct, text):
    print('PROGRESS %d %s' % (pct, text), flush=True)


def download(url, out, sha, lo, hi, what):
    """Download url to out (resumable cache), progress lo..hi %, sha256 checked when known."""
    if out.exists() and (sha is None or digest(out) == sha):
        say(hi, '%s: already downloaded' % what)
        return out
    tmp = out.with_suffix(out.suffix + '.part')
    req = urllib.request.Request(url, headers={'User-Agent': 'AERIXIS-installer'})
    with urllib.request.urlopen(req, timeout=60) as r, open(tmp, 'wb') as f:
        total = int(r.headers.get('Content-Length') or 0)
        done, last = 0, -1
        while True:
            chunk = r.read(1 << 20)
            if not chunk:
                break
            f.write(chunk)
            done += len(chunk)
            pct = lo + (hi - lo) * done // total if total else lo
            if pct != last:
                last = pct
                say(pct, '%s: %d of %s MB' % (what, done >> 20, (total >> 20) or '?'))
    if sha is not None and digest(tmp) != sha:
        tmp.unlink()
        raise SystemExit('%s: checksum does not match - not installed' % what)
    tmp.replace(out)
    return out


def digest(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 22), b''):
            h.update(block)
    return h.hexdigest()


def safe_extract(archive, dest):
    """Unpack the runtime; nothing may land outside dest (no '..', no absolute paths, no links out)."""
    dest = Path(dest).resolve()
    dest.mkdir(parents=True, exist_ok=True)
    inside = lambda path: (dest / path).resolve().is_relative_to(dest)
    if archive.name.endswith('.zip'):
        with zipfile.ZipFile(archive) as z:
            bad = [n for n in z.namelist() if not inside(n)]
            if bad:
                raise SystemExit('Unsafe path in the runtime archive: %s' % bad[0])
            z.extractall(dest)
        return
    with tarfile.open(archive) as t:
        for m in t.getmembers():
            target = Path(m.name).parent / m.linkname if m.issym() else Path(m.linkname) if m.islnk() else None
            if not inside(m.name) or (target is not None and not inside(target)) or m.isdev():
                raise SystemExit('Unsafe entry in the runtime archive: %s' % m.name)
        if hasattr(tarfile, 'data_filter'):
            t.extractall(dest, filter='data')
        else:
            t.extractall(dest)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--dest', required=True)
    p.add_argument('--platform', choices=('linux', 'windows'), default='windows' if os.name == 'nt' else 'linux')
    p.add_argument('--from', dest='source', default='')
    a = p.parse_args()
    dest = Path(a.dest)
    (dest / 'models').mkdir(parents=True, exist_ok=True)
    if a.source:
        src = Path(a.source)
        if not (src / 'runtime').is_dir() or not list(src.glob('models/*.gguf')):
            raise SystemExit('%s must contain runtime/ and models/*.gguf' % src)
        say(5, 'Copying the chat runtime')
        shutil.copytree(src / 'runtime', dest / 'runtime', dirs_exist_ok=True)
        for i, model in enumerate(src.glob('models/*.gguf')):
            say(20, 'Copying the model %s' % model.name)
            shutil.copy2(model, dest / 'models' / model.name)
        say(100, 'Copilot installed')
        return
    cache = dest / 'downloads'
    cache.mkdir(exist_ok=True)
    url, sha = RUNTIME[a.platform]
    runtime = download(url, cache / url.rsplit('/', 1)[1], sha, 0, 5, 'Chat runtime')
    say(5, 'Unpacking the chat runtime')
    shutil.rmtree(dest / 'runtime' / 'vulkan', ignore_errors=True)
    safe_extract(runtime, dest / 'runtime' / 'vulkan')
    model = download(MODEL[0], dest / 'models' / MODEL[0].rsplit('/', 1)[1], MODEL[1], 6, 99, 'Chat model')
    runtime.unlink(missing_ok=True)
    say(100, 'Copilot installed (%s)' % model.name)


if __name__ == '__main__':
    try:
        main()
    except (OSError, urllib.error.URLError) as exc:
        print('ERROR %s' % exc, flush=True)
        sys.exit(1)
