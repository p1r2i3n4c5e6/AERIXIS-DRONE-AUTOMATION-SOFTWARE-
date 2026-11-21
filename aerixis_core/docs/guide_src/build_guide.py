#!/usr/bin/env python3
"""Build docs/AERIXIS_CORE_GUIDE.pdf from docs/guide_src/guide.html (2026-11-14).

The appendix (every AERIXIS code file with its length and the first line of its own
description) is generated from the code at build time, so re-running this script after code
changes keeps the PDF honest. Printing uses the installed Google Chrome (headless).

    python3 docs/guide_src/build_guide.py            # writes docs/AERIXIS_CORE_GUIDE.pdf
"""
import ast
import html
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]                      # ~/aerostack2
AERIXIS = REPO / 'aerixis'
OUT = REPO / 'docs' / 'AERIXIS_CORE_GUIDE.pdf'
SKIP_DIRS = {'test', 'tests', '__pycache__', 'build', 'install', 'log', '.git', 'models', 'calib',
             'venv', 'node_modules', 'vendor', 'weights_pt', 'model'}
CODE = ('.py', '.cpp', '.hpp', '.sh')


def describe(path):
    """First line of the file's own description: Python docstring, else the first comment."""
    text = path.read_text(errors='ignore')
    if path.suffix == '.py':
        try:
            doc = ast.get_docstring(ast.parse(text)) or ''
        except SyntaxError:
            doc = ''
        line = next((l.strip() for l in doc.splitlines() if l.strip() and not set(l.strip()) <= set('=-#')), '')
        if line:
            return line
    # Comment blocks (runs of comment lines) in the first 60 lines; a block that is a licence is
    # skipped as a whole, so no licence sentence is mistaken for a description.
    blocks, current = [], []
    for raw in text.splitlines()[:60]:
        s = raw.strip()
        is_comment = s.startswith(('#', '//', '/*', '*')) and not s.startswith(
            ('#!', '#include', '#pragma', '#ifndef', '#define', '#endif', '#if', '#else'))
        if is_comment:
            current.append(s.lstrip('/#*').strip())
        elif current:
            blocks.append(current); current = []
    if current:
        blocks.append(current)
    licence = re.compile(r'copyright|redistribution|licen[cs]e|all rights reserved|warrant', re.I)
    for block in blocks:
        if any(licence.search(line) for line in block):
            continue
        for line in block:
            if len(line) > 4 and not set(line) <= set('=-#*/ ') and not re.search(r'@file|@author|@brief\s*$', line):
                return re.sub(r'^@brief\s+', '', line)
    return ''


def appendix():
    out = []
    for feature in sorted(p for p in AERIXIS.iterdir() if p.is_dir() and not p.name.startswith('__')):
        packages = sorted(p for p in feature.iterdir() if p.is_dir() and not p.name.startswith('__'))
        # onboard_tools is a folder of scripts, not a set of packages
        groups = [(feature.name, feature)] if not any((p / 'package.xml').exists() for p in packages) else \
            [(f'{feature.name} / {p.name}', p) for p in packages]
        for title, root in groups:
            rows = []
            for dirpath, dirnames, filenames in os.walk(root):
                dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS and not d.startswith('.'))
                for name in sorted(filenames):
                    f = Path(dirpath) / name
                    if f.suffix not in CODE or name.startswith(('setup', 'test_')) or name == '__init__.py':
                        continue
                    lines = sum(1 for _ in f.open(errors='ignore'))
                    rows.append((str(f.relative_to(root)), lines, describe(f)))
            if not rows:
                continue
            total = sum(r[1] for r in rows)
            out.append(f'<h3>{html.escape(title)} <span class="small">({len(rows)} files, {total:,} lines)</span></h3>')
            out.append('<table><tr><th style="width:38%">File</th><th style="width:7%">Lines</th><th>What it does (its own words)</th></tr>')
            for rel, lines, doc in rows:
                text = html.escape(doc[:160]) if doc else '<span class="small">(no description in the file)</span>'
                out.append(f'<tr><td><code>{html.escape(rel)}</code></td><td>{lines}</td><td>{text}</td></tr>')
            out.append('</table>')
    return '\n'.join(out)


def chrome():
    for name in ('google-chrome', 'google-chrome-stable', 'chromium', 'chromium-browser'):
        if shutil.which(name):
            return shutil.which(name)
    sys.exit('Google Chrome or Chromium is needed to print the PDF')


def main():
    page = (HERE / 'guide.html').read_text().replace('<!--APPENDIX-->', appendix())
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / 'guide.html'
        src.write_text(page)
        subprocess.run([chrome(), '--headless=new', '--no-sandbox', '--disable-gpu', f'--user-data-dir={tmp}/profile',
                        '--no-pdf-header-footer', f'--print-to-pdf={OUT}', src.as_uri()],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=180)
    print(f'wrote {OUT} ({OUT.stat().st_size // 1024} KB)')


if __name__ == '__main__':
    main()
