"""Behaviour trees built in the BT Studio and saved on this GCS laptop (config/trees/<id>.json), 2026-12-03.

Unlike a custom mission (a feature spec the planner composes every time, see mission_store.py), a studio
tree is the operator's own behaviour tree. It may be saved while unfinished (a draft); every save stores
the safety-shell verdict (tree_shell.py, the same rule the drone runs in C++ on upload), and only a tree
with an intact shell can ever be flown: the drone checks it again and refuses it otherwise.
"""
import json
import os
from pathlib import Path
import re
import threading
import time
import uuid

import tree_shell

ID = re.compile(r't_[0-9a-f]{12}')
MAX_TREES = 200
MAX_XML_BYTES = 1_000_000


class TreeStore:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.lock = threading.Lock()

    def _read(self, path):
        try:
            value = json.loads(path.read_text())
            return value if isinstance(value, dict) and ID.fullmatch(str(value.get('id', ''))) else None
        except (OSError, ValueError):
            return None

    def trees(self):
        rows = [self._read(p) for p in sorted(self.directory.glob('t_*.json'))] if self.directory.is_dir() else []
        return sorted((r for r in rows if r), key=lambda r: -float(r.get('updated') or 0))

    def catalog(self):
        return dict(trees=self.trees())

    def save(self, request):
        name = str(request.get('name') or '').strip()
        if not 1 <= len(name) <= 60:
            raise ValueError('Give the tree a name (1-60 characters)')
        xml = request.get('xml')
        if not isinstance(xml, str) or not 0 < len(xml.encode()) <= MAX_XML_BYTES:
            raise ValueError('The tree is empty or larger than 1 MB')
        tree_shell.parse_xml(xml)                      # must at least be a readable tree
        verdict = tree_shell.check_xml(xml)
        notes = str(request.get('notes') or '')[:500]
        key = str(request.get('id') or '')
        with self.lock:
            existing = {r['id']: r for r in self.trees()}
            if key:
                if not ID.fullmatch(key) or key not in existing:
                    raise ValueError('Tree not found; save it as a new tree')
            else:
                if len(existing) >= MAX_TREES:
                    raise ValueError('Too many saved trees; delete some first')
                key = 't_' + uuid.uuid4().hex[:12]
            if any(r['name'].lower() == name.lower() and r['id'] != key for r in existing.values()):
                raise ValueError('Another saved tree already has this name')
            record = dict(id=key, name=name, notes=notes, xml=xml, based_on=str(request.get('based_on') or '')[:60],
                          safe=bool(verdict['ok']), problems=len(verdict['errors']),
                          recovery=(verdict.get('shell') or {}).get('recovery') or '',
                          created=existing.get(key, {}).get('created', time.time()), updated=time.time())
            self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
            path = self.directory / (key + '.json')
            temp = path.with_suffix('.tmp')
            temp.write_text(json.dumps(record, indent=1))
            os.replace(temp, path)
        return record

    def delete(self, request):
        key = str(request.get('id') or '')
        if not ID.fullmatch(key):
            raise ValueError('Unknown tree')
        with self.lock:
            path = self.directory / (key + '.json')
            if not path.is_file():
                raise ValueError('Tree not found')
            path.unlink()
        return dict(ok=True, id=key)
