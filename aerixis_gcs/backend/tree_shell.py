"""AERIXIS safety shell check on the GCS (2026-12-03) — the same rule the drone runs in C++
(aerostack2 aerixis/mission_manager/as2_mission_safety, `mission_shell_check`) on every upload of a
tree that can fly. The behaviour-tree studio uses it to show problems while the operator edits; the
drone's own check stays the final word. The node sets come from the drone's checker
(`mission_shell_check --describe`, exported into frontend/shared/data/bt_catalog.json 'shell'), and
the same test trees (tests/fixtures/shell) must give the same verdicts and rules on both sides.

Shell (see the C++ header for the full text):
  RecoverThenFail[ task: ...SafetyGate(VehicleHealthy)[ Sequence: Offboard, Arm, ManagedTakeoff,
  BODY, [ReturnToLaunch], ManagedLand, Disarm ] , recovery: RTL+land | land | hold ]
Rules S0 (XML) .. S9: see RULES.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

CATALOG = Path(__file__).resolve().parents[1] / 'frontend' / 'shared' / 'data' / 'bt_catalog.json'
RULES_VERSION = 1
_GENERIC = {'Action', 'Condition', 'Decorator', 'Control', 'SubTree'}
_shell = None


def shell_sets(catalog=CATALOG):
    global _shell
    if _shell is None:
        data = json.loads(Path(catalog).read_text())['shell']
        if data.get('rules_version') != RULES_VERSION:
            raise ValueError('Node catalog safety rules v%s, this GCS knows v%s' % (data.get('rules_version'), RULES_VERSION))
        _shell = dict(data, ground_safe=set(data['ground_safe']), raw=set(data['raw']), start=list(data['start']),
                      wrappers=set(data['lifecycle_wrappers']))
    return _shell


class Node:
    __slots__ = ('type', 'attrs', 'children', 'path')

    def __init__(self, type_, attrs, path):
        self.type, self.attrs, self.children, self.path = type_, attrs, [], path

    def label(self):
        name = self.attrs.get('name')
        if name and name != self.type:
            return "%s '%s'" % (self.type, name)
        if self.type == 'SafetyGate' and 'flag' in self.attrs:
            return 'SafetyGate(%s)' % self.attrs['flag']
        return self.type


def parse_xml(xml):
    if not isinstance(xml, str) or not 0 < len(xml.encode()) <= 1_000_000:
        raise ValueError('XML must contain 1..1,000,000 bytes')
    try:
        root = ET.fromstring(xml)
    except ET.ParseError as exc:
        raise ValueError('Invalid XML: %s' % exc) from None
    if root.tag != 'root':
        raise ValueError('The XML root must be <root>')
    main = root.get('main_tree_to_execute')
    trees = root.findall('BehaviorTree')
    if not trees:
        raise ValueError('No <BehaviorTree> in the XML')
    tree = next((t for t in trees if main and t.get('ID') == main), trees[0])
    if main and tree.get('ID') != main:
        raise ValueError("Main tree '%s' is missing" % main)
    if len(tree) != 1:
        raise ValueError('The main tree must have exactly one root node')

    def convert(e, path, depth):
        if depth > 60:
            raise ValueError('Tree is nested too deeply')
        attrs = {k: v for k, v in e.attrib.items() if not (e.tag in _GENERIC and k == 'ID')}
        kind = e.tag
        if e.tag in _GENERIC:
            if not e.get('ID'):
                raise ValueError('<%s> without ID' % e.tag)
            kind = 'SubTree' if e.tag == 'SubTree' else e.get('ID')
            if e.tag == 'SubTree':
                attrs['ID'] = e.get('ID')
        n = Node(kind, attrs, path)
        n.children = [convert(c, '%s.%d' % (path, i), depth + 1) for i, c in enumerate(e)]
        return n
    return convert(tree[0], '0', 0)


def check_xml(xml, catalog=CATALOG):
    try:
        return check_tree(parse_xml(xml), catalog)
    except ValueError as exc:
        return dict(ok=False, rules_version=RULES_VERSION, requires_flight=True, node_count=0,
                    errors=[dict(rule='S0', path='', node='', where='', message=str(exc))])


def check_tree(root, catalog=CATALOG):
    s = shell_sets(catalog)
    safe = lambda t: t in s['ground_safe']
    entries = []

    def walk(n, up):
        entries.append((n, list(up)))
        up.append(n)
        for c in n.children:
            walk(c, up)
        up.pop()
    walk(root, [])
    errors = []
    out = dict(ok=False, rules_version=RULES_VERSION, requires_flight=False, node_count=len(entries), errors=errors)

    def where(anc):
        return ' > '.join(a.label() for a in anc[-4:])

    def add(rule, n, anc, message):
        errors.append(dict(rule=rule, path=n.path, node=n.type, where=where(anc), message=message))

    out['requires_flight'] = any(not safe(n.type) for n, _ in entries)
    if not out['requires_flight']:
        out['ok'] = True
        return out
    for n, anc in entries:
        if n.type == 'SubTree':
            add('S8', n, anc, 'SubTree is not allowed: build the mission in one tree.')
        elif n.type in s['raw']:
            add('S7', n, anc, '%s is raw Aerostack2 control: it skips AERIXIS route approval, separation and the '
                'corridor check. Use the AERIXIS blocks (SurveyWaypoint, FlyToTarget, ManagedTakeoff, ManagedLand ...).'
                % n.type)
    shells = [(n, anc) for n, anc in entries if n.type == 'RecoverThenFail']
    if not shells:
        add('S1', root, [], 'No safety shell: a mission that flies must keep the AERIXIS safety shell (health gate, '
            'take-off and landing, recovery). Edit only the mission body inside it.')
        return out
    for n, anc in shells[1:]:
        add('S1', n, anc, 'Only one safety shell is allowed in a mission.')
    shell, shell_anc = shells[0]
    if len(shell.children) != 2:
        add('S1', shell, shell_anc, 'The safety shell needs exactly two parts: the flight and the recovery.')
        return out
    rec = shell.children[1]

    def land_sequence(q):
        if q.type != 'Sequence':
            return ''
        kinds = [c.type for c in q.children]
        return {('ManagedLand',): 'LAND', ('ReturnToLaunch', 'ManagedLand'): 'RTL'}.get(tuple(kinds), '')
    recovery = ''
    if rec.type == 'RequestRecovery' and not rec.children:
        recovery = 'HOLD'
    elif rec.type == 'Fallback' and len(rec.children) == 2 and rec.children[1].type == 'RequestRecovery' \
            and land_sequence(rec.children[0]):
        recovery = land_sequence(rec.children[0])
    else:
        add('S2', rec, [shell], 'The recovery branch is fixed by AERIXIS: return home and land (or land) then hold. '
            'It cannot be changed.')
    task = shell.children[0]
    found = []

    def find_gate(n):
        if n.type not in ('Sequence', 'Fallback'):
            return
        for i, c in enumerate(n.children):
            if c.type == 'SafetyGate' and c.attrs.get('flag') == 'VehicleHealthy':
                found.append((c, n.type == 'Sequence' and i + 1 == len(n.children)))
            else:
                find_gate(c)
    find_gate(task)
    gate = found[0][0] if len(found) == 1 and found[0][1] else None
    if gate is None:
        add('S3', task, [shell], 'The flight must sit inside one SafetyGate(VehicleHealthy), the last step of the shell.')
        return out
    out['shell'] = dict(recovery=recovery, gate=gate.path, body=[])
    if len(gate.children) != 1 or gate.children[0].type != 'Sequence':
        add('S4', gate, [shell, task], 'The health gate must hold one Sequence: take-off, mission body, landing.')
        return out
    life = gate.children[0]
    steps = life.children

    def unwrap(n):
        while n.type in s['wrappers'] and len(n.children) == 1:
            n = n.children[0]
        return n
    lifecycle_ok = len(steps) >= 5
    start_paths, end_paths = set(), set()
    if lifecycle_ok:
        for i, want in enumerate(s['start']):
            u = unwrap(steps[i])
            lifecycle_ok &= u.type == want
            start_paths.add(u.path)
        lifecycle_ok &= steps[-1].type == 'Disarm' and unwrap(steps[-2]).type == 'ManagedLand'
        end_paths |= {steps[-1].path, unwrap(steps[-2]).path}
    body = []
    if not lifecycle_ok:
        add('S4', life, [shell, task, gate], 'The flight must start Offboard, Arm, ManagedTakeoff and end ManagedLand, '
            'Disarm (after an optional ReturnToLaunch).')
    else:
        body = [st.path for st in steps[3:-2]]
    under = lambda path, anc: bool(anc) and (path == anc or path.startswith(anc + '.'))
    subtree_moves = lambda n: not safe(n.type) or any(subtree_moves(c) for c in n.children)
    for n, anc in entries:
        in_gate, in_rec = under(n.path, gate.path), under(n.path, rec.path)
        if not in_gate and not in_rec and not safe(n.type) and n.type not in s['raw'] and n.type != 'SubTree':
            add('S5', n, anc, '%s moves or actuates the aircraft: it must be inside the flight (after take-off, '
                'before landing).' % n.type)
        if in_gate and lifecycle_ok:
            if n.type in s['start'] and n.path not in start_paths:
                add('S6', n, anc, '%s only at the start of the flight (the shell already takes off).' % n.type)
            if n.type in ('Disarm', 'ManagedLand') and n.path not in end_paths:
                add('S6', n, anc, '%s only at the end of the flight (the shell lands and disarms).' % n.type)
        if n.type in ('Parallel', 'ParallelAll') and sum(1 for c in n.children if subtree_moves(c)) > 1:
            add('S9', n, anc, 'Two flight actions may never run in parallel.')
    out['ok'] = not errors
    out['shell']['body'] = body
    return out
