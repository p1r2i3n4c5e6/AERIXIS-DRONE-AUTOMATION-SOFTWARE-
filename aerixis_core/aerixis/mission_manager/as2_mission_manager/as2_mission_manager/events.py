"""Shared structured executor event consumer; no ROS dependency."""
import json

PREFIX = 'AS2_BT_EVENT '
OUTCOMES = {'SUCCESS': 0, 'FAILURE': 1, 'CANCELLED': 2, 'ERROR': 3}


FALLBACKS = ('Fallback', 'ReactiveFallback')
CONVERTERS = ('ForceSuccess', 'ForceFailure', 'Inverter')


def expected_failures(nodes):
    """uids whose FAILURE does not fail the tree by itself: condition checks, any branch of a
    fallback except its last one (the next branch takes over) and the child of a node that converts
    the result (ForceSuccess / ForceFailure / Inverter)."""
    out = {uid for uid, n in nodes.items() if n.get('node_category') == 'Condition'}
    for n in nodes.values():
        children = [c for c in n.get('children_uids') or [] if c in nodes]
        if n.get('node_type') in FALLBACKS:
            out.update(children[:-1])
        elif n.get('node_type') in CONVERTERS:
            out.update(children)
    return out


class EventState:
    """Only explicit, identified executor events establish mission outcomes."""

    def __init__(self, mission_id):
        self.mission_id = mission_id
        self.run_id = None
        self.sequence = 0
        self.nodes = {}
        self.outcome = None
        self.detail = ''
        # Nodes whose FAILURE is a normal outcome (2026-11-02): a reactive search ticks its "person?"
        # check ~50 times a second, each one IDLE -> RUNNING -> FAILURE; that was logged as a warning
        # (x17883 in one flight) and wrote 44 MB of journal in 6 minutes.
        self.expected_failures = set()

    def accept(self, line):
        # The executable is launched directly: prefixed launch/ROS log text is not an event.
        if not line.startswith(PREFIX) or self.outcome is not None:
            return False
        try:
            event = json.loads(line[len(PREFIX):])
            if not isinstance(event, dict):
                return False
            sequence = event['sequence']
            run_id = event['run_id']
            if (event.get('schema_version') != 1 or
                    event.get('mission_id') != self.mission_id or
                    not isinstance(run_id, str) or not run_id or
                    type(sequence) is not int or sequence <= self.sequence or
                    self.run_id not in (None, run_id)):
                return False
            kind = event['event']
            if kind == 'started':
                if self.run_id is not None:
                    return False
                nodes = {}
                for node in event['nodes']:
                    uid = node['node_uid']
                    if type(uid) is not int or uid in nodes:
                        return False
                    if not all(isinstance(node[k], str) for k in
                               ('node_type', 'node_name', 'node_path')):
                        return False
                    nodes[uid] = dict(node, status='IDLE', display_status='pending')
                self.nodes = nodes
                self.expected_failures = expected_failures(nodes)
            elif kind == 'node_status':
                uid = event['node_uid']
                status = event['status']
                if (uid not in self.nodes or status not in
                        ('IDLE', 'RUNNING', 'SUCCESS', 'FAILURE', 'SKIPPED') or
                        event['node_path'] != self.nodes[uid]['node_path']):
                    return False
                self.nodes[uid]['status'] = status
                # Preserve the last result when the library resets a finished child to IDLE.
                if status != 'IDLE':
                    self.nodes[uid]['display_status'] = {
                        'RUNNING': 'running', 'SUCCESS': 'success',
                        'FAILURE': 'failed', 'SKIPPED': 'skipped'}[status]
            elif kind == 'finished':
                outcome = event['outcome']
                if outcome not in OUTCOMES or event['exit_code'] != OUTCOMES[outcome]:
                    return False
                self.outcome = outcome
                self.detail = str(event.get('detail', ''))
                for node in self.nodes.values():
                    if node['display_status'] == 'running':
                        node['display_status'] = 'cancelled' if outcome == 'CANCELLED' else 'unknown'
            else:
                return False
            self.run_id = run_id
            self.sequence = sequence
            return True
        except (ValueError, KeyError, TypeError):
            return False

    def quiet(self, event):
        """True for a transition that carries no news: a normal failure (or its reset)."""
        return (event.get('event') == 'node_status' and event.get('node_uid') in self.expected_failures
                and event.get('status') != 'SUCCESS')

    def finish_process(self, returncode):
        if self.outcome is None or OUTCOMES[self.outcome] != returncode:
            self.outcome = 'ERROR'
            self.detail = f'Missing or inconsistent executor result (process exit {returncode})'
        for node in self.nodes.values():
            if node['display_status'] == 'running':
                node['display_status'] = 'unknown'

    def steps(self):
        return [dict(id=f"node_{uid}", type=n['node_type'], name=n['node_name'],
                     status=n['display_status'], node_uid=uid, node_path=n['node_path'],
                     bt_status=n['status']) for uid, n in self.nodes.items()]

