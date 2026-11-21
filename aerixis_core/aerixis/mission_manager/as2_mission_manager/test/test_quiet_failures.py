"""2026-11-02: a reactive search's "person?" check fails ~50 times a second by design; that was a
GCS warning (x17883) and 44 MB of journal in 6 minutes. Only real failures are reported."""
import json
import unittest

from as2_mission_manager.events import PREFIX, EventState, expected_failures


def node(uid, name, kind, category, children=()):
    return dict(node_uid=uid, node_name=name, node_type=kind, node_category=category, node_path=f'{name}::{uid}',
                children_uids=list(children), status='IDLE')


NODES = [node(1, 'SearchAndGeotag', 'ReactiveFallback', 'Control', (2, 6)),
         node(2, 'PersonIncident', 'Sequence', 'Control', (3, 4)),
         node(3, 'HumanDetected', 'HumanDetected', 'Condition'),
         node(4, 'ForceFailure', 'ForceFailure', 'Decorator', (5,)),
         node(5, 'GeotagResponse', 'Sequence', 'Control'),
         node(6, 'CheckpointedCoverage', 'Sequence', 'Control', (7,)),
         node(7, 'SurveyWaypoint', 'SurveyWaypoint', 'Action')]


class QuietFailureTests(unittest.TestCase):
    def test_which_failures_are_normal(self):
        quiet = expected_failures({n['node_uid']: n for n in NODES})
        self.assertEqual(quiet, {2, 3, 5})          # person check, its condition, the converted response
        self.assertNotIn(6, quiet)                  # the last branch failing fails the search
        self.assertNotIn(7, quiet)

    def test_quiet_transitions(self):
        state = EventState('m')
        base = dict(schema_version=1, mission_id='m', run_id='r')
        self.assertTrue(state.accept(PREFIX + json.dumps(dict(base, event='started', sequence=1, nodes=NODES))))
        person = dict(base, event='node_status', node_uid=2, node_name='PersonIncident', node_path='PersonIncident::2',
                      previous_status='RUNNING', status='FAILURE', sequence=2)
        leg = dict(base, event='node_status', node_uid=7, node_name='SurveyWaypoint', node_path='SurveyWaypoint::7',
                   previous_status='RUNNING', status='FAILURE', sequence=3)
        self.assertTrue(state.quiet(person))
        self.assertFalse(state.quiet(leg))
        self.assertFalse(state.quiet(dict(person, status='SUCCESS')))   # a person handled is news


if __name__ == '__main__':
    unittest.main()
