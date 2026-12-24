"""GCS copy of the AERIXIS safety shell rule (2026-12-03): the same verdicts as the drone's C++ check on
the shared test trees (tests/fixtures/shell, written by aerostack2 tools/shell_fixtures.py)."""
import json
import subprocess
import unittest
from pathlib import Path

import tree_shell

FIXTURES = Path(__file__).resolve().parent / 'fixtures' / 'shell'
CPP = Path.home() / 'aerostack2/rescue_ws/install/as2_mission_safety/lib/as2_mission_safety/mission_shell_check'


class ShellRuleTests(unittest.TestCase):
    def test_every_shared_tree_gives_the_expected_verdict(self):
        expected = json.loads((FIXTURES / 'expected.json').read_text())
        self.assertGreaterEqual(len(expected), 50)
        for name, want in expected.items():
            got = tree_shell.check_xml((FIXTURES / name).read_text())
            rules = {e['rule'] for e in got['errors']}
            self.assertEqual(got['ok'], want['ok'], '%s: %s' % (name, got['errors'][:2]))
            self.assertTrue(set(want['rules']) <= rules, '%s: wanted %s, got %s' % (name, want['rules'], rules))

    def test_shell_parts_for_the_editor(self):
        got = tree_shell.check_xml((FIXTURES / 'good_mission7_delivery.xml').read_text())
        self.assertTrue(got['ok'])
        self.assertEqual(got['shell']['recovery'], 'RTL')
        self.assertTrue(got['shell']['body'])
        bench = tree_shell.check_xml('<root BTCPP_format="4"><BehaviorTree ID="B"><Sleep msec="5"/></BehaviorTree></root>')
        self.assertTrue(bench['ok'])
        self.assertFalse(bench['requires_flight'])

    @unittest.skipUnless(CPP.exists(), 'drone checker not built on this computer')
    def test_identical_to_the_drones_cpp_check(self):
        for path in sorted(FIXTURES.glob('*.xml')):
            text = path.read_text()
            cpp = json.loads(subprocess.run([str(CPP)], input=text, capture_output=True, text=True, timeout=10).stdout)
            py = tree_shell.check_xml(text)
            strip = lambda r: (r['ok'], r['requires_flight'], [(e['rule'], e['path'], e['node'], e['where'])
                                                                for e in r['errors'] if e['rule'] != 'S0'],
                               r.get('shell'))
            self.assertEqual(strip(py), strip(cpp), path.name)


if __name__ == '__main__':
    unittest.main()
