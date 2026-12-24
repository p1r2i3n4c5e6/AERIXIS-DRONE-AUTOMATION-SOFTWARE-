"""Lossy radio (2026-11-18): one missed status poll used to show the aircraft as ERROR and stop polling it for
15 s ("mission manager connects, disconnects"). Now it stays CONNECTED through MISSES_BEFORE_ERROR - 1 misses
and is polled again at the normal rate; ERROR (and the 15 s back-off) only after 3 misses in a row."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'as2_link'))
from fleet import Fleet  # noqa: E402


class QuietFleet(Fleet):
    """No background poller: the test drives _one() itself (the real poller raced it)."""
    def _poll(self):
        pass


class ScriptedRadio:
    def __init__(self, answers):
        self.answers = list(answers)

    def request(self, profile, path, body=None, timeout=9):
        answer = self.answers.pop(0)
        if answer is None:
            raise ValueError('Radio acknowledgement timed out; inspect onboard status before retrying')
        return dict(drone_id=profile['drone_id'], active=False)


class FleetMisses(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name) / 'fleet.json'
        self.profile = dict(drone_id='drone0', label='1', endpoint='mavlink://1', token='t' * 40,
                            transport='mavlink', system_id=1)
        self.path.write_text(json.dumps({'drone0': self.profile}))

    def tearDown(self):
        self.tmp.cleanup()

    def run_polls(self, answers):
        fleet = QuietFleet(self.path, radio=ScriptedRadio(answers))
        seen = []
        for _ in answers:
            with fleet.lock:
                fleet.states.setdefault('drone0', {})['attempt'] = -1e9   # bypass rate limit and back-off
            fleet._one(self.profile)
            seen.append(fleet.states['drone0']['connection'])
        return seen

    def test_two_misses_keep_connected(self):
        self.assertEqual(self.run_polls([True, None, None, True]),
                         ['CONNECTED', 'CONNECTED', 'CONNECTED', 'CONNECTED'])

    def test_three_misses_in_a_row_show_error(self):
        self.assertEqual(self.run_polls([True, None, None, None])[-1], 'ERROR')

    def test_never_connected_fails_at_once(self):
        self.assertEqual(self.run_polls([None]), ['ERROR'])

    def test_a_success_resets_the_count(self):
        self.assertEqual(self.run_polls([True, None, None, True, None, None])[-1], 'CONNECTED')


class DamagedList(unittest.TestCase):
    """A list cut by a power failure kept the ground station from starting (2026-12-24)."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.folder = Path(self.tmp.name)
        self.good = {'drone0': dict(drone_id='drone0', label='1', endpoint='mavlink://1', token='t' * 40, transport='mavlink', system_id=1)}

    def tearDown(self):
        self.tmp.cleanup()

    def test_it_starts_and_keeps_the_damaged_file(self):
        whole = json.dumps(self.good)
        for n, text in enumerate(('', whole[:30], '[]', 'null', '\x00' * 50)):
            path = self.folder / str(n) / 'fleet.json'
            path.parent.mkdir()
            path.write_text(text)
            fleet = QuietFleet(path)
            self.assertEqual((fleet.profiles, json.loads(path.read_text())), ({}, {}), text)
            self.assertIn('damaged', fleet.note)
            self.assertEqual(next(path.parent.glob('fleet_damaged_*.json')).read_text(), text)
            self.assertEqual(QuietFleet(path).note, '')
        path = self.folder / 'fleet.json'
        path.write_text(json.dumps(dict(self.good, drone1='?')))
        fleet = QuietFleet(path)
        self.assertEqual(fleet.profiles, self.good)      # what can be read stays
        self.assertIn('1 aircraft', fleet.note)
        self.assertEqual(json.loads(path.read_text()), self.good)

    def test_the_real_drones_never_get_into_the_simulation_list(self):
        real, sim = self.folder / 'fleet.json', self.folder / 'fleet_sim.json'
        real.write_text(json.dumps(self.good))
        sim.write_text('{"drone')
        fleet = QuietFleet(real, radio=object())
        self.assertIn('note', fleet.use(sim))
        self.assertEqual((fleet.path, fleet.profiles), (sim, {}))
        fleet.configure(dict(drone_id='drone5', transport='mavlink', system_id=5, token='s' * 40))
        self.assertEqual(list(json.loads(sim.read_text())), ['drone5'])
        self.assertEqual(fleet.use(real), dict(ok=True, changed=True, list='fleet.json'))
        self.assertEqual((fleet.profiles, json.loads(real.read_text())), (self.good, self.good))


class RecordingRadio:
    def __init__(self):
        self.paths = []

    def request(self, profile, path, body=None, timeout=9):
        self.paths.append(path)
        return dict(drone_id=profile['drone_id'], active=False, ok=True)


class CommandPath(FleetMisses):
    def test_radio_command_is_sent_without_a_full_status_first(self):
        """2026-11-19: the identity check fetched a FULL status (~11 radio chunks) before every command and often
        failed on a weak link, so the upload was never sent. Over the radio the signed request is the check."""
        radio = RecordingRadio()
        fleet = QuietFleet(self.path, radio=radio)
        fleet.command({'drone_id': 'drone0', 'action': 'cancel'})
        self.assertEqual(radio.paths[0], '/api/mission/cancel')


class Kick(FleetMisses):
    def test_kick_polls_a_backed_off_aircraft_at_once(self):
        """2026-11-19: after a cable/link drop the aircraft is ERROR and backed off 15 s; link back or Open link
        must ask again at once."""
        radio = ScriptedRadio([True])
        fleet = QuietFleet(self.path, radio=radio)
        import time as _t
        with fleet.lock:
            fleet.states['drone0'] = {'connection': 'ERROR', 'attempt': _t.monotonic(), 'misses': 3, 'last_ok': None,
                                      'error': 'Radio acknowledgement timed out', 'data': None}
        fleet._one(self.profile)
        self.assertEqual(radio.answers, [True], 'backed-off aircraft was polled without a kick')
        fleet.kick()
        fleet._one(self.profile)
        self.assertEqual(radio.answers, [])
        self.assertEqual(fleet.states['drone0']['connection'], 'CONNECTED')


class Freshness(unittest.TestCase):
    """A status a few seconds old after one lost poll is still shown (fresh); only an old one is STALE."""

    def snapshot_at(self, age):
        import time as _t
        tmp = tempfile.TemporaryDirectory(); self.addCleanup(tmp.cleanup)
        path = Path(tmp.name) / 'fleet.json'
        path.write_text(json.dumps({'drone0': dict(drone_id='drone0', label='1', endpoint='mavlink://1', token='t' * 40,
                                                   transport='mavlink', system_id=1)}))
        fleet = QuietFleet(path, radio=ScriptedRadio([]))
        with fleet.lock:
            fleet.states['drone0'] = {'connection': 'CONNECTED', 'last_ok': _t.monotonic() - age, 'error': '', 'data': {}}
        return fleet.snapshot()['drones'][0]

    def test_one_lost_poll_stays_fresh(self):
        row = self.snapshot_at(8.0)
        self.assertTrue(row['fresh']); self.assertEqual(row['connection'], 'CONNECTED')

    def test_old_status_is_stale(self):
        row = self.snapshot_at(Fleet.FRESH_S + 1)
        self.assertFalse(row['fresh']); self.assertEqual(row['connection'], 'STALE')


class LinksMerge(unittest.TestCase):
    """Onboard sends ros.links only when it changed; the GCS rebuilds it from the last copy + live values."""

    def test_live_values_overlay_the_last_links(self):
        from fleet import merge_status, status_path
        full = {'lite': True, 'ros': {'links_key': 'k1', 'links': {
            'fc': {'gps': {'fix': '3d', 'sats': 12, 'eph': 1.0}, 'age_s': 0.1}, 'vision': {'locked': True, 'fps': 19.0}}}}
        first = merge_status(None, full)
        self.assertIn('lk=k1', status_path(first))
        delta = {'lite': True, 'ros': {'links_key': 'k1', 'links_live': {'fc': {'gps': {'eph': 2.5}, 'age_s': 0.3},
                                                                         'vision': {'fps': 21.0}}}}
        merged = merge_status(first, delta)
        links = merged['ros']['links']
        self.assertEqual(links['fc']['gps'], {'fix': '3d', 'sats': 12, 'eph': 2.5})
        self.assertEqual(links['vision'], {'locked': True, 'fps': 21.0})
        self.assertNotIn('links_live', merged['ros'])
        self.assertEqual(first['ros']['links']['fc']['gps']['eph'], 1.0, 'previous view must not change')


if __name__ == '__main__':
    unittest.main()
