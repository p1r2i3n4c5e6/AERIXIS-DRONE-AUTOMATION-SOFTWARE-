"""Flying BT Studio trees (2026-12-04, S3 + S4): a studio copy of a ready-made mission plans to EXACTLY the
planner's own tree for every drone (blocks replaced by the planner's pieces), bundles are re-bound to the
studio tree and pass the drone's route-bundle check, and unplannable trees are refused with a reason."""
import json
import math
import tempfile
import unittest
from pathlib import Path

import planner_bridge
import studio_plan
import tree_shell
from tree_store import TreeStore

CATALOG = json.loads(Path(tree_shell.CATALOG).read_text())
LAT0, LON0, R = 47.397742, 8.545594, 6378137.0


def kml(width=60, height=40):
    ll = lambda x, y: (LAT0 + math.degrees(y / R), LON0 + math.degrees(x / (R * math.cos(math.radians(LAT0)))))
    c = [(-width / 2, 0), (width / 2, 0), (width / 2, height), (-width / 2, height)]
    ring = ' '.join('%.8f,%.8f,0' % (ll(x, y)[1], ll(x, y)[0]) for x, y in c + c[:1])
    return ('<?xml version="1.0"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document><Placemark><name>area</name>'
            '<Polygon><outerBoundaryIs><LinearRing><coordinates>%s</coordinates></LinearRing></outerBoundaryIs>'
            '</Polygon></Placemark></Document></kml>' % ring)


class StudioPlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mission = planner_bridge._load()
        import as2_rescue_planner.trees as trees
        cls.trees = trees

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = TreeStore(Path(self.tmp.name) / 'trees')
        self.ids = {}
        for key, tree in CATALOG['studio_templates'].items():
            rec = self.store.save(dict(name=key, xml=self.trees.xml(tree)))
            self.assertTrue(rec['safe'], key)
            self.ids[key] = rec['id']

    def tearDown(self):
        self.tmp.cleanup()

    def request(self, fleet, **extra):
        base = dict(kml=kml(), mission_id='a' * 32, altitude_m=12, spacing_m=10, speed_mps=2.0, emergency_action='RTL',
                    payload_confirmation='operator',
                    fleet=[dict(drone_id=d, endurance_s=1200, reserve_fraction=.25, coverage=True) for d in fleet])
        base.update(extra)
        return base

    def studio(self, fleet, trees, **extra):
        return studio_plan.plan(self.request(fleet, template='studio', studio=dict(trees=trees), **extra), self.store)

    def assertSameTrees(self, studio, planner, drones):
        self.assertTrue(planner['complete'], planner['reason'])
        self.assertTrue(studio['complete'], studio['reason'])
        for d in drones:
            self.assertEqual(studio['xml'][d], planner['xml'][d], d)

    def test_studio_copy_of_mission_3_is_mission_3_for_one_and_two_drones(self):
        for fleet in (['drone0'], ['drone0', 'drone1']):
            planner = self.mission.plan_mission(self.request(fleet, template='human_geotag_resume'))
            studio = self.studio(fleet, {d: self.ids['human_geotag_resume'] for d in fleet})
            self.assertSameTrees(studio, planner, fleet)
            self.assertEqual(studio['template'], 'studio')
            for b in studio['bundles']:
                self.assertEqual(b['delivery_policy']['overhead_authorized'], False)

    def test_studio_copy_of_mission_2_watch_is_mission_2(self):
        fleet = ['drone0', 'drone1']
        planner = self.mission.plan_mission(self.request(fleet, template='human_orbit'))
        studio = self.studio(fleet, {d: self.ids['human_orbit'] for d in fleet})
        self.assertSameTrees(studio, planner, fleet)

    def test_mission_7_search_and_delivery_drone_trees_match_the_planner(self):
        spec = dict(camera=True, payload=False, type='coverage', detect=True, geotag=True, orbit=False, drop=False,
                    resume=True, finish='RTL', emergency='RTL')
        req = self.request(['drone0', 'drone1'], template='custom', features=spec)
        req['fleet'][0]['role'], req['fleet'][1]['role'] = 'search', 'delivery'
        planner = self.mission.plan_mission(req)
        studio = self.studio(['drone0', 'drone1'], dict(drone0=self.ids['human_geotag_resume'], drone1=self.ids['delivery_drone']))
        self.assertSameTrees(studio, planner, ['drone0', 'drone1'])
        drone1 = next(b for b in studio['bundles'] if b['drone_id'] == 'drone1')
        self.assertEqual(drone1['coverage']['waypoints'], [])
        self.assertTrue(drone1['delivery_policy']['overhead_authorized'])

    def test_cooperative_example_plans_and_binds_its_bundles(self):
        studio = self.studio(['drone0', 'drone1'], dict(drone0=self.ids['cooperative_search_deliver'], drone1=self.ids['delivery_drone']))
        self.assertTrue(studio['complete'], studio['reason'])
        for b in studio['bundles']:
            text = studio['xml'][b['drone_id']]
            self.mission.validate_route_bundle(b, b['drone_id'], text)        # the drone's own check
            self.assertTrue(tree_shell.check_xml(text)['ok'])
            self.assertNotIn('<SearchMyLanes', text)
        policy = next(b for b in studio['bundles'] if b['drone_id'] == 'drone0')['delivery_policy']
        self.assertEqual((policy['overhead_authorized'], policy['target_id']), (True, 'geotag'))
        self.assertEqual(studio['studio']['trees'], dict(drone0='cooperative_search_deliver', drone1='delivery_drone'))
        manifest = {a['drone_id']: a['xml_sha256'] for a in studio['manifest']['artifacts']}
        self.assertEqual(manifest['drone0'], next(b for b in studio['bundles'] if b['drone_id'] == 'drone0')['xml_sha256'])

    def test_unplannable_trees_are_refused_with_a_reason(self):
        m3 = CATALOG['studio_templates']['human_geotag_resume']
        twice = json.loads(json.dumps(m3))
        life = studio_plan._find(twice, lambda x: x['ports'].get('name') == 'FlightLifecycle')
        life['children'].insert(4, dict(type='SearchMyLanes', ports={}, children=[]))
        bad = self.store.save(dict(name='two lanes', xml=self.trees.xml(twice)))
        with self.assertRaisesRegex(ValueError, 'only once'):
            self.studio(['drone0'], dict(drone0=bad['id']))
        raw = json.loads(json.dumps(m3))
        life = studio_plan._find(raw, lambda x: x['ports'].get('name') == 'FlightLifecycle')
        life['children'].insert(4, dict(type='SurveyWaypoint', ports=dict(segment_id='x', pose='0;0;12'), children=[]))
        bad = self.store.save(dict(name='raw leg', xml=self.trees.xml(raw)))
        with self.assertRaisesRegex(ValueError, 'use the "Search my lanes" block'):
            self.studio(['drone0'], dict(drone0=bad['id']))
        with self.assertRaisesRegex(ValueError, 'needs "Search my lanes"'):
            self.studio(['drone1'], dict(drone1=self.ids['delivery_drone']))
        draft = self.store.save(dict(name='draft', xml=(Path(__file__).parent / 'fixtures/shell/bad_S1_no_shell.xml').read_text()))
        with self.assertRaisesRegex(ValueError, 'problem'):
            self.studio(['drone0'], dict(drone0=draft['id']))


if __name__ == '__main__':
    unittest.main()
