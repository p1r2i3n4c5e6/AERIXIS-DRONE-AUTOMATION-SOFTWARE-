"""GCS fleet board (2026-12-03): every person geotagged by any drone, who tagged them and who
dropped a package there; saved per mission as CSV/JSON/KML and a time-ordered event list."""
import csv
import json
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import fleet_board
from mission_archive import MissionArchive


def tag(mission, n, x, y, t):
    return dict(id='%s-L%d-%d' % (mission, n, n), label='L%d' % n, latitude=28.67 + y * 9e-6, longitude=77.49 + x * 1e-5,
                local=[x, y, 0.0], sigma_m=0.7, wall_time=t)


class BoardTests(unittest.TestCase):
    def drones(self):
        return [dict(drone_id='drone0', label='Res 1', geotags=[tag('m0', 1, 10, 0, 100), tag('m0', 2, 40, 5, 160)],
                     deliveries=[]),                                       # 0 packages: only geotags
                dict(drone_id='drone1', label='Res 2', geotags=[tag('m1', 1, -30, 0, 120)],
                     deliveries=[dict(own_tag=1, xy=[-30, 0], package='kitB#1', t=125),        # its own person
                                 dict(tag='drone0-1', xy=[10, 0], package='kitB#2', t=300)]),   # drone0's person
                dict(drone_id='drone2', label='Res 3', geotags=[],
                     deliveries=[dict(xy=[40.6, 5.4], package='kitC#1', t=310),                # matched by place
                                 dict(tag='drone0-1', package='kitC#2', t=320)])]               # late double drop

    def test_who_tagged_and_who_dropped(self):
        rows = {r['id']: r for r in fleet_board.build(self.drones())}
        self.assertEqual(sorted(rows), ['drone0-1', 'drone0-2', 'drone1-1'])
        self.assertEqual((rows['drone0-1']['tagged_by'], rows['drone0-1']['delivered_by'], rows['drone0-1']['package']),
                         ('drone0', 'drone1', 'kitB#2'))
        self.assertEqual(rows['drone0-1']['also_delivered_by'], ['drone2'])
        self.assertEqual(rows['drone0-2']['delivered_by_label'], 'Res 3')
        self.assertEqual(rows['drone1-1']['delivered_by'], 'drone1')
        self.assertEqual(fleet_board.summary(list(rows.values())),
                         dict(people_geotagged=3, people_with_package=3, people_without_package=0))
        kinds = [(e['event'], e['id']) for e in fleet_board.events(list(rows.values()))]
        self.assertEqual(kinds[0], ('geotag', 'drone0-1'))
        self.assertIn(('package_dropped', 'drone0-2'), kinds)

    def test_kml_has_area_pins_and_tracks(self):
        rows = fleet_board.build(self.drones()[:1])
        area = fleet_board.area_latlon(dict(origin=dict(latitude=28.67, longitude=77.49),
                                            region=dict(shell=[[0, 0], [100, 0], [100, 50], [0, 50]])))
        self.assertAlmostEqual(area[1][1] - 77.49, 100 / (6378137.0 * 0.8770) * 57.29578, places=5)
        text = fleet_board.kml(rows, 'Mission 3', area, {'Res 1': [[28.67, 77.49, 230.0], [28.6701, 77.4901, 231.0]]})
        root = ET.fromstring(text.encode())
        ns = {'k': 'http://www.opengis.net/kml/2.2'}
        names = [p.find('k:name', ns).text for p in root.iter('{http://www.opengis.net/kml/2.2}Placemark')]
        self.assertEqual(names, ['Search area', 'drone0-1', 'drone0-2', 'Res 1'])
        self.assertIn('No package dropped', text)


class ArchiveFleetFilesTests(unittest.TestCase):
    def test_mission_folder_gets_fleet_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            archive = MissionArchive(Path(tmp) / 'm', Path(tmp) / 's', Path(tmp) / 'p', close_after_s=30)
            archive.note_stage(dict(drone_id='drone1', action='stage', xml='<root/>', gcs_label='x',
                                    route_bundle=dict(origin=dict(latitude=28.67, longitude=77.49),
                                                      region=dict(shell=[[0, 0], [50, 0], [50, 50]]))))

            def status(active, tags, deliveries, state='RUNNING'):
                rescue = dict(active_operation='SurveyWaypoint' if active else None, geotags=tags, deliveries=deliveries,
                              vehicle=dict(position=[0, 0, 15], speed=2.0, battery=0.9, armed=active),
                              gps=dict(latitude=28.67, longitude=77.49, altitude=230.0))
                return dict(active=active, execution=dict(mission_id='m', state=state, started_at=1000.0,
                                                          finished_at=None if active else 1300.0),
                            ros=dict(rescue=dict(data=rescue)))
            t0 = [tag('m0', 1, 10, 0, 1100)]
            for k in range(3):
                archive.tick([dict(drone_id='drone0', label='Res 1', data=status(True, t0, [])),
                              dict(drone_id='drone1', label='Res 2', data=status(True, [], [dict(tag='drone0-1', package='k#1', t=1200.0)] if k else []))],
                             True, now=1001.0 + k)
            done = [dict(drone_id=d, label=d, data=status(False, t0 if d == 'drone0' else [], [], 'SUCCESS')) for d in ('drone0', 'drone1')]
            archive.tick(done, True, now=1302.0)
            live = archive.fleet_rows()        # still open: the live board (for the GCS pages)
            self.assertEqual([(r['id'], r['delivered_by']) for r in live], [('drone0-1', 'drone1')])
            summary = archive.tick(done, True, now=1340.0) or {}
            folder = Path(summary.get('folder') or next(Path(tmp, 'm', 'Simulation').iterdir()))
            rows = list(csv.DictReader(open(folder / 'geotags.csv')))
            self.assertEqual([(r['id'], r['tagged_by'], r['delivered_by'], r['package']) for r in rows],
                             [('drone0-1', 'drone0', 'drone1', 'k#1')])
            self.assertEqual(summary['people_with_package'], 1)
            self.assertIn('Search area', (folder / 'geotags.kml').read_text())
            self.assertIn('package_dropped', (folder / 'fleet_events.csv').read_text())
            self.assertIn('1 with a package', (folder / 'summary.txt').read_text())


if __name__ == '__main__':
    unittest.main()
