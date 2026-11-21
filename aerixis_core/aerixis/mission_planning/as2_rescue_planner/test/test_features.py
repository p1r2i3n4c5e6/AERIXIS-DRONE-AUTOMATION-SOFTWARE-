"""Custom missions composed from GCS feature specs (features.py)."""
import math
import itertools
import os
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from as2_rescue_planner.features import (BUILTIN_FEATURES, SPEC_DEFAULTS, custom_mission, describe,
                                         feature_spec, requirements)
from as2_rescue_planner.mission import plan_mission, validate_route_bundle
from as2_rescue_planner.trees import vision_mission, xml

KML = Path(__file__).resolve().parents[4] / 'docs' / 'examples' / 'sample_field_mission.kml'
POINTS = [[0, 0, 15], [20, 0, 15], [20, 10, 15]]
AREA = [[0, 0], [30, 0], [30, 30]]
CAMERA_NODES = {'SetGimbalSearch', 'VisionHealthy', 'SetSearchArea', 'HumanDetected', 'ScanArea',
                'TrackTarget', 'OrbitTarget', 'ApproachOverhead', 'GeotagOverhead', 'ReleaseTargetLock'}
RUNNER = Path(os.environ.get('AS2_TEST_RUNNER', '/home/prince/aerostack2/install/as2_behavior_tree/lib/as2_behavior_tree/as2_behavior_tree_node'))


def valid_specs():
    """Every combination the builder can send that the rules accept."""
    keys = ('camera', 'payload', 'detect', 'geotag', 'orbit', 'drop', 'resume')
    for values in itertools.product((False, True), repeat=len(keys)):
        for kind in ('coverage', 'watch', 'track'):
            for finish, emergency in (('RTL', 'RTL'), ('LAND', 'LAND'), ('RTL', 'LAND')):
                spec = dict(zip(keys, values), type=kind, finish=finish, emergency=emergency)
                try:
                    yield feature_spec(spec)
                except ValueError:
                    pass


def root_of(spec, **kw):
    return ET.fromstring(xml(custom_mission(spec, POINTS, 'group', area=AREA, **kw)))


def test_builtin_specs_reproduce_the_builtin_missions_exactly():
    for mode, spec in BUILTIN_FEATURES.items():
        for fleet in (1, 3):
            kw = dict(fleet_size=fleet, area=AREA, stations='1,2;drone1=3,4' if fleet > 1 else None,
                      orbit_radius_m=12, search_time_s=300)
            assert xml(custom_mission(spec, POINTS, 'g', **kw)) == xml(vision_mission(mode, POINTS, 'g', **kw)), (mode, fleet)


def test_rules_reject_impossible_combinations():
    bad = [dict(camera=False, detect=True), dict(type='watch', detect=False, geotag=False),
           dict(type='track', geotag=True), dict(drop=True, payload=False), dict(drop=True, payload=True, geotag=False, orbit=True),
           dict(geotag=False, orbit=False), dict(camera=False, detect=False, geotag=True), dict(finish='HOVER'),
           dict(emergency='rtl'), dict(type='survey'), dict(camera='yes'), dict(nodes=['Arm'])]
    for spec in bad:
        with pytest.raises(ValueError):
            feature_spec(spec)
    with pytest.raises(ValueError):
        feature_spec(['camera'])
    assert feature_spec({}) == SPEC_DEFAULTS


def test_without_camera_no_camera_nodes_are_built():
    spec = feature_spec(dict(camera=False, detect=False, geotag=False))
    tags = {e.tag for e in root_of(spec).iter()}
    assert not tags & CAMERA_NODES
    assert requirements(spec) == []
    assert 'SurveyWaypoint' in tags
    # Camera carried but detection off: still no camera nodes.
    assert not {e.tag for e in root_of(feature_spec(dict(detect=False, geotag=False))).iter()} & CAMERA_NODES


def test_mandatory_safety_is_always_present():
    count = 0
    for spec in valid_specs():
        for fleet in (1, 2):
            count += 1
            root = root_of(spec, fleet_size=fleet, stations='1,2;drone1=3,4' if fleet > 1 else None)
            top = root.find('BehaviorTree')[0]
            assert top.tag == 'RecoverThenFail' and len(top) == 2
            task, recovery = top
            assert task[0].get('name') == 'WaitForVehicleHealthy'
            assert task[1].tag == 'SafetyGate' and task[1].get('flag') == 'VehicleHealthy'
            life = list(task[1][0])
            assert [life[-2].tag, life[-1].tag] == ['ManagedLand', 'Disarm']
            assert (life[-3].tag == 'ReturnToLaunch') == (spec['finish'] == 'RTL')
            assert recovery.tag == 'Fallback' and recovery[-1].tag == 'RequestRecovery'
            assert [e.tag for e in recovery[0]] == (['ReturnToLaunch', 'ManagedLand'] if spec['emergency'] == 'RTL' else ['ManagedLand'])
            flags = [e.get('flag') for e in root.iter('SafetyGate')]
            if fleet > 1:
                assert root.find(".//*[@name='WaitForPeersFresh']") is not None
                assert {'SeparationSafe', 'PeersFresh'} <= set(flags)
                gate = next(e for e in root.iter('SafetyGate') if e.get('flag') == 'SeparationSafe')
                assert len(list(gate.iter('SurveyWaypoint'))) == len(POINTS)
            else:
                assert flags == ['VehicleHealthy']
            tags = {e.tag for e in root.iter()}
            assert ('DropPayload' in tags) == spec['drop'] and ('OrbitTarget' in tags) == spec['orbit']
            assert ('GeotagOverhead' in tags) == spec['geotag'] and ('ScanArea' in tags) == (spec['type'] == 'watch')
            assert bool(tags & CAMERA_NODES) == spec['detect']
            assert ('ResumeCoverage' in tags) == (spec['detect'] and spec['resume'] and spec['type'] != 'watch')
    assert count > 40


def test_geotag_orbit_drop_and_resume_order():
    spec = feature_spec(dict(payload=True, geotag=True, drop=True, orbit=True, resume=True))
    response = root_of(spec).find(".//*[@name='GeotagResponse']")
    assert [e.tag for e in response] == ['CheckpointCoverage', 'PauseCoverage', 'ApproachOverhead', 'GeotagOverhead',
                                         'ForceSuccess', 'OrbitTarget', 'ReleaseTargetLock', 'ForceSuccess',
                                         'ResumeCoverage', 'CompleteRescue']
    watch = root_of(feature_spec(dict(type='watch', geotag=False, orbit=True, resume=True)))
    response = watch.find(".//*[@name='PersonResponse']")
    assert [e.tag for e in response] == ['PauseCoverage', 'OrbitTarget', 'ReleaseTargetLock', 'ForceSuccess', 'CompleteRescue']


def test_describe_and_requirements_follow_the_features():
    spec = dict(payload=True, drop=True, orbit=True, finish='LAND', emergency='LAND')
    text = ' '.join(describe(spec, fleet_size=2))
    assert 'payload' in text and 'circles' in text and 'lands where it is' in text and 'Fleet' in text
    assert requirements(spec) == ['camera', 'gimbal', 'gnss', 'payload', 'overhead_envelope']


@pytest.mark.skipif(not RUNNER.exists(), reason='as2_behavior_tree runner not built')
def test_every_custom_tree_passes_the_onboard_registry_validation():
    validation = pytest.importorskip('as2_mission_manager.validation')
    manager = pytest.importorskip('as2_mission_manager.manager')
    registry = manager.load_registry(RUNNER)
    for spec in valid_specs():
        for fleet in (1, 2):
            text = xml(custom_mission(spec, POINTS, 'group', fleet_size=fleet, area=AREA,
                                      stations='1,2;drone1=3,4' if fleet > 1 else None))
            report = validation.validate_xml(text, registry)
            assert report['requires_flight'], spec


def _plan(features, fleet=('drone0',), **extra):
    return plan_mission(dict(kml=KML.read_text(), template='custom', features=features, mission_id=uuid.uuid4().hex,
                             fleet=[dict(drone_id=d, endurance_s=1200, reserve_fraction=.25) for d in fleet],
                             altitude_m=12, speed_mps=1.5, **extra))


@pytest.mark.skipif(not KML.exists(), reason='sample KML not present')
def test_custom_plans_validate_against_their_route_bundles():
    cases = [dict(camera=False, detect=False, geotag=False),
             dict(payload=True, drop=True, orbit=True, finish='LAND'),
             dict(type='track', geotag=False, resume=True),
             dict(type='watch', geotag=True, orbit=True, emergency='LAND')]
    for features in cases:
        # The sample field is too small for two lane bands at 10 m separation; two watch stations fit.
        fleet = ('drone0', 'drone1') if features.get('type') == 'watch' else ('drone0',)
        result = _plan(features, fleet=fleet, search_time_s=120)
        assert result['complete'], (features, result['reason'])
        assert result['template'] == 'custom' and result['features'] == feature_spec(features)
        for bundle in result['bundles']:
            validate_route_bundle(bundle, bundle['drone_id'], result['xml'][bundle['drone_id']])
            assert bundle['delivery_policy']['overhead_authorized'] == bool(features.get('drop'))
        if features.get('type') == 'watch':
            assert set(result['stations']) == {'drone0', 'drone1'}
            assert all(len(b['coverage']['waypoints']) == 1 for b in result['bundles'])
    with pytest.raises(ValueError):
        _plan(dict(camera=False, detect=True))


@pytest.mark.skipif(not KML.exists(), reason='sample KML not present')
def test_emergency_action_setting_changes_only_the_recovery_branch():
    base = dict(template='human_geotag_resume', mission_id='a' * 32)
    rtl = plan_mission(dict(kml=KML.read_text(), fleet=[dict(drone_id='drone0', endurance_s=1200)], altitude_m=12, **base))
    land = plan_mission(dict(kml=KML.read_text(), fleet=[dict(drone_id='drone0', endurance_s=1200)], altitude_m=12,
                             emergency_action='LAND', **base))
    a, b = rtl['xml']['drone0'], land['xml']['drone0']
    assert a != b and land['emergency_action'] == 'LAND'
    assert a.replace('<Sequence name="ReturnAndLand"><ReturnToLaunch speed="2.0" timeout_s="900" />', '<Sequence name="LandInPlace">') == b
    with pytest.raises(ValueError):
        plan_mission(dict(kml=KML.read_text(), fleet=[dict(drone_id='drone0', endurance_s=1200)], altitude_m=12,
                          emergency_action='HOVER', **base))


# Per-aircraft behaviour (2026-11-01): "Search & orbit" — only the drones the operator chose
# orbit a person; the others geotag and keep searching.
SEARCH = dict(type='coverage', detect=True, geotag=True, orbit=False, resume=True)
ORBIT = dict(SEARCH, orbit=True)


def plan_two(own=None, **kw):
    fleet = [dict(drone_id='drone0', endurance_s=1800), dict(drone_id='drone1', endurance_s=1800, **({'features': own} if own is not None else {}))]
    return plan_mission(dict(kml=KML.read_text(), fleet=fleet, mission_id=uuid.uuid4().hex, template='custom',
                             features=SEARCH, altitude_m=15, spacing_m=15, speed_mps=1.5, **kw))


def test_only_the_chosen_drone_orbits_and_both_keep_searching():
    result = plan_two(ORBIT, orbit_radius_m=8, orbit_laps=1)
    tags = {d: [e.tag for e in ET.fromstring(result['xml'][d]).iter()] for d in ('drone0', 'drone1')}
    assert 'OrbitTarget' in tags['drone1'] and 'OrbitTarget' not in tags['drone0']
    for d in ('drone0', 'drone1'):
        assert 'GeotagOverhead' in tags[d] and 'ResumeCoverage' in tags[d] and 'SurveyWaypoint' in tags[d]
    orbit = next(ET.fromstring(result['xml']['drone1']).iter('OrbitTarget'))
    assert float(orbit.get('radius_m')) == 8 and float(orbit.get('laps')) == 1
    assert result['aircraft_features']['drone1']['orbit'] is True


def test_per_aircraft_features_may_not_change_the_mission_type():
    with pytest.raises(ValueError, match='may not change type'):
        plan_two(dict(ORBIT, type='watch', geotag=False))


# "My drones, my tasks" (2026-11-02): every drone its own sensors and jobs.
def test_each_drone_its_own_sensors_and_tasks():
    lanes_only = dict(type='coverage', camera=False, detect=False, geotag=False, orbit=False, resume=True)
    search_drop = dict(SEARCH, payload=True, drop=True)
    fleet = [dict(drone_id='drone0', endurance_s=1800, features=lanes_only),
             dict(drone_id='drone1', endurance_s=1800, features=search_drop),
             dict(drone_id='drone2', endurance_s=1800, features=SEARCH),
             dict(drone_id='drone3', endurance_s=1800, role='delivery')]
    result = plan_mission(dict(kml=KML.read_text(), fleet=fleet, mission_id=uuid.uuid4().hex, template='custom',
                               features=SEARCH, altitude_m=15, spacing_m=5, speed_mps=1.5, corridor_m=0))
    assert result['complete'], result['reason']
    tags = {d: [e.tag for e in ET.fromstring(result['xml'][d]).iter()] for d in result['xml']}
    assert 'SurveyWaypoint' in tags['drone0'] and 'HumanDetected' not in tags['drone0']      # no camera: lanes only
    assert 'GeotagOverhead' in tags['drone1'] and 'DropPayload' in tags['drone1']           # search, geotag, drop
    assert 'GeotagOverhead' in tags['drone2'] and 'DropPayload' not in tags['drone2']
    assert 'DropAtTarget' in tags['drone3']                                                  # delivers others' geotags
    by_id = {b['drone_id']: b for b in result['bundles']}
    assert by_id['drone1']['delivery_policy']['overhead_authorized'] is True
    assert by_id['drone2']['delivery_policy']['overhead_authorized'] is False
    for d, b in by_id.items():
        validate_route_bundle(b, d, result['xml'][d])
    assert {a['drone_id'] for a in result['plan']['assignments']} == {'drone0', 'drone1', 'drone2'}


def test_per_aircraft_features_need_a_custom_mission():
    fleet = [dict(drone_id='drone0', endurance_s=1800, features=ORBIT)]
    with pytest.raises(ValueError, match='custom mission'):
        plan_mission(dict(kml=KML.read_text(), fleet=fleet, mission_id=uuid.uuid4().hex,
                          template='human_geotag_resume', altitude_m=15, spacing_m=15, speed_mps=1.5))


# Mission 7 (2026-11-01): 2 search drones + 2 delivery drones.
def plan_roles(roles, **kw):
    fleet = [dict(drone_id='drone%d' % i, endurance_s=1800, **({'role': r} if r else {})) for i, r in enumerate(roles)]
    return plan_mission(dict(kml=KML.read_text(), fleet=fleet, mission_id=uuid.uuid4().hex, template='custom',
                             features=SEARCH, altitude_m=15, spacing_m=15, speed_mps=1.5, **kw))


def test_delivery_drones_get_no_lanes_and_a_delivery_tree():
    result = plan_roles(['search', 'search', 'delivery', 'delivery'], delivery_wait_s=900, delivery_speed=2, airborne_wait_s=60)
    assert result['complete'], result['reason']
    assert result['delivery'] == ['drone2', 'drone3']
    by_id = {b['drone_id']: b for b in result['bundles']}
    assert set(by_id) == {'drone0', 'drone1', 'drone2', 'drone3'}
    for d in ('drone2', 'drone3'):
        tags = [e.tag for e in ET.fromstring(result['xml'][d]).iter()]
        assert by_id[d]['coverage']['waypoints'] == []
        assert tags.index('AcquireTarget') < tags.index('Arm') < tags.index('FlyToTarget') < tags.index('DropAtTarget')
        assert 'SurveyWaypoint' not in tags and 'HumanDetected' not in tags
        assert 'PeersFresh' in tags and 'RecoverThenFail' in tags and 'ReturnToLaunch' in tags
        acquire = [e for e in ET.fromstring(result['xml'][d]).iter('AcquireTarget')]
        assert [float(e.get('timeout_s')) for e in acquire] == [900, 60]      # ground wait, in-air wait
        assert 'KeepRunningUntilFailure' in tags and 'PayloadAvailable' in tags  # until packages run out
        # The ground wait is outside the flight safety gate (a parked data gap must not cancel it).
        root = ET.fromstring(result['xml'][d])
        gate = next(root.iter('SafetyGate'))
        assert len(list(root.iter('AcquireTarget'))) == 2 and len(list(gate.iter('AcquireTarget'))) == 1
        # Nobody to serve on the ground: no take-off, a normal end (Inverter makes it a success).
        top = root.find('.//Fallback[@name="DeliverIfSomeoneIsLeft"]')
        assert top is not None and top[0].tag == 'Inverter' and top[0][0].tag == 'AcquireTarget'
        assert tags.index('DropAtTarget') < tags.index('PayloadAvailable') < tags.index('ReturnToLaunch')
        validate_route_bundle(by_id[d], d, result['xml'][d])      # what the GCS checks at staging
    for d in ('drone0', 'drone1'):
        tags = [e.tag for e in ET.fromstring(result['xml'][d]).iter()]
        assert 'SurveyWaypoint' in tags and 'GeotagOverhead' in tags and 'AcquireTarget' not in tags
    # Lanes are split between the two search drones only.
    assert {a['drone_id'] for a in result['plan']['assignments']} == {'drone0', 'drone1'}
    assert len(result['manifest']['artifacts']) == 4


def test_delivery_needs_geotagging_search_drones():
    with pytest.raises(ValueError, match='at least one search drone'):
        plan_roles(['delivery', 'delivery'])
    with pytest.raises(ValueError, match='role must be'):
        plan_roles(['search', 'courier'])
    fleet = [dict(drone_id='drone0', endurance_s=1800), dict(drone_id='drone1', endurance_s=1800, role='delivery')]
    with pytest.raises(ValueError, match='geotag'):
        plan_mission(dict(kml=KML.read_text(), fleet=fleet, mission_id=uuid.uuid4().hex, template='custom',
                          features=dict(type='coverage', detect=True, geotag=False, orbit=True, resume=True),
                          altitude_m=15, spacing_m=15, speed_mps=1.5))


# Height layers (2026-11-01): a delivery drone at the search height came within the separation
# margin of a search drone and ended its search; delivery drones now fly their own layer.
def takeoff_height(xml_text):
    return float(next(ET.fromstring(xml_text).iter('ManagedTakeoff')).get('height'))


def test_delivery_drones_fly_above_the_search_drones():
    result = plan_roles(['search', 'search', 'delivery', 'delivery'])
    assert result['complete'], result['reason']
    assert takeoff_height(result['xml']['drone0']) == 15.0
    assert takeoff_height(result['xml']['drone2']) == 20.0                # 15 + DELIVERY_LAYER_M
    lowered = plan_roles(['search', 'delivery'], delivery_altitude_m=9)
    assert takeoff_height(lowered['xml']['drone1']) == 9.0
    with pytest.raises(ValueError, match='Delivery flight height'):
        plan_roles(['search', 'delivery'], delivery_altitude_m=80)


# Area split into squares (2026-11-02): "divide the area in 4 parts, one square per drone".
def square_kml(size_m=200.0, lat=28.677, lon=77.497):
    dlat, dlon = size_m / 110540.0, size_m / (111320.0 * math.cos(math.radians(lat)))
    ring = [(lon, lat), (lon + dlon, lat), (lon + dlon, lat + dlat), (lon, lat + dlat), (lon, lat)]
    coords = ' '.join('%.7f,%.7f,0' % p for p in ring)
    return ('<?xml version="1.0" encoding="UTF-8"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document>'
            '<Placemark><name>square</name><Polygon><outerBoundaryIs><LinearRing><coordinates>%s'
            '</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></Document></kml>' % coords)


def test_four_drones_get_four_squares():
    fleet = [dict(drone_id='drone%d' % i, endurance_s=3600) for i in range(4)]
    result = plan_mission(dict(kml=square_kml(), fleet=fleet, mission_id=uuid.uuid4().hex, template='custom',
                               features=SEARCH, altitude_m=15, spacing_m=17, speed_mps=2, corridor_m=10, split_grid=1))
    assert result['complete'], result['reason']
    assert result['plan']['split'] == 'grid' and result['plan']['grid'] == [2, 2]
    boxes = {}
    for a in result['plan']['assignments']:
        pts = [p for lane in a['lanes'] for p in (lane['start'], lane['end'])]
        assert pts, a['drone_id']
        boxes[a['drone_id']] = (min(p[0] for p in pts), max(p[0] for p in pts), min(p[1] for p in pts), max(p[1] for p in pts))
    # Two drones on each side (east/west) and two in each half (north/south): four quarters.
    mid_x = sum((b[0] + b[1]) / 2 for b in boxes.values()) / 4
    mid_y = sum((b[2] + b[3]) / 2 for b in boxes.values()) / 4
    quarters = {((b[0] + b[1]) / 2 > mid_x, (b[2] + b[3]) / 2 > mid_y) for b in boxes.values()}
    assert len(quarters) == 4
    for b in boxes.values():
        assert b[1] - b[0] < 120 and b[3] - b[2] < 120       # each about 100 x 100 m, not a full-width strip


def test_strips_stay_the_default():
    fleet = [dict(drone_id='drone%d' % i, endurance_s=3600) for i in range(4)]
    result = plan_mission(dict(kml=square_kml(), fleet=fleet, mission_id=uuid.uuid4().hex, template='custom',
                               features=SEARCH, altitude_m=15, spacing_m=17, speed_mps=2))
    assert result['plan']['split'] == 'strips'


def test_track_distance_and_record_ports_only_when_used():
    """2026-11-12: track at a kept distance and record video; a plain track tree is unchanged, so it
    still validates on a drone whose software does not know the new ports."""
    from as2_rescue_planner.trees import mission, VISION_DEFAULTS, track_ports
    assert set(track_ports(dict(VISION_DEFAULTS))) == {'lost_timeout_s', 'duration_s', 'timeout_s'}
    ports = track_ports(dict(VISION_DEFAULTS, track_distance_m=8, track_record=1, approach_speed=1.2))
    assert ports['distance_m'] == 8 and ports['record'] == 1 and ports['speed'] == 1.2

    def find(tree, kind):
        hits = [tree] if tree['type'] == kind else []
        for child in tree.get('children', []):
            hits += find(child, kind)
        return hits
    from as2_rescue_planner.features import custom_mission, BUILTIN_FEATURES
    pts = [[0.0, 0.0, 10.0], [20.0, 0.0, 10.0]]
    plain = custom_mission(BUILTIN_FEATURES['human_track_rtl'], pts, 'group')
    assert 'distance_m' not in find(plain, 'TrackTarget')[0]['ports']
    follow = custom_mission(BUILTIN_FEATURES['human_track_rtl'], pts, 'group', track_distance_m=10.0, track_record=1.0)
    track = find(follow, 'TrackTarget')[0]['ports']
    assert track['distance_m'] == '10.0' and track['record'] == '1'


# Missions without a KML (2026-11-12): "orbit the first person you see", "track a person and record".
def _local(template, features=None, fleet=('drone0',), **extra):
    request = dict(local_area=dict(latitude=28.677, longitude=77.497, radius_m=120), template=template,
                   mission_id=uuid.uuid4().hex, altitude_m=12, speed_mps=1.5, search_time_s=900,
                   fleet=[dict(drone_id=d, endurance_s=1500, reserve_fraction=.25) for d in fleet], **extra)
    if features is not None:
        request['features'] = features
    return plan_mission(request)


def _kinds(text):
    return [n.tag for n in ET.fromstring(text).iter()]


def test_orbit_only_mission_needs_no_kml():
    result = _local('human_orbit')
    assert result['complete'], result['reason']
    assert result['local_area']['radius_m'] == 120 and result['area'].startswith('local area')
    bundle = result['bundles'][0]
    validate_route_bundle(bundle, 'drone0', result['xml']['drone0'])
    # One station at the drones' position (the area's centre), then orbit the first person seen.
    assert len(bundle['coverage']['waypoints']) == 1
    assert max(abs(v) for v in bundle['coverage']['waypoints'][0]['pose'][:2]) < 1.0
    kinds = _kinds(result['xml']['drone0'])
    assert 'ScanArea' in kinds and 'OrbitTarget' in kinds and 'GeotagTarget' not in kinds


def test_track_only_mission_holds_a_station_keeps_distance_and_records():
    result = _local('human_track_rtl', track_distance_m=10, track_record=1, track_duration_s=1200)
    assert result['complete'], result['reason']
    assert result['template'] == 'custom' and result['features']['type'] == 'track'
    bundle = result['bundles'][0]
    validate_route_bundle(bundle, 'drone0', result['xml']['drone0'])
    assert len(bundle['coverage']['waypoints']) == 1
    root = ET.fromstring(result['xml']['drone0'])
    assert root.find('.//ScanArea') is not None and root.find('.//CheckpointCoverage') is None
    track = root.find('.//TrackTarget')
    assert float(track.get('distance_m')) == 10 and float(track.get('record')) == 1
    assert float(track.get('duration_s')) == 1200


def test_local_area_rules():
    two = _local('custom', dict(type='watch', geotag=False, orbit=True, resume=False), fleet=('drone0', 'drone1'))
    assert two['complete'], two['reason']
    assert set(two['stations']) == {'drone0', 'drone1'}
    with pytest.raises(ValueError, match='Local area size'):
        _local('human_orbit', local_area=None) if False else plan_mission(dict(
            local_area=dict(latitude=28.6, longitude=77.4, radius_m=5), template='human_orbit',
            mission_id='x', altitude_m=12, fleet=[dict(drone_id='drone0', endurance_s=900)]))
    with pytest.raises(ValueError, match='either a KML'):
        plan_mission(dict(kml='<kml/>', local_area=dict(latitude=28.6, longitude=77.4), template='human_orbit',
                          mission_id='x', altitude_m=12, fleet=[dict(drone_id='drone0', endurance_s=900)]))


# Take-off speed (2026-11-21): 0.5 m/s left the real drone shaking on its legs for seconds (vibration abort,
# 11 s for the first 1.7 m). Every planned take-off now climbs at Aerostack2's usual 1.0 m/s.
def test_every_takeoff_climbs_at_one_metre_per_second():
    result = plan_roles(['search', 'search', 'delivery'])
    assert result['complete'], result['reason']
    for xml_text in result['xml'].values():
        speeds = [float(n.get('speed')) for n in ET.fromstring(xml_text).iter('ManagedTakeoff')]
        assert speeds and all(s == 1.0 for s in speeds), speeds
