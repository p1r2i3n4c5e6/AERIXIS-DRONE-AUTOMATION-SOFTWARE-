"""Mission tree construction, owned by the planner package.

This lives in ``as2_rescue_planner`` rather than the runtime so the dependency
graph stays acyclic: the runtime and the mission manager both depend on the
planner (they validate route bundles and emit XML), but the planner must not
depend on either of them.

The trees describe control flow only. Every physical operation stays guarded by
the runtime's own interlocks; generating a tree never arms, moves or releases
anything.
"""
import copy
import math
import xml.etree.ElementTree as ET

MODES = ('waypoints', 'surveillance', 'search_geotag', 'rescue_delivery',
         'waypoint_delivery', 'swarm_search', 'swarm_delivery')

# A8-tracker missions (gimbal-guided). Shown first in the GCS; human_geotag_resume is the
# default. Each one works for a single aircraft or a fleet partition from the same KML.
VISION_MODES = {
    'human_track_rtl': 'Mission 1 - Track & target a person; return to launch if lost',
    'human_orbit': 'Mission 2 - Orbit the detected person, then return to launch',
    'human_geotag_resume': 'Mission 3 - Geotag every person and resume the search',
    'human_geotag_drop_resume': 'Mission 4 - Geotag, drop payload over the person, resume',
    'swarm_coverage': 'Mission 5 - Swarm area coverage only',
}
# Delivery drones fly this far above the search drones by default (height layers, 2026-11-01);
# 5 m keeps a 15 m search inside the usual 5..20 m drop window (delivery at 20 m).
DELIVERY_LAYER_M = 5.0

# track_distance_m / track_record (2026-11-12): TrackTarget keeps this distance from the person
# (0 = holds its position, as before) and records the camera video while tracking (1 = yes).
# Speed limits (2026-12-02). Survey/search: 5 m/s. SITL (human_geotag_resume, 2 people, 12 m): before the
# re-lock fix 5 m/s geotagged only 1/2 (the camera re-locked the person just geotagged and blanket lock
# blocks blinded it while the next person passed); with tagged/deferred people as tracker image exclusions
# 5 m/s geotagged 2/2 twice (survey 94 s vs 109 s at 3 m/s, 153 s at 1.5 m/s). Delivery legs: 5 m/s.
# Return / transit legs (no searching): 8 m/s. PX4's own MPC_XY_VEL_MAX (default 12 m/s) must be above
# these on the flight controller.
MAX_SURVEY_SPEED_MPS = 5.0
MAX_DELIVERY_SPEED_MPS = 5.0
MAX_FLIGHT_SPEED_MPS = 8.0
MIN_SWEEP_PERIOD_S = 4.0     # fastest gimbal side sweep the A8 follows smoothly

SEARCH_PITCH_CEILING_DEG = 0.0   # level; was -45 (2026-12-10 user: too strict)
VISION_DEFAULTS = dict(search_pitch_deg=-45.0, lost_timeout_s=3.0, track_duration_s=0.0,
                       track_distance_m=0.0, track_record=0.0,
                       orbit_radius_m=10.0, orbit_laps=2.0, orbit_speed=1.0,
                       approach_speed=1.0, rtl_speed=2.0, suppress_s=8.0, mesh_wait_s=30.0,
                       search_time_s=600.0, scan_rate_dps=12.0, delivery_wait_s=1500.0, delivery_speed=4.0,
                       airborne_wait_s=120.0, sweep_deg=-1.0, sweep_period_s=0.0)


def search_sweep(altitude_m, spacing_m, speed_mps, hfov_deg=65.0, vfov_deg=42.0, overlap=1.1):
    """Gimbal side sweep so each lane sees its own strip of the area (2026-11-01).

    A lane must see spacing/2 to each side (times `overlap`). Straight down the camera already
    sees altitude * tan(hfov/2) to each side (the image's wide axis is across the lane while the
    nose follows the lane); if that is enough the camera stays still (sweep 0). Otherwise it
    swings sideways (the narrow vfov is then across the lane) just far enough that the outer edge
    reaches the strip edge, and fast enough that a point beside the lane is passed over within one
    footprint length along the lane (the wide hfov is then along it), so nothing slips through.
    Returns dict(sweep_deg, period_s, swath_m, nadir_swath_m, covered)."""
    h, need = float(altitude_m), float(spacing_m) / 2.0 * overlap
    if not (h > 0 and need > 0 and 1 <= hfov_deg <= 170 and 1 <= vfov_deg <= 170 and speed_mps > 0):
        raise ValueError('Search sweep needs altitude, spacing, speed and a camera field of view')
    nadir = h * math.tan(math.radians(hfov_deg / 2.0))
    if nadir >= need:
        return dict(sweep_deg=0.0, period_s=8.0, swath_m=round(2 * nadir, 1), nadir_swath_m=round(2 * nadir, 1), covered=True,
                    fast_enough=True, max_speed_mps=MAX_SURVEY_SPEED_MPS)
    tilt = math.degrees(math.atan(need / h)) - vfov_deg / 2.0
    covered = tilt <= 60.0
    along_m = 2.0 * h * math.tan(math.radians(hfov_deg / 2.0))
    # Faster than this, the next sweep starts after the ground has moved more than one footprint:
    # strips beside the lane would pass unseen (2026-12-02).
    max_speed = 0.8 * along_m / MIN_SWEEP_PERIOD_S
    tilt = max(2.0, min(60.0, tilt))
    along = 2.0 * h * math.tan(math.radians(hfov_deg / 2.0))
    period = max(MIN_SWEEP_PERIOD_S, min(20.0, 0.8 * along / float(speed_mps)))
    swath = 2.0 * h * math.tan(math.radians(tilt + vfov_deg / 2.0))
    return dict(sweep_deg=round(tilt, 1), period_s=round(period, 1), swath_m=round(swath, 1),
                nadir_swath_m=round(2 * nadir, 1), covered=covered,
                fast_enough=float(speed_mps) <= max_speed + 1e-9, max_speed_mps=round(max_speed, 1))


def node(kind, children=None, **ports):
    return dict(type=kind, ports={k: str(v) for k, v in ports.items()},
                children=children or [])


def track_ports(o):
    """Ports of TrackTarget. The distance / record ports (2026-11-12) are only written when used, so a
    plain track mission still validates on a drone whose software does not know them yet."""
    ports = dict(lost_timeout_s=o['lost_timeout_s'], duration_s=o['track_duration_s'], timeout_s=1800)
    if float(o.get('track_distance_m') or 0) > 0:
        ports.update(distance_m=o['track_distance_m'], speed=o['approach_speed'])
    if float(o.get('track_record') or 0) > 0:
        ports.update(record=1)
    return ports


def mission(mode, points, swarm_id, target_id='delivery-zone-1', segment_ids=None,
            speed=.5, payload_confirmation='sensors'):
    if mode not in MODES:
        raise ValueError('Unknown mission template')
    if payload_confirmation not in ('sensors', 'operator'):
        raise ValueError('Unknown payload confirmation mode')
    # Operator-confirmed payloads have no physical release sensor, so the tree
    # reports the command outcome instead of claiming a verified release.
    outcome = 'ReportPayloadOutcome' if payload_confirmation == 'operator' else 'VerifyPayloadRelease'
    if not points:
        raise ValueError('At least one waypoint is required')
    if not swarm_id:
        raise ValueError('Common mission group ID is required')
    if segment_ids is not None and len(segment_ids) != len(points):
        raise ValueError('Segment IDs must match all waypoints')

    coverage = node('Sequence', name='CheckpointedCoverage', children=[
        node('SurveyWaypoint',
             segment_id=segment_ids[i] if segment_ids else 'leg_%d' % i,
             pose=';'.join(map(str, p)), speed=speed, timeout_s=120, swarm_id=swarm_id)
        for i, p in enumerate(points)])
    detection = mode in ('search_geotag', 'rescue_delivery', 'swarm_search', 'swarm_delivery')
    delivery = mode in ('rescue_delivery', 'swarm_delivery', 'waypoint_delivery')
    swarm = mode.startswith('swarm_')

    if swarm:
        coverage = node('SafetyGate', flag='SeparationSafe', children=[
            node('SafetyGate', flag='PeersFresh', children=[coverage])])

    if detection:
        response = [node('CheckpointCoverage'), node('PauseCoverage'), node('ConfirmHold'),
                    node('Timeout', msec=10000, children=[node('TrackPerson', timeout_s=9)]),
                    node('GeotagTarget')]
        if delivery:
            response += [
                node('AcquireAssignment', swarm_id=swarm_id),
                node('ApproachDeliveryZone', swarm_id=swarm_id, timeout_s=60),
                node('PauseCoverage'), node('ConfirmHold'), node('VerifyDeliveryZone'),
                node('Timeout', msec=8000, children=[
                    node('RetryUntilSuccessful', num_attempts=-1, children=[
                        node('Delay', delay_msec=100, children=[
                            node('StableFor', seconds=2, children=[node('SafeToRelease')])])])]),
                node('ReleasePayload', timeout_s=5), node(outcome),
                node('ReleaseAssignment', swarm_id=swarm_id)]
        response += [node('ReportObservation'), node('ResumeCoverage', timeout_s=60),
                     node('CompleteRescue')]
        incident = node('Sequence', children=[
            node('RescuePending'), node('ForceFailure', children=[node('Fallback', children=[
                node('Sequence', name='RescueResponse', children=response),
                node('Sequence', name='ObservationRecovery', children=[
                    node('PauseCoverage'), node('ConfirmHold'), node('ReportObservation'),
                    node('ResumeCoverage', timeout_s=60), node('CompleteRescue')])])])])
        coverage = node('ReactiveFallback', children=[incident, coverage])
    elif mode == 'waypoint_delivery':
        coverage = node('Sequence', children=[
            coverage, node('PauseCoverage'), node('ConfirmHold'),
            node('AcquireAssignment', target_id=target_id, swarm_id=swarm_id),
            node('VerifyDeliveryZone', target_id=target_id),
            node('Timeout', msec=8000, children=[
                node('RetryUntilSuccessful', num_attempts=-1, children=[
                    node('Delay', delay_msec=100, children=[
                        node('StableFor', seconds=2, children=[node('SafeToRelease')])])])]),
            node('ReleasePayload', target_id=target_id, timeout_s=5), node(outcome),
            node('ReleaseAssignment', target_id=target_id, swarm_id=swarm_id)])
    if mode == 'surveillance':
        coverage = node('Sequence', children=[coverage, node('ReportObservation')])

    flight = node('SafetyGate', flag='VehicleHealthy', children=[
        node('Sequence', name='FlightLifecycle', children=[
            node('Offboard', service_name='set_offboard_mode'),
            node('Arm', service_name='set_arming_state'),
            node('ManagedTakeoff', height=points[0][2], speed=TAKEOFF_SPEED_MPS),
            coverage,
            node('ManagedLand', speed=.5, timeout_s=LAND_TIMEOUT_S),
            node('Disarm', service_name='set_arming_state')])])
    ready = node('Timeout', msec=10000, children=[
        node('RetryUntilSuccessful', num_attempts=-1, children=[
            node('Delay', delay_msec=100, children=[node('VehicleHealthy')])])])
    return node('RecoverThenFail', children=[
        node('Sequence', children=[ready, flight]), node('RequestRecovery', timeout_s=15)])


def xml(tree, pretty=False):
    root = ET.Element('root', BTCPP_format='4', main_tree_to_execute='Mission')
    main = ET.SubElement(root, 'BehaviorTree', ID='Mission')

    def add(parent, entry):
        element = ET.SubElement(parent, entry['type'], entry.get('ports', {}))
        for child in entry.get('children', []):
            add(element, child)

    add(main, tree)
    # Compact on purpose: the tree travels over a low-rate telemetry radio and the route bundle
    # binds this exact text by checksum. Viewers lay it out themselves.
    if pretty:
        ET.indent(root)
    return ET.tostring(root, encoding='unicode')


def _coverage(points, swarm_id, segment_ids, speed):
    return node('Sequence', name='CheckpointedCoverage', children=[
        node('SurveyWaypoint',
             segment_id=segment_ids[i] if segment_ids else 'leg_%d' % i,
             pose=';'.join(map(str, p)), speed=speed, timeout_s=600, swarm_id=swarm_id)
        for i, p in enumerate(points)])


def _wait_for(flag, msec, period=200):
    return node('Timeout', name='WaitFor' + flag, msec=int(msec), children=[
        node('RetryUntilSuccessful', num_attempts=-1, children=[
            node('Delay', delay_msec=period, children=[node(flag)])])])


END_ACTIONS = ('RTL', 'LAND')
# A landing is the last safety step: its time limit only guards a landing that never ends. At its
# old 120 s a slow descent was cancelled in mid-air and the drone held position low (SITL
# 2026-10-31); a real failure still ends the landing at once. 300 s is the onboard runtime's
# limit for a short operation (600 s was refused: 'Invalid operation timeout') and covers 50 m at
# 0.17 m/s.
LAND_TIMEOUT_S = 300
# Climb speed of every take-off (2026-11-21). Aerostack2's own examples take off at 1.0 m/s. At 0.5 m/s
# (plus PX4's smooth-take-off ramp) the real drone sat light on its legs for several seconds, shook
# (vibration 8-10) and needed 11 s for the first 1.7 m; a pilot in Position mode just pushes the
# throttle and it leaves the ground at once.
TAKEOFF_SPEED_MPS = 1.0


def _sweep_ports(o):
    """SetGimbalSearch ports: pitch, plus the planned side sweep for a straight-down search."""
    # Never above level (2026-12-10, user: the camera must never face upward; -45 was too strict).
    ports = dict(pitch_deg=min(SEARCH_PITCH_CEILING_DEG, float(o['search_pitch_deg'])))
    if float(o.get('sweep_deg', -1)) >= 0 and float(o['search_pitch_deg']) <= -80:
        ports.update(sweep_deg=o['sweep_deg'], sweep_period_s=o['sweep_period_s'])
    return ports


def _end_steps(action, rtl_speed):
    """How the flight ends: fly home and land (RTL) or land where the aircraft is (LAND)."""
    if action not in END_ACTIONS:
        raise ValueError('End action must be RTL or LAND')
    land = node('ManagedLand', speed=.5, timeout_s=LAND_TIMEOUT_S)
    if action == 'LAND':
        return [land]
    return [node('ReturnToLaunch', speed=rtl_speed, timeout_s=900), land]


def _recovery(action, rtl_speed):
    """Mandatory recovery branch of RecoverThenFail; the operator only picks RTL or LAND."""
    steps = _end_steps(action, rtl_speed)
    return node('Fallback', name='Recovery', children=[
        node('Sequence', name='ReturnAndLand' if action == 'RTL' else 'LandInPlace', children=steps),
        node('RequestRecovery', timeout_s=15)])


def _takeoff_steps(height):
    # A freshly started runner can lose the first service response during DDS discovery;
    # offboard and arm requests are idempotent, so retry them a few times.
    return [node('RetryUntilSuccessful', num_attempts=3, children=[
                node('Offboard', service_name='set_offboard_mode')]),
            node('RetryUntilSuccessful', num_attempts=3, children=[
                node('Arm', service_name='set_arming_state')]),
            node('ManagedTakeoff', height=height, speed=TAKEOFF_SPEED_MPS, timeout_s=90)]


def _search_area(area):
    return node('SetSearchArea', area=';'.join('%g,%g' % (round(x, 1), round(y, 1)) for x, y in area),
                timeout_s=5)


def _wrap_flight(steps, emergency, rtl_speed):
    """Mandatory safety shell: wait healthy -> SafetyGate(VehicleHealthy)[lifecycle], recovery."""
    flight = node('SafetyGate', flag='VehicleHealthy', children=[
        node('Sequence', name='FlightLifecycle', children=steps)])
    return node('RecoverThenFail', children=[
        node('Sequence', children=[_wait_for('VehicleHealthy', 10000, 100), flight]),
        _recovery(emergency, rtl_speed)])


def vision_mission(mode, points, swarm_id, segment_ids=None, speed=.5, fleet_size=1,
                   area=None, stations=None, finish='RTL', emergency='RTL', **options):
    """Behaviour trees for the five A8-tracker missions.

    Structure shared by all of them:
      RecoverThenFail
        Sequence: wait VehicleHealthy -> SafetyGate(VehicleHealthy)[ lifecycle ]
        recovery: Fallback[ ReturnToLaunch -> ManagedLand , RequestRecovery (hold) ]
      lifecycle: Offboard, Arm, ManagedTakeoff, [mesh check], [gimbal search pose,
                 vision check], <mission body>, ReturnToLaunch, ManagedLand, Disarm
    """
    if mode not in VISION_MODES:
        raise ValueError('Unknown mission template')
    if not points:
        raise ValueError('At least one waypoint is required')
    if not swarm_id:
        raise ValueError('Common mission group ID is required')
    if segment_ids is not None and len(segment_ids) != len(points):
        raise ValueError('Segment IDs must match all waypoints')
    o = dict(VISION_DEFAULTS)
    o.update({k: v for k, v in options.items() if v is not None})
    swarm = fleet_size > 1
    coverage = _coverage(points, swarm_id, segment_ids, speed)
    if swarm:
        coverage = node('SafetyGate', flag='SeparationSafe', children=[
            node('SafetyGate', flag='PeersFresh', children=[coverage])])
    search_pose = node('ForceSuccess', children=[
        node('SetGimbalSearch', timeout_s=6, **_sweep_ports(o))])
    release = node('ReleaseTargetLock', suppress_s=o['suppress_s'], timeout_s=5)

    if mode == 'human_orbit':
        # Watch, not survey: fly to this aircraft's station inside the area, hold and sweep
        # yaw for search_time_s. A person inside the area pre-empts the watch. ScanArea knows
        # the planned station (pose) and, in a fleet, the stations it may move the watch to
        # when a peer's orbit covers it (area; see watch.py).
        scan = dict(duration_s=o['search_time_s'], yaw_rate_dps=o['scan_rate_dps'],
                    timeout_s=min(1800, int(o['search_time_s']) + 60),
                    pose=';'.join(map(str, points[-1])), speed=speed,
                    segment_id=segment_ids[-1] if segment_ids else 'leg_%d' % (len(points) - 1))
        if swarm and stations:
            scan['area'] = stations
        coverage = node('Sequence', name='WatchArea', children=[coverage, node('ScanArea', **scan)])

    if mode == 'human_track_rtl':
        body = node('ReactiveFallback', name='SearchThenTrack', children=[
            node('Sequence', name='TrackPerson', children=[
                node('HumanDetected'), node('PauseCoverage', timeout_s=15),
                node('ForceSuccess', children=[
                    node('TrackTarget', **track_ports(o))])]),
            coverage])
    elif mode == 'human_orbit':
        body = node('ReactiveFallback', name='SearchThenOrbit', children=[
            node('Sequence', name='OrbitPerson', children=[
                node('HumanDetected'), node('PauseCoverage', timeout_s=15),
                node('ForceSuccess', children=[node('Sequence', children=[
                    node('OrbitTarget', radius_m=o['orbit_radius_m'], laps=o['orbit_laps'],
                         speed=o['orbit_speed'], lost_timeout_s=o['lost_timeout_s'], timeout_s=1200),
                    release])])]),
            coverage])
    elif mode in ('human_geotag_resume', 'human_geotag_drop_resume'):
        response = [node('CheckpointCoverage'), node('PauseCoverage', timeout_s=15),
                    node('ApproachOverhead', speed=o['approach_speed'],
                         lost_timeout_s=o['lost_timeout_s'], timeout_s=240),
                    node('GeotagOverhead', timeout_s=5)]
        if mode == 'human_geotag_drop_resume':
            response.append(node('ForceSuccess', name='DropIfLoaded', children=[
                node('Sequence', children=[
                    node('PayloadAvailable'),
                    node('Timeout', msec=10000, children=[
                        node('RetryUntilSuccessful', num_attempts=-1, children=[
                            node('Delay', delay_msec=100, children=[
                                node('StableFor', seconds=1, children=[node('OverheadTarget')])])])]),
                    node('DropPayload', timeout_s=30),   # may descend into the drop window first
                    node('ReportPayloadOutcome', timeout_s=5)])]))
        response += [release, search_pose, node('ResumeCoverage', timeout_s=300),
                     node('CompleteRescue')]
        incident = node('Sequence', name='PersonIncident', children=[
            node('HumanDetected'), node('ForceFailure', children=[node('Fallback', children=[
                node('Sequence', name='GeotagResponse', children=response),
                node('Sequence', name='LostPersonRecovery', children=[
                    node('PauseCoverage', timeout_s=15), release, search_pose,
                    node('ReportObservation'), node('ResumeCoverage', timeout_s=300),
                    node('CompleteRescue')])])])])
        body = node('ReactiveFallback', name='SearchAndGeotag', children=[incident, coverage])
    else:  # swarm_coverage
        body = coverage

    steps = _takeoff_steps(points[0][2])
    if swarm:
        steps.append(_wait_for('PeersFresh', o['mesh_wait_s'] * 1000))
    if mode != 'swarm_coverage':
        steps += [search_pose, _wait_for('VisionHealthy', 10000)]
        if area:
            # Only people standing inside the KML area count as detections.
            steps.append(_search_area(area))
    steps.append(body)
    drops = mode == 'human_geotag_drop_resume' and swarm
    if swarm and o.get('help_lanes') and mode != 'human_orbit':
        # Help first, then deliver (user, 2026-12-05): after its own lanes a drone helps a slower drone's
        # lanes; only when no lanes are left does it deliver its packages to the open geotags. Who takes
        # which person is the fleet-wide soonest-arrival assignment (swarm agent, work.cpp), which already
        # counts drones that are still flying lanes, so a person next to a busy drone waits for it.
        incident = body['children'][0] if body['type'] == 'ReactiveFallback' else None
        steps.append(help_step(o, speed, incident))
        if drops:
            steps.append(delivery_tail(o, name='AfterHelpDeliverToOpenGeotags'))
    elif drops:
        steps.append(delivery_tail(o))
    steps += [*_end_steps(finish, o['rtl_speed']), node('Disarm', service_name='set_arming_state')]
    return _wrap_flight(steps, emergency, o['rtl_speed'])


def encode_lanes(fleet_lanes):
    """Every drone's planned waypoints as the HelpRemainingLanes port: "drone0:x,y,z;x,y,z|drone1:..."
    (waypoint i of a drone; lane N = waypoints 2N -> 2N+1, segment ids leg_N_start / leg_N_end)."""
    return '|'.join('%s:%s' % (drone, ';'.join(','.join('%.2f' % float(v) for v in pose[:3]) for pose in poses))
                    for drone, poses in sorted(fleet_lanes.items()) if poses)


def help_step(o, speed, incident=None):
    """Cooperative swarm phase 3 (2026-12-04): after its own lanes (and the deliveries open right now),
    the drone helps a slower drone: the swarm agent chooses whose remaining lanes to split and the
    owner agrees over the mesh; this drone then flies the far half of them (approved legs of the
    owner's plan, in every signed plan as fleet_lanes). People found on the way are answered as on
    its own lanes (the same incident branch first). Nothing to help ends the step normally.

      ReactiveFallback HelpLanesAndGeotag [ <incident>, HelpRemainingLanes (lanes, speed) ]
    """
    help_node = node('HelpRemainingLanes', lanes=o['help_lanes'], speed=speed, timeout_s=1800)
    if incident is None:
        return help_node
    return node('ReactiveFallback', name='HelpLanesAndGeotag', children=[copy.deepcopy(incident), help_node])


def delivery_tail(o, wait_s=None, name='AfterLanesDeliverToOpenGeotags'):
    """Cooperative swarm phase 2 (2026-12-04): after its own lanes, a search drone that still has
    packages delivers to OPEN geotags of ANY drone of the fleet (no drop yet, not being served), one
    after the other while packages last, then returns. Which person it takes comes from the work
    picker in swarm_agent (the soonest free drone with packages and battery; more packages wins a
    near-tie), so two drones never serve the same person. No open geotag within airborne_wait_s, or
    no package left, ends the tail normally. A failed delivery does not stop the return: the drone
    flies home and the mission result reports "delivery not done: <reason>" (C++ tree runner).

      ForceSuccess AfterLanesDeliverToOpenGeotags
        KeepRunningUntilFailure
          Sequence DeliverWhilePackagesLeft
            PayloadAvailable, AcquireTarget (airborne_wait_s),
            RetryUntilSuccessful x3 [ Sequence DeliverToTarget [ FlyToTarget (delivery_speed), DropAtTarget ] ]
    """
    speed = float(o['delivery_speed'])
    if not 0 < speed <= MAX_DELIVERY_SPEED_MPS:
        raise ValueError('Delivery speed must be in (0, %g] m/s' % MAX_DELIVERY_SPEED_MPS)
    airborne = float(o['airborne_wait_s'] if wait_s is None else wait_s)
    if not 10 <= airborne <= 1800:
        raise ValueError('In-air wait for the next person must be 10..1800 s')
    deliver = node('RetryUntilSuccessful', num_attempts=3, children=[
        node('Sequence', name='DeliverToTarget', children=[
            node('FlyToTarget', speed=speed, timeout_s=600), node('DropAtTarget', timeout_s=30)])])
    return node('ForceSuccess', name=name, children=[
        node('KeepRunningUntilFailure', children=[
            node('Sequence', name='DeliverWhilePackagesLeft', children=[
                node('PayloadAvailable'), node('AcquireTarget', timeout_s=int(airborne)), deliver])])])


def delivery_mission(height, swarm_id, fleet_size=1, emergency='RTL', finish='RTL', **options):
    """Mission 7 delivery drone (2026-11-01). No lanes: on the ground it waits for a person the
    search drones geotagged (heard over the mesh) that nobody else serves, claims the nearest one
    (two delivery drones never take the same person: the claim rule in vision_ops), then takes
    off, flies over the person, drops once, returns and lands. The usual safety shell applies.

      RecoverThenFail
        Sequence: wait VehicleHealthy -> SafetyGate(VehicleHealthy)[ lifecycle ]
        recovery: Fallback[ ReturnToLaunch -> ManagedLand , RequestRecovery (hold) ]
        (AcquireTarget, on the ground, runs first, outside the SafetyGate; nobody to serve within
         delivery_wait_s ends the mission without taking off, as a success)
      lifecycle: Offboard, Arm, ManagedTakeoff, [mesh check],
                 ForceSuccess[ KeepRunningUntilFailure[ Sequence[
                     Retry x3 [ FlyToTarget, DropAtTarget ],
                     PayloadAvailable,                         # packages left on board?
                     AcquireTarget (in the air, airborne_wait_s) ] ] ],
                 ReturnToLaunch, ManagedLand, Disarm
    Several packages (2026-11-01): after each drop the drone takes the next person nobody serves,
    until its packages are used up or nobody new is geotagged within airborne_wait_s; then it
    returns and lands.
    """
    if not swarm_id:
        raise ValueError('Common mission group ID is required')
    if not 1 <= float(height) <= 50:
        raise ValueError('Delivery height must be 1..50 m')
    o = dict(VISION_DEFAULTS)
    o.update({k: v for k, v in options.items() if v is not None and k in VISION_DEFAULTS})
    wait = float(o['delivery_wait_s'])
    if not 10 <= wait <= 1800:
        raise ValueError('Delivery wait must be 10..1800 s')
    speed = float(o['delivery_speed'])
    if not 0 < speed <= MAX_DELIVERY_SPEED_MPS:
        raise ValueError('Delivery speed must be in (0, %g] m/s' % MAX_DELIVERY_SPEED_MPS)
    airborne = float(o['airborne_wait_s'])
    if not 10 <= airborne <= 1800:
        raise ValueError('In-air wait for the next person must be 10..1800 s')
    steps = _takeoff_steps(float(height))
    if fleet_size > 1:
        steps.append(_wait_for('PeersFresh', o['mesh_wait_s'] * 1000))
    # A drop refused (not yet steady over the target) is tried again after re-centring; a release
    # already sent is never repeated (one-shot payload journal).
    deliver = node('RetryUntilSuccessful', num_attempts=3, children=[
        node('Sequence', name='DeliverToTarget', children=[
            node('FlyToTarget', speed=speed, timeout_s=600),
            node('DropAtTarget', timeout_s=30)])])
    steps.append(node('ForceSuccess', children=[node('KeepRunningUntilFailure', children=[
        node('Sequence', name='DeliverWhilePackagesLeft', children=[
            deliver, node('PayloadAvailable'), node('AcquireTarget', timeout_s=int(airborne))])])]))
    steps += [*_end_steps(finish, o['rtl_speed']), node('Disarm', service_name='set_arming_state')]
    tree = _wrap_flight(steps, emergency, o['rtl_speed'])
    # The wait for a target is on the ground, BEFORE the flight safety gate: a short data gap
    # while parked must not cancel it (SITL 2026-11-01: a start-up readiness blip failed a
    # delivery drone that had not even taken off). The gate applies from take-off on.
    # Nobody left to serve within the wait (the other delivery drones took everyone) is a normal
    # end, not a failure: Fallback[ Inverter[AcquireTarget] -> done, no take-off ; fly ].
    flight = tree['children'][0]
    tree['children'][0] = node('Fallback', name='DeliverIfSomeoneIsLeft', children=[
        node('Inverter', children=[node('AcquireTarget', timeout_s=int(wait))]), flight])
    return tree

