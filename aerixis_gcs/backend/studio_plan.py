"""Fly a BT Studio tree (2026-12-04, BT Studio S3 + S4).

A studio tree keeps BLOCKS where only the planner knows the details for each drone:

  SearchMyLanes     this drone's search legs (with the fleet's separation gates)
  WatchMyStation    the leg to this drone's watch station + the slow-turn watch (duration_s, yaw_rate_dps)
  SearchAreaFilter  only people inside the KML area count
  WaitForFleet      wait for the mesh (removed when one drone flies)
  SearchCameraPose  gimbal pitch + side sweep planned from the camera, height, spacing and speed

Planning runs the SAME planner as every other mission first (lane split, route bundles, origin, region,
camera sweep, delivery layer), for a fleet where a drone whose tree has lanes or a station is a search
drone and any other drone gets no lanes. Then each drone's studio tree gets its blocks replaced by the
pieces of the tree the planner made for that very drone, and its take-off height set to the planned one
(search height, or the delivery layer for a drone without lanes). So a studio copy of mission 3 flies
exactly mission 3's tree. Each route bundle is then bound to the final tree again as the planner does
(XML checksum, drop permission) and checked with the drone's own rules before it goes to Upload: the
route-bundle check (validate_route_bundle) and the safety shell (tree_shell = the drone's C++ rule).
"""
from collections import Counter
import copy
import hashlib
import xml.etree.ElementTree as ET

import planner_bridge
import tree_shell

BLOCKS = ('SearchMyLanes', 'WatchMyStation', 'SearchAreaFilter', 'WaitForFleet', 'SearchCameraPose')
# Nodes the planner places itself: in a studio tree they come only from blocks.
PLANNED_ONLY = {'SurveyWaypoint': 'Search my lanes', 'ScanArea': 'Watch my station'}
VISION = {'HumanDetected', 'ApproachOverhead', 'GeotagOverhead', 'OrbitTarget', 'TrackTarget', 'TrackPerson',
          'DropPayload', 'VisionHealthy', 'TargetLocked', 'OverheadTarget', 'ReleaseTargetLock', 'SetGimbalSearch',
          'SearchCameraPose', 'SearchAreaFilter', 'WatchMyStation'}
DROPS = {'DropPayload', 'DropAtTarget', 'ReleasePayload'}
_GENERIC = {'Action', 'Condition', 'Decorator', 'Control'}


def parse(xml):
    """BT XML -> planner-style node dicts {type, ports (name included, attribute order kept), children}."""
    root = ET.fromstring(xml)
    main = root.get('main_tree_to_execute')
    trees = root.findall('BehaviorTree')
    tree = next((t for t in trees if t.get('ID') == main), trees[0] if trees else None)
    if tree is None or len(tree) != 1:
        raise ValueError('The tree needs one main BehaviorTree with one root node')

    def walk(e):
        kind = e.get('ID') if e.tag in _GENERIC and e.get('ID') else e.tag
        ports = {k: v for k, v in e.attrib.items() if not (e.tag in _GENERIC and k == 'ID')}
        return dict(type=kind, ports=ports, children=[walk(c) for c in e])
    return walk(tree[0])


def _walk(n):
    yield n
    for c in n['children']:
        yield from _walk(c)


def _find(n, pred):
    return next((x for x in _walk(n) if pred(x)), None)


def _takeoff(n):
    return _find(n, lambda x: x['type'] == 'ManagedTakeoff')


def describe(root):
    """What a studio tree needs from the planner (and problems that stop it from being planned)."""
    kinds = Counter(x['type'] for x in _walk(root))
    problems = []
    for block in ('SearchMyLanes', 'WatchMyStation'):
        if kinds[block] > 1:
            problems.append('"%s" may appear only once in a tree' % block)
    if kinds['SearchMyLanes'] and kinds['WatchMyStation']:
        problems.append('A tree either searches lanes or watches a station, not both')
    for kind, block in PLANNED_ONLY.items():
        if kinds[kind]:
            problems.append('%s is placed by the planner: use the "%s" block' % (kind, block))
    return dict(lanes=bool(kinds['SearchMyLanes']), watch=bool(kinds['WatchMyStation']),
                vision=bool(VISION & set(kinds)), drops=sorted(DROPS & set(kinds)),
                blocks=sorted(b for b in BLOCKS if kinds[b]), problems=problems)


def _pieces(planned_xml):
    """The planner-made parts of one drone's planned tree that blocks stand for."""
    t = parse(planned_xml)
    name = lambda x, n: x['ports'].get('name') == n
    holds = lambda x, n: _find(x, lambda y: name(y, n)) is not None
    lanes = _find(t, lambda x: x['type'] == 'SafetyGate' and x['ports'].get('flag') == 'SeparationSafe'
                  and holds(x, 'CheckpointedCoverage')) or _find(t, lambda x: name(x, 'CheckpointedCoverage'))
    watch = _find(t, lambda x: name(x, 'WatchArea'))
    return dict(lanes=lanes, watch=watch,
                area=_find(t, lambda x: x['type'] == 'SetSearchArea'),
                fleet=_find(t, lambda x: x['type'] == 'Timeout' and name(x, 'WaitForPeersFresh')),
                camera=_find(t, lambda x: x['type'] == 'ForceSuccess' and len(x['children']) == 1
                             and x['children'][0]['type'] == 'SetGimbalSearch'),
                takeoff=_takeoff(t),
                help=_find(t, lambda x: x['type'] == 'HelpRemainingLanes'))


def expand(root, pieces):
    """Replace the blocks of a studio tree with the planner's pieces for this drone."""
    def piece(block, n):
        if block == 'WatchMyStation':
            watch = copy.deepcopy(pieces['watch'])
            if watch is None:
                raise ValueError('"Watch my station" needs a planned watch station for this drone')
            scan = next(c for c in watch['children'] if c['type'] == 'ScanArea')
            duration = float(n['ports'].get('duration_s', scan['ports'].get('duration_s', 600)))
            rate = float(n['ports'].get('yaw_rate_dps', scan['ports'].get('yaw_rate_dps', 12)))
            if not 30 <= duration <= 1740 or not 0 < rate <= 90:
                raise ValueError('"Watch my station": duration 30..1740 s and turn rate 0..90 deg/s')
            scan['ports'].update(duration_s=str(duration), yaw_rate_dps=str(rate), timeout_s=str(min(1800, int(duration) + 60)))
            return watch
        key = dict(SearchMyLanes='lanes', SearchAreaFilter='area', WaitForFleet='fleet', SearchCameraPose='camera')[block]
        if pieces[key] is None:
            if block == 'WaitForFleet':
                return None          # one drone: nobody to wait for
            if block == 'SearchCameraPose':
                return dict(type='ForceSuccess', ports={}, children=[dict(type='SetGimbalSearch',
                            ports=dict(timeout_s='6', pitch_deg='-45.0'), children=[])])
            raise ValueError('"%s" has nothing to fill in for this drone (no lanes planned for it)' % block)
        return copy.deepcopy(pieces[key])

    def rec(n):
        if n['type'] == 'HelpRemainingLanes' or (n['type'] == 'ReactiveFallback' and n['ports'].get('name') == 'HelpLanesAndGeotag'):
            # Phase 3: every drone's lanes and the plan speed come from the planner's own help step. Only
            # one drone searching lanes: nobody to help, the step is left out (like "Wait for the fleet").
            if pieces.get('help') is None:
                return []
            if n['type'] == 'HelpRemainingLanes':
                return [copy.deepcopy(pieces['help'])]
        if n['type'] in BLOCKS:
            p = piece(n['type'], n)
            return [p] if p else []
        kids = [k for c in n['children'] for k in rec(c)]
        if n['children'] and not kids:
            # A block that disappeared was this decorator's / control's only child.
            kids = [dict(type='AlwaysSuccess', ports={}, children=[])]
        return [dict(type=n['type'], ports=dict(n['ports']), children=kids)]
    out = rec(root)
    if len(out) != 1:
        raise ValueError('The tree root cannot be a block')
    return out[0]


def plan(request, store):
    """POST /api/plan/kml with template 'studio' -> the same result shape as the planner's."""
    mission = planner_bridge._load()
    import as2_rescue_planner.bundle as bundle
    import as2_rescue_planner.trees as trees
    chosen = request.get('studio') or {}
    records = {t['id']: t for t in store.trees()}
    fleet = [dict(e) for e in request.get('fleet') or [] if isinstance(e, dict)]
    if not fleet:
        raise ValueError('Fleet must contain at least one aircraft')
    default = chosen.get('default')
    per_drone = chosen.get('trees') or {}
    roots, names, info = {}, {}, {}
    for entry in fleet:
        drone = entry.get('drone_id')
        tree_id = per_drone.get(drone) or default
        rec = records.get(tree_id)
        if not rec:
            raise ValueError('%s: the studio tree to fly is not saved on this GCS' % drone)
        verdict = tree_shell.check_xml(rec['xml'])
        if not verdict['ok']:
            raise ValueError('%s: "%s" has %d problem(s); fix it in the studio first' % (drone, rec['name'], len(verdict['errors'])))
        roots[drone], names[drone] = parse(rec['xml']), rec['name']
        info[drone] = describe(roots[drone])
        if info[drone]['problems']:
            raise ValueError('%s: "%s": %s' % (drone, rec['name'], '; '.join(info[drone]['problems'])))
    if not any(i['lanes'] or i['watch'] for i in info.values()):
        raise ValueError('At least one drone\'s tree needs "Search my lanes" or "Watch my station"')
    if any(i['lanes'] for i in info.values()) and any(i['watch'] for i in info.values()):
        raise ValueError('In one plan the drones either search lanes or watch stations, not both')
    watching = any(i['watch'] for i in info.values())
    searchers = [d for d, i in info.items() if i['lanes'] or i['watch']]
    others = [d for d in info if d not in searchers]
    camera = any(i['vision'] for i in info.values()) or bool(others)
    # The planner's own plan for this fleet: lanes/stations for the search drones, an empty route and
    # the delivery layer for the others. Its trees are only a source of planned pieces.
    base = {k: v for k, v in request.items() if k not in ('studio', 'features', 'template')}
    base.update(template='custom', features=dict(camera=camera, payload=False, type='watch' if watching else 'coverage',
                detect=camera, geotag=camera and not watching, orbit=watching, drop=False, resume=not watching,
                finish='RTL', emergency=request.get('emergency_action') or 'RTL'))
    base['fleet'] = [dict({k: v for k, v in e.items() if k not in ('features', 'role')},
                          **({'role': 'delivery'} if others and e.get('drone_id') in others else
                             {'role': 'search'} if others else {})) for e in fleet]
    result = mission.plan_mission(base)
    result.update(template='studio', features=None, studio=dict(trees=names,
        blocks={d: i['blocks'] for d, i in info.items()}, uses_camera={d: i['vision'] for d, i in info.items()}))
    if not result['complete']:
        return result
    xmls, reasons = {}, []
    for item in result['bundles']:
        drone = item['drone_id']
        pieces = _pieces(result['xml'][drone])
        tree = expand(roots[drone], pieces)
        takeoff, planned = _takeoff(tree), pieces['takeoff']
        if takeoff is not None and planned is not None:
            takeoff['ports']['height'] = planned['ports']['height']
        text = trees.xml(tree)
        verdict = tree_shell.check_xml(text)
        if not verdict['ok']:
            reasons.append('%s: %s' % (drone, verdict['errors'][0]['message']))
            continue
        drops = info[drone]['drops']
        item.update(xml_sha256=hashlib.sha256(text.encode()).hexdigest(),
                    delivery_policy=dict(drop_mode='overhead' if drops else 'beside', overhead_authorized=bool(drops),
                                         planned_waypoint=False,
                                         target_id='geotag' if 'DropAtTarget' in drops else request.get('target_id') or 'delivery-zone-1'))
        item['bundle_sha256'] = bundle.body_checksum({k: v for k, v in item.items() if k != 'bundle_sha256'})
        try:
            mission.validate_route_bundle(item, drone, text)     # the drone's own check at upload
        except ValueError as exc:
            reasons.append('%s: %s' % (drone, exc))
            continue
        xmls[drone] = text
    result['xml'] = xmls
    result['manifest']['artifacts'] = [dict(drone_id=b['drone_id'], bundle_sha256=b['bundle_sha256'], xml_sha256=b['xml_sha256'])
                                       for b in result['bundles']]
    if reasons:
        result.update(complete=False, reason='; '.join(reasons))
    return result
