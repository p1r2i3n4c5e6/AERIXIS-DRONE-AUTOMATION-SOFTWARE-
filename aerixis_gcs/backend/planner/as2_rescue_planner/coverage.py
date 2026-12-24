"""Boustrophedon coverage generation and deterministic fleet partitioning.

Two properties matter here and are enforced rather than assumed:

* Determinism. The same region and the same fleet always produce byte-identical
  assignments, so a preview cannot disagree with the uploaded plan.
* Workload balance is by estimated flight distance, not by area alone, because
  turn overhead and corridor length differ between partitions.
"""
import hashlib
import json
import math
import re

from .geometry import PlannerRegion

DEFAULT_SPACING_M = 10.0
DEFAULT_CORRIDOR_M = 2.5      # 2026-11-11: the fleet separation (was 5 m)
MIN_SPACING_M = 1.0
MAX_SPACING_M = 200.0
# Lane ends stay this far inside the area edge (2026-11-13). Ends exactly on the edge are a
# millimetre outside after the waypoints are rounded, and a drone that stops a few centimetres
# past a lane end is then outside: the onboard route check (rightly) refuses the next leg when it
# runs along the edge without coming back in (SIH, "around the drones" 50 m: Route refused:
# Requested transit crosses outside/excluded area). Short lanes give up at most a quarter of their
# length at each end.
# 3 m (was 1 m, 2026-12-04 SITL): with AI avoidance on, a lane end is handed over while the drone still
# moves, and the drone ran 3-5 m past it; 1 m inside the edge put it outside the area and the route check
# ended the search ("Avoidance detour left the planning area"). AI avoidance can be switched on during a
# mission, so every plan keeps this room. The camera still sees the last 3 m before the turn (-45 deg:
# 5-27 m ahead; straight down: about +-4.6 m along the track at 12 m).
EDGE_MARGIN_M = 3.0


def _line_segments(line_y, region, shell):
    """Intersect a horizontal lane with the region, returning usable x spans.

    ``shell`` is supplied separately because during a rotated sweep the ring is
    expressed in rotated coordinates while ``region`` is the original object.
    """
    crossings = []
    count = len(shell)
    for index in range(count):
        x1, y1 = shell[index]
        x2, y2 = shell[(index + 1) % count]
        if (y1 > line_y) != (y2 > line_y):
            crossings.append((x2 - x1) * (line_y - y1) / (y2 - y1) + x1)
    crossings.sort()
    spans = []
    for index in range(0, len(crossings) - 1, 2):
        left, right = crossings[index], crossings[index + 1]
        if right - left <= 1e-6:
            continue
        # Sample the span so holes and exclusions genuinely break the lane. A run ends at its
        # last sample inside the area, never at the first sample inside a hole.
        samples = max(3, int((right - left) / 2.0) + 1)
        run_start = last_inside = None
        for step in range(samples + 1):
            x = left + (right - left) * step / samples
            # The first and last samples lie exactly on the edge: test a hair inside it.
            probe = x + 1e-6 if step == 0 else x - 1e-6 if step == samples else x
            if region.contains((probe, line_y)):
                if run_start is None:
                    run_start = x
                last_inside = x
            elif run_start is not None:
                if last_inside - run_start > 1e-6:
                    spans.append((run_start, last_inside))
                run_start = None
        if run_start is not None and last_inside - run_start > 1e-6:
            spans.append((run_start, last_inside))
    # Keep every lane end inside the edge (EDGE_MARGIN_M), so a small overshoot at a lane end
    # still leaves the drone inside the area for the leg to the next lane.
    inset = []
    for left, right in spans:
        margin = min(EDGE_MARGIN_M, (right - left) / 4.0)
        inset.append((left + margin, right - margin))
    return inset


def generate_lanes(region, spacing_m=DEFAULT_SPACING_M, heading_deg=0.0):
    """Sweep parallel lanes over the region and return them in traversal order.

    Lanes are generated in a rotated frame so a caller can align coverage with a
    shore, road or channel. The result is always ordered in a boustrophedon
    (alternating direction) sequence to avoid dead-heading between rows.
    """
    if not isinstance(region, PlannerRegion):
        raise ValueError('A validated PlannerRegion is required')
    if not isinstance(spacing_m, (int, float)) or isinstance(spacing_m, bool):
        raise ValueError('Lane spacing must be a number')
    if not MIN_SPACING_M <= spacing_m <= MAX_SPACING_M:
        raise ValueError('Lane spacing must be between %g and %g m' % (MIN_SPACING_M, MAX_SPACING_M))
    if not isinstance(heading_deg, (int, float)) or not math.isfinite(heading_deg):
        raise ValueError('Coverage heading must be a finite angle')

    angle = math.radians(heading_deg)
    cos_a, sin_a = math.cos(angle), math.sin(angle)

    def rotate(point):
        return (point[0] * cos_a + point[1] * sin_a, -point[0] * sin_a + point[1] * cos_a)

    def unrotate(point):
        return (point[0] * cos_a - point[1] * sin_a, point[0] * sin_a + point[1] * cos_a)

    corners = [rotate(corner) for corner in
               [(region.bounds()[0], region.bounds()[1]), (region.bounds()[2], region.bounds()[1]),
                (region.bounds()[2], region.bounds()[3]), (region.bounds()[0], region.bounds()[3])]]
    low = min(point[1] for point in corners)
    high = max(point[1] for point in corners)

    # Containment is tested through the same transform, so the rotated shell must
    # be available for lane intersection as well.
    rotated_shell = [rotate(point) for point in region.shell]

    class Rotated:
        shell = rotated_shell
        bounds = lambda self: (min(p[0] for p in corners), low, max(p[0] for p in corners), high)

        def contains(self, point):
            return region.contains(unrotate(point))

    rotated = Rotated()
    rows = int(math.floor((high - low) / spacing_m)) + 1
    if rows > 100000:
        raise ValueError('Coverage spacing produces an unreasonable number of lanes')

    lanes = []
    index = 0
    y = low + spacing_m / 2.0
    while y <= high + 1e-9:
        spans = _line_segments(y, rotated, rotated.shell)
        # Alternating rows travel in opposite directions, so the span itself is
        # reversed: start/end and the stored length must stay mutually consistent.
        if index % 2:
            spans = [(right, left) for left, right in reversed(spans)]
        for left, right in spans:
            lanes.append({'index': len(lanes), 'row': index,
                          'start': unrotate((left, y)), 'end': unrotate((right, y)),
                          'length_m': abs(right - left)})
        index += 1
        y = low + spacing_m / 2.0 + index * spacing_m
    return lanes


def _convex_hull(points):
    points = sorted(set((float(x), float(y)) for x, y in points))
    if len(points) <= 2:
        return points
    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(p)
        return out
    lower, upper = half(points), half(reversed(points))
    return lower[:-1] + upper[:-1]


def long_side_heading(region):
    """Lane heading (deg, same convention as ``heading_deg``) along the long side of the area.

    2026-12-12 (mission 43, operator: "zig-zag, not proper lanes"): the default heading 0 ran east-west
    lanes across a rectangle drawn at -22 deg, so every lane started and ended somewhere else and the drone
    flew diagonal hops along the edge between lanes. The smallest rectangle around the area (one side on a
    hull edge) gives the area's own direction; lanes run along its longer side, so a drawn rectangle is
    covered by full-length lanes parallel to its edges with the fewest turns."""
    hull = _convex_hull(region.shell)
    best = None
    for index in range(len(hull)):
        a, b = hull[index], hull[(index + 1) % len(hull)]
        edge = math.atan2(b[1] - a[1], b[0] - a[0])
        if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-6:
            continue
        c, s = math.cos(edge), math.sin(edge)
        along = [p[0] * c + p[1] * s for p in hull]
        across = [-p[0] * s + p[1] * c for p in hull]
        length, width = max(along) - min(along), max(across) - min(across)
        area = length * width
        angle = edge if length >= width else edge + math.pi / 2.0
        heading = math.degrees(angle)
        heading = (heading + 90.0) % 180.0 - 90.0     # a lane has no direction: keep -90 .. 90
        if heading <= -90.0 + 1e-9:
            heading += 180.0
        key = (round(area, 6), round(abs(heading), 6))
        if best is None or key < best[0]:
            best = (key, round(heading, 3))
    return 0.0 if best is None else best[1]


def _chain(lanes, first):
    """Nearest-endpoint chaining after a given first lane (oriented)."""
    route = [first]
    remaining = [lane for lane in lanes if lane['index'] != first['index']]
    current = first['end']
    while remaining:
        chosen = min(remaining, key=lambda lane: (min(math.dist(current, lane['start']),
                                                      math.dist(current, lane['end'])), lane['index']))
        if math.dist(current, chosen['end']) < math.dist(current, chosen['start']):
            chosen = dict(chosen, start=chosen['end'], end=chosen['start'])
        route.append(chosen)
        remaining = [lane for lane in remaining if lane['index'] != chosen['index']]
        current = chosen['end']
    return route


def plan_route(lanes, start=None):
    """Order lanes by nearest-endpoint chaining, optionally from the drone's position.

    A lane may be traversed in either direction, so a reversed copy records the
    swapped endpoints.

    With ``start`` (2026-12-12, operator: "make the starting point near the drone") the route begins
    at one end of the sweep - a lane of the first or the last row, flown from either of its ends - and
    the choice is the one with the shortest flight from the drone through every lane. Starting at the
    lane nearest the drone instead could begin in the middle of the area and fly back across it.
    """
    if not lanes:
        return []
    if start is None:
        first = min(lanes, key=lambda lane: (lane['row'], lane['index']))
        return _chain(lanes, first)
    rows = [lane['row'] for lane in lanes]
    ends = [lane for lane in lanes if lane['row'] in (min(rows), max(rows))]
    best = None
    for lane in ends:
        for first in (lane, dict(lane, start=lane['end'], end=lane['start'])):
            route = _chain(lanes, first)
            cost = route_length(route, start)
            key = (round(cost, 6), first['index'], first['start'])
            if best is None or key < best[0]:
                best = (key, route)
    return best[1]


def route_length(route, start=None):
    total = 0.0
    current = start
    for lane in route:
        if current is not None:
            total += math.dist(current, lane['start'])
        total += lane['length_m']
        current = lane['end']
    return total


def _capability_error(aircraft, spacing_m):
    if not isinstance(aircraft, dict):
        raise ValueError('Each aircraft must be a capability mapping')
    identifier = aircraft.get('drone_id')
    if not isinstance(identifier, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]{0,63}',identifier):
        raise ValueError('Each aircraft needs a drone_id')
    endurance = aircraft.get('endurance_s')
    if endurance is not None and (not isinstance(endurance, (int, float))
                                  or isinstance(endurance, bool)
                                  or not math.isfinite(endurance) or endurance <= 0):
        raise ValueError('Aircraft %s has an invalid endurance' % identifier)
    reserve = aircraft.get('reserve_fraction', 0.25)
    if not isinstance(reserve, (int, float)) or isinstance(reserve, bool) \
            or not 0.0 <= reserve < 1.0:
        raise ValueError('Aircraft %s has an invalid reserve fraction' % identifier)
    if not aircraft.get('coverage', True):
        raise ValueError('Aircraft %s is not assigned a coverage capability' % identifier)
    footprint = aircraft.get('footprint_m', spacing_m)
    if not isinstance(footprint, (int, float)) or isinstance(footprint, bool) \
            or not math.isfinite(footprint) or footprint <= 0:
        raise ValueError('Aircraft %s has an invalid sensor footprint' % identifier)
    return identifier


def grid_shape(count):
    """(rows, columns) of a near-square grid for `count` cells: 4 -> 2 x 2, 6 -> 2 x 3, 3 -> 2 x 2
    with the last row one cell wider."""
    columns = math.ceil(math.sqrt(count))
    return math.ceil(count / columns), columns


def grid_bands(region, lanes, count, heading_deg, corridor_m):
    """Split the lanes into `count` cells of EQUAL AREA (2026-12-05): rows x columns (2 x 2 for 4 drones)
    in the lane frame. Rows are cut between lanes where the total lane length (= area searched) divides
    evenly; inside each row the columns are cut where that row's lane length divides evenly, so an
    irregular KML does not leave one drone a cell that is mostly outside the area. Each lane is clipped
    to its cell; neighbouring cells keep `corridor_m` apart. Returns one list of lanes per cell, row by row."""
    angle = math.radians(heading_deg)
    cos_a, sin_a = math.cos(angle), math.sin(angle)
    rotate = lambda p: (p[0] * cos_a + p[1] * sin_a, -p[0] * sin_a + p[1] * cos_a)
    unrotate = lambda p: (p[0] * cos_a - p[1] * sin_a, p[0] * sin_a + p[1] * cos_a)
    flat = []
    for lane in lanes:
        a, b = rotate(lane['start']), rotate(lane['end'])
        flat.append(dict(lane=lane, y=(a[1] + b[1]) / 2, left=min(a[0], b[0]), right=max(a[0], b[0]),
                         forward=a[0] <= b[0]))
    flat.sort(key=lambda f: f['y'])
    rows, columns = grid_shape(count)
    per_row = [columns if r < rows - 1 else count - columns * (rows - 1) for r in range(rows)]
    # Rows: whole lanes, each row's share of the total length proportional to its number of cells.
    total = sum(f['right'] - f['left'] for f in flat) or 1.0
    row_of, acc, r, target = [], 0.0, 0, total * per_row[0] / count
    for f in flat:
        mid = acc + (f['right'] - f['left']) / 2
        while r < rows - 1 and mid > target:
            r += 1
            target += total * per_row[r] / count
        row_of.append(r)
        acc += f['right'] - f['left']
    bands = []
    for r in range(rows):
        members = [f for f, k in zip(flat, row_of) if k == r]
        n = per_row[r]
        if not members:
            bands.extend([] for _ in range(n))
            continue
        lo_x, hi_x = min(f['left'] for f in members), max(f['right'] for f in members)
        covered = lambda x: sum(max(0.0, min(f['right'], x) - f['left']) for f in members)
        row_total = covered(hi_x)
        cuts = [lo_x]
        for k in range(1, n):
            want, lo, hi = row_total * k / n, lo_x, hi_x
            for _ in range(60):                    # bisection: covered() is monotonic in x
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if covered(mid) < want else (lo, mid)
            cuts.append((lo + hi) / 2)
        cuts.append(hi_x)
        for c in range(n):
            x0 = cuts[c] + (corridor_m / 2 if c > 0 else 0)
            x1 = cuts[c + 1] - (corridor_m / 2 if c < n - 1 else 0)
            band = []
            for f in members:
                lo, hi = max(f['left'], x0), min(f['right'], x1)
                if hi - lo < 1.0:
                    continue
                y = f['y']
                start, end = ((lo, y), (hi, y)) if f['forward'] else ((hi, y), (lo, y))
                band.append({'index': 0, 'row': f['lane']['row'], 'start': unrotate(start), 'end': unrotate(end),
                             'length_m': hi - lo})
            band.sort(key=lambda lane: lane['row'])
            for i, lane in enumerate(band):
                lane['index'] = i
            bands.append(band)
    return bands


def partition_region(region, aircraft, spacing_m=DEFAULT_SPACING_M, heading_deg=0.0,
                     speed_mps=5.0, corridor_m=DEFAULT_CORRIDOR_M, split='strips', starts=None):
    """Split coverage into one deterministic assignment per aircraft.

    Aircraft are placed in a caller-supplied order so the assignment does not
    depend on dictionary iteration order. Each partition is a contiguous band of
    lanes, which keeps separation corridors meaningful; a partition that would
    exceed its endurance budget is reported rather than silently exceeding it.
    """
    if not isinstance(aircraft, list) or not aircraft:
        raise ValueError('At least one aircraft capability is required')
    if not isinstance(speed_mps, (int, float)) or isinstance(speed_mps, bool) \
            or not math.isfinite(speed_mps) or speed_mps <= 0:
        raise ValueError('Planned cruise speed must be positive')
    if not isinstance(corridor_m, (int, float)) or isinstance(corridor_m, bool) \
            or not math.isfinite(corridor_m) or corridor_m < 0:
        raise ValueError('Separation corridor must be a non-negative distance')

    identifiers = [_capability_error(item, spacing_m) for item in aircraft]
    if len(set(identifiers)) != len(identifiers):
        raise ValueError('Aircraft identifiers must be unique within a fleet')

    lanes = generate_lanes(region, spacing_m, heading_deg)
    if not lanes:
        raise ValueError('Coverage spacing produces no lanes over this region')

    # Contiguous bands in lane order keep neighbours geometrically adjacent.
    total_lanes = len(lanes)
    count = len(aircraft)
    if split not in ('strips', 'grid', 'auto'):
        raise ValueError('Area split must be strips, grid (squares) or auto')
    if split == 'auto':
        # Best of both (2026-12-05): the split whose slowest drone finishes first (equal work wins), complete
        # plans before incomplete ones; strips on a tie (fewer cell edges to cross).
        options = [partition_region(region, aircraft, spacing_m, heading_deg, speed_mps, corridor_m, split=kind,
                                    starts=starts)
                   for kind in (('strips', 'grid') if count > 1 else ('strips',))]
        slowest = lambda plan: max((a['estimated_duration_s'] for a in plan['assignments']), default=0.0)
        best = min(options, key=lambda plan: (not plan['complete'], round(slowest(plan), 1)))
        best['split_requested'] = 'auto'
        best['split_alternatives'] = {plan['split']: round(slowest(plan), 1) for plan in options}
        return best
    grid = grid_bands(region, lanes, count, heading_deg, corridor_m) if split == 'grid' and count > 1 else None
    bounds = []
    weights=[item.get('endurance_s')*(1-item.get('reserve_fraction',.25)) if item.get('endurance_s') else 1.0 for item in aircraft]
    # Equal AREA, not equal lane count (2026-12-05): on an irregular KML lanes differ in length, so each
    # band ends where the cumulative lane length reaches its endurance-weighted share (whole lanes).
    lengths = [max(lane['length_m'], 0.0) for lane in lanes]
    total_length = sum(lengths) or 1.0
    cumulative = [0.0]
    for length in lengths:
        cumulative.append(cumulative[-1] + length)
    def lane_boundary(share):
        target = total_length * share
        # The lane edge closest to the target (cumulative[i] = length of lanes before lane i).
        return min(range(total_lanes + 1), key=lambda i: (abs(cumulative[i] - target), i))
    accumulated=0.0
    for index in range(count):
        first = lane_boundary(accumulated / sum(weights))
        accumulated+=weights[index]
        last = lane_boundary(accumulated / sum(weights)) if index < count - 1 else total_lanes
        bounds.append((first, max(first, last)))
    # 2026-11-11 (operator: when the waypoints of two drones are too close, make the paths by
    # itself): lanes closer than the corridor used to end in "Assigned paths do not meet the
    # requested geometric separation". Each later band now leaves out its first lane(s) until its
    # neighbour's last lane is at least the corridor away (never its only lane).
    trim = 0
    if grid is None and count > 1 and corridor_m > spacing_m > 0:
        trim = max(0, math.ceil((corridor_m - 1e-6) / spacing_m) - 1)
        bounds = [(first + (trim if index and last - first > trim else 0), last)
                  for index, (first, last) in enumerate(bounds)]

    assignments = []
    unassigned = []
    for index, (first, last) in enumerate(bounds):
        # Grid (2026-11-02): the drone's square of the area instead of a band of whole lanes.
        band = grid[index] if grid is not None else lanes[first:last]
        if grid is not None:
            first, last = 0, len(band)
        entry = aircraft[index]
        drone_id = entry['drone_id']
        if not band:
            # A band that rounds to zero lanes means this aircraft contributes
            # no coverage. Reporting it explicitly is required: silently
            # dropping it would let an operator believe every aircraft is
            # working when one is idle, and would hide a reserve breach.
            unassigned.append(drone_id)
            assignments.append({
                'drone_id': drone_id,
                'lane_count': 0,
                'distance_m': 0.0,
                'estimated_duration_s': 0.0,
                'endurance_budget_s': (None if entry.get('endurance_s') is None else
                                       round(entry['endurance_s']
                                             * (1.0 - entry.get('reserve_fraction', 0.25)), 3)),
                'within_endurance': False,
                'lane_range': [first, last - 1],
                'lanes': [],
            })
            continue
        # Each drone's route starts at the end of its band nearest to it (2026-12-12).
        route = plan_route(band, (starts or {}).get(drone_id))
        distance = route_length(route)
        # Reserve both the travel time and a fixed per-lane turn allowance.
        turn_overhead = 2.0 * len(route)
        estimated_s = distance / speed_mps + turn_overhead
        budget = entry.get('endurance_s')
        reserve = entry.get('reserve_fraction', 0.25)
        usable = None if budget is None else budget * (1.0 - reserve)
        fits = True if usable is None else estimated_s <= usable
        if not fits:
            unassigned.append(drone_id)
        assignments.append({
            'drone_id': drone_id,
            'lane_count': len(route),
            'distance_m': round(distance, 3),
            'estimated_duration_s': round(estimated_s, 3),
            'endurance_budget_s': None if usable is None else round(usable, 3),
            'within_endurance': fits,
            'lane_range': [first, last - 1],
            'lanes': [{'index': lane['index'],
                       'start': [round(lane['start'][0], 3), round(lane['start'][1], 3)],
                       'end': [round(lane['end'][0], 3), round(lane['end'][1], 3)],
                       'length_m': round(lane['length_m'], 3)} for lane in route],
        })

    return {
        'schema_version': 1,
        'region': region.name,
        'area_m2': round(region.area, 3),
        'spacing_m': float(spacing_m),
        'heading_deg': float(heading_deg),
        'corridor_m': float(corridor_m),
        'corridor_trim_lanes': trim,     # lanes left out per shared edge to keep the corridor
        'speed_mps': float(speed_mps),
        'split': 'grid' if grid is not None else 'strips',
        'grid': list(grid_shape(count)) if grid is not None else None,
        'lane_count': total_lanes,
        'assignments': assignments,
        'unassigned': unassigned,
        'complete': not unassigned,
        'reason': ('' if not unassigned else
                   'Endurance budget exceeded for: ' + ', '.join(unassigned)),
    }


def separation_ok(assignments, corridor_m):
    """Check that adjacent assigned bands keep the requested minimum corridor.

    Bands are contiguous by construction, so the corridor is enforced by
    trimming the shared boundary lane set rather than by relying on flight-time
    deconfliction alone.
    """
    if corridor_m <= 0:
        return True
    from .geometry import _segments_cross
    def point_distance(p,a,b):
        dx,dy=b[0]-a[0],b[1]-a[1];length=dx*dx+dy*dy
        t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length)) if length else 0
        return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)
    routes=[]
    for item in assignments:
        points=[p for lane in item['lanes'] for p in (lane['start'],lane['end'])]
        routes.append(list(zip(points,points[1:])))
    for i,route in enumerate(routes):
        for other in routes[i+1:]:
            for a,b in route:
                for c,d in other:
                    if _segments_cross(a,b,c,d) or min(point_distance(a,c,d),point_distance(b,c,d),point_distance(c,a,b),point_distance(d,a,b))<corridor_m-1e-6:
                        return False
    return True


def manifest(plan, mission_id, revision):
    """Wrap a plan in the identity a download, preview and upload all share."""
    if not isinstance(mission_id, str) or not mission_id or len(mission_id) > 200:
        raise ValueError('A mission ID is required')
    if not isinstance(revision, int) or isinstance(revision, bool) or revision < 1:
        raise ValueError('A positive integer revision is required')
    body = json.dumps(plan, sort_keys=True, allow_nan=False, separators=(',', ':'))
    return {
        'schema_version': 1,
        'mission_id': mission_id,
        'revision': revision,
        'plan': plan,
        'plan_sha256': hashlib.sha256(body.encode('utf-8')).hexdigest(),
    }
