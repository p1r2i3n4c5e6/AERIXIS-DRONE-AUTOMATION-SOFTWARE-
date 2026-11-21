"""Encounter generators for training and evaluation (metres, ENU, all drones at one height).

Every scenario is timed so the drones meet: without avoidance they would come together.
  head_on     two drones on exactly the same path in opposite directions (the operator's case)
  crossing    two paths crossing at 30..150 deg, both reaching the crossing together
  overtaking  same path, same direction, the faster drone catches the slower one
  blocker     a drone orbits a person (10 m circle) right on another drone's path
  random      3..5 drones, random paths that all pass through the same central area
  squares     two lawn-mower drones in neighbouring squares: their lane ends meet at the shared
              edge (SITL mission 7, 2026-11-02: 4 squares, 19 m lanes, both drones swerved there)
  same_point  2..4 drones whose routes have a waypoint at the SAME point and reach it together from
              different directions, then fly on (2026-11-11: they must go through one by one)
  same_goal   2..3 drones whose routes END at the same point: the first holds there a few seconds and
              leaves, the others wait their turn
  close_lanes two drones on parallel lanes closer than the separation: opposite directions, or side
              by side in the same direction (planned waypoints too close)
Small random offsets (start, speed, timing) make every seed a different encounter.
"""
import math
import random

FAMILIES = ('head_on', 'crossing', 'overtaking', 'blocker', 'random', 'squares',
            'same_point', 'same_goal', 'close_lanes')


def _line(start, end, speed):
    return dict(route=[start, end], speed=speed)


def _ideal(drones):
    return max(math.dist(d['route'][0], d['route'][-1]) / d['speed'] for d in drones if len(d['route']) > 1)


def head_on(rng):
    half = rng.uniform(50.0, 90.0)
    lateral = rng.uniform(-1.0, 1.0)            # "exactly the same path" up to GNSS
    sa, sb = rng.uniform(1.0, 2.0), rng.uniform(1.0, 2.0)
    # Start so that both reach the middle at the same moment.
    ta, tb = half / sa, half / sb
    lead = max(ta, tb)
    da = _line((-sa * lead, 0.0), (half + 20.0, 0.0), sa)
    db = _line((sb * lead, lateral), (-half - 20.0, lateral), sb)
    drones = [da, db]
    return dict(family='head_on', drones=drones, ideal_time=_ideal(drones))


def crossing(rng):
    angle = math.radians(rng.uniform(30.0, 150.0))
    meet = rng.uniform(50.0, 80.0)
    sa, sb = rng.uniform(1.0, 2.0), rng.uniform(1.0, 2.0)
    t = meet / min(sa, sb)
    a0 = (-sa * t, 0.0)
    b0 = (-sb * t * math.cos(angle), -sb * t * math.sin(angle))
    da = _line(a0, (-a0[0] * 0.8 + 20.0, 0.0), sa)
    db = _line(b0, (-b0[0] * 0.8 + 20.0 * math.cos(angle), -b0[1] * 0.8 + 20.0 * math.sin(angle)), sb)
    drones = [da, db]
    return dict(family='crossing', drones=drones, ideal_time=_ideal(drones))


def overtaking(rng):
    slow, fast = rng.uniform(0.6, 1.0), rng.uniform(1.6, 2.0)
    gap = rng.uniform(25.0, 40.0)
    length = gap * fast / (fast - slow) + 40.0
    drones = [_line((gap, 0.0), (gap + length * slow / fast + 30.0, 0.0), slow),
              _line((0.0, rng.uniform(-1.0, 1.0)), (length + gap, 0.0), fast)]
    return dict(family='overtaking', drones=drones, ideal_time=_ideal(drones))


def blocker(rng):
    radius = 10.0
    centre = (rng.uniform(-5.0, 5.0), rng.uniform(-6.0, 6.0))
    circle = [(centre[0] + radius * math.cos(k * math.pi / 6), centre[1] + radius * math.sin(k * math.pi / 6))
              for k in range(13)]
    orbit = dict(route=circle, speed=1.0, loop=True)
    speed = rng.uniform(1.0, 2.0)
    mover = _line((-80.0, 0.0), (80.0, 0.0), speed)
    drones = [mover, orbit]
    return dict(family='blocker', drones=drones, ideal_time=_ideal(drones))


def random_fleet(rng):
    count = rng.randint(3, 5)
    drones = []
    for k in range(count):
        heading = rng.uniform(0.0, 2 * math.pi)
        speed = rng.uniform(1.0, 2.0)
        through = (rng.uniform(-15.0, 15.0), rng.uniform(-15.0, 15.0))
        before = rng.uniform(55.0, 75.0)
        start = (through[0] - before * math.cos(heading), through[1] - before * math.sin(heading))
        end = (through[0] + 60.0 * math.cos(heading), through[1] + 60.0 * math.sin(heading))
        drones.append(_line(start, end, speed))
    # Launch points at least 15 m apart (the swarm gate's rule before take-off).
    for i in range(count):
        for j in range(i):
            if math.dist(drones[i]['route'][0], drones[j]['route'][0]) < 15.0:
                return random_fleet(rng)
    return dict(family='random', drones=drones, ideal_time=_ideal(drones))


def _length(route):
    return sum(math.dist(a, b) for a, b in zip(route, route[1:]))


def squares(rng):
    """Two lawn-mower squares side by side (shared edge x = 0, each inset `gap` m from it, as the
    planner leaves them): the drones fly towards the edge, turn along it and fly back, so their lane
    ends meet at the edge, either head-on (mirrored lanes) or at a corner (lanes 90 deg apart)."""
    width = rng.uniform(50.0, 80.0)
    lane = rng.uniform(15.0, 25.0)
    gap = rng.uniform(0.5, 3.0)
    lanes = 3
    sa, sb = rng.uniform(1.0, 2.0), rng.uniform(1.0, 2.0)

    def mower(x_far, x_edge, y0):
        route = []
        for k in range(lanes):
            y = y0 + k * lane
            ends = (x_far, x_edge) if k % 2 == 0 else (x_edge, x_far)
            route += [(ends[0], y), (ends[1], y)]
        return route

    a = mower(-width, -gap, 0.0)
    shift = rng.uniform(-0.5, 0.5) * lane
    if rng.random() < 0.7:
        b = mower(width, gap, shift)                      # mirrored: lane ends meet head-on
    else:                                                 # lanes along y in the other square
        b = []
        for k in range(lanes):
            x = gap + k * lane
            ends = (-width * 0.3 + shift, lane * (lanes - 1) + width * 0.3) if k % 2 == 0 else \
                   (lane * (lanes - 1) + width * 0.3, -width * 0.3 + shift)
            b += [(x, ends[0]), (x, ends[1])]
    # Time it so both reach the first lane end together (+- a few seconds).
    ta = math.dist(a[0], a[1]) / sa
    tb = math.dist(b[0], b[1]) / sb + rng.uniform(-4.0, 4.0)
    if tb < ta:
        dx, dy = b[1][0] - b[0][0], b[1][1] - b[0][1]
        n = math.hypot(dx, dy)
        b[0] = (b[0][0] - dx / n * (ta - tb) * sb, b[0][1] - dy / n * (ta - tb) * sb)
    else:
        a[0] = (a[0][0] - (tb - ta) * sa, a[0][1])
    drones = [dict(route=a, speed=sa), dict(route=b, speed=sb)]
    xs = [p[0] for d in drones for p in d['route']]
    ys = [p[1] for d in drones for p in d['route']]
    area = [(min(xs) - 3, min(ys) - 3), (max(xs) + 3, min(ys) - 3), (max(xs) + 3, max(ys) + 3), (min(xs) - 3, max(ys) + 3)]
    ideal = max(_length(d['route']) / d['speed'] for d in drones)
    return dict(family='squares', drones=drones, area=area, ideal_time=ideal)


def _spread_headings(rng, count, minimum_deg=35.0):
    """`count` approach directions at least `minimum_deg` apart (not on top of each other)."""
    while True:
        headings = [rng.uniform(0.0, 360.0) for _ in range(count)]
        if all(min(abs(a - b), 360.0 - abs(a - b)) >= minimum_deg
               for i, a in enumerate(headings) for b in headings[:i]):
            return [math.radians(h) for h in headings]


def same_point(rng):
    """Every drone has the same waypoint (within GNSS) in the middle of its route and reaches it at
    the same moment (+- 2 s), then turns up to 60 deg and flies on."""
    count = rng.randint(2, 4)
    centre = (rng.uniform(-5.0, 5.0), rng.uniform(-5.0, 5.0))
    drones = []
    for heading in _spread_headings(rng, count):
        speed = rng.uniform(1.0, 2.0)
        before = speed * (rng.uniform(40.0, 50.0) + rng.uniform(-2.0, 2.0))
        point = (centre[0] + rng.uniform(-0.5, 0.5), centre[1] + rng.uniform(-0.5, 0.5))
        start = (point[0] - before * math.cos(heading), point[1] - before * math.sin(heading))
        out = heading + math.radians(rng.uniform(-60.0, 60.0))
        end = (point[0] + 50.0 * math.cos(out), point[1] + 50.0 * math.sin(out))
        drones.append(dict(route=[start, point, end], speed=speed))
    ideal = max(_length(d['route']) / d['speed'] for d in drones)
    return dict(family='same_point', drones=drones, ideal_time=ideal)


def same_goal(rng):
    """Every route ends at the same point; all would arrive together. A drone that has arrived leaves
    after sim.LEAVE_S (lands / starts its next task), so the others can come in one after another."""
    count = rng.randint(2, 3)
    goal = (rng.uniform(-5.0, 5.0), rng.uniform(-5.0, 5.0))
    drones = []
    for heading in _spread_headings(rng, count, 50.0):
        speed = rng.uniform(1.0, 2.0)
        before = speed * (rng.uniform(40.0, 50.0) + rng.uniform(-2.0, 2.0))
        end = (goal[0] + rng.uniform(-0.5, 0.5), goal[1] + rng.uniform(-0.5, 0.5))
        drones.append(_line((end[0] - before * math.cos(heading), end[1] - before * math.sin(heading)), end, speed))
    ideal = max(_length(d['route']) / d['speed'] for d in drones)
    # Each later drone may wait for the ones before it (approach + hold + leave).
    return dict(family='same_goal', drones=drones, ideal_time=ideal, queue=count)


def close_lanes(rng):
    """Two lanes 0.3..2.4 m apart (closer than any separation): opposite directions, meeting in the
    middle, or the same direction side by side at nearly the same speed."""
    offset = rng.uniform(0.3, 2.4) * rng.choice((-1.0, 1.0))
    length = rng.uniform(110.0, 160.0)
    sa = rng.uniform(1.0, 2.0)
    if rng.random() < 0.5:
        sb = rng.uniform(1.0, 2.0)
        t = 0.5 * length / max(sa, sb)
        drones = [_line((-sa * t, 0.0), (0.5 * length, 0.0), sa), _line((sb * t, offset), (-0.5 * length, offset), sb)]
    else:
        sb = sa * rng.uniform(0.9, 1.1)
        lead = rng.uniform(-6.0, 6.0)                     # side by side, one a little ahead
        # Launch points apart (as the pre-flight gate demands), then both join their lane.
        drones = [dict(route=[(-20.0, -12.0), (0.0, 0.0), (length, 0.0)], speed=sa),
                  dict(route=[(-20.0 + lead, 12.0 + offset), (lead, offset), (length + lead, offset)], speed=sb)]
    ideal = max(_length(d['route']) / d['speed'] for d in drones)
    return dict(family='close_lanes', drones=drones, ideal_time=ideal)


GENERATORS = {'head_on': head_on, 'crossing': crossing, 'overtaking': overtaking,
              'blocker': blocker, 'random': random_fleet, 'squares': squares,
              'same_point': same_point, 'same_goal': same_goal, 'close_lanes': close_lanes}


def make(family, seed):
    scenario = GENERATORS[family](random.Random(seed))
    scenario['seed'] = seed
    scenario['time_limit'] = scenario['ideal_time'] * 2.5 + 60.0 + 30.0 * scenario.get('queue', 0)
    return scenario
