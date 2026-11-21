"""Coordinated avoidance: right of way, yielding by speed, planned curves (2026-11-02).

Operator's rule after SITL mission 7 (four drones, squares, AI on): two drones that meet both bent
their paths, wandered off their lanes and came back ("unwanted trajectory"). Instead:

  * one drone has the right of way and keeps its lane and speed;
  * the other YIELDS: it stays on its own lane (its search coverage is kept) and slows down just
    enough that the pair never comes inside the separation; once the way is clear it speeds up
    again (the layer's acceleration limit makes that gradual) to mission speed;
  * a drone that has to go around another (a drone holding position, e.g. geotagging or dropping,
    or a yielder that had to stop right on its lane) plans ONE smooth curve: a cosine-shaped
    offset from its lane, wide enough to keep the separation, then back onto the lane. The side is
    chosen once and kept, so it never weaves: the side with the shorter curve, given where the
    other drone is (right-hand when it sits on the lane line; never out of the area). If neither
    side fits (area edge) or the other drone sits on its goal, it holds short and waits its turn.

Who has the right of way, computed the same way by both drones from what the mesh tells them:
  1. a drone holding still (slower than STILL_MPS for STILL_S) is an obstacle: movers go around it;
  2. same direction, one behind the other: the one behind follows (yields);
  3. otherwise the lower drone number has the right of way (drone0 before drone1 ...).

Pure Python and small (a few neighbours, under a millisecond on the Pi 5). The ORCA shield stays
the last resort in the onboard layer, only when this plan would still come inside the gate margin
within a few seconds (e.g. a peer that does not yield: its mesh data is old or it runs without AI).
"""
from dataclasses import dataclass, fields, replace
import math
import re

from .orca import AREA_MARGIN_M, _inside, time_to_closest


@dataclass(frozen=True)
class Tuning:
    """Parameters tuned on the encounter simulator (tune.py); defaults = the tuned values."""
    horizon_s: float = 20.0       # conflicts predicted this far ahead
    clear_factor: float = 1.15    # wanted miss distance = neighbour radius x this
    curve_extra_m: float = 1.0    # a planned curve passes this much wider than the wanted miss
    ramp_min_m: float = 10.0      # shortest run-in / run-out of a curve (along the lane)
    ramp_per_m: float = 2.5       # run-in length per metre of sideways offset (gentle bends)
    curve_speed: float = 0.85     # speed factor while flying a curve ("slightly slow")
    lookahead_m: float = 6.0      # carrot distance along the lane (as the route following)
    decel_mps2: float = 1.0       # braking assumed for a yielder's stop point


DEFAULT = Tuning()
# 2026-11-11 (operator: several drones at the same point go in one by one): 30 s, was 10 s. With
# three drones at one waypoint the third waited for two and gave up (its leg ended short) while
# the queue was still moving. Only a drone that really stays there ends the leg short.
# Close fleets only (wanted miss up to QUEUE_CLEAR_M, i.e. RTK separations): at 10 m a queue of four
# takes minutes, and waiting 30 s per drone ran two of 810 missions out of time; there it stays 10 s.
BLOCKED_GIVE_UP_S = 30.0    # a goal blocked this long by a drone holding there counts as reached ...
BLOCKED_GIVE_UP_WIDE_S = 10.0
QUEUE_CLEAR_M = 8.0
BLOCKED_NEAR_M = 3.0        # ... when within the wanted miss + this of it (a lane end a few m short)
RAMP_MAX_M = 25.0           # longest run-in / run-out of a curve
CURVE_MAX_EXTRA_M = 4.0     # a curve never goes further out than the widest wanted miss + this:
                            # beyond that (several drones on both sides) it waits instead
SIDE_PREFERENCE_M = 0.75    # the shorter side is flown; right-hand only when both are within this
STILL_MPS = 0.35
STILL_S = 1.0
SPEED_STEPS = tuple(k / 20.0 for k in range(20, -1, -1))     # 1.0, 0.95 ... 0.0
SAME_DIRECTION = 0.7                                        # cos(45 deg)


def rank(identity):
    """Right-of-way order: lower is first. 'drone0' < 'drone1' < 'drone10'; ints as they are."""
    if isinstance(identity, (int, float)):
        return (int(identity), '')
    text = str(identity)
    digits = re.findall(r'\d+', text)
    return (int(digits[-1]) if digits else 1 << 30, text)


class Coordinator:
    """One per leg (it remembers the committed curve side and who it yields to)."""

    def __init__(self, tuning=DEFAULT):
        self.t = tuning
        self.curve = None        # dict(peers, side, d, lo, hi): offset d between lane coords lo..hi
        self.still = {}          # peer -> time first seen still
        self.state = 'clear'
        self.detail = ''
        self.blocked_since = None
        self.goal_blocked = False     # True: the layer may end the leg here (see BLOCKED_GIVE_UP_S)

    # ---------------------------------------------------------------- helpers
    def _miss(self, rel, own_v, peer_v):
        return time_to_closest(rel, (own_v[0] - peer_v[0], own_v[1] - peer_v[1]))

    def _conflict(self, rel, own_v, peer_v, clear):
        """True if the pair would come inside `clear` within the horizon (time to breach, not the
        closest point: on one line any closing speed reaches a closest distance of 0, so a CPA test
        let a follower creep in until the gate - SIM 2026-11-02)."""
        vx, vy = own_v[0] - peer_v[0], own_v[1] - peer_v[1]       # distance(t) = |rel - v t|
        c = rel[0] * rel[0] + rel[1] * rel[1] - clear * clear
        b = -2.0 * (rel[0] * vx + rel[1] * vy)
        if c <= 0.0:
            return b < 0.0                                         # inside: only if still closing
        a = vx * vx + vy * vy
        if a < 1e-9 or b >= 0.0:
            return False
        disc = b * b - 4.0 * a * c
        if disc < 0.0:
            return False
        return (-b - math.sqrt(disc)) / (2.0 * a) < self.t.horizon_s

    def _inside_area(self, point, area):
        pts = [(float(p[0]), float(p[1])) for p in area or []]
        if len(pts) < 3:
            return True
        if pts[0] == pts[-1]:
            pts = pts[:-1]
        if not _inside(point, pts):
            return False
        for a, b in zip(pts, pts[1:] + pts[:1]):
            lx, ly = b[0] - a[0], b[1] - a[1]
            l2 = lx * lx + ly * ly or 1e-9
            k = max(0.0, min(1.0, ((point[0] - a[0]) * lx + (point[1] - a[1]) * ly) / l2))
            if math.hypot(point[0] - a[0] - k * lx, point[1] - a[1] - k * ly) < AREA_MARGIN_M + 0.5:
                return False
        return True

    # ---------------------------------------------------------------- main
    def __call__(self, view, neighbours, now):
        """Velocity (vx, vy) for this tick.

        view: pos, vel, pref (route velocity), speed, route_dir, cross_track (+ = left of the lane),
              remaining (to the leg's goal), area (optional outline), id.
        neighbours: dict(id, pos, vel, radius) as the layer avoids them (extrapolated by age)."""
        t = self.t
        px, py = view['pos']
        ux, uy = view['route_dir']
        lx, ly = -uy, ux
        pref = view['pref']
        pref_speed = math.hypot(*pref)
        cross = view['cross_track']
        remaining = view['remaining']
        me = rank(view.get('id', 0))
        factor, obstacles, holds, yields_to = 1.0, [], [], []
        seen = set()
        for n in neighbours:
            peer = n.get('id', id(n))
            seen.add(peer)
            rx, ry = n['pos'][0] - px, n['pos'][1] - py
            nvx, nvy = n['vel']
            nspeed = math.hypot(nvx, nvy)
            clear = n['radius'] * t.clear_factor
            if nspeed < STILL_MPS:
                self.still.setdefault(peer, now)
            else:
                self.still.pop(peer, None)
            still = peer in self.still and (now - self.still[peer] >= STILL_S or
                                             (self.curve is not None and peer in self.curve['peers']))
            if still:
                obstacles.append((peer, n['pos'], clear))
                continue
            if not self._conflict((rx, ry), pref, (nvx, nvy), clear):
                continue
            ahead = rx * ux + ry * uy > 0
            same_dir = (nspeed > STILL_MPS and pref_speed > 0.1 and
                        (nvx * pref[0] + nvy * pref[1]) / (nspeed * pref_speed) > SAME_DIRECTION)
            along = rx * ux + ry * uy
            if same_dir and abs(along) > 0.5 * clear:
                i_yield = ahead                      # the one behind follows ...
                clear += 0.5 * t.ramp_min_m          # ... with room to curve if the leader stops
            elif same_dir:
                i_yield = me > rank(peer)            # side by side: the lower number goes first
            else:
                i_yield = me > rank(peer)
            if i_yield:
                k = 0.0
                for step in SPEED_STEPS:
                    if not self._conflict((rx, ry), (pref[0] * step, pref[1] * step), (nvx, nvy), clear):
                        k = step
                        break
                if k < factor:
                    factor = k
                yields_to.append(peer)
            elif not same_dir and ahead:
                # Right of way, but if the yielder has to stop ON my lane (head-on) I go around where
                # it stops; a crossing yielder stops before my lane and nothing changes for me.
                stop = nspeed / (2.0 * t.decel_mps2)
                point = (n['pos'][0] + nvx * stop, n['pos'][1] + nvy * stop)
                obstacles.append((peer, point, clear))
        for peer in list(self.still):
            if peer not in seen:
                del self.still[peer]

        # ONE curve around every drone on (or near) my lane ahead; the side is chosen once.
        curve = self.curve
        cands = []
        for peer, point, clear in obstacles:
            rx, ry = point[0] - px, point[1] - py
            s_o = rx * ux + ry * uy                    # along my lane, from me
            c_o = cross + rx * lx + ry * ly            # its distance from the lane line (+ = left)
            committed = curve is not None and peer in curve['peers']
            want = clear + t.curve_extra_m
            if s_o < -(0.6 * want if not committed else want + t.ramp_min_m) or s_o > remaining + want:
                continue                               # already passed it / beyond my goal
            if abs(c_o) >= want + (2.0 if committed else 0.0):
                continue                               # not on my lane (any more)
            cands.append((s_o, c_o, want, peer, point))
        cands.sort(key=lambda c: c[0])
        group = [c for c in cands if c[0] <= cands[0][0] + 2.0 * cands[0][2] + t.ramp_min_m] if cands else []
        velocity = pref
        state, detail = 'clear', ''
        blocked_goal, give_up_s = False, BLOCKED_GIVE_UP_S
        goal = (px + ux * remaining - lx * cross, py + uy * remaining - ly * cross)
        blockers = [c for c in group if c[0] > 0 and math.hypot(goal[0] - c[4][0], goal[1] - c[4][1]) < c[2]]
        flying_curve = False
        if blockers:
            c = blockers[0]
            holds.append((c[3], c[0] - c[2]))
            blocked_goal = remaining < c[2] + BLOCKED_NEAR_M
            give_up_s = BLOCKED_GIVE_UP_S if c[2] <= QUEUE_CLEAR_M else BLOCKED_GIVE_UP_WIDE_S
        elif group:
            sides = (curve['side'],) if curve is not None else (-1, 1)
            options = []
            for side in sides:                         # -1: I pass them on my right (they stay left)
                d = min(c[1] - c[2] for c in group) if side < 0 else max(c[1] + c[2] for c in group)
                inside = all(self._inside_area((px + ux * c[0] + lx * (d - cross), py + uy * c[0] + ly * (d - cross)),
                                               view.get('area')) for c in group)
                if inside or curve is not None:        # committed: never flip mid-curve
                    options.append((side, d))
            limit = max(c[2] for c in group) + CURVE_MAX_EXTRA_M
            options = [o for o in options if abs(o[1]) <= limit] or (
                [(options[0][0], max(-limit, min(limit, options[0][1])))] if curve is not None else [])
            if not options:
                holds.append((group[0][3], group[0][0] - group[0][2]))
            else:
                # 2026-11-11 (operator): the side is decided by where the other drone is. It is passed
                # on the side with the smaller sideways offset (the shortest curve); right-hand only
                # when both sides cost the same (it sits on the lane line). Before: right-hand unless
                # the left was 4 m shorter, which flew up to 4 m of extra width around a drone that
                # was already off to the right.
                if len(options) == 2 and abs(options[1][1]) + SIDE_PREFERENCE_M < abs(options[0][1]):
                    options = [options[1]]
                side, d = options[0]
                lo = min(c[0] - 0.6 * c[2] for c in group) - remaining     # lane coordinates (goal = 0)
                hi = max(c[0] + 0.6 * c[2] for c in group) - remaining
                peers = {c[3] for c in group}
                if curve is not None:
                    old = curve['d']
                    d = d if abs(d) > abs(old) else 0.8 * old + 0.2 * d    # grow at once, shrink slowly
                    lo, hi = min(lo, curve['lo']), max(hi, curve['hi'])
                    peers |= curve['peers']
                self.curve = curve = dict(peers=peers, side=side, d=d, lo=lo, hi=hi)   # (not returning)
                flying_curve = True
                detail = 'curving around %s' % ', '.join(str(c[3]) for c in group)
        elif curve is not None:
            # The drones it went around have left my lane: fly the rest of the planned curve back
            # onto the lane as it was planned, then forget it.
            ramp = min(RAMP_MAX_M, max(t.ramp_min_m, t.ramp_per_m * abs(curve['d'])))
            if curve['hi'] + remaining < -ramp:
                self.curve = curve = None
            else:
                # Nothing left on the lane: the run-out starts here, not after the planned end.
                if not curve.get('returning'):
                    here = -remaining
                    curve.update(returning=True, hi=min(curve['hi'], here), lo=min(curve['lo'], here))
                flying_curve = True
                detail = 'returning to the lane'
        if flying_curve:
            d = curve['d']
            ramp = min(RAMP_MAX_M, max(t.ramp_min_m, t.ramp_per_m * abs(d)))
            la = min(t.lookahead_m, max(remaining, 0.5))
            lane_s = la - remaining                    # the carrot in lane coordinates
            if lane_s < curve['lo']:
                x = (curve['lo'] - lane_s) / ramp
            elif lane_s > curve['hi']:
                room = -curve['hi']                    # from the end of the flat part to the goal
                x = (lane_s - curve['hi']) / (min(ramp, room) if room > 1.0 else ramp)
            else:
                x = 0.0
            target = d * (0.5 * (1.0 + math.cos(math.pi * x)) if x < 1.0 else 0.0)
            ax, ay = ux * la + lx * (target - cross), uy * la + ly * (target - cross)
            norm = math.hypot(ax, ay) or 1.0
            speed = pref_speed * t.curve_speed
            velocity = (ax / norm * speed, ay / norm * speed)
            state = 'curve'
        for peer, distance in holds:
            # Stop short of a drone that blocks my goal (or both sides): wait until it moves.
            allowed = math.sqrt(2.0 * t.decel_mps2 * max(0.0, distance))
            k = min(1.0, allowed / pref_speed) if pref_speed > 0.05 else 1.0
            if k < factor:
                factor = k
            state, detail = 'hold', 'holding for %s' % peer
        if factor < 1.0 and state != 'hold':
            if state == 'clear':
                state, detail = 'yield', 'yielding to %s' % ', '.join(str(p) for p in yields_to)
            else:
                detail += ', yielding to %s' % ', '.join(str(p) for p in yields_to)
        if blocked_goal:
            self.blocked_since = self.blocked_since if self.blocked_since is not None else now
            self.goal_blocked = now - self.blocked_since >= give_up_s
            if self.goal_blocked:
                detail += ' (goal blocked: leg ended %.0f m short)' % remaining
        else:
            self.blocked_since, self.goal_blocked = None, False
        self.state, self.detail = state, detail
        return (velocity[0] * factor, velocity[1] * factor)


def with_values(**values):
    """A Tuning with some values changed (tune.py)."""
    names = {f.name for f in fields(Tuning)}
    return replace(DEFAULT, **{k: v for k, v in values.items() if k in names})


# ------------------------------------------------------------------ the full policy (sim + onboard)
EMERGENCY_S = 4.0


def last_resort(view, desired, neighbours, dt=0.1):
    """ORCA on the planned velocity, only when it would still come inside a peer's gate margin
    (radius minus the avoidance buffer) within EMERGENCY_S, or is inside it now. Returns
    (velocity, used)."""
    from . import orca
    px, py = view['pos']
    for n in neighbours:
        rel = (n['pos'][0] - px, n['pos'][1] - py)
        margin = n['radius'] - orca.GATE_BUFFER_M
        t, miss = time_to_closest(rel, (desired[0] - n['vel'][0], desired[1] - n['vel'][1]))
        if (miss < margin and t < EMERGENCY_S) or math.hypot(*rel) < margin:
            walls = orca.area_walls(view['pos'], view.get('area'), view['max_speed'])
            return orca.orca_velocity(view['pos'], view['vel'], desired, neighbours, view['max_speed'],
                                      EMERGENCY_S, dt, walls=walls), True
    return desired, False


def gate_neighbours(view):
    from . import orca
    own_speed = math.hypot(*view['vel'])
    out = []
    for n in view['neighbours']:
        g = orca.neighbour_for_gate(n['pos'], n['vel'], n['age'], view['sigma'], own_speed, n['sigma'],
                                    view['min_separation'])
        g['id'] = n.get('id')
        out.append(g)
    return out


class CoordinatedPolicy:
    """Simulator policy: one Coordinator per drone (and per leg), last-resort ORCA."""

    def __init__(self, tuning=DEFAULT):
        self.tuning = tuning
        self.drones = {}

    def __call__(self, view):
        neighbours = gate_neighbours(view)
        key = (view['id'], tuple(round(c, 3) for c in view['route_dir']))
        coordinator = self.drones.get(view['id'])
        if coordinator is None or coordinator[0] != key:
            coordinator = (key, Coordinator(self.tuning))
            self.drones[view['id']] = coordinator
        if not neighbours or view.get('done'):
            return view['pref']
        lane = dict(view, remaining=view.get('leg_remaining', view['remaining']))
        desired = coordinator[1](lane, neighbours, view['t'])
        vx, vy = last_resort(view, desired, neighbours)[0]
        return (vx, vy, coordinator[1].goal_blocked)     # sim.Episode: True ends this leg here
