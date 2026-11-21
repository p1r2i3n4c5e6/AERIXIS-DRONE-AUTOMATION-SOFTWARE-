"""Coordinated avoidance (2026-11-02): right of way, yield by speed on the own lane, one planned
curve, no weaving (SITL mission 7: both drones swerved at the squares' shared edge and came back)."""
import math
import unittest

from as2_rescue_avoidance import coordinate, links, scenarios, sim
from as2_rescue_avoidance.coordinate import Coordinator, rank


def view(pos=(0.0, 0.0), vel=(1.5, 0.0), pref=(1.5, 0.0), ident='drone1', remaining=60.0, cross=0.0, area=None):
    return dict(id=ident, pos=pos, vel=vel, pref=pref, speed=1.5, max_speed=2.25, route_dir=(1.0, 0.0),
                cross_track=cross, remaining=remaining, area=area)


def peer(ident, pos, vel, radius=5.0):
    return dict(id=ident, pos=pos, vel=vel, radius=radius)


class RightOfWayTests(unittest.TestCase):
    def test_lower_number_first(self):
        self.assertLess(rank('drone0'), rank('drone1'))
        self.assertLess(rank('drone2'), rank('drone10'))
        self.assertLess(rank(0), rank(3))

    def test_crossing_lower_rank_yields_by_speed_and_keeps_its_lane(self):
        # drone1 flies +x, drone0 crosses from the south, both reach the crossing together.
        c = Coordinator()
        vx, vy = c(view(ident='drone1'), [peer('drone0', (15.0, -15.0), (0.0, 1.5))], 0.0)
        self.assertEqual(c.state, 'yield')
        self.assertLess(vx, 1.5)
        self.assertAlmostEqual(vy, 0.0, places=6)                 # no sideways motion: lane kept

    def test_crossing_right_of_way_drone_keeps_lane_and_speed(self):
        c = Coordinator()
        vx, vy = c(view(ident='drone0', pref=(0.0, 1.5), vel=(0.0, 1.5)) | dict(route_dir=(0.0, 1.0)),
                   [peer('drone1', (-15.0, 15.0), (1.5, 0.0))], 0.0)
        self.assertEqual(c.state, 'clear')
        self.assertEqual((vx, vy), (0.0, 1.5))

    def test_head_on_right_of_way_drone_plans_one_curve_to_the_right(self):
        c = Coordinator()
        sides = []
        for k in range(30):           # the peer (yielder) slows to a stop on my lane
            px = 30.0 - 1.5 * k * 0.1 - 0.5 * max(0, k - 5) * 0.1
            vx, vy = c(view(ident='drone0', pos=(1.5 * k * 0.1, 0.0)), [peer('drone1', (px, 0.3), (-1.0, 0.0))], k * 0.1)
            sides.append(vy)
        self.assertEqual(c.state, 'curve')
        self.assertTrue(all(v <= 1e-9 for v in sides))             # always right (-y), never back and forth
        self.assertLess(sides[-1], -0.05)

    def test_head_on_lower_rank_drone_stops_on_its_lane(self):
        c = Coordinator()
        vx, vy = c(view(ident='drone1', pref=(-1.5, 0.0), vel=(-1.5, 0.0)) | dict(route_dir=(-1.0, 0.0)),
                   [peer('drone0', (-20.0, 0.0), (1.5, 0.0))], 0.0)
        self.assertEqual(c.state, 'yield')
        self.assertAlmostEqual(vy, 0.0, places=6)
        self.assertLess(abs(vx), 1.5)

    def test_a_drone_holding_still_on_the_lane_is_flown_around_whoever_it_is(self):
        c = Coordinator()
        for k in range(15):
            vx, vy = c(view(ident='drone3', pos=(0.15 * k, 0.0)), [peer('drone0', (25.0, 0.5), (0.0, 0.0))], 0.1 * k)
        self.assertEqual(c.state, 'curve')
        self.assertLess(vy, -0.05)

    def test_goal_blocked_by_a_hovering_drone_ends_the_leg_short_after_waiting(self):
        c = Coordinator()
        for k in range(330):
            c(view(ident='drone2', pos=(54.0, 0.0), vel=(0.0, 0.0), pref=(1.0, 0.0), remaining=6.0),
              [peer('drone0', (61.0, 0.0), (0.0, 0.0))], 0.1 * k)
            if k == 130:                       # 13 s: still waiting its turn (2026-11-11: 30 s)
                self.assertEqual(c.state, 'hold')
                self.assertFalse(c.goal_blocked)
        self.assertEqual(c.state, 'hold')
        self.assertTrue(c.goal_blocked)

    def test_a_drone_off_to_one_side_is_passed_on_the_shorter_side(self):
        # 2026-11-11: the side follows where the other drone is (before: right-hand unless 4 m shorter).
        for offset, sign in ((-1.5, 1.0), (1.5, -1.0)):          # it sits right / left of my lane
            c = Coordinator()
            for k in range(40):
                vx, vy = c(view(ident='drone0', pos=(0.5 * k * 0.1, 0.0), vel=(1.0, 0.0), pref=(1.0, 0.0), remaining=60.0),
                           [peer('drone1', (25.0, offset), (0.0, 0.0))], 0.1 * k)
            self.assertEqual(c.state, 'curve')
            self.assertEqual(c.curve['side'], int(sign))          # the side away from it ...
            self.assertGreater(sign * c.curve['d'], 3.0)          # ... and the offset goes that way
            self.assertLess(abs(c.curve['d']), 5.0 * 1.2 + 1.5)   # the short side, not around the far one
            self.assertGreaterEqual(sign * vy, 0.0)

    def test_follower_does_not_creep_in_on_one_line(self):
        # Same line, same direction, leader slower: the follower settles at a distance, never closes in.
        policy = coordinate.CoordinatedPolicy()
        scenario = scenarios.make('overtaking', 7)
        r = sim.run_episode(scenario, policy, links.PROFILES['base_station'], 7, rules=sim.RTK)
        self.assertEqual(r['collisions'], 0)
        self.assertEqual(r['violation_s'], 0.0)


class SimulatorTests(unittest.TestCase):
    def test_squares_lane_ends_safe_finished_and_without_weaving(self):
        for seed in range(100000, 100006):
            for link in ('base_station', 'lora'):
                r = sim.run_episode(scenarios.make('squares', seed), coordinate.CoordinatedPolicy(),
                                    links.PROFILES[link], seed, rules=sim.RTK)
                self.assertEqual(r['collisions'], 0, (seed, link))
                self.assertEqual(r['violation_s'], 0.0, (seed, link))
                self.assertTrue(r['completed'], (seed, link))
                self.assertLessEqual(r['weaves'], 4, (seed, link))       # 2 = the lane turns themselves

    def test_crossing_drones_stay_on_their_lanes(self):
        for seed in range(100000, 100006):
            r = sim.run_episode(scenarios.make('crossing', seed), coordinate.CoordinatedPolicy(),
                                links.PROFILES['base_station'], seed, rules=sim.RTK)
            self.assertEqual(r['collisions'], 0)
            self.assertLess(r['max_path_error'], 2.0)


if __name__ == '__main__':
    unittest.main()
