"""Bearing Kalman for the A8 gimbal: convergence, sign learning, fallbacks (2026-11-17)."""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from bearing_kalman import AxisKalman, BearingEstimator  # noqa: E402

HFOV, VFOV, W, H = 65.0, 42.0, 640, 360
TAN_H, TAN_V = math.tan(math.radians(HFOV / 2)), math.tan(math.radians(VFOV / 2))


def pixel(offset_x_deg, offset_y_deg):
    return (W / 2 * (1 + math.tan(math.radians(offset_x_deg)) / TAN_H),
            H / 2 * (1 + math.tan(math.radians(offset_y_deg)) / TAN_V))


class Scene:
    """Person walking at a constant bearing rate; gimbal sweeping; picture offset = bearing - k * gimbal."""

    def __init__(self, k_yaw, k_pitch, person_rate=3.0, seed=1):
        self.ky, self.kp, self.rate = k_yaw, k_pitch, person_rate
        self.rand = random.Random(seed)

    def gimbal(self, t):
        return (10 * math.sin(0.9 * t), -20 + 6 * math.sin(0.7 * t),
                10 * 0.9 * math.cos(0.9 * t), 6 * 0.7 * math.cos(0.7 * t))

    def bearing(self, t):
        return 2.0 + self.rate * t, -22.0 + 0.5 * t

    def offsets(self, t):
        g, b = self.gimbal(t), self.bearing(t)
        return b[0] - self.ky * g[0], b[1] - self.kp * g[1]

    def attitude(self, t):
        g = self.gimbal(t)
        return dict(yaw=g[0], pitch=g[1], yaw_rate=g[2], pitch_rate=g[3], age_s=0.0)

    def run(self, est, seconds=6.0, hz=15.0, noise_px=1.5):
        t = 0.0
        while t < seconds:
            ox, oy = self.offsets(t)
            cx, cy = pixel(ox, oy)
            est.observe(1, cx + self.rand.gauss(0, noise_px), cy + self.rand.gauss(0, noise_px), W, H,
                        t, self.attitude(t), t)
            t += 1.0 / hz
        return t


def teach(est, a_yaw, s_yaw, a_pitch, s_pitch, n=40, seed=2):
    """Control-loop samples: the controller corrects a picture error with command sign s; the gimbal
    angle then moves with sign a per command unit (plus noise)."""
    rand = random.Random(seed)
    for _ in range(n):
        ex, ey = rand.uniform(-.8, .8), rand.uniform(-.8, .8)
        cx, cy = s_yaw * 60 * ex, s_pitch * 60 * ey
        att = dict(yaw=0.0, pitch=-20.0, yaw_rate=a_yaw * 0.7 * cx + rand.gauss(0, 1),
                   pitch_rate=a_pitch * 0.7 * cy + rand.gauss(0, 1), age_s=0.0)
        est.learn(cx, cy, ex, ey, att, deadband=.035)


class AxisTests(unittest.TestCase):
    def test_constant_rate_is_learned_and_predicted(self):
        f, rand = AxisKalman(), random.Random(3)
        t = 0.0
        while t < 2.0:
            f.update(t, 10 + 20 * t + rand.gauss(0, .5))
            t += 1 / 15
        angle, rate = f.at(t + .2)
        self.assertAlmostEqual(rate, 20.0, delta=2.0)
        self.assertAlmostEqual(angle, 10 + 20 * (t + .2), delta=1.0)


class SignLearning(unittest.TestCase):
    def test_sign_is_the_gimbal_response_times_the_controller_direction(self):
        for a in (+1, -1):
            for s in (+1, -1):
                with self.subTest(response=a, controller=s):
                    est = BearingEstimator(HFOV, VFOV)
                    teach(est, a, s, -a, s)
                    self.assertEqual(est.x.sign, a * s)
                    self.assertEqual(est.y.sign, -a * s)

    def test_no_sign_when_the_response_is_mixed(self):
        est, rand = BearingEstimator(HFOV, VFOV), random.Random(5)
        for i in range(60):                                   # half the samples each way: unclear
            ex = rand.uniform(.2, .8)
            sign = 1 if i % 2 else -1
            est.learn(60 * ex, 0, ex, 0, dict(yaw=0, pitch=0, yaw_rate=sign * 30.0, pitch_rate=0.0, age_s=0.0), .035)
        self.assertIsNone(est.x.sign)

    def test_no_sign_from_a_still_gimbal_or_stale_attitude(self):
        est = BearingEstimator(HFOV, VFOV)
        for _ in range(50):
            est.learn(40, 40, .5, .5, dict(yaw=0, pitch=0, yaw_rate=0.0, pitch_rate=0.0, age_s=0.0), .035)
            est.learn(40, 40, .5, .5, dict(yaw=0, pitch=0, yaw_rate=20.0, pitch_rate=20.0, age_s=0.6), .035)
        self.assertIsNone(est.x.sign)
        self.assertIsNone(est.y.sign)

    def test_prediction_with_the_learned_sign_matches_the_scene(self):
        for ky, kp in ((+1, -1), (-1, +1)):
            with self.subTest(yaw=ky, pitch=kp):
                est, scene = BearingEstimator(HFOV, VFOV), Scene(ky, kp)
                teach(est, ky, +1, kp, +1)                 # learns k = a * s = (ky, kp)
                t = scene.run(est)
                future = t - 1 / 15 + 0.2
                got = est.predict_offset(future, scene.attitude(future), future)
                self.assertIsNotNone(got)
                want_x, want_y = scene.offsets(future)
                self.assertAlmostEqual(math.degrees(math.atan(got[0] * TAN_H)), want_x, delta=1.0)
                self.assertAlmostEqual(math.degrees(math.atan(got[1] * TAN_V)), want_y, delta=1.0)

    def test_kalman_beats_the_image_plane_speed_while_the_gimbal_turns(self):
        est, scene = BearingEstimator(HFOV, VFOV), Scene(+1, -1)
        teach(est, +1, +1, -1, +1)
        t = scene.run(est)
        last, lead = t - 1 / 15, 0.2
        o1, o0 = scene.offsets(last), scene.offsets(last - 1 / 15)
        old = o1[0] + (o1[0] - o0[0]) * 15 * lead      # old: picture speed, extrapolated
        got = est.predict_offset(last + lead, scene.attitude(last + lead), last + lead)
        new = math.degrees(math.atan(got[0] * TAN_H))
        truth = scene.offsets(last + lead)[0]
        self.assertLess(abs(new - truth), abs(old - truth))


class Fallbacks(unittest.TestCase):
    def test_no_prediction_before_the_sign_is_known(self):
        est, scene = BearingEstimator(HFOV, VFOV), Scene(+1, -1)
        t = scene.run(est)
        self.assertIsNone(est.predict_offset(t + .2, scene.attitude(t), t))

    def test_stale_attitude_means_no_prediction(self):
        est, scene = BearingEstimator(HFOV, VFOV), Scene(+1, -1)
        teach(est, +1, +1, -1, +1)
        t = scene.run(est)
        att = scene.attitude(t)
        att['age_s'] = 0.5                                    # older than 0.3 s
        self.assertIsNone(est.predict_offset(t + .2, att, t))

    def test_new_person_restarts_the_filter_but_keeps_the_learned_sign(self):
        est, scene = BearingEstimator(HFOV, VFOV), Scene(-1, +1)
        teach(est, -1, +1, +1, +1)
        t = scene.run(est)
        est.observe(2, 100, 100, W, H, t, scene.attitude(t), t)
        self.assertEqual(est.x.sign, -1)
        self.assertEqual(est.x.filters[-1].x[1], 0.0)          # rate restarted for the new person


if __name__ == '__main__':
    unittest.main()
