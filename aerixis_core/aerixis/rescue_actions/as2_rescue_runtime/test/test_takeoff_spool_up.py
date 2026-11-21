"""Real drone 2026-11-21: every take-off aborted AIRCRAFT_UNSTABLE 2.8 s after arming, still on the ground.

The aircraft sat level (tilt 0.3 deg) but motor vibration at spool-up put single raw gyro samples at
55 deg/s (limit 45) and the accelerometer spread at 10 (limit 6). The take-off was cancelled, the
emergency stop dropped Offboard and PX4 disarmed. The rate check now uses the mean gyro over 0.3 s, and
vibration on the ground during take-off spool-up counts like touchdown contact."""
import math
import unittest

from as2_rescue_runtime.runtime_node import rate_estimate
from as2_rescue_runtime.safety import Evidence, Limits, Safety


def gyro(t0, t1, rate=50.0, noise_dps=0.0, roll_dps=0.0):
    out, n = [], int(round((t1 - t0) * rate))
    for k in range(n):
        wx = math.radians(roll_dps + noise_dps * (-1) ** k)
        wy = math.radians(noise_dps * (-1) ** (k // 2))
        out.append((t0 + k / rate, [wx, wy, 0.0]))
    return out


class RateEstimate(unittest.TestCase):
    def test_spool_up_vibration_averages_out(self):
        samples = gyro(9.0, 10.0, noise_dps=55.0)
        raw = math.degrees(math.hypot(*samples[-1][1][:2]))
        self.assertGreater(raw, 45.0)                       # the old single-sample value aborted
        tilt_rate, _ = rate_estimate(samples, 10.0)
        self.assertLess(tilt_rate, 10.0)

    def test_real_rotation_is_kept(self):
        tilt_rate, body = rate_estimate(gyro(9.0, 10.0, noise_dps=30.0, roll_dps=80.0), 10.0)
        self.assertGreater(tilt_rate, 60.0)
        self.assertGreaterEqual(body, tilt_rate)

    def test_few_samples_use_the_newest_and_none_is_unknown(self):
        tilt_rate, _ = rate_estimate([(9.95, [math.radians(50), 0, 0])], 10.0)
        self.assertAlmostEqual(tilt_rate, 50.0, places=3)
        self.assertTrue(math.isnan(rate_estimate([], 10.0)[0]))


class Clock:
    def __init__(self):
        self.value = 1000.0

    def __call__(self):
        return self.value


class SpoolUpOnTheGround(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.e = Evidence(self.clock)
        self.safety = Safety(self.e)

    def vehicle(self, **kw):
        v = dict(position=[0, 0, 0], frame_id='earth', position_valid=True, connected=True, speed=0.06,
                 tilt_deg=0.3, body_rate_dps=5, tilt_rate_dps=5, vibration_rms=10.3, battery=0.63,
                 platform_state=2)
        v.update(kw)
        self.clock.value += 0.05
        self.e.put('vehicle', v)
        return self.safety.evaluate()

    def test_spool_up_vibration_on_the_ground_does_not_abort(self):
        for _ in range(60):                                  # 3 s of spool-up
            flags = self.vehicle()
        self.assertFalse(flags['AbortRequested'], flags['health'])
        self.assertTrue(flags['VehicleHealthy'], flags['health'])

    def test_vibration_alone_never_aborts_by_default(self):
        # Aerostack2 has no vibration abort; AERIXIS reports it (warning) and leaves it to PX4.
        for _ in range(20):
            flags = self.vehicle(speed=0.5, vibration_rms=25.0)
        self.assertFalse(flags['AbortRequested'], flags['health'])
        self.assertTrue(flags['VehicleHealthy'], flags['health'])

    def test_unknown_vibration_does_not_withdraw_readiness(self):
        for _ in range(5):
            flags = self.vehicle(speed=0.5, platform_state=3, vibration_rms=float('nan'))
        self.assertTrue(flags['VehicleHealthy'], flags['health'])

    def test_vibration_abort_can_be_switched_back_on(self):
        self.safety = Safety(self.e, Limits(vibration_aborts=True))
        for _ in range(20):
            flags = self.vehicle(speed=0.5, vibration_rms=25.0)
        self.assertTrue(flags['AbortRequested'])

    def test_real_drone_climb_tilt_and_rates_are_far_inside_the_limits(self):
        for _ in range(20):
            flags = self.vehicle(speed=0.35, platform_state=2, tilt_deg=25, tilt_rate_dps=90, vibration_rms=9.0)
        self.assertFalse(flags['AbortRequested'], flags['health'])

    def test_a_flip_still_aborts(self):
        for _ in range(20):
            flags = self.vehicle(speed=0.5, platform_state=3, tilt_deg=20, tilt_rate_dps=200)
        self.assertTrue(flags['AbortRequested'])

    def test_stable_climb_with_the_real_drone_vibration_does_not_abort(self):
        # 2026-11-21: aborted at 1-1.5 m with tilt 1.2-1.5 deg, rates 2-4 deg/s, vibration 8.9-9.0.
        for _ in range(40):
            flags = self.vehicle(speed=0.35, tilt_deg=1.5, tilt_rate_dps=3.6, body_rate_dps=8.7, vibration_rms=9.0)
        self.assertFalse(flags['AbortRequested'], flags['health'])
        self.assertTrue(flags['VehicleHealthy'], flags['health'])

    def test_tilt_still_aborts_on_the_ground(self):
        for _ in range(20):
            flags = self.vehicle(tilt_deg=70)
        self.assertTrue(flags['AbortRequested'])


if __name__ == '__main__':
    unittest.main()
