"""A8 mini whose motors are off (Pi 5 bench, 2026-11-04, gimbal firmware 0.3.7): it answers every
query and ACKs "centre", but its angle never changes until a power cycle. The tracker must say so
clearly, and must not flood the gimbal with "speed 0" packets while it has no target."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))
from siyi_startup import center_and_verify  # noqa: E402
from as2_link import MotorWatchdog  # noqa: E402
from test_siyi_startup import ADDRESS, Clock, Gimbal  # noqa: E402


class StartupMotorsOffTests(unittest.TestCase):
    def test_centre_with_the_measured_pitch_offset_verifies(self):
        clock = Clock()
        sock = Gimbal(clock, attitude=(-1.3, 3.3, 0.0, 0.0))         # bench, after a power cycle
        result = center_and_verify(sock, ADDRESS, timeout=3.0, clock=clock, sleep=clock.sleep)
        self.assertAlmostEqual(result['pitch'], 3.3)

    def test_ack_but_no_movement_says_motors_not_responding(self):
        clock = Clock()
        sock = Gimbal(clock, attitude=(-11.7, 2.0, 0.0, 0.0))        # as measured on the bench
        with self.assertRaisesRegex(RuntimeError, 'motors not responding.*yaw -11.7.*Power-cycle'):
            center_and_verify(sock, ADDRESS, timeout=3.0, clock=clock, sleep=clock.sleep)

    def test_no_reply_at_all_says_so(self):
        clock = Clock()
        sock = Gimbal(clock, attitude=None, send_ack=False)
        with self.assertRaisesRegex(RuntimeError, 'no fresh attitude reply'):
            center_and_verify(sock, ADDRESS, timeout=3.0, clock=clock, sleep=clock.sleep)


def sample(yaw, pitch, age=0.1):
    return dict(yaw=yaw, pitch=pitch, roll=0.0, age_s=age)


class MotorWatchdogTests(unittest.TestCase):
    def test_told_to_turn_but_angle_still_is_a_fault_once(self):
        w = MotorWatchdog()
        out = [w.update(t / 10, (40, 0), sample(-11.7, 2.0)) for t in range(0, 40)]
        faults = [o for o in out if o]
        self.assertEqual(len(faults), 1)
        self.assertIn('motors not responding', faults[0])
        self.assertTrue(w.fault)

    def test_a_moving_gimbal_is_fine(self):
        w = MotorWatchdog()
        for t in range(0, 60):
            self.assertEqual(w.update(t / 10, (40, 0), sample(-11.7 + t * 0.4, 2.0)), '')
        self.assertEqual(w.fault, '')

    def test_at_rest_or_without_feedback_no_verdict(self):
        w = MotorWatchdog()
        for t in range(0, 60):
            self.assertEqual(w.update(t / 10, (0, 0), sample(-11.7, 2.0)), '')
            self.assertEqual(w.update(t / 10, (40, 0), None), '')
            self.assertEqual(w.update(t / 10, (40, 0), sample(-11.7, 2.0, age=5.0)), '')
        self.assertEqual(w.fault, '')

    def test_absolute_move_that_never_happens_is_a_fault(self):
        w = MotorWatchdog()
        target = (0.0, -45.0, 0.0)                                   # set_attitude to -45 deg
        faults = [w.update(t / 10, None, sample(-11.7, 2.0), target) for t in range(0, 40)]
        self.assertTrue(any(faults))


class IdleFloodTests(unittest.TestCase):
    def test_at_rest_only_a_few_stops_then_one_per_second(self):
        import hybrid_tracker as ht

        class Sock:
            def __init__(self):
                self.sent = []

            def sendto(self, data, address):
                self.sent.append(data)

        g = ht.UnifiedGimbalController.__new__(ht.UnifiedGimbalController)
        g.preview_only, g.mode, g.siyi_active, g.mav_master = False, 'siyi_udp', True, None
        g.max_rate, g.siyi_command_cap, g.seq = 60.0, 100, 0
        g.siyi_ip, g.siyi_port, g.udp_sock = '192.168.144.25', 37260, Sock()
        import logging
        g._tx_log = logging.getLogger('test')
        clock = [100.0]
        real = ht.time.monotonic
        ht.time.monotonic = lambda: clock[0]
        try:
            for _ in range(10):                       # tracking: every packet goes out
                g._transmit(10.0, 20.0, 0, 0); clock[0] += 0.02
            moving = len(g.udp_sock.sent)
            for _ in range(500):                      # 10 s at rest at 50 Hz
                g._transmit(0.0, 0.0, 0, 0); clock[0] += 0.02
            at_rest = len(g.udp_sock.sent) - moving
        finally:
            ht.time.monotonic = real
        self.assertEqual(moving, 10)
        self.assertLessEqual(at_rest, ht.IDLE_STOP_REPEATS + 11)    # was 500
        self.assertGreaterEqual(at_rest, ht.IDLE_STOP_REPEATS + 9)  # still a stop every second


if __name__ == '__main__':
    unittest.main()
