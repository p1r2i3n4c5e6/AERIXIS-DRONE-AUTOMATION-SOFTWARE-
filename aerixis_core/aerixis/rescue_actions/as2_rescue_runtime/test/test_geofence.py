"""Geofence (2026-11-02): the KML search area is a fence once the aircraft has been inside it."""
import unittest

from as2_rescue_runtime.engine import FENCE_MARGIN_M, FENCE_PERSIST_S
import test_avoidance_layer as base   # module import: pytest must not collect its tests twice

AREA = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0], [0.0, 100.0]]


class GeofenceTests(unittest.TestCase):
    setUp, tearDown, put, leg = (base.AvoidanceLayerTests.setUp, base.AvoidanceLayerTests.tearDown,
                                 base.AvoidanceLayerTests.put, base.AvoidanceLayerTests.leg)

    def fly(self, x, y, seconds=0.2):
        for _ in range(max(1, int(seconds / 0.1))):
            self.clock.value += 0.1
            self.put(position=(x, y, 15.0), velocity=(0.0, 0.0, 0.0))
            self.engine.tick()

    def test_leaving_the_area_after_being_inside_lands_or_returns(self):
        self.put(position=(50, 50, 15.0))
        self.leg('150;50;15')                                    # the mission starts...
        self.engine.vision.search_area = AREA                    # ...and its tree sets the area
        self.fly(50, 50)                                         # inside
        self.fly(100 + FENCE_MARGIN_M - 1, 50, 2.0)              # within the margin: fine
        self.assertEqual(self.engine.safety.abort_reason, '')
        self.fly(100 + FENCE_MARGIN_M + 3, 50, FENCE_PERSIST_S + 0.5)
        self.assertIn('GEOFENCE_BREACH', self.engine.safety.abort_reason)
        self.assertIn('stop', self.d.calls)
        self.assertFalse(self.engine.flags()['VehicleHealthy'])  # the tree's recovery takes over

    def test_launch_point_outside_and_the_return_are_allowed(self):
        self.put(position=(-40, -40, 15.0))
        self.leg('50;50;15')
        self.engine.vision.search_area = AREA
        self.fly(-40, -40, 3.0)                                  # launch outside, never inside yet
        self.assertEqual(self.engine.safety.abort_reason, '')
        self.fly(50, 50)
        self.engine.active = None                                # the leg ended
        self.engine.submit(dict(schema_version=1, stamp=self.clock(), mission_id='m', run_id='r', command_id='rtl',
                                operation='ReturnToLaunch', speed=2.0, timeout_s=300))
        self.fly(-40, -40, 3.0)                                  # flying home outside the area
        self.assertEqual(self.engine.safety.abort_reason, '')

    def test_no_area_no_fence(self):
        self.fly(500, 500, 3.0)
        self.assertEqual(self.engine.safety.abort_reason, '')


if __name__ == '__main__':
    unittest.main()
