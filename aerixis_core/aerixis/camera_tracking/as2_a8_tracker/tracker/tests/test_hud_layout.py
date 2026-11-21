"""The HUD panel sits ABOVE the camera picture; the whole 16:9 picture stays visible (2026-11-17)."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import hybrid_tracker as ht  # noqa: E402


class HudLayout(unittest.TestCase):
    def draw(self, locked=None):
        picture = np.full((360, 640, 3), 200, np.uint8)
        return picture, ht.draw_frame(picture.copy(), [], locked, 'LOCKED', 30.0, 40.0, True, 640, 360,
                                      'Gimbal test', latency_str='Grab:1ms')

    def test_panel_is_stacked_above_the_full_picture(self):
        picture, vis = self.draw()
        self.assertEqual(vis.shape, (360 + ht.HUD_BANNER_H, 640, 3))
        # The picture's top rows (hidden under the panel before) are now visible below it.
        np.testing.assert_array_equal(vis[ht.HUD_BANNER_H:ht.HUD_BANNER_H + 40, 300:600],
                                      picture[0:40, 300:600])

    def test_lock_box_follows_the_picture(self):
        _, vis = self.draw(dict(id=3, box=[100, 50, 200, 300]))
        self.assertEqual(tuple(int(v) for v in vis[50 + ht.HUD_BANNER_H, 150]), (0, 0, 255))


if __name__ == '__main__':
    unittest.main()
