"""Offline lock regression tests: no sockets, video source, or actuator."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from dual_tracking import DualTracker


class Nano:
    def __init__(self):
        self.ok = True
        self.xywh = (100, 60, 80, 160)
        self.score = .9
        self.calls = self.inits = 0
        self.on_update = lambda: None

    def init(self, frame, box):
        self.inits += 1
        self.xywh = box

    def update(self, frame):
        self.calls += 1
        self.on_update()
        return self.ok, self.xywh

    def getTrackingScore(self):
        return self.score


class OC:
    def __init__(self, ids):
        self.ids = ids
        self.trackers = [SimpleNamespace(id=i-1, hits=2) for i in ids]

    def update(self, arr, *args):
        return np.array([list(d[:4]) + [i] for d, i in zip(arr, self.ids)])


class LockTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.nano = Nano()
        self.factory_calls = 0
        def factory():
            self.factory_calls += 1
            return self.nano
        self.t = DualTracker(".", factory=factory, clock=lambda: self.now)
        self.frame = np.zeros((360, 640, 3), np.uint8)
        self.box = [100, 60, 180, 220]
        self.t._seed(self.frame, 1, self.now, self.box, ())
        self.t.selected_id = self.t.oc_id = 1
        self.t.selected_cls = 0
        self.t.selected_generation = 0
        self.t.last_detection_t = self.now
        self.t.last_detection_box = self.box
        self.fid = 1

    def step(self, result=None, advance=.04):
        self.now += advance
        self.fid += 1
        return self.t.process(self.frame, self.fid, self.now, result)[1]

    def result(self, ids, boxes):
        self.t.ocs = {0: OC(ids)}
        return (self.fid, self.now, [b+[.9] for b in boxes], self.frame)

    def test_failed_outside_box_retains_identity_and_stops(self):
        self.nano.ok = False
        self.nano.xywh = (800, 0, 80, 160)
        self.assertIsNone(self.step())
        self.assertEqual(self.t.selected_id, 1)

    def test_brief_score_dip_requires_two_good_fresh_frames(self):
        self.nano.score = .1
        self.assertIsNone(self.step())
        self.nano.score = .9
        self.assertIsNone(self.step())
        self.assertEqual(self.step()["id"], 1)
        self.assertEqual(self.factory_calls, 1)

    def test_duplicate_frame_does_not_count_as_recovery(self):
        self.nano.score = .1
        self.step()
        self.nano.score = .9
        self.step()
        calls = self.nano.calls
        self.assertIsNone(self.t.process(self.frame, self.fid, self.now)[1])
        self.assertEqual(calls, self.nano.calls)
        self.assertIsNotNone(self.step())

    def test_uncertain_recovery_has_deadline(self):
        self.nano.score = .1
        self.step()
        self.nano.score = .9
        self.assertIsNone(self.step(advance=.3))
        self.assertFalse(self.t.nano_initialized)
        self.assertEqual(self.t.selected_id, 1)

    def test_ambiguity_blocks_motion_despite_good_nano(self):
        result = self.result([1, 2], [self.box, [110, 60, 190, 220]])
        self.assertIsNone(self.step(result))
        self.assertIsNone(self.step())
        self.assertEqual(self.t.selected_id, 1)
        self.assertIsNotNone(self.step(self.result([1], [self.box])))

    def test_id_change_needs_three_distinct_detections(self):
        self.t.known_max_id = 2                               # ID 2 already existed: maybe a neighbour
        for _ in range(2):
            self.assertIsNone(self.step(self.result([2], [self.box])))
        self.assertIsNotNone(self.step(self.result([2], [self.box])))
        self.assertEqual(self.t.oc_id, 2)
        self.assertEqual(self.t.selected_id, 1)

    def test_reborn_id_on_a_confident_nano_box_reattaches_at_once(self):
        # Live, Pi 5 + A8: OC-SORT lost the moving person between gappy detections and gave them a
        # new ID; waiting for three detections released the lock ("identity in doubt").
        self.t.known_max_id = 1
        self.step()                                           # Nano confident on our box
        self.assertIsNotNone(self.step(self.result([7], [self.box])))
        self.assertEqual(self.t.oc_id, 7)
        self.assertIsNone(self.t.motion_block)
        self.assertEqual(self.t.known_max_id, 7)
        self.assertEqual(self.t.selected_id, 1)

    def test_reborn_id_with_a_doubtful_nano_still_needs_three(self):
        self.t.known_max_id = 1
        self.nano.score = .5                                  # valid for Nano, but not confident
        self.step()
        self.assertIsNone(self.step(self.result([7], [self.box])))
        self.assertEqual(self.t.oc_id, 1)

    def test_reborn_id_next_to_someone_else_still_needs_three(self):
        self.t.known_max_id = 1
        self.step()
        self.assertIsNone(self.step(self.result([7, 3], [self.box, [110, 60, 190, 220]])))
        self.assertEqual(self.t.oc_id, 1)

    def test_lone_reborn_id_with_a_jumped_box_size_reattaches_at_once(self):
        # 2026-11-17 live: a close person's detection box jumped in size, the reborn ID overlapped
        # NanoTrack's box by 0.3-0.5 and waited for three detections -> "identity in doubt" releases.
        self.t.known_max_id = 1
        self.step()
        bigger = [80, 40, 200, 260]                           # IoU with our box 0.48
        self.assertIsNotNone(self.step(self.result([7], [bigger])))
        self.assertEqual(self.t.oc_id, 7)
        self.assertIsNone(self.t.motion_block)

    def test_jumped_box_next_to_someone_else_still_needs_three(self):
        self.t.known_max_id = 1
        self.step()
        bigger, far = [80, 40, 200, 260], [500, 60, 580, 220]   # second person far away (no overlap)
        self.assertIsNone(self.step(self.result([7, 3], [bigger, far])))
        self.assertEqual(self.t.oc_id, 1)

    def test_lone_old_id_still_needs_three(self):
        # An ID that existed before ours was confirmed may be a neighbour NanoTrack slid onto.
        self.t.known_max_id = 5
        self.step()
        self.assertIsNone(self.step(self.result([4], [[80, 40, 200, 260]])))
        self.assertEqual(self.t.oc_id, 1)

    def test_detector_rate_limit_only_while_clearly_locked(self):
        self.step()                                           # LOCKED, Nano 0.9, box in the middle
        self.assertEqual(self.t.state, 'LOCKED')
        self.assertFalse(self.t.wants_detection(self.now, self.now - .05))   # 10 Hz: wait
        self.assertTrue(self.t.wants_detection(self.now, self.now - .11))
        self.t.motion_block = 'OC-SORT identity changed; waiting for three matching detections'
        self.assertTrue(self.t.wants_detection(self.now, self.now - .01))    # identity work: full speed
        self.t.motion_block = None
        self.nano.score = .7
        self.step()
        self.assertTrue(self.t.wants_detection(self.now, self.now - .01))    # Nano not confident
        self.t.locked_detect_hz = 0
        self.nano.score = .9
        self.step()
        self.assertTrue(self.t.wants_detection(self.now, self.now - .01))    # limit switched off

    def test_detector_runs_full_speed_near_the_edge_and_while_searching(self):
        self.t.box = [600, 60, 640, 220]                      # touching the right border
        self.t.state = 'LOCKED'
        self.assertTrue(self.t.wants_detection(self.now, self.now - .01))
        self.t.state = 'SEARCHING'
        self.t.box = list(self.box)
        self.assertTrue(self.t.wants_detection(self.now, self.now - .01))

    def test_stale_during_nano_update_cannot_drive(self):
        self.nano.on_update = lambda: setattr(self, "now", self.now+.5)
        self.assertIsNone(self.step())

    def hold(self, seconds, advance=.04):
        target = None
        for _ in range(int(seconds / advance)):
            target = self.step(advance=advance)
        return target

    def test_confident_nano_holds_the_lock_while_the_detector_is_quiet(self):
        # Small target at altitude: no detections, but NanoTrack is sure and the box is well inside.
        self.assertIsNotNone(self.hold(3.5))
        self.assertIn("holding", self.t.reason)
        self.assertIsNone(self.hold(1.0))                     # beyond nano_hold_s (4 s): movement stops
        self.assertEqual(self.t.selected_id, 1)               # but the selection is still held

    def test_detector_expiry_stops_a_doubtful_nano(self):
        self.nano.score = .5                                  # valid for Nano, below hold_score
        self.assertIsNone(self.hold(2.2))
        self.assertEqual(self.t.selected_id, 1)

    def test_detection_elsewhere_ends_the_long_hold(self):
        # Others seen, ours missed: only the normal 2 s grace, no 4 s NanoTrack hold.
        self.hold(2.2)
        self.assertIsNone(self.step(self.result([5], [[400, 60, 480, 220]])))
        self.assertIn("expired", self.t.reason)
        self.assertEqual(self.t.selected_id, 1)

    def test_a_miss_in_a_crowd_does_not_stop_the_gimbal(self):
        self.assertIsNotNone(self.step(self.result([5], [[400, 60, 480, 220]])))   # ours missed once
        self.assertIsNone(self.t.motion_block)
        self.assertIsNotNone(self.step(self.result([1], [self.box])))               # ours seen again

    def test_overlapping_other_person_still_stops(self):
        self.assertIsNone(self.step(self.result([1, 2], [self.box, [104, 60, 184, 220]])))
        self.assertIn("ambiguous", self.t.reason)

    def test_target_leaving_the_frame_releases_the_selection(self):
        for x in range(85, 0, -15):                           # walks to the left edge
            self.nano.xywh = (x, 60, 80, 160)
            self.step()
        self.nano.ok = False                                  # gone out of the picture
        self.hold(1.2)
        self.assertIsNone(self.t.selected_id)
        self.assertEqual(self.t.reason, "target left the frame")
        self.assertEqual(self.t.state, "SEARCHING")

    def test_person_filling_the_frame_height_keeps_the_lock(self):
        # Pi 5 + A8, 2026-11-14: a person close to the camera spans the whole 360 px height. With
        # NanoTrack at 0.91 and the detector quiet (low score on a cut-off person) the lock must
        # hold and the gimbal keep moving; before, it stopped after 0.3 s and released after 1 s.
        self.nano.xywh = (250, -10, 160, 380)                 # taller than the picture
        self.t.box = [250., -10., 410., 370.]                 # walked up to the camera earlier
        target = self.hold(1.5)
        self.assertIsNotNone(target)
        self.assertEqual(self.t.state, "LOCKED")
        self.assertEqual(self.t.selected_id, 1)
        self.assertFalse(self.t._at_edge([250, 0, 410, 360]))

    def test_frame_filling_person_walking_out_sideways_is_still_released(self):
        self.t.box = [250., -10., 410., 370.]
        for x in range(250, -10, -40):                        # full height, walks to the left edge
            self.nano.xywh = (x, -10, 160, 380)
            self.step()
        self.assertTrue(self.t._at_edge(self.t.box))          # touches left, not right: leaving
        self.nano.ok = False
        self.hold(1.2)
        self.assertIsNone(self.t.selected_id)
        self.assertEqual(self.t.reason, "target left the frame")

    def test_close_person_cut_off_at_the_bottom_keeps_the_lock(self):
        # The common close-up seen live: head in the picture, legs cut off by the bottom border
        # (box 307-360 px of 360). One border only, but the box is big: not leaving.
        self.nano.xywh = (250, 50, 160, 330)
        self.t.box = [250., 50., 410., 380.]
        target = self.hold(3.0)
        self.assertIsNotNone(target)                          # gimbal still follows
        self.assertEqual(self.t.state, "LOCKED")
        self.assertEqual(self.t.selected_id, 1)

    def test_confident_nano_at_a_side_edge_is_not_released_early(self):
        # Small target at the left edge, detector quiet: the gimbal stops (only fresh detections may
        # move it there), but the selection is not dropped while NanoTrack still sees it ...
        self.nano.xywh = (5, 60, 80, 160)
        self.t.box = [5., 60., 85., 220.]
        self.assertIsNone(self.hold(1.5))
        self.assertEqual(self.t.selected_id, 1)
        # ... and is released as soon as NanoTrack loses it too.
        self.nano.ok = False
        self.hold(1.2)
        self.assertIsNone(self.t.selected_id)
        self.assertEqual(self.t.reason, "target left the frame")

    def test_edge_rule_by_side(self):
        t = self.t
        self.assertTrue(t._at_edge([0, 100, 80, 200]))        # left only
        self.assertTrue(t._at_edge([560, 100, 640, 200]))     # right only
        self.assertTrue(t._at_edge([200, 0, 280, 200]))       # top only
        self.assertTrue(t._at_edge([200, 0, 280, 360]) is False)   # top and bottom: bigger than the frame
        self.assertFalse(t._at_edge([0, 0, 640, 360]))        # fills the whole picture
        self.assertTrue(t._at_edge([0, 0, 300, 360]))         # full height, at the left edge only
        self.assertFalse(t._at_edge([250, 50, 410, 360]))     # bottom only, but 86 % of the height
        self.assertTrue(t._at_edge([250, 250, 330, 360]))     # bottom only, small: leaving
        self.assertFalse(t._at_edge([200, 100, 280, 200]))    # well inside

    def test_target_lost_in_the_middle_is_released_after_five_seconds(self):
        self.nano.ok = False
        self.hold(4.5)
        self.assertEqual(self.t.selected_id, 1)               # short occlusion: kept
        self.hold(0.7)
        self.assertIsNone(self.t.selected_id)
        self.assertIn("not seen", self.t.reason)

    def test_next_target_is_selected_after_a_release(self):
        self.nano.ok = False
        self.hold(5.2)
        self.nano.ok = True
        self.t.ocs = {}
        for _ in range(4):
            self.fid += 1
            self.now += .04
            target = self.t.process(self.frame, self.fid, self.now,
                                    (self.fid, self.now, [[300, 60, 380, 220, .9]], self.frame))[1]
        self.assertIsNotNone(self.t.selected_id)
        self.assertEqual(self.t.releases, 1)

    def test_reseed_keeps_loaded_networks(self):
        self.assertTrue(self.t._seed(self.frame, 2, self.now, self.box, ()))
        self.assertEqual(self.factory_calls, 1)
        self.assertEqual(self.nano.inits, 2)

    def test_replay_budget_fails_closed(self):
        history = [(2, self.now, self.frame), (3, self.now, self.frame)]
        with patch("dual_tracking.time.perf_counter", side_effect=[0., .1, .11]):
            self.assertFalse(self.t._seed(self.frame, 1, self.now, self.box, history))
        self.assertFalse(self.t.nano_initialized)

    def test_actual_ocsort_acquires_after_confirmation(self):
        self.t.reset()
        for _ in range(3):
            self.fid += 1
            self.now += .04
            result = (self.fid, self.now, [self.box+[.9]], self.frame)
            target = self.t.process(self.frame, self.fid, self.now, result)[1]
            if self.t.selected_id is not None:
                break
        self.assertIsNotNone(target)


if __name__ == "__main__":
    unittest.main()
