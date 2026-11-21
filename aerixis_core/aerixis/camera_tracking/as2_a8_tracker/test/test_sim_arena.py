"""Simulated tracker in the rescue arena: people given in the arena frame are converted to AS2's
earth frame from the first pose on the ground and the drone's spawn point (2026-10-31)."""
import rclpy
from geometry_msgs.msg import PoseStamped

from as2_a8_tracker.sim_vision_node import SimVision


def pose(x, y, z=0.0):
    msg = PoseStamped()
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
    msg.pose.orientation.w = 1.0
    return msg


def make(*params):
    rclpy.init(args=['--ros-args', *sum((['-p', p] for p in params), [])])
    return SimVision()


def test_arena_persons_follow_the_measured_earth_offset():
    node = make('persons:=20.0,5.0;-30.0,40.0', 'persons_frame:=arena', 'spawn_xy:=10.0,0.0')
    try:
        assert node.pose is None
        node.on_pose(pose(12.0, -4.0, 1.9))          # not on the ground yet: wait
        assert node.pose is None and not node.calibrated
        node.on_pose(pose(7.65, -3.73, 0.02))         # on the ground: earth - arena = (-2.35, -3.73)
        assert node.calibrated
        assert [round(v, 2) for v in node.people[0][:2]] == [17.65, 1.27]
        assert [round(v, 2) for v in node.people[1][:2]] == [-32.35, 36.27]
        node.on_pose(pose(-6.0, 20.0, 0.0))            # estimator jumps while settling: follow it
        assert [round(v, 2) for v in node.people[0][:2]] == [4.0, 25.0]
        node.on_pose(pose(7.65, -3.73, 0.02))         # settled again
        node.on_pose(pose(9.0, -3.0, 4.0))             # first take-off: offset frozen
        node.on_pose(pose(30.0, 30.0, 0.5))            # landed elsewhere: never re-measured
        assert [round(v, 2) for v in node.people[0][:2]] == [17.65, 1.27]
        assert node.frozen
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_default_earth_frame_is_unchanged():
    node = make('persons:=20.0,5.0')
    try:
        node.on_pose(pose(3.0, 4.0, 0.0))
        assert node.calibrated and node.people[0][:2] == [20.0, 5.0]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_true_gazebo_pose_uses_arena_persons_directly():
    import time
    node = make('persons:=20.0,5.0', 'persons_frame:=arena', 'spawn_xy:=10.0,0.0')
    try:
        node.on_pose(pose(7.65, -3.73, 0.0))                       # estimate (calibrated, offset applied)
        node.truth = ([10.0, 0.0, 12.0], 0.0, time.monotonic())    # true pose from Gazebo
        aircraft, yaw, people = node.view()
        assert aircraft == [10.0, 0.0, 12.0] and people[0][:2] == [20.0, 5.0]   # arena frame, no offset
        node.truth = ([10.0, 0.0, 12.0], 0.0, time.monotonic() - 2.0)          # stale: fall back
        aircraft, _, people = node.view()
        assert aircraft == [7.65, -3.73, 0.0] and [round(v, 2) for v in people[0][:2]] == [17.65, 1.27]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _detections(node, boxes, width=640, height=360):
    import json
    from std_msgs.msg import String
    node.on_detections(String(data=json.dumps(dict(width=width, height=height, boxes=boxes, infer_ms=10.0))))


def test_model_mode_picks_up_only_people_the_operator_model_has_a_box_on():
    # 2026-11-02: the operator's person model on the camera frames decides who is SEEN.
    import time
    node = make('persons:=20.0,0.0', 'detection_source:=model', 'start_pitch_deg:=-45.0')
    try:
        node.on_pose(pose(0.0, 0.0, 20.0))
        node.truth = None
        err = node.visible(0, [0.0, 0.0, 20.0], 0.0)
        assert err is not None                                     # in view by geometry
        node.tick()
        assert node.selected is None                               # but no model box: not seen
        u, v = 320 * (1 + err[0]), 180 * (1 + err[1])
        _detections(node, [[200.0, 20.0, 220.0, 50.0, 0.7]])       # a box somewhere else
        node.tick()
        assert node.selected is None
        _detections(node, [[u - 6, v - 15, u + 6, v + 15, 0.61]])  # the box on the person
        node.tick()
        assert node.selected == 0 and abs(node.model_conf - 0.61) < 1e-9
        node.detections = (node.detections[0], 640.0, 360.0, time.monotonic() - 5.0, 10.0)
        node.tick()
        assert node.selected == 0                                  # locked: kept like a tracker keeps it
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_auto_uses_the_model_only_while_its_detections_arrive():
    node = make('persons:=20.0,0.0', 'start_pitch_deg:=-45.0')       # detection_source auto
    try:
        node.on_pose(pose(0.0, 0.0, 20.0))
        assert node.model_mode() == 'truth'                          # no camera window: geometry
        node.tick()
        assert node.selected == 0
        node.drop('test')
        _detections(node, [])                                        # window running, model sees nobody
        assert node.model_mode() == 'model'
        node.tick()
        assert node.selected is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
