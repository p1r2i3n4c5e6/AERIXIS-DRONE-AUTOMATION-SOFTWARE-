"""Exercise the real bridge executable with synthetic FC feedback; never connect to an FC.

Run on a dedicated localhost-only ROS domain. These are publication/transition tests,
not a flight simulation or evidence of aircraft stability.
"""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from px4_msgs.msg import (VehicleControlMode, VehicleRatesSetpoint,
                         VehicleAttitudeSetpoint, TrajectorySetpoint,
                         OffboardControlMode, VehicleCommand)
from as2_msgs.msg import PlatformInfo, ControlMode
from as2_msgs.srv import SetControlMode
from geometry_msgs.msg import TwistStamped
from std_srvs.srv import SetBool


class ControlOwnership(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '211':
            raise RuntimeError('Tests require ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=211')
        cls.exe = os.environ['AS2_PIXHAWK_TEST_EXECUTABLE']
        cls.config = str(Path(__file__).resolve().parents[1] / 'config/control_modes.yaml')
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='as2-authority-')
        self.log = open(Path(self.tmp.name) / 'platform.log', 'w+')
        self.node = rclpy.create_node('ownership_probe')
        self.base = '/ownership_test/fmu'
        self.ns = '/ownership_drone'
        self.msgs = {key: [] for key in ('rate', 'attitude', 'trajectory', 'heartbeat', 'command', 'info')}
        for key, typ, topic in (
            ('rate', VehicleRatesSetpoint, self.base + '/in/vehicle_rates_setpoint'),
            ('attitude', VehicleAttitudeSetpoint, self.base + '/in/vehicle_attitude_setpoint'),
            ('trajectory', TrajectorySetpoint, self.base + '/in/trajectory_setpoint'),
            ('heartbeat', OffboardControlMode, self.base + '/in/offboard_control_mode'),
            ('command', VehicleCommand, self.base + '/in/vehicle_command'),
            ('info', PlatformInfo, self.ns + '/platform/info')):
            self.node.create_subscription(typ, topic, lambda msg, key=key: self.msgs[key].append(msg), QOS)
        self.fc_pub = self.node.create_publisher(VehicleControlMode, self.base + '/out/vehicle_control_mode', QOS)
        self.twist_pub = self.node.create_publisher(TwistStamped, self.ns + '/actuator_command/twist', QOS)
        self.arm = self.node.create_client(SetBool, self.ns + '/set_arming_state')
        self.off = self.node.create_client(SetBool, self.ns + '/set_offboard_mode')
        self.mode = self.node.create_client(SetControlMode, self.ns + '/set_platform_control_mode')
        self.armed = False
        self.offboard = False
        self.feed_fc = True
        self.freeze_fc = False
        self.fc_timestamp = 1
        self.command_velocity = None
        self.command_stamp = None
        self.command_frame = 'ownership_drone/odom'
        args = [self.exe, '--ros-args', '-r', '__ns:=' + self.ns]
        params = {'control_modes_file': self.config, 'cmd_freq': '100.0', 'info_freq': '20.0',
                  'max_thrust': '29.0', 'min_thrust': '0.15', 'external_odom': 'false',
                  'fmu_prefix': '/ownership_test', 'target_system_id': '1'}
        for key, value in params.items():
            args += ['-p', key + ':=' + value]
        self.proc = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT)
        self.addCleanup(self.cleanup_bridge)
        self.spin(.6)
        self.assertTrue(self.arm.wait_for_service(
            timeout_sec=float(os.environ.get('AS2_TEST_STARTUP_TIMEOUT', '4'))))
        self.spin(.2)

    def cleanup_bridge(self):
        self.proc.send_signal(signal.SIGINT)
        try:
            self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait(timeout=3)
        # Retain the test name and node log in the chosen evidence folder.
        folder = os.environ.get('AS2_TEST_EVIDENCE')
        if folder:
            Path(folder).mkdir(parents=True, exist_ok=True)
            self.log.flush()
            self.log.seek(0)
            (Path(folder) / (self._testMethodName + '.log')).write_text(self.log.read())
        self.log.close()
        self.node.destroy_node()
        self.tmp.cleanup()
        time.sleep(.1)

    def spin(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            if self.feed_fc:
                if not self.freeze_fc:
                    self.fc_timestamp += 10000
                m = VehicleControlMode(timestamp=self.fc_timestamp,
                                       flag_armed=self.armed,
                                       flag_control_offboard_enabled=self.offboard)
                self.fc_pub.publish(m)
            if self.command_velocity is not None:
                m = TwistStamped()
                m.header.frame_id = self.command_frame
                m.header.stamp = self.command_stamp or self.node.get_clock().now().to_msg()
                m.twist.linear.x = float(self.command_velocity)
                self.twist_pub.publish(m)
            rclpy.spin_once(self.node, timeout_sec=.005)
            time.sleep(.005)
        self.assertIsNone(self.proc.poll(), 'bridge exited unexpectedly')

    def call(self, client, request):
        future = client.call_async(request)
        deadline = time.monotonic() + 3
        while not future.done() and time.monotonic() < deadline:
            self.spin(.01)
        self.assertTrue(future.done(), 'service timed out')
        return future.result()

    def set_speed(self):
        m = ControlMode(control_mode=ControlMode.SPEED, yaw_mode=ControlMode.YAW_SPEED)
        self.assertTrue(self.call(self.mode, SetControlMode.Request(control_mode=m)).success)

    def activate(self, armed=True):
        self.armed = armed
        self.spin(.1)
        request = self.off.call_async(SetBool.Request(data=True))
        self.spin(1.35)
        self.assertTrue(any(m.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE for m in self.msgs['command']))
        self.assertEqual(self.msgs['trajectory'], [])
        self.offboard = True
        self.spin(.15)
        self.assertTrue(request.done() and request.result().success)
        self.assertTrue(self.msgs['info'][-1].offboard)
        self.assertTrue(self.msgs['trajectory'])
        self.set_speed()
        self.command_velocity = .8
        self.spin(.2)

    def assert_quiet(self, duration=.3):
        self.spin(.08)  # drain messages queued before the transition
        counts = {k: len(self.msgs[k]) for k in ('rate', 'attitude', 'trajectory', 'heartbeat')}
        self.spin(duration)
        self.assertEqual(counts, {k: len(self.msgs[k]) for k in counts})
        self.assertFalse(self.msgs['rate'])
        self.assertFalse(self.msgs['attitude'])

    def test_startup_and_manual_arm_never_publish_flight_setpoints(self):
        request = self.arm.call_async(SetBool.Request(data=True))
        self.spin(.15)
        self.assertFalse(request.done())
        self.assertFalse(self.msgs['info'][-1].armed, 'request must not masquerade as feedback')
        self.armed = True
        self.spin(.1)
        self.assertTrue(request.done() and request.result().success)
        self.set_speed()
        self.command_velocity = 3.0
        self.assert_quiet(.5)

    def test_rejected_offboard_has_only_bounded_heartbeat(self):
        self.armed = True
        request = self.off.call_async(SetBool.Request(data=True))
        self.spin(1.35)
        self.assertFalse(self.msgs['info'][-1].offboard)
        self.assertTrue(self.msgs['heartbeat'])
        self.assertFalse(self.msgs['trajectory'])
        self.spin(3.2)
        self.assertTrue(request.done())
        self.assertFalse(request.result().success)
        self.assert_quiet()
        # A late or unrelated Offboard report cannot revive the timed-out session.
        self.offboard = True
        self.assert_quiet()

    def test_confirmed_offboard_converts_velocity_and_pilot_takeover_stops_it(self):
        self.activate()
        self.assertTrue(any(abs(m.velocity[1] - .8) < .01 for m in self.msgs['trajectory']))
        self.assertTrue(all(m.velocity[0] == 0 for m in self.msgs['trajectory']))
        self.offboard = False
        self.assert_quiet()
        self.offboard = True  # RC re-entry alone must not resume the old mission
        self.assert_quiet()

    def assert_zero_hold(self, duration=.65):
        # A pause in controller commands is a bounded STOP: zero velocity, never the old target.
        # The last command stays valid for its 0.5 s age limit first.
        self.spin(.55)
        start = len(self.msgs['trajectory'])
        self.spin(duration)
        held = self.msgs['trajectory'][start:]
        self.assertTrue(held, 'no hold setpoints during a short command pause')
        for m in held:
            self.assertEqual([float(v) for v in m.velocity], [0.0, 0.0, 0.0])

    def test_controller_loss_stops_heartbeat_and_does_not_replay_on_recovery(self):
        self.activate()
        self.command_velocity = None
        self.assert_zero_hold()
        self.spin(2.8)  # past the 3 s pause limit (counted from the last sent command)
        self.assert_quiet()
        self.command_velocity = 2.0
        self.assert_quiet()

    def test_short_pause_holds_zero_velocity_then_resumes(self):
        self.activate()
        self.command_velocity = None
        self.assert_zero_hold(1.0)
        self.command_velocity = 1.5
        self.spin(.3)
        self.assertTrue(any(abs(m.velocity[1] - 1.5) < .01 for m in self.msgs['trajectory'][-10:]))

    def test_fc_feedback_loss_revokes_session(self):
        self.activate()
        self.feed_fc = False
        self.spin(1.65)
        self.assert_quiet()
        self.assertFalse(self.msgs['info'][-1].connected)
        self.feed_fc = True
        self.assert_quiet()

    def test_duplicate_fc_feedback_does_not_extend_authority(self):
        self.activate()
        self.freeze_fc = True
        self.spin(1.65)
        self.assert_quiet()

    def test_explicit_release_requests_position_only_while_owned(self):
        self.activate()
        request = self.off.call_async(SetBool.Request(data=False))
        self.spin(.1)
        self.assertFalse(request.done())
        self.offboard = False
        self.spin(.1)
        self.assertTrue(request.done() and request.result().success)
        self.assert_quiet()
        self.assertEqual(self.msgs['command'][-1].param2, 3.0)
        count = len(self.msgs['command'])
        self.assertTrue(self.call(self.off, SetBool.Request(data=False)).success)
        self.spin(.1)
        self.assertEqual(count, len(self.msgs['command']))

    def test_restart_observing_offboard_has_no_implicit_authority(self):
        self.armed = True
        self.offboard = True
        self.set_speed()
        self.command_velocity = 1.0
        self.assert_quiet()
        self.assertFalse(self.call(self.off, SetBool.Request(data=True)).success)
        self.assert_quiet()

    def test_disarmed_in_offboard_starts_a_new_session(self):
        # 2026-11-12: PX4 left in Offboard after a disarm refused every later mission.
        self.armed = False
        self.offboard = True
        self.spin(.2)
        request = self.off.call_async(SetBool.Request(data=True))
        self.spin(1.6)
        self.assertTrue(request.done() and request.result().success)
        self.assertTrue(self.msgs['info'][-1].offboard)
        self.assertFalse(self.msgs['rate'])
        self.assertFalse(self.msgs['attitude'])

    def test_low_level_modes_are_rejected(self):
        for mode in (ControlMode.BODY_RATES, ControlMode.ATTITUDE):
            m = ControlMode(control_mode=mode, yaw_mode=ControlMode.YAW_SPEED)
            self.assertFalse(self.call(self.mode, SetControlMode.Request(control_mode=m)).success)
        self.assert_quiet()

    def test_nonfinite_command_revokes_session(self):
        self.activate()
        self.command_velocity = math.nan
        self.spin(.1)
        self.assert_quiet()
        self.assertTrue(all(not math.isnan(m.velocity[1]) for m in self.msgs['trajectory']))

    def test_old_commands_cannot_keep_a_session_alive(self):
        self.activate()
        self.command_stamp = self.node.get_clock().now().to_msg()
        self.assert_zero_hold()
        self.spin(2.8)
        self.assert_quiet()

    def test_future_commands_are_rejected(self):
        self.activate()
        self.command_stamp = self.node.get_clock().now().to_msg()
        self.command_stamp.sec += 10
        self.assert_zero_hold()
        self.spin(2.6)
        self.assert_quiet()

    def test_unavailable_frame_revokes_session(self):
        self.activate()
        self.command_frame = 'missing_frame'
        self.spin(.1)
        self.assert_quiet()

    def test_two_disarm_requests_share_one_confirmation(self):
        # Land behaviour and the mission's Disarm step both ask; both get PX4's answer.
        self.armed = True
        self.spin(.2)
        first = self.arm.call_async(SetBool.Request(data=False))
        second = self.arm.call_async(SetBool.Request(data=False))
        self.spin(.4)
        self.assertFalse(first.done() or second.done(), 'replied before PX4 confirmed')
        self.armed = False
        self.spin(.4)
        self.assertTrue(first.done() and second.done())
        self.assertTrue(first.result().success and second.result().success)

    def test_arm_waits_for_offboard_confirmation(self):
        off_request = self.off.call_async(SetBool.Request(data=True))
        self.spin(.05)
        arm_request = self.arm.call_async(SetBool.Request(data=True))
        self.spin(1.35)
        self.assertFalse(off_request.done())
        self.assertFalse(arm_request.done())
        self.assertFalse(any(m.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM for m in self.msgs['command']))
        self.offboard = True
        self.spin(.15)
        self.assertTrue(off_request.done() and off_request.result().success)
        self.assertFalse(arm_request.done())
        self.assertTrue(any(m.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM for m in self.msgs['command']))
        self.assertFalse(self.msgs['info'][-1].armed)
        self.armed = True
        self.spin(.1)
        self.assertTrue(arm_request.done() and arm_request.result().success)
        self.assertFalse(self.msgs['rate'])
        self.assertFalse(self.msgs['attitude'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
