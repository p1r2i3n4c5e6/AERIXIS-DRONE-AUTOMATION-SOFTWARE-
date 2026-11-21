"""px4_compat: versioned topic names and PX4's message-format hash (2026-11-16)."""
import os
import time
import tempfile
import unittest

from as2_rescue_runtime import px4_compat


class Versioned:
    MESSAGE_VERSION = 2


class Unversioned:
    pass


class TopicNames(unittest.TestCase):
    def test_version_suffix_comes_from_the_message(self):
        self.assertEqual(px4_compat.topic('/fmu/out/vehicle_status', Versioned), '/fmu/out/vehicle_status_v2')

    def test_version_zero_and_unversioned_keep_the_plain_name(self):
        class Zero:
            MESSAGE_VERSION = 0
        self.assertEqual(px4_compat.topic('/fmu/out/vehicle_global_position', Zero), '/fmu/out/vehicle_global_position')
        self.assertEqual(px4_compat.topic('/fmu/out/sensor_combined', Unversioned), '/fmu/out/sensor_combined')


class Hash(unittest.TestCase):
    def test_fnv1a_matches_pxs_definition(self):
        # PX4 hash_32_fnv1a: offset basis 0x811c9dc5, prime 0x1000193, 32 bit.
        self.assertEqual(px4_compat.hash_32_fnv1a(''), 0x811c9dc5)
        self.assertEqual(px4_compat.hash_32_fnv1a('a'), 0xe40c292c)

    def test_constants_comments_and_nested_types(self):
        with tempfile.TemporaryDirectory() as folder:
            with open(os.path.join(folder, 'Outer.msg'), 'w') as f:
                f.write('uint64 timestamp # time\n# comment line\nuint8 MODE_A = 1\nInner[2] inner\nfloat32[3] q\n')
            with open(os.path.join(folder, 'Inner.msg'), 'w') as f:
                f.write('uint64 timestamp\nint32 rpm   # rpm\n')
            text = px4_compat.fields_text(os.path.join(folder, 'Outer.msg'))
        self.assertEqual(text, 'uint64 timestamp\nInner[2] inner\nuint64 timestamp\nint32 rpm\nfloat32[3] q\n')

    def test_hashes_equal_what_the_real_px4_reported(self):
        # Answers of the Arkin Aeromind6X (PX4 f31e1c4277) to /fmu/in/message_format_request, 2026-11-16.
        try:
            from px4_msgs.msg import FailsafeFlags, SensorGps, VehicleOdometry, VehicleStatus
        except ImportError:
            self.skipTest('px4_msgs not built')
        try:
            self.assertEqual(px4_compat.message_hash(VehicleOdometry), 0x3af07476)
        except (FileNotFoundError, LookupError) as exc:
            self.skipTest('px4_msgs definitions not installed: %s' % exc)
        self.assertEqual(px4_compat.message_hash(VehicleStatus), 0xf779fa65)
        self.assertEqual(px4_compat.message_hash(SensorGps), 0x11d0e79c)
        self.assertEqual(px4_compat.message_hash(FailsafeFlags), 0x69e039f7)

    def test_the_kept_px4_v116_layouts_differ_from_the_new_ones(self):
        old_gps = px4_compat.old_class('SensorGpsV116')
        old_flags = px4_compat.old_class('FailsafeFlagsV116')
        if old_gps is None or old_flags is None:
            self.skipTest('px4_msgs_old not built')
        from px4_msgs.msg import FailsafeFlags, SensorGps
        self.assertNotEqual(px4_compat.message_hash(old_gps), px4_compat.message_hash(SensorGps))
        self.assertNotEqual(px4_compat.message_hash(old_flags), px4_compat.message_hash(FailsafeFlags))


class LateFlightController(unittest.TestCase):
    """The FC answers only after the fallback started: FormatProbe must switch to the real layout."""

    def test_fallback_first_then_switch_when_the_fc_answers(self):
        try:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from px4_msgs.msg import MessageFormatRequest, MessageFormatResponse, SensorGps
            expected = px4_compat.message_hash(SensorGps)
        except (ImportError, FileNotFoundError, LookupError) as exc:
            self.skipTest('ROS / px4_msgs not available: %s' % exc)
        rclpy.init()
        try:
            node = rclpy.create_node('probe_test')
            fc = rclpy.create_node('fake_fc')
            state = dict(online=False)
            reply = fc.create_publisher(MessageFormatResponse, '/probe_test/fmu/out/message_format_response',
                                        qos_profile_sensor_data)

            def answer(req):
                if not state['online']:
                    return  # FC not connected yet
                out = MessageFormatResponse()
                out.protocol_version = req.protocol_version
                out.topic_name = req.topic_name
                out.success = True
                out.message_hash = expected
                reply.publish(out)
            fc.create_subscription(MessageFormatRequest, '/probe_test/fmu/in/message_format_request', answer,
                                   qos_profile_sensor_data)
            calls = []
            px4_compat.FormatProbe(node, '/probe_test', '/fmu/out/vehicle_gps_position', [SensorGps],
                                   lambda cls, info: calls.append((cls, info)), timeout_s=0.5, retry_s=0.1,
                                   slow_retry_s=0.3)

            def spin(seconds, until=lambda: False):
                end = time.monotonic() + seconds
                while time.monotonic() < end and not until():
                    rclpy.spin_once(node, timeout_sec=0.05)
                    rclpy.spin_once(fc, timeout_sec=0.05)
            spin(1.5, lambda: len(calls) >= 1)
            self.assertEqual(len(calls), 1)
            self.assertIsNone(calls[0][0])
            self.assertFalse(calls[0][1]['final'])
            state['online'] = True
            spin(5.0, lambda: len(calls) >= 2)
            self.assertEqual(len(calls), 2, 'no switch after the FC answered')
            self.assertIs(calls[1][0], SensorGps)
            self.assertTrue(calls[1][1]['final'])
            spin(1.0)
            self.assertEqual(len(calls), 2, 'a final decision must not be repeated')
        finally:
            rclpy.shutdown()


class TwoPrefixes(unittest.TestCase):
    """The runtime asks under /fmu and /<drone>/fmu. When one answers, the other is cancelled silently
    (2026-11-18: a real FC answered under /fmu, the /drone0/fmu probe warned 'no answer' 20 s later)."""

    def test_cancel_stops_the_unanswered_prefix_without_a_call(self):
        try:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from px4_msgs.msg import MessageFormatRequest, MessageFormatResponse, SensorGps
            expected = px4_compat.message_hash(SensorGps)
        except (ImportError, FileNotFoundError, LookupError) as exc:
            self.skipTest('ROS / px4_msgs not available: %s' % exc)
        rclpy.init()
        try:
            node = rclpy.create_node('probe_two')
            fc = rclpy.create_node('fake_fc_two')
            reply = fc.create_publisher(MessageFormatResponse, '/real/fmu/out/message_format_response',
                                        qos_profile_sensor_data)
            asked = {'/real': 0, '/ghost': 0}

            def answer(req):
                asked['/real'] += 1
                out = MessageFormatResponse()
                out.protocol_version = req.protocol_version
                out.topic_name = req.topic_name
                out.success = True
                out.message_hash = expected
                reply.publish(out)
            fc.create_subscription(MessageFormatRequest, '/real/fmu/in/message_format_request', answer,
                                   qos_profile_sensor_data)
            fc.create_subscription(MessageFormatRequest, '/ghost/fmu/in/message_format_request',
                                   lambda req: asked.__setitem__('/ghost', asked['/ghost'] + 1), qos_profile_sensor_data)
            calls, probes = [], {}

            def done(prefix, cls, info):
                calls.append((prefix, cls, info))
                if cls is not None:
                    for other, probe in probes.items():
                        if other != prefix:
                            probe.cancel()
            for prefix in ('/real', '/ghost'):
                probes[prefix] = px4_compat.FormatProbe(
                    node, prefix, '/fmu/out/vehicle_gps_position', [SensorGps],
                    lambda cls, info, prefix=prefix: done(prefix, cls, info), timeout_s=1.0, retry_s=0.1,
                    slow_retry_s=0.2)

            def spin(seconds):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    rclpy.spin_once(fc, timeout_sec=0.02)
            spin(2.5)
            self.assertEqual([(p, c) for p, c, _ in calls], [('/real', SensorGps)], calls)
            ghost_asks = asked['/ghost']
            spin(1.0)
            self.assertEqual(asked['/ghost'], ghost_asks, 'the cancelled probe kept asking')
        finally:
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
