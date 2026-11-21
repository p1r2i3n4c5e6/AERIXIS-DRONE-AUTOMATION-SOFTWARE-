"""Talk to any PX4 firmware generation with one AERIXIS build (2026-11-16).

PX4 keeps two kinds of uORB/DDS messages:

* Versioned messages (msg/versioned in PX4: VehicleStatus, VehicleLocalPosition, BatteryStatus, ...)
  carry MESSAGE_VERSION. Their DDS topic is ``<name>_v<N>`` when N > 0. AERIXIS always uses the
  newest version from px4_msgs; PX4's message translation node (package ``translation_node``, started
  next to the XRCE-DDS agent) converts automatically when the FC runs an older or newer version.
  ``topic()`` builds the name from the message class, so nothing here hard-codes ``_v1``.

* Non-versioned messages (SensorGps, FailsafeFlags, ...) may change between PX4 releases without a
  rename and are not translated. PX4 answers ``/fmu/in/message_format_request`` with a 32-bit hash of
  the topic's fields. ``FormatProbe`` asks for it and picks the first candidate class (newest
  px4_msgs, then the older layouts kept in px4_msgs_old) whose hash matches; no match means the
  caller must use a stable fallback instead of decoding garbage.
"""
import os
import time

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:  # pragma: no cover - only outside ROS
    get_package_share_directory = None

BUILTIN = {'bool', 'byte', 'char', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64',
           'float32', 'float64', 'string'}


def message_version(msg_cls):
    return int(getattr(msg_cls, 'MESSAGE_VERSION', 0) or 0)


def topic(base, msg_cls):
    """'/drone0/fmu/out/vehicle_status' + VehicleStatus (version 1) -> '/drone0/fmu/out/vehicle_status_v1'."""
    version = message_version(msg_cls)
    return '%s_v%d' % (base, version) if version > 0 else base


def hash_32_fnv1a(text):
    """PX4 Tools/msg/px_generate_uorb_topic_helper.py hash_32_fnv1a."""
    value = 0x811c9dc5
    for ch in text:
        value = ((value ^ ord(ch)) * 0x1000193) & 0xffffffff
    return value


def _fields(path):
    out = []
    with open(path, encoding='utf-8') as handle:
        for raw in handle:
            line = raw.split('#', 1)[0].strip()
            if not line or '=' in line:          # blank, comment or constant
                continue
            parts = line.split()
            if len(parts) >= 2:
                out.append((parts[0], parts[1]))
    return out


def fields_text(path):
    """PX4 get_message_fields_str_for_message_hash: 'type name' lines, nested types expanded."""
    text = ''
    folder = os.path.dirname(path)
    for type_name, name in _fields(path):
        if '/' in type_name:
            type_name = type_name.split('/', 1)[1]
        text += '%s %s\n' % (type_name, name)
        base = type_name.split('[', 1)[0]
        if base not in BUILTIN:
            nested = os.path.join(folder, base + '.msg')
            if os.path.exists(nested):
                text += fields_text(nested)
    return text


def msg_file(msg_cls):
    """Installed .msg file of a generated ROS message class (share/<pkg>/msg/<Type>.msg)."""
    package = msg_cls.__module__.split('.', 1)[0]
    if get_package_share_directory is None:
        raise FileNotFoundError('ament_index_python is not available')
    return os.path.join(get_package_share_directory(package), 'msg', msg_cls.__name__ + '.msg')


def message_hash(msg_cls):
    return hash_32_fnv1a(fields_text(msg_file(msg_cls)))


def old_class(name):
    """px4_msgs_old.msg.<name> or None when the package or the type is missing."""
    try:
        import px4_msgs_old.msg as old
    except ImportError:
        return None
    return getattr(old, name, None)


class FormatProbe:
    """Ask PX4 which layout a non-versioned topic has and report the matching message class.

    ``FormatProbe(node, prefix, '/fmu/out/failsafe_flags', [FailsafeFlags, FailsafeFlagsV116], done)``
    calls ``done(cls_or_None, info)``:

    * once with the matching class, or with None when PX4 answered "unknown topic" / an unknown hash
      (final: the caller must use its stable fallback, never a wrong layout);
    * with None and ``info['final'] = False`` when PX4 has not answered within ``timeout_s`` (no FC
      link yet, FC still booting, PX4 without the format service). It KEEPS ASKING every
      ``slow_retry_s``, and when the FC answers later ``done`` is called again with the final result,
      so the caller can switch from its fallback to the real topic (2026-11-16: the first version gave
      up after 20 s and kept the fallback until restart when the FC was connected later).
    """

    def __init__(self, node, prefix, topic_name, candidates, done, timeout_s=20.0, retry_s=1.0, slow_retry_s=5.0):
        from rclpy.qos import qos_profile_sensor_data
        from px4_msgs.msg import MessageFormatRequest, MessageFormatResponse
        self.node, self.topic_name, self.done = node, topic_name, done
        self.candidates = []
        for cls in candidates:
            if cls is None:
                continue
            try:
                self.candidates.append((cls, message_hash(cls)))
            except (OSError, ValueError) as exc:
                node.get_logger().warn('PX4 format check: no definition for %s (%s)' % (cls.__name__, exc))
        self.Request = MessageFormatRequest
        self.decided = False        # final answer given
        self.waiting = False        # provisional "no answer yet" given, still asking
        self.started = time.monotonic()
        self.last_ask = 0.0
        self.timeout_s, self.slow_retry_s = timeout_s, slow_retry_s
        prefix = prefix.rstrip('/')
        self.pub = node.create_publisher(MessageFormatRequest, prefix + '/fmu/in/message_format_request',
                                         qos_profile_sensor_data)
        self.sub = node.create_subscription(MessageFormatResponse, prefix + '/fmu/out/message_format_response',
                                            self._answer, qos_profile_sensor_data)
        self.timer = node.create_timer(retry_s, self._ask)
        self._ask()

    def _ask(self):
        if self.decided:
            return
        now = time.monotonic()
        if not self.waiting and now - self.started > self.timeout_s:
            self.waiting = True
            self.node.get_logger().warn('PX4 message format %s: no answer from PX4 yet; using the fallback and '
                                        'still asking every %.0f s' % (self.topic_name, self.slow_retry_s))
            self.done(None, dict(topic=self.topic_name, result='no answer from PX4 yet (still asking)', final=False))
        if self.waiting and now - self.last_ask < self.slow_retry_s:
            return
        self.last_ask = now
        req = self.Request()
        req.protocol_version = self.Request.LATEST_PROTOCOL_VERSION
        name = self.topic_name.encode()[:49]
        req.topic_name = list(name) + [0] * (len(req.topic_name) - len(name))
        self.pub.publish(req)

    def _answer(self, msg):
        if self.decided:
            return
        name = bytes(int(c) for c in msg.topic_name).split(b'\0', 1)[0].decode(errors='replace')
        if name.rsplit('/', 1)[-1] != self.topic_name.rsplit('/', 1)[-1]:
            return  # another node's question
        if not msg.success:
            self._decide(None, dict(topic=self.topic_name, result='PX4 does not know this topic', final=True))
            return
        for cls, value in self.candidates:
            if value == msg.message_hash:
                self._decide(cls, dict(topic=self.topic_name, result='%s.%s' % (cls.__module__.split('.', 1)[0], cls.__name__),
                                       hash='%08x' % value, final=True))
                return
        self._decide(None, dict(topic=self.topic_name, result='unknown format', hash='%08x' % msg.message_hash, final=True))

    def cancel(self):
        """Stop asking without a decision or a warning (2026-11-18: the runtime asks under two prefixes,
        /fmu and /<drone>/fmu; once one answered, the other used to warn "no answer ... using the
        fallback" 20 s later and keep asking every 5 s on a real FC)."""
        if self.decided:
            return
        self.decided = True
        self.timer.cancel()
        self.node.destroy_timer(self.timer)
        self.node.destroy_publisher(self.pub)
        self.node.destroy_subscription(self.sub)

    def _decide(self, cls, info):
        self.decided = True
        self.timer.cancel()
        self.node.destroy_timer(self.timer)
        self.node.destroy_publisher(self.pub)
        self.node.destroy_subscription(self.sub)
        log = self.node.get_logger().info if cls is not None else self.node.get_logger().warn
        log('PX4 message format %s: %s%s' % (self.topic_name, info.get('result'),
                                             ' (after the fallback)' if self.waiting else ''))
        self.done(cls, info)
