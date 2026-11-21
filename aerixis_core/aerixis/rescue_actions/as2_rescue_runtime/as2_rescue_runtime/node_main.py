"""One start/stop path for the rescue nodes.

ROS 2 Humble's own SIGINT handler shuts the ROS context down before Python's ``finally`` blocks
run. On every link restart the rescue nodes then crashed on the way out ("rcl_shutdown already
called", "publisher's context is invalid", destroy_node errors), and the runtime's last "stop and
hover" command was never sent (Pi 5 log, 2026-10-25). Here SIGINT/SIGTERM only stop the spin loop;
ROS stays up for the node's own shutdown step, then everything is closed once.
"""
import os
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos_event import PublisherEventCallbacks, SubscriptionEventCallbacks
from rclpy.signals import SignalHandlerOptions


def _without_default_qos_events():
    """Create subscriptions and publishers without rclpy's default QoS-event handlers.

    Pi 5 profile, 2026-11-04: in rescue_runtime ~60 % of the CPU was rclpy's executor rebuilding
    its wait set on every message, and most of that was ~14 default "incompatible QoS" event
    handlers re-added on each wake-up (123,750 times in 30 s). They only log a warning when two
    nodes' QoS settings cannot match; our topics are fixed. AERIXIS_ROS_QOS_EVENTS=1 keeps them
    (debugging). A caller that passes its own event_callbacks is left as it is."""
    if os.environ.get('AERIXIS_ROS_QOS_EVENTS') == '1' or getattr(Node, '_aerixis_qos_events_off', False):
        return
    create_subscription, create_publisher = Node.create_subscription, Node.create_publisher

    def subscription(self, *args, event_callbacks=None, **kwargs):
        if event_callbacks is None:
            event_callbacks = SubscriptionEventCallbacks(use_default_callbacks=False)
        return create_subscription(self, *args, event_callbacks=event_callbacks, **kwargs)

    def publisher(self, *args, event_callbacks=None, **kwargs):
        if event_callbacks is None:
            event_callbacks = PublisherEventCallbacks(use_default_callbacks=False)
        return create_publisher(self, *args, event_callbacks=event_callbacks, **kwargs)

    Node.create_subscription, Node.create_publisher = subscription, publisher
    Node._aerixis_qos_events_off = True


_without_default_qos_events()


def _stop(_signum, _frame):
    raise KeyboardInterrupt


def run(make_node, args=None, graceful=None, cleanup=None, poll_s=0.2):
    """Spin ``make_node()`` until SIGINT/SIGTERM.

    graceful(node): runs while ROS is still up (may publish and spin), e.g. stop and hover.
    cleanup(node): closes the node's own files, sockets and locks.
    poll_s: the spin wakes at least this often, so a node with no traffic still sees the signal.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    node = None
    try:
        node = make_node()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=poll_s)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # a second Ctrl+C must not cut the shutdown step
        try:
            if node is not None and graceful is not None and rclpy.ok():
                graceful(node)
        except KeyboardInterrupt:
            pass
        finally:
            try:
                if node is not None and cleanup is not None:
                    cleanup(node)
            finally:
                if node is not None and rclpy.ok():
                    node.destroy_node()
                rclpy.try_shutdown()
