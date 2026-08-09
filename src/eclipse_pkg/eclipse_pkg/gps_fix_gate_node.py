#!/usr/bin/env python3
"""Withhold /gps/fix from navsat_transform_node until EKF yaw is calibrated.

navsat_transform_node locks its UTM->map orientation datum permanently the
first time it sees a GPS fix together with an /odometry/filtered message
(typically ~2s after boot) using whatever EKF yaw exists at that moment.
At that point EKF yaw is still the arbitrary, uncalibrated boot-time IMU
orientation -- heading_calibration_node has not yet run, since it needs the
robot to be moving fast enough for a GPS motion-based heading. Because
navsat_transform_node never re-reads EKF yaw after its one-shot lock, this
permanently bakes in the wrong orientation reference, which /fromLL then
uses to convert lat/lon goals -- while Nav2/the controller navigate using
the (later, correctly calibrated) map->base_link TF. The mismatch shows up
as GPS-goal driving in the wrong direction.

This node re-publishes /gps/fix to /gps/fix_gated, but drops every message
until heading_calibration_node reports (via /heading_calibration/done) that
it has finished correcting EKF yaw. navsat_transform_node is remapped to
subscribe to /gps/fix_gated instead of /gps/fix (see description.launch.py),
so its one-shot lock ends up using the corrected yaw instead of the boot-time
one. This only delays when navsat_transform_node first sees a usable fix; it
does not touch robot_localization internals.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Empty

from eclipse_pkg.heading_calibration_node import CALIBRATION_DONE_QOS

# Matches GPS_node.py's publisher QoS for /gps/fix (GPS_node.py:263-269) so
# the gate's republished topic connects identically for any subscriber.
GPS_FIX_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


def gate_should_pass(gate_open: bool) -> bool:
    """Whether a /gps/fix message should be forwarded right now.

    Kept as a pure function so the gating decision is testable without
    constructing an rclpy node, mirroring how heading_calibration_node.py
    tests build_set_pose_request() directly.
    """
    return gate_open


class GpsFixGateNode(Node):
    def __init__(self):
        super().__init__('gps_fix_gate_node')

        self._gate_open = False

        self.fix_pub = self.create_publisher(
            NavSatFix, '/gps/fix_gated', GPS_FIX_QOS
        )
        self.fix_sub = self.create_subscription(
            NavSatFix, '/gps/fix', self._fix_callback, GPS_FIX_QOS
        )
        self.done_sub = self.create_subscription(
            Empty,
            '/heading_calibration/done',
            self._done_callback,
            CALIBRATION_DONE_QOS,
        )

        self.get_logger().info(
            'GPS fix gate started. Dropping /gps/fix until '
            'heading_calibration_node reports EKF yaw is calibrated...'
        )

    def _done_callback(self, _msg):
        if not self._gate_open:
            self._gate_open = True
            self.get_logger().info(
                'Heading calibration done signal received; gate open, '
                'forwarding /gps/fix to /gps/fix_gated from now on.'
            )

    def _fix_callback(self, msg):
        if not gate_should_pass(self._gate_open):
            return
        self.fix_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GpsFixGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
