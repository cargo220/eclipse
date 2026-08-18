#!/usr/bin/env python3
"""One-shot EKF yaw alignment using the IMU magnetometer heading.

At boot the EKF's absolute yaw is anchored to whichever direction the robot
happened to face at power-on — the vendor IMU orientation has no absolute
reference (see ekf.yaml's imu0_config: orientation yaw is fused as false).
The /imu/mag_heading published by iahrs.py is a stationary-stable true-north
ENU yaw (verified outdoors against an iPhone compass to within 3–8°), so this
node overwrites the EKF pose via /set_pose without requiring the robot to move
first.

This replaces the GPS-motion-heading path (heading_calibration_node +
heading_calibration_bootstrap_node): generating a GPS motion heading forced a
bootstrap creep that degraded single-base RTK to DGNSS, corrupting the very
position the heading was meant to serve (2026-08-13 handoff).
"""

import copy
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from robot_localization.srv import SetPose
from std_msgs.msg import Empty

from eclipse_pkg.heading_calibration_node import (
    CALIBRATION_DONE_QOS,
    MAX_HEADING_DISPERSION_DEG,
    build_set_pose_request,
    circular_dispersion_deg,
    circular_mean_yaw,
    quaternion_to_yaw,
)

# How many consecutive stationary magnetometer headings to average before the
# /set_pose correction. iahrs publishes /imu/mag_heading at 20 Hz, so five
# samples span ~0.25 s — short enough that the robot is effectively still, but
# long enough to reject a single motor-current-surge outlier.
MAG_HEADING_SAMPLE_COUNT = 5


def mag_heading_dispersion_ok(
    yaws, max_dispersion_deg=MAX_HEADING_DISPERSION_DEG
):
    """Whether a set of stationary mag headings is tight enough to accept.

    Deliberately NO frozen-floor check (unlike the GPS path, where identical
    samples meant a held receiver register): a still robot's magnetometer
    legitimately repeats the same value. Only an over-wide spread is rejected.
    """
    return circular_dispersion_deg(yaws) <= max_dispersion_deg


class MagHeadingCalibrationNode(Node):
    def __init__(self):
        super().__init__('mag_heading_calibration_node')

        self._latest_odom = None
        self._calibrated = False
        self._heading_yaws = []

        # iahrs.py publishes /imu/mag_heading best-effort, matching GPS_node.
        mag_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_callback, 10
        )
        self.heading_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/imu/mag_heading',
            self._heading_callback,
            mag_qos,
        )
        self.set_pose_client = self.create_client(SetPose, '/set_pose')
        self.done_pub = self.create_publisher(
            Empty, '/heading_calibration/done', CALIBRATION_DONE_QOS
        )

        self.get_logger().info(
            'Mag heading calibration node started. Waiting for a stationary '
            '/imu/mag_heading sample to align map yaw with true north...'
        )

    def _odom_callback(self, msg):
        self._latest_odom = msg

    def _heading_callback(self, msg):
        if self._calibrated:
            return
        if self._latest_odom is None:
            self.get_logger().warning(
                'Mag heading received before /odometry/filtered; skipping '
                'calibration this time.'
            )
            return
        if not self.set_pose_client.service_is_ready():
            self.get_logger().warning(
                '/set_pose service not ready; skipping calibration this time.'
            )
            return

        self._heading_yaws.append(quaternion_to_yaw(msg.pose.pose.orientation))
        if len(self._heading_yaws) < MAG_HEADING_SAMPLE_COUNT:
            return

        dispersion_deg = circular_dispersion_deg(self._heading_yaws)
        # A stationary magnetometer is meant to be quiet, so there is NO
        # frozen-floor check here (unlike the GPS path, where identical
        # samples meant a held receiver register): identical samples are the
        # normal, healthy case for a still robot. Only an over-wide spread is
        # rejected — see mag_heading_dispersion_ok.
        if not mag_heading_dispersion_ok(self._heading_yaws):
            n = len(self._heading_yaws)
            self.get_logger().warning(
                f'Mag heading held: {n} samples disagree by '
                f'{dispersion_deg:.1f} deg (limit '
                f'{MAX_HEADING_DISPERSION_DEG:.1f}). Likely motor-current '
                'surge or magnetic interference; dropping the oldest half.'
            )
            drop = n // 2
            self._heading_yaws = self._heading_yaws[drop:]
            return

        self.get_logger().info(
            f'Mag heading accepted: {len(self._heading_yaws)} samples, spread '
            f'{dispersion_deg:.1f} deg.'
        )

        averaged_heading = copy.deepcopy(msg)
        averaged_yaw = circular_mean_yaw(self._heading_yaws)
        averaged_heading.pose.pose.orientation.x = 0.0
        averaged_heading.pose.pose.orientation.y = 0.0
        averaged_heading.pose.pose.orientation.z = math.sin(averaged_yaw / 2.0)
        averaged_heading.pose.pose.orientation.w = math.cos(averaged_yaw / 2.0)
        request = build_set_pose_request(averaged_heading, self._latest_odom)

        # 한 번만 시도한다. 반복적인 EKF 상태 리셋은 주행 중 튐을 만들 수 있으므로,
        # 부팅 후 첫 유효 heading에서만 정렬한다(기존 GPS 경로와 동일 의도).
        self._calibrated = True
        future = self.set_pose_client.call_async(request)
        future.add_done_callback(self._set_pose_response_callback)

    def _set_pose_response_callback(self, future):
        try:
            future.result()
        except Exception as exc:
            # Re-arm. _calibrated was set optimistically before the async call
            # to stop concurrent attempts, but a FAILED call must not count as
            # "calibrated" — leaving it latched here would block every future
            # mag-heading sample, so /heading_calibration/done would never
            # publish and gps_fix_gate_node would withhold /gps/fix forever
            # (the map-TF deadlock seen live 2026-08-11).
            self._calibrated = False
            self._heading_yaws.clear()
            self.get_logger().error(
                f'/set_pose call failed: {exc}; will retry on the next valid '
                'mag heading.'
            )
            return
        self.get_logger().info(
            'Aligned EKF yaw to magnetometer heading. Map frame now reflects '
            'true north.'
        )
        self.done_pub.publish(Empty())
        self._release_calibration_inputs()

    def _release_calibration_inputs(self):
        """Drop the input subscriptions once alignment has actually succeeded.

        Same pattern as heading_calibration_node: this node is boot-only work,
        but it must NOT exit because it owns the TRANSIENT_LOCAL
        /heading_calibration/done publisher, and that latch is only served
        while the publisher lives. So the process stays and only the expensive
        part goes away.
        """
        for attr in ('heading_sub', 'odom_sub'):
            subscription = getattr(self, attr, None)
            if subscription is None:
                continue
            self.destroy_subscription(subscription)
            setattr(self, attr, None)
        self.get_logger().info(
            'Calibration inputs released; node stays alive only to serve the '
            '/heading_calibration/done latch.'
        )


def main(args=None):
    rclpy.init(args=args)
    node = MagHeadingCalibrationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
