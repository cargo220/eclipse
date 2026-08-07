#!/usr/bin/env python3
"""One-shot EKF yaw alignment using GPS motion-based heading.

At boot, the EKF's absolute yaw state is anchored to whichever direction
the robot happened to be facing at power-on (fused from IMU orientation,
which has no verified absolute reference). The first time the robot moves
fast enough for GPS_node to publish a motion-based /gps/heading (a true,
RTK-quality compass bearing that is independent of boot orientation), this
node overwrites the EKF's pose via the /set_pose service so map-frame yaw
actually matches the robot's real heading.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from robot_localization.srv import SetPose

# pose covariance flat-index for yaw (row 5, col 5) in a 6x6 matrix.
YAW_COVARIANCE_INDEX = 35


def build_set_pose_request(heading_msg, odom_msg):
    """Build a SetPose request that corrects yaw while keeping position.

    Reuses the current filtered x/y/z so the EKF position state is not
    perturbed by this correction; only orientation (yaw) is taken from the
    GPS motion-based heading.
    """
    request = SetPose.Request()
    pose = request.pose
    pose.header.frame_id = odom_msg.header.frame_id
    pose.header.stamp = heading_msg.header.stamp

    pose.pose.pose.position.x = odom_msg.pose.pose.position.x
    pose.pose.pose.position.y = odom_msg.pose.pose.position.y
    pose.pose.pose.position.z = odom_msg.pose.pose.position.z
    pose.pose.pose.orientation = heading_msg.pose.pose.orientation

    pose.pose.covariance = list(odom_msg.pose.covariance)
    pose.pose.covariance[YAW_COVARIANCE_INDEX] = (
        heading_msg.pose.covariance[YAW_COVARIANCE_INDEX]
    )

    return request


class HeadingCalibrationNode(Node):
    def __init__(self):
        super().__init__('heading_calibration_node')

        self._latest_odom = None
        self._calibrated = False

        # GPS_node publishes /gps/heading best-effort.
        gps_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_callback, 10
        )
        self.heading_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/gps/heading',
            self._heading_callback,
            gps_qos,
        )
        self.set_pose_client = self.create_client(SetPose, '/set_pose')

        self.get_logger().info(
            'Heading calibration node started. Waiting for the first '
            'GPS motion-based heading to align map yaw with the real '
            'robot heading...'
        )

    def _odom_callback(self, msg):
        self._latest_odom = msg

    def _heading_callback(self, msg):
        if self._calibrated:
            return
        if self._latest_odom is None:
            self.get_logger().warning(
                'GPS heading received before /odometry/filtered; '
                'skipping calibration this time.'
            )
            return
        if not self.set_pose_client.service_is_ready():
            self.get_logger().warning(
                '/set_pose service not ready; skipping calibration this time.'
            )
            return

        request = build_set_pose_request(msg, self._latest_odom)
        # 한 번만 시도한다. 반복적으로 EKF 상태를 리셋하면 주행 중 튐이
        # 생길 수 있으므로, 부팅 후 첫 유효 heading에서만 정렬한다.
        self._calibrated = True
        future = self.set_pose_client.call_async(request)
        future.add_done_callback(self._set_pose_response_callback)

    def _set_pose_response_callback(self, future):
        try:
            future.result()
        except Exception as exc:
            self.get_logger().error(f'/set_pose call failed: {exc}')
            return
        self.get_logger().info(
            'Aligned EKF yaw to GPS motion-based heading. Map frame now '
            'reflects the real robot heading.'
        )


def main(args=None):
    rclpy.init(args=args)
    node = HeadingCalibrationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
