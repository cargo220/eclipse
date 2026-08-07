import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

from eclipse_pkg.heading_calibration_node import (
    YAW_COVARIANCE_INDEX,
    build_set_pose_request,
)


def _heading(yaw_z, yaw_w, yaw_variance=0.05):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.orientation.z = yaw_z
    msg.pose.pose.orientation.w = yaw_w
    msg.pose.covariance[YAW_COVARIANCE_INDEX] = yaw_variance
    return msg


def _odom(x, y, z=0.0):
    msg = Odometry()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = z
    msg.pose.covariance[0] = 0.01
    msg.pose.covariance[7] = 0.01
    return msg


def test_build_set_pose_request_keeps_position_takes_heading_orientation():
    heading_msg = _heading(
        math.sin(math.pi / 4.0), math.cos(math.pi / 4.0), yaw_variance=0.02
    )
    odom_msg = _odom(12.5, -3.25)

    request = build_set_pose_request(heading_msg, odom_msg)

    assert request.pose.header.frame_id == 'map'
    assert math.isclose(request.pose.pose.pose.position.x, 12.5)
    assert math.isclose(request.pose.pose.pose.position.y, -3.25)
    assert math.isclose(
        request.pose.pose.pose.orientation.z, heading_msg.pose.pose.orientation.z
    )
    assert math.isclose(
        request.pose.pose.pose.orientation.w, heading_msg.pose.pose.orientation.w
    )
    assert math.isclose(
        request.pose.pose.covariance[YAW_COVARIANCE_INDEX], 0.02
    )
    assert math.isclose(request.pose.pose.covariance[0], 0.01)
