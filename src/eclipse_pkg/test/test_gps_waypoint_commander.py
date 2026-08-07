import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_srvs.srv import Trigger

from eclipse_pkg.gps_waypoint_commander import (
    GpsWaypointCommander,
    gps_fix_ready_for_navigation,
)


def _goal(frame_id='gps_link'):
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.pose.position.x = 1.0
    msg.pose.position.y = 2.0
    msg.pose.orientation.z = 1.0
    msg.pose.orientation.w = 1.0
    return msg


def test_prepare_map_goal_uses_latest_transform_and_auto_heading():
    rclpy.init()
    node = GpsWaypointCommander()
    try:
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'gps_link'
        transform.transform.translation.x = 10.0
        transform.transform.translation.y = 20.0
        transform.transform.rotation.w = 1.0
        node.tf_buffer.set_transform_static(transform, 'test')

        base_transform = TransformStamped()
        base_transform.header.frame_id = 'map'
        base_transform.child_frame_id = 'base_link'
        base_transform.transform.rotation.w = 1.0
        node.tf_buffer.set_transform_static(base_transform, 'test')

        result = node._prepare_map_goal(_goal())

        assert result.header.frame_id == 'map'
        assert math.isclose(result.pose.position.x, 11.0)
        assert math.isclose(result.pose.position.y, 22.0)
        q = result.pose.orientation
        expected_yaw = math.atan2(22.0, 11.0)
        assert math.isclose(q.z, math.sin(expected_yaw / 2.0))
        assert math.isclose(q.w, math.cos(expected_yaw / 2.0))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_prepare_map_goal_ignores_zero_quaternion():
    rclpy.init()
    node = GpsWaypointCommander()
    try:
        msg = _goal('map')
        msg.pose.orientation.z = 0.0
        msg.pose.orientation.w = 0.0

        base_transform = TransformStamped()
        base_transform.header.frame_id = 'map'
        base_transform.child_frame_id = 'base_link'
        base_transform.transform.rotation.w = 1.0
        node.tf_buffer.set_transform_static(base_transform, 'test')

        result = node._prepare_map_goal(msg)

        assert result is not None
        expected_yaw = math.atan2(2.0, 1.0)
        assert math.isclose(
            result.pose.orientation.z, math.sin(expected_yaw / 2.0)
        )
        assert math.isclose(
            result.pose.orientation.w, math.cos(expected_yaw / 2.0)
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_gps_fix_ready_for_navigation_requires_minimum_status():
    assert gps_fix_ready_for_navigation(2, 2) is True
    assert gps_fix_ready_for_navigation(1, 2) is False
    assert gps_fix_ready_for_navigation(None, 2) is False
    assert gps_fix_ready_for_navigation(2, 1) is True


def test_send_nav2_goal_rejects_when_gps_not_fixed():
    rclpy.init()
    node = GpsWaypointCommander()
    try:
        node._gps_fix_status = 1  # RTK Float, not Fixed.

        node._send_nav2_goal(_goal())

        assert node.send_goal_future is None
        assert node._goal_handle is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_cancel_without_active_goal_is_idempotent():
    rclpy.init()
    node = GpsWaypointCommander()
    try:
        response = node.cancel_navigation_callback(
            Trigger.Request(), Trigger.Response()
        )

        assert response.success is True
        assert 'already stopped' in response.message
        assert node._cancel_requested is False
    finally:
        node.destroy_node()
        rclpy.shutdown()
