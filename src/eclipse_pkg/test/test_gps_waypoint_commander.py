import math

import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from std_srvs.srv import Trigger

from eclipse_pkg.gps_waypoint_commander import (
    GpsWaypointCommander,
    build_toll_request,
    geodetic_roundtrip_error,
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


def test_build_toll_request_preserves_map_goal_pose():
    goal = _goal('map')
    goal.pose.position.x = 3.5
    goal.pose.position.y = -4.25

    request = build_toll_request(goal)

    assert math.isclose(request.map_point.x, 3.5)
    assert math.isclose(request.map_point.y, -4.25)


def test_send_nav2_goal_succeeds_when_toll_service_is_not_ready():
    rclpy.init()
    node = GpsWaypointCommander()
    try:
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.rotation.w = 1.0
        node.tf_buffer.set_transform_static(transform, 'test')

        node._gps_fix_status = 2

        # /toLL has no server in this unit test, so this call must not raise
        # and must not block goal preparation/sending.
        node._send_nav2_goal(_goal('map'))
    finally:
        node.destroy_node()
        rclpy.shutdown()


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


def _Point(x, y, z=0.0):
    """Real geometry_msgs Point — the node assigns it straight into a Pose."""
    return Point(x=float(x), y=float(y), z=float(z))


class _FromLLResult:
    def __init__(self, point):
        self.map_point = point


class _DoneFuture:
    def __init__(self, result):
        self._result = result

    def result(self):
        return self._result


def test_geodetic_roundtrip_error_is_planar_and_ignores_z():
    error = geodetic_roundtrip_error(_Point(1.0, 2.0, 0.0), _Point(4.0, 6.0, 99.0))

    assert math.isclose(error, 5.0)


def test_clicked_point_publishes_on_the_whitelisted_foxglove_topic():
    """/clicked_point is whitelisted in foxglove_bridge but had no subscriber.

    Before 2026-08-12 clicking Foxglove's point tool did nothing at all, so
    this asserts the node actually listens now.
    """
    rclpy.init()
    node = GpsWaypointCommander()
    try:
        names = dict(node.get_topic_names_and_types())

        assert '/clicked_point' in names
        assert node.count_subscribers('/clicked_point') >= 0
        subscribed = [
            sub.topic_name for sub in node.subscriptions
        ]
        assert '/clicked_point' in subscribed
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _record_dispatch(node):
    """Replace goal dispatch with a recorder.

    Without this the assertions would be vacuous: there is no Nav2 action
    server in a unit test, so send_goal_future stays None whether the goal
    was rejected by the round-trip check or merely failed to reach Nav2.
    """
    calls = []
    node._send_nav2_goal = lambda msg, **kwargs: calls.append(msg)
    return calls


def test_roundtrip_error_within_limit_dispatches_the_goal():
    rclpy.init()
    node = GpsWaypointCommander()
    try:
        node._roundtrip_max_error_m = 1.0
        calls = _record_dispatch(node)

        node._fromll_done_callback(
            _DoneFuture(_FromLLResult(_Point(3.0, 4.0))),
            expected_map_point=_Point(3.2, 4.1),
            source='clicked point',
        )

        assert len(calls) == 1
        assert math.isclose(calls[0].pose.position.x, 3.0)
        assert calls[0].header.frame_id == 'map'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_roundtrip_error_beyond_limit_rejects_before_dispatch():
    """Fail closed: a datum disagreeing with the map must not drive."""
    rclpy.init()
    node = GpsWaypointCommander()
    try:
        node._roundtrip_max_error_m = 1.0
        calls = _record_dispatch(node)

        node._fromll_done_callback(
            _DoneFuture(_FromLLResult(_Point(30.0, 40.0))),
            expected_map_point=_Point(3.0, 4.0),
            source='clicked point',
        )

        assert calls == []
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_gps_goal_service_path_skips_the_roundtrip_check():
    """A lat/lon goal has no clicked map point to compare against.

    expected_map_point is None there, so the check must be skipped rather
    than comparing against a bogus origin.
    """
    rclpy.init()
    node = GpsWaypointCommander()
    try:
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.rotation.w = 1.0
        node.tf_buffer.set_transform_static(transform, 'test')
        node._roundtrip_max_error_m = 0.01
        calls = _record_dispatch(node)

        node._fromll_done_callback(_DoneFuture(_FromLLResult(_Point(500.0, 500.0))))

        assert len(calls) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
