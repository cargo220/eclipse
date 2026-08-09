import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

from eclipse_pkg.heading_calibration_node import (
    HeadingCalibrationNode,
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


class _FakeLogger:
    def info(self, *_args, **_kwargs):
        pass

    def error(self, *_args, **_kwargs):
        pass


class _FakeFuture:
    def __init__(self, result=None, exception=None):
        self._result = result
        self._exception = exception

    def result(self):
        if self._exception is not None:
            raise self._exception
        return self._result


class _FakePublisher:
    def __init__(self):
        self.published = []

    def publish(self, msg):
        self.published.append(msg)


class _FakeHeadingCalibrationNode:
    """Duck-typed stand-in so the callback can run without rclpy.init()."""

    def __init__(self):
        self.done_pub = _FakePublisher()

    def get_logger(self):
        return _FakeLogger()


def test_set_pose_response_callback_publishes_done_signal_on_success():
    fake_self = _FakeHeadingCalibrationNode()

    HeadingCalibrationNode._set_pose_response_callback(
        fake_self, _FakeFuture(result=None)
    )

    assert len(fake_self.done_pub.published) == 1


def test_set_pose_response_callback_skips_done_signal_on_failure():
    fake_self = _FakeHeadingCalibrationNode()

    HeadingCalibrationNode._set_pose_response_callback(
        fake_self, _FakeFuture(exception=RuntimeError('set_pose failed'))
    )

    assert fake_self.done_pub.published == []
