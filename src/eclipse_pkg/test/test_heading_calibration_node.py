import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

from eclipse_pkg.heading_calibration_node import (
    HeadingCalibrationNode,
    YAW_COVARIANCE_INDEX,
    build_set_pose_request,
    DEFAULT_FIX_SIGMA_M,
    MAX_HEADING_BASELINE_M,
    MAX_HEADING_DISPERSION_DEG,
    MIN_HEADING_DISPERSION_DEG,
    MIN_HEADING_BASELINE_M,
    circular_dispersion_deg,
    haversine_m,
    required_baseline_m,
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
        self._calibrated = True  # set optimistically before the async call
        self._heading_yaws = [0.1, 0.2]
        self.odom_sub = object()
        self.cmd_vel_sub = object()
        self.heading_sub = object()
        self.destroyed = []

    def get_logger(self):
        return _FakeLogger()

    def destroy_subscription(self, subscription):
        self.destroyed.append(subscription)

    def _release_calibration_inputs(self):
        # Exercise the real implementation through the duck-typed self, the
        # same unbound-call pattern the tests below use.
        HeadingCalibrationNode._release_calibration_inputs(self)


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


def test_success_releases_the_three_calibration_subscriptions():
    """Boot work done: drop the inputs but keep the node (it owns the latch)."""
    fake_self = _FakeHeadingCalibrationNode()

    HeadingCalibrationNode._set_pose_response_callback(
        fake_self, _FakeFuture(result=None)
    )

    assert len(fake_self.destroyed) == 3
    assert fake_self.odom_sub is None
    assert fake_self.cmd_vel_sub is None
    assert fake_self.heading_sub is None


def test_failure_rearms_calibration_and_keeps_subscriptions():
    """A failed /set_pose must not latch the node into a permanent no-op.

    _calibrated is set before the async call to prevent concurrent attempts;
    leaving it True after a failure would block every later heading sample, so
    /heading_calibration/done would never fire and gps_fix_gate_node would
    withhold /gps/fix forever (the map-TF deadlock seen live 2026-08-11).
    """
    fake_self = _FakeHeadingCalibrationNode()

    HeadingCalibrationNode._set_pose_response_callback(
        fake_self, _FakeFuture(exception=RuntimeError('set_pose failed'))
    )

    assert fake_self._calibrated is False
    assert fake_self._heading_yaws == []
    assert fake_self.destroyed == []
    assert fake_self.odom_sub is not None


# --------------------------------------------------------------------------
# DISPLACEMENT GATE (2026-08-12 field failure: calibration latched after
# 0.319 m under RTK Float, giving a 40.9 deg heading error)
# --------------------------------------------------------------------------

def test_haversine_matches_a_known_short_baseline():
    # ~3 m east at this latitude.
    d = haversine_m(36.7644695, 127.2796296, 36.7644695, 127.2796632)
    assert 2.7 < d < 3.3


def test_haversine_is_zero_for_the_same_point():
    assert haversine_m(36.76, 127.27, 36.76, 127.27) == 0.0


def test_required_baseline_grows_as_the_fix_gets_worse():
    good = required_baseline_m(0.02)   # RTK Fixed
    poor = required_baseline_m(0.28)   # RTK Float, the failing day's hacc
    assert poor > good


def test_required_baseline_rejects_the_case_that_actually_failed():
    """0.319 m must not have been enough at hacc 0.28 m."""
    assert required_baseline_m(0.28) > 0.319


def test_required_baseline_is_clamped_both_ways():
    assert required_baseline_m(1e-9) == MIN_HEADING_BASELINE_M
    assert required_baseline_m(1000.0) == MAX_HEADING_BASELINE_M


def test_required_baseline_falls_back_on_a_useless_sigma():
    assert required_baseline_m(float('nan')) == required_baseline_m(
        DEFAULT_FIX_SIGMA_M
    )
    assert required_baseline_m(-1.0) == required_baseline_m(DEFAULT_FIX_SIGMA_M)


def test_dispersion_is_zero_for_identical_samples():
    assert circular_dispersion_deg([0.3, 0.3, 0.3]) == 0.0


def test_dispersion_handles_the_wraparound_at_pi():
    """Samples straddling +-pi are close together, not 360 deg apart."""
    near_pi = [math.pi - 0.01, -math.pi + 0.01, math.pi - 0.005]
    assert circular_dispersion_deg(near_pi) < 5.0


def test_dispersion_flags_a_scattered_set():
    scattered = [0.0, math.pi / 2, math.pi, -math.pi / 2]
    assert circular_dispersion_deg(scattered) > MAX_HEADING_DISPERSION_DEG


def test_dispersion_of_a_single_sample_is_zero():
    assert circular_dispersion_deg([1.0]) == 0.0


def test_no_escape_hatch_when_the_requirement_saturates():
    """A clamped requirement must still be met, not bypassed.

    Regression for 2026-08-12: hacc 3.00 m clamped the requirement to the
    6.00 m cap, and a 'never immobilise the robot' bypass then accepted a
    0.37 m baseline whose own expected error was ~85 deg.
    """
    import inspect
    from eclipse_pkg import heading_calibration_node as mod

    src = inspect.getsource(mod.HeadingCalibrationNode._heading_callback)
    assert 'saturated =' not in src, 'the saturation flag must stay removed'
    assert 'if saturated' not in src, 'the saturation bypass must stay removed'
    # The hold must be unconditional on the baseline comparison.
    assert 'if baseline_m < needed_m:' in src


def test_saturating_hacc_demands_the_cap_not_zero():
    assert required_baseline_m(3.00) == MAX_HEADING_BASELINE_M


def test_frozen_samples_are_rejected_not_treated_as_perfect():
    """A spread of ~0 means the sensor is frozen, not excellent.

    Regression for 2026-08-12: /gps/heading published one identical value
    200 times across the calibration window, so five copies averaged to a
    stale bearing while the log proudly reported 'spread 0.0 deg'.
    """
    identical = [0.7853981634] * 5
    assert circular_dispersion_deg(identical) < MIN_HEADING_DISPERSION_DEG


def test_real_samples_clear_the_frozen_floor():
    """Genuine GPS noise sits above the floor and below the ceiling."""
    jittered = [0.7853, 0.7861, 0.7847, 0.7869, 0.7852]
    d = circular_dispersion_deg(jittered)
    assert MIN_HEADING_DISPERSION_DEG < d < MAX_HEADING_DISPERSION_DEG


def test_frozen_check_runs_before_the_scatter_check():
    """Order matters: a frozen set would otherwise pass the scatter check."""
    import inspect
    from eclipse_pkg import heading_calibration_node as mod
    src = inspect.getsource(mod.HeadingCalibrationNode._heading_callback)
    assert src.index('MIN_HEADING_DISPERSION_DEG') < src.index(
        'MAX_HEADING_DISPERSION_DEG'
    )
