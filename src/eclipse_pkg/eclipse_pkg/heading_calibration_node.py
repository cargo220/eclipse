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

import copy
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from robot_localization.srv import SetPose
from std_msgs.msg import Empty

# pose covariance flat-index for yaw (row 5, col 5) in a 6x6 matrix.
YAW_COVARIANCE_INDEX = 35
HEADING_SAMPLE_COUNT = 5
MIN_FORWARD_COMMAND_MPS = 0.10
MAX_STRAIGHT_ANGULAR_COMMAND_RPS = 0.05

# --------------------------------------------------------------------------
# DISPLACEMENT GATE — why this exists
# --------------------------------------------------------------------------
# A GPS motion heading is the bearing of the line between two fixes, so its
# angular error is set by how that baseline compares to the position noise:
#     heading error ~= atan( sigma * sqrt(2) / baseline )
# Until 2026-08-12 this node accepted a heading as soon as HEADING_SAMPLE_COUNT
# samples passed the /cmd_vel gate, and never looked at how far the robot had
# actually travelled. That gate only proves a command was ISSUED, not that the
# robot MOVED.
# Field failure that day: calibration latched 1.594 s after the bootstrap creep
# began — 0.319 m at 0.20 m/s — while GPS was RTK Float with hacc 0.26-0.33 m.
# Baseline and noise were the same size, so the expected error was about
# +-51 deg; measured error was 40.9 deg (EKF yaw 79.8 vs true GPS course 38.9).
# The operator clicked a point 4.3 deg off the robot's real heading (i.e.
# straight ahead) and the robot turned away from it, because it believed it
# was pointing 41 deg elsewhere.
# The required baseline is therefore derived from the CURRENT fix accuracy:
# RTK Fixed earns its heading almost immediately, RTK Float must drive further
# for the same confidence. 조정가능.
HEADING_TARGET_ERROR_DEG = 10.0
# Never accept on less than this, even with an implausibly good hacc.
MIN_HEADING_BASELINE_M = 0.50
# Never demand more than this. Refusing forever is not "safe" here: this gate
# keeps /gps/fix from navsat_transform, so no map frame ever appears and the
# robot is immobilised. Past this point we accept and shout about it.
MAX_HEADING_BASELINE_M = 6.0
# Fallback when the fix carries no usable covariance.
DEFAULT_FIX_SIGMA_M = 0.5
# Samples must AGREE, not merely be numerous — a spread this wide means the
# "straight line" was not straight, or was noise.
MAX_HEADING_DISPERSION_DEG = 20.0
# ...and they must not agree TOO well. Real GPS samples never repeat to the
# bit. A spread this small means the upstream value is frozen, which is
# exactly what happened on 2026-08-12: /gps/heading emitted one identical
# value 200 times across the whole calibration window, so the five samples
# averaged to a stale bearing while reporting a spread of 0.0 deg — the most
# convincing-looking number in the log was the symptom. GPS_node now gates
# this at the source (headAcc + frozen-headMot rejection); this is the second
# line of defence, because a silent freeze must never again look perfect.
MIN_HEADING_DISPERSION_DEG = 0.01
# A pause longer than this starts a fresh baseline. The bootstrap pauses ~3 s
# between creep attempts and that must NOT reset it; a real stop-and-restart
# should.
HEADING_SAMPLE_GAP_RESET_S = 5.0
EARTH_RADIUS_M = 6371000.0


def haversine_m(lat1, lon1, lat2, lon2):
    """Great-circle distance in metres between two lat/lon pairs."""
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = (
        math.sin(dphi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    )
    return 2.0 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def required_baseline_m(
    fix_sigma_m,
    target_error_deg=HEADING_TARGET_ERROR_DEG,
    minimum_m=MIN_HEADING_BASELINE_M,
    maximum_m=MAX_HEADING_BASELINE_M,
):
    """How far the robot must travel before a GPS heading is trustworthy.

    Inverts heading_error = atan(sigma*sqrt(2)/baseline) for the baseline
    that holds the error at target_error_deg, then clamps it.
    """
    if not math.isfinite(fix_sigma_m) or fix_sigma_m <= 0.0:
        fix_sigma_m = DEFAULT_FIX_SIGMA_M
    needed = (fix_sigma_m * math.sqrt(2.0)) / math.tan(
        math.radians(target_error_deg)
    )
    return max(minimum_m, min(maximum_m, needed))


def circular_dispersion_deg(yaws):
    """Circular standard deviation of yaw samples, in degrees."""
    if len(yaws) < 2:
        return 0.0
    sine = sum(math.sin(y) for y in yaws) / len(yaws)
    cosine = sum(math.cos(y) for y in yaws) / len(yaws)
    resultant = math.hypot(sine, cosine)
    if resultant >= 1.0:
        return 0.0
    if resultant <= 0.0:
        return 180.0
    return math.degrees(math.sqrt(-2.0 * math.log(resultant)))


# navsat_transform_node locks its UTM->map orientation datum from whatever
# EKF yaw is available at the first GPS fix it sees (independently of this
# node's /set_pose correction). gps_fix_gate_node withholds /gps/fix from
# navsat_transform_node until it observes this done signal, so that lock
# uses the corrected yaw instead of the arbitrary boot-time IMU yaw. This
# must be RELIABLE + TRANSIENT_LOCAL (unlike the BEST_EFFORT GPS topics)
# because it is a one-shot event that a late-starting subscriber must still
# be able to receive.
CALIBRATION_DONE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


def quaternion_to_yaw(orientation):
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
    )


def circular_mean_yaw(yaws):
    if not yaws:
        raise ValueError('at least one yaw sample is required')
    sine = sum(math.sin(yaw) for yaw in yaws)
    cosine = sum(math.cos(yaw) for yaw in yaws)
    return math.atan2(sine, cosine)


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
        self._latest_cmd = Twist()
        self._heading_yaws = []
        # Parallel to _heading_yaws: (lat, lon, monotonic_time) per sample, so
        # the accumulated GPS baseline can be measured. See DISPLACEMENT GATE.
        self._heading_fixes = []
        self._latest_fix = None
        self._last_gate_log = 0.0

        # GPS_node publishes /gps/heading best-effort.
        gps_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_callback, 10
        )
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self._cmd_vel_callback, 10
        )
        self.heading_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/gps/heading',
            self._heading_callback,
            gps_qos,
        )
        # Raw fixes give both the baseline and the accuracy that sets how long
        # that baseline has to be.
        self.fix_sub = self.create_subscription(
            NavSatFix, '/gps/fix', self._fix_callback, gps_qos
        )
        self.set_pose_client = self.create_client(SetPose, '/set_pose')
        self.done_pub = self.create_publisher(
            Empty, '/heading_calibration/done', CALIBRATION_DONE_QOS
        )

        self.get_logger().info(
            'Heading calibration node started. Waiting for the first '
            'GPS motion-based heading to align map yaw with the real '
            'robot heading...'
        )

    def _odom_callback(self, msg):
        self._latest_odom = msg

    def _cmd_vel_callback(self, msg):
        self._latest_cmd = msg

    def _fix_callback(self, msg):
        self._latest_fix = msg

    def _fix_sigma_m(self):
        """Horizontal 1-sigma from the newest fix, or a safe fallback."""
        fix = self._latest_fix
        if fix is None:
            return DEFAULT_FIX_SIGMA_M
        # 0 == COVARIANCE_TYPE_UNKNOWN
        if int(fix.position_covariance_type) == 0:
            return DEFAULT_FIX_SIGMA_M
        east_var = float(fix.position_covariance[0])
        if not math.isfinite(east_var) or east_var <= 0.0:
            return DEFAULT_FIX_SIGMA_M
        return math.sqrt(east_var)

    def _reset_samples(self, reason):
        if self._heading_yaws:
            self.get_logger().info(
                f'Heading baseline reset ({reason}); '
                f'discarded {len(self._heading_yaws)} sample(s).'
            )
        self._heading_yaws = []
        self._heading_fixes = []

    def _heading_callback(self, msg):
        if self._calibrated:
            return
        if self._latest_odom is None:
            self.get_logger().warning(
                'GPS heading received before /odometry/filtered; '
                'skipping calibration this time.'
            )
            return
        if (
            self._latest_cmd.linear.x < MIN_FORWARD_COMMAND_MPS
            or abs(self._latest_cmd.angular.z) > MAX_STRAIGHT_ANGULAR_COMMAND_RPS
        ):
            return
        if not self.set_pose_client.service_is_ready():
            self.get_logger().warning(
                '/set_pose service not ready; skipping calibration this time.'
            )
            return

        if self._latest_fix is None:
            self.get_logger().warning(
                'GPS heading received before /gps/fix; cannot measure the '
                'travelled baseline, so calibration is held.'
            )
            return

        now = time.monotonic()
        if (
            self._heading_fixes
            and now - self._heading_fixes[-1][2] > HEADING_SAMPLE_GAP_RESET_S
        ):
            self._reset_samples(
                f'no qualifying motion for '
                f'{now - self._heading_fixes[-1][2]:.1f}s'
            )

        self._heading_yaws.append(quaternion_to_yaw(msg.pose.pose.orientation))
        self._heading_fixes.append(
            (
                float(self._latest_fix.latitude),
                float(self._latest_fix.longitude),
                now,
            )
        )
        if len(self._heading_yaws) < HEADING_SAMPLE_COUNT:
            return

        # ---- DISPLACEMENT GATE (see module header) -----------------------
        sigma = self._fix_sigma_m()
        needed_m = required_baseline_m(sigma)
        first = self._heading_fixes[0]
        last = self._heading_fixes[-1]
        baseline_m = haversine_m(first[0], first[1], last[0], last[1])
        dispersion_deg = circular_dispersion_deg(self._heading_yaws)
        if baseline_m < needed_m:
            # HOLD. There is deliberately NO escape hatch here.
            # An earlier revision let a saturated requirement (needed_m clamped
            # at MAX) bypass this check so the robot could never be immobilised.
            # Live on 2026-08-12 that fired immediately: hacc was 3.00 m, the
            # requirement clamped to 6.00 m, and the bypass accepted a 0.37 m
            # baseline whose own expected error was ~85 deg. Driving on an 85
            # deg datum sends the robot somewhere else entirely, which is far
            # worse than not driving: the failure is loud (readiness reports
            # BLOCKED, the bootstrap exhausts its budget and logs ERROR) and a
            # human can always drive further by hand to earn the baseline.
            if now - self._last_gate_log > 2.0:
                self._last_gate_log = now
                self.get_logger().info(
                    f'Heading held: travelled {baseline_m:.2f} m of the '
                    f'{needed_m:.2f} m needed at hacc {sigma:.2f} m '
                    f'({len(self._heading_yaws)} samples). Keep driving '
                    'straight — wait for a better fix if this distance looks '
                    'unreachable.'
                )
            return

        if dispersion_deg < MIN_HEADING_DISPERSION_DEG:
            if now - self._last_gate_log > 2.0:
                self._last_gate_log = now
                self.get_logger().error(
                    f'Heading held: {len(self._heading_yaws)} samples are '
                    f'identical to within {dispersion_deg:.4f} deg over '
                    f'{baseline_m:.2f} m of travel. Real GPS samples do not '
                    'repeat exactly — /gps/heading is FROZEN, not accurate. '
                    'Check the GPS_node heading gate (hdg_rej_* in GPS diag).'
                )
            # Drop everything: every sample in the window is the same stale
            # number, so none of them is worth keeping.
            self._reset_samples('frozen /gps/heading')
            return

        if dispersion_deg > MAX_HEADING_DISPERSION_DEG:
            if now - self._last_gate_log > 2.0:
                self._last_gate_log = now
                self.get_logger().warning(
                    f'Heading held: samples disagree by {dispersion_deg:.1f} '
                    f'deg (limit {MAX_HEADING_DISPERSION_DEG:.1f}). The path '
                    'was not straight enough, or GPS is noisy.'
                )
            # Drop the oldest half so a genuinely straight stretch can still
            # win without waiting out every stale sample.
            drop = len(self._heading_yaws) // 2
            self._heading_yaws = self._heading_yaws[drop:]
            self._heading_fixes = self._heading_fixes[drop:]
            return

        self.get_logger().info(
            f'Heading accepted: baseline {baseline_m:.2f} m '
            f'(needed {needed_m:.2f} m at hacc {sigma:.2f} m), '
            f'{len(self._heading_yaws)} samples, spread {dispersion_deg:.1f} deg, '
            f'expected error ~'
            f'{math.degrees(math.atan2(sigma * math.sqrt(2), max(baseline_m, 1e-3))):.0f} deg.'
        )

        averaged_heading = copy.deepcopy(msg)
        averaged_yaw = circular_mean_yaw(self._heading_yaws)
        averaged_heading.pose.pose.orientation.x = 0.0
        averaged_heading.pose.pose.orientation.y = 0.0
        averaged_heading.pose.pose.orientation.z = math.sin(averaged_yaw / 2.0)
        averaged_heading.pose.pose.orientation.w = math.cos(averaged_yaw / 2.0)
        request = build_set_pose_request(averaged_heading, self._latest_odom)
        # 한 번만 시도한다. 반복적으로 EKF 상태를 리셋하면 주행 중 튐이
        # 생길 수 있으므로, 부팅 후 첫 유효 heading에서만 정렬한다.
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
            # heading sample, so /heading_calibration/done would never publish
            # and gps_fix_gate_node would withhold /gps/fix forever (the map-TF
            # deadlock observed live on 2026-08-11). The "only align once"
            # intent above applies to a SUCCESSFUL alignment.
            self._calibrated = False
            self._heading_yaws.clear()
            self.get_logger().error(
                f'/set_pose call failed: {exc}; will retry on the next '
                'valid GPS heading.'
            )
            return
        self.get_logger().info(
            'Aligned EKF yaw to GPS motion-based heading. Map frame now '
            'reflects the real robot heading.'
        )
        self.done_pub.publish(Empty())
        self._release_calibration_inputs()

    def _release_calibration_inputs(self):
        """Drop the input subscriptions once alignment has actually succeeded.

        This node is boot-only work, but it must NOT exit: it owns the
        TRANSIENT_LOCAL /heading_calibration/done publisher, and that latch is
        only served while the publisher lives (see CALIBRATION_DONE_QOS above).
        Killing it would leave any later-starting gps_fix_gate_node waiting
        forever. So the process stays and only the expensive part goes away —
        these three subscriptions were still deserializing /odometry/filtered,
        /cmd_vel and /gps/heading on every message long after they were needed
        (7.2% of a core measured 2026-08-11), even though _heading_callback
        returns immediately once _calibrated is set.

        Called only from the success branch: on failure the subscriptions must
        survive so the retry above can actually receive another heading.
        """
        for attr in ('heading_sub', 'cmd_vel_sub', 'odom_sub'):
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
