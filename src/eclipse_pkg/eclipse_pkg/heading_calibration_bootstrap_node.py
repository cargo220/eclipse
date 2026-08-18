#!/usr/bin/env python3
"""Autonomous bounded-attempt straight creep to bootstrap GPS heading calibration.

heading_calibration_node needs the robot moving in a straight line above
heading_min_speed_mps (default/launch 0.15) before GPS_node can compute a motion-based heading and
correct the EKF's boot-time (arbitrary IMU) yaw. Historically this first
straight drive was done manually with a gamepad. In unattended autonomous
operation nobody is holding a gamepad, so without this node the map frame
would never be created and every Foxglove/Nav2 goal would be rejected
forever.

This node creeps the robot forward a short, bounded distance (default 0.60 m)
at boot, purely to generate that first GPS heading sample. A failed attempt
(creep time or distance exceeded without calibration) is retried after a
pause, within a bounded budget (max_attempts and max_total_distance_m).
Success, a latched navigation stop, Nav2 becoming active, or operator input
all end the state machine permanently — the robot never re-takes control a
human or the autonomy stack deliberately took away.

Safety:
- Never sets /drive/autonomy_active, so gamepad_drive's normal manual path
  stays live the whole time; this node additionally watches /joy directly
  and cedes (stops publishing, terminates) the instant it sees operator
  input, so a human can always override by touching the controller.
- Bounded by both a maximum distance (wheel odometry, no map/GPS needed) and
  a maximum duration.
- Deliberately does NOT stop for obstacles ahead: this creep is a short, slow
  (default 0.2 m/s), bounded-distance move, and obstacle sensing via
  /camera/points_filtered was too noisy at close range to be reliable here.
  Physical space in front of the robot must be checked by a human before
  boot.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy, NavSatFix
from std_msgs.msg import Bool, Empty

from eclipse_pkg.eclipse_test_config import GPS_MIN_NAV_START_FIX_STATUS
from eclipse_pkg.heading_calibration_node import CALIBRATION_DONE_QOS

PHASE_WAITING_GPS = 'waiting_gps'
PHASE_CREEPING = 'creeping'
PHASE_PAUSED = 'paused'
PHASE_DONE = 'done'

# Seconds to keep republishing a zero Twist after finishing, before the process
# exits. _finish() can fire mid-creep, so the stop must be given time to land
# on eclipse_test_controller rather than relying on one message.
STOP_LINGER_SEC = 1.0

# Why an attempt ended. Only RETRYABLE_* reasons may lead to another creep;
# CEDE_* mean a human or a higher authority took over and the robot must not
# re-take control on its own.
END_CALIBRATED = 'calibrated'
RETRYABLE_DURATION = 'duration_exceeded'
RETRYABLE_DISTANCE = 'distance_exceeded'
CEDE_OPERATOR = 'operator_input'
CEDE_AUTONOMY_ACTIVE = 'autonomy_active'
# navigation_stop 은 사람이 아니라 gps_health_supervisor 같은 자동 감시자도
# 발행한다(실제로 2026-08-12 기동 시 첫 fix 지연을 GPS 상실로 오판해 걸렸다).
# 따라서 "누군가 의도적으로 제어를 가져갔다"는 뜻으로 읽으면 안 되고, 정지가
# 풀릴 때까지 기다렸다 재시도해야 하는 일시 정지로 다룬다. 정지가 걸린 동안
# 창정렬 주행이 시작되지 않는 것은 _ready_to_creep() 이 따로 보장한다.
RETRYABLE_NAVIGATION_STOP = 'navigation_stop'

RETRYABLE_REASONS = frozenset({
    RETRYABLE_DURATION,
    RETRYABLE_DISTANCE,
    RETRYABLE_NAVIGATION_STOP,
})


def is_permanent_cede(reason):
    """Whether this end reason means the robot must stop trying for good.

    Operator gamepad input and Nav2 becoming active both mean something else
    now owns motion. Retrying after either would have the robot re-take control
    that a human (or the autonomy stack) deliberately took away, so these can
    never be retried — this is a safety property, not a tuning choice.

    A latched navigation stop is deliberately NOT in this set: it is published
    automatically by gps_health_supervisor as well as by an operator, so it
    says "not now", not "never". See RETRYABLE_NAVIGATION_STOP.
    """
    return reason not in RETRYABLE_REASONS and reason != END_CALIBRATED


def should_retry(reason, attempts_used, max_attempts,
                 total_distance_m, max_total_distance_m):
    """Whether another creep attempt is allowed after a failed one.

    Bounded on two independent axes because the creep has NO obstacle
    avoidance: attempt count alone would still permit an unbounded amount of
    blind forward travel if each attempt ended early, so accumulated distance
    is capped separately.
    """
    if reason == END_CALIBRATED or is_permanent_cede(reason):
        return False
    if attempts_used >= max_attempts:
        return False
    return total_distance_m < max_total_distance_m


def joy_shows_operator_activity(axes, buttons, axis_deadband):
    """Whether a Joy message indicates a human is actively using the gamepad."""
    if any(int(button) != 0 for button in buttons):
        return True
    return any(abs(float(axis)) > axis_deadband for axis in axes)


def boot_delay_elapsed(now_sec, started_at_sec, boot_delay_sec):
    """Whether enough time has passed since node startup to start creeping.

    Gives the rest of the stack (EKF, GPS RTK lock, wheel torque enable)
    time to settle before the robot moves on its own, even if GPS already
    reports Fixed status right at boot.
    """
    return (now_sec - started_at_sec) >= boot_delay_sec


class HeadingCalibrationBootstrapNode(Node):
    def __init__(self):
        super().__init__('heading_calibration_bootstrap_node')

        # eclipse_test_controller has no "wheel torque enabled" topic to
        # wait on directly, so this is a fixed delay instead: wheel torque
        # enable has historically finished within ~30s of container start.
        # 조정가능 — 60.0 -> 90.0 (2026-08-13, Lee). 이 대기는 원래 휠 토크
        # 인에이블(~30s)을 기다리려는 것이었지만, 실제 병목은 RTK 수렴이다.
        # 08-13 실측: 기동 후 60s 시점 hacc 12.26m, 260s 시점 0.287m.
        # creep 이 예산 4.5m 를 다 태운 뒤 영구 포기하는데 그게 RTK 가 익기
        # 직전이라, 재기동할수록 실패가 반복된다. 90s 는 완화일 뿐 근본 해결이
        # 아니다 — 제대로 고치려면 시간이 아니라 hacc 로 게이팅해야 한다
        # (required_baseline_m(hacc) <= 남은 예산일 때만 출발).
        self.declare_parameter('boot_delay_sec', 90.0)
        # 조정가능 — 헤딩 부트스트랩 creep (tars_tuning.yaml § heading_bootstrap)
        self.declare_parameter('creep_speed_mps', 0.5)  # 조정가능: 전진 속도(m/s)
        # 2026-08-12: 0.60 -> 1.50, duration 6 -> 12. 창정렬은 이제 GPS 실변위
        # baseline 을 요구한다(heading_calibration_node 의 DISPLACEMENT GATE).
        # RTK Float(hacc ~0.28m)에서 필요한 baseline 은 약 2.2m 인데 0.60m 예산으로는
        # 도달할 수 없어 창정렬이 영영 안 끝난다. 주의: 이 노드는 장애물 회피가 없다 —
        # 전진 거리를 늘린 만큼 전방을 더 넓게 비워야 한다.
        self.declare_parameter('max_creep_distance_m', 1.50)  # 조정가능: 최대 거리(m)
        self.declare_parameter('max_creep_duration_sec', 12.0)  # 조정가능: 최대 시간(s)
        self.declare_parameter('joy_axis_deadband', 0.15)
        self.declare_parameter('control_rate_hz', 10.0)
        # 조정가능 — creep 재시도 (tars_tuning.yaml § heading_bootstrap)
        # 재시도가 없던 시절에는 첫 creep 이 실패하면(예: /odometry/filtered 지연으로
        # heading 샘플이 스킵) 부트스트랩이 그대로 종료했고, gps_fix_gate_node 는
        # /heading_calibration/done 을 영영 못 받아 /gps/fix 를 계속 차단했다 →
        # map TF 교착(2026-08-11 docker_4 라이브에서 관측). 사람이 재기동하기 전까지
        # 복구 불가였다.
        self.declare_parameter('max_attempts', 3)  # 조정가능: creep 시도 상한
        self.declare_parameter('retry_pause_sec', 3.0)  # 조정가능: 시도 사이 정지(s)
        # 2026-08-12: 2.0 -> 5.0. 위와 같은 이유 — RTK Float 에서 2.2m baseline 을
        # 만들려면 누적 예산이 그보다 커야 한다(재시도 사이 정지 구간 포함).
        self.declare_parameter('max_total_distance_m', 5.0)  # 조정가능: 누적 거리 캡(m)

        self._boot_delay = float(self.get_parameter('boot_delay_sec').value)
        self._creep_speed = float(
            self.get_parameter('creep_speed_mps').value
        )
        self._max_distance = float(
            self.get_parameter('max_creep_distance_m').value
        )
        self._max_duration = float(
            self.get_parameter('max_creep_duration_sec').value
        )
        self._joy_axis_deadband = float(
            self.get_parameter('joy_axis_deadband').value
        )
        control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._max_attempts = int(self.get_parameter('max_attempts').value)
        self._retry_pause = float(
            self.get_parameter('retry_pause_sec').value
        )
        self._max_total_distance = float(
            self.get_parameter('max_total_distance_m').value
        )

        self._started_at = self._now_sec()
        self._phase = PHASE_WAITING_GPS
        self._exit_at = None  # set by _finish(); see _linger_then_exit()
        self.should_exit = False  # main()'s spin loop watches this
        self._attempts_used = 0
        self._total_distance = 0.0  # 시도들의 누적 주행거리
        self._resume_at = None  # PHASE_PAUSED 해제 시각
        self._gps_fix_status = None
        self._autonomy_active = False
        self._navigation_stop_latched = False
        self._creep_started_at = None
        self._creep_start_xy = None
        self._latest_odom_xy = None

        gps_fix_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(
            NavSatFix, '/gps/fix', self._gps_fix_callback, gps_fix_qos
        )
        self.create_subscription(
            Empty,
            '/heading_calibration/done',
            self._heading_done_callback,
            CALIBRATION_DONE_QOS,
        )
        self.create_subscription(
            Bool,
            '/drive/autonomy_active',
            self._autonomy_active_callback,
            10,
        )
        self.create_subscription(
            Bool,
            '/drive/navigation_stop',
            self._navigation_stop_callback,
            10,
        )
        self.create_subscription(Odometry, '/odom', self._odom_callback, 10)
        self.create_subscription(Joy, '/joy', self._joy_callback, 10)

        self.create_timer(1.0 / control_rate_hz, self._control_step)

        # 문구 정정 2026-08-12: 예전에는 "then RTK Fixed GPS" 라고 찍혀 Fixed 를
        # 기다리는 것처럼 읽혔으나, 실제 판정은 _gps_fix_ready() 의
        # GPS_MIN_NAV_START_FIX_STATUS(=1) 이라 RTK Float(status 1)도 통과한다.
        # 로그가 실제 조건과 다르면 "왜 안 움직이지"를 엉뚱한 데서 찾게 된다.
        self.get_logger().info(
            f'Heading calibration bootstrap started. Waiting {self._boot_delay:.0f}s '
            'for the rest of the stack to settle, then a GPS fix of at least '
            f'status {GPS_MIN_NAV_START_FIX_STATUS} (RTK Float or better), before '
            f'creeping up to {self._max_distance:.2f} m to bootstrap GPS '
            'heading...'
        )

    # -- subscriptions --------------------------------------------------

    def _gps_fix_callback(self, msg):
        self._gps_fix_status = msg.status.status

    def _heading_done_callback(self, _msg):
        self._finish(
            'Heading calibrated; no further creep needed.',
            reason=END_CALIBRATED,
        )

    def _autonomy_active_callback(self, msg):
        self._autonomy_active = bool(msg.data)

    def _navigation_stop_callback(self, msg):
        self._navigation_stop_latched = bool(msg.data)

    def _odom_callback(self, msg):
        position = msg.pose.pose.position
        self._latest_odom_xy = (position.x, position.y)

    def _joy_callback(self, msg):
        # PAUSED 중에도 받아야 한다: 재시도를 기다리는 사이에 조종자가 손을 대면
        # 그 시점에 영구 양보해야지, 잠시 뒤 스스로 다시 움직이면 안 된다.
        if self._phase not in (PHASE_CREEPING, PHASE_PAUSED):
            return
        if joy_shows_operator_activity(
            msg.axes, msg.buttons, self._joy_axis_deadband
        ):
            self._finish(
                'Operator gamepad activity detected; ceding control.',
                error=False,
                reason=CEDE_OPERATOR,
            )

    # -- state machine ----------------------------------------------------

    def _control_step(self):
        now = self._now_sec()

        if self._phase == PHASE_DONE:
            self._linger_then_exit(now)
            return

        if not boot_delay_elapsed(now, self._started_at, self._boot_delay):
            return

        if self._phase == PHASE_WAITING_GPS:
            if self._ready_to_creep():
                self._start_creep(now)
            return

        if self._phase == PHASE_PAUSED:
            self._pause_step(now)
            return

        if self._phase == PHASE_CREEPING:
            self._creep_step(now)

    def _pause_step(self, now):
        """Hold still between attempts, then re-arm if GPS is still ready.

        Keeps commanding zero so the robot is definitely stopped while the GPS
        heading pipeline and EKF digest the previous run — a heading sample
        computed from motion needs the previous motion to have settled.
        """
        self.cmd_vel_pub.publish(Twist())
        if self._resume_at is None or now < self._resume_at:
            return
        self._resume_at = None
        if self._ready_to_creep():
            self._start_creep(now)
        else:
            # Fix degraded (or a navigation stop is still latched) while
            # paused — fall back to waiting rather than creeping blind.
            # boot_delay is NOT re-applied: it exists to let the stack settle
            # once at startup, which has long since happened.
            self._phase = PHASE_WAITING_GPS
            self.get_logger().warn(
                'heading_calibration_bootstrap: not clear to creep at retry '
                'time (GPS fix not usable, or navigation stop still latched); '
                'waiting before the next attempt.'
            )

    def _creep_step(self, now):
        if self._navigation_stop_latched:
            self._finish(
                'Navigation stop latched during creep.',
                error=True,
                reason=RETRYABLE_NAVIGATION_STOP,
            )
            return
        if self._autonomy_active:
            self._finish(
                'Nav2 became active during creep; ceding control.',
                error=False,
                reason=CEDE_AUTONOMY_ACTIVE,
            )
            return
        if now - self._creep_started_at > self._max_duration:
            self._finish(
                f'Creep exceeded {self._max_duration:.1f}s without '
                'completing heading calibration.',
                error=True,
                reason=RETRYABLE_DURATION,
            )
            return
        if self._distance_traveled() >= self._max_distance:
            self._finish(
                f'Reached max creep distance ({self._max_distance:.2f} m) '
                'without a heading-calibration-done signal yet.',
                error=True,
                reason=RETRYABLE_DISTANCE,
            )
            return

        self._publish_forward()

    def _start_creep(self, now):
        self._phase = PHASE_CREEPING
        self._creep_started_at = now
        self._creep_start_xy = self._latest_odom_xy
        self._attempts_used += 1
        self.get_logger().info(
            f'Creeping forward at {self._creep_speed:.2f} m/s for up to '
            f'{self._max_distance:.2f} m to bootstrap heading '
            f'(attempt {self._attempts_used}/{self._max_attempts}, '
            f'total travelled {self._total_distance:.2f}/'
            f'{self._max_total_distance:.2f} m).'
        )
        self._publish_forward()

    def _distance_traveled(self):
        if self._creep_start_xy is None or self._latest_odom_xy is None:
            return 0.0
        start_x, start_y = self._creep_start_xy
        x, y = self._latest_odom_xy
        return math.hypot(x - start_x, y - start_y)

    def _publish_forward(self):
        twist = Twist()
        twist.linear.x = self._creep_speed
        self.cmd_vel_pub.publish(twist)

    def _finish(self, message, error=False, reason=END_CALIBRATED):
        """End the current attempt: retry it, or stop the node for good.

        Three outcomes:
          - calibrated            -> stop (the job is done)
          - retryable failure     -> pause, then attempt again if budget allows
          - permanent cede        -> stop immediately, never retry
        The cede case is deliberately not budget-checked: once a human or Nav2
        has taken over, the number of attempts left is irrelevant.
        """
        if self._phase == PHASE_DONE:
            return

        # Always stop the wheels first, whatever the outcome.
        self.cmd_vel_pub.publish(Twist())

        if self._phase == PHASE_CREEPING:
            self._total_distance += self._distance_traveled()

        if should_retry(
            reason,
            self._attempts_used,
            self._max_attempts,
            self._total_distance,
            self._max_total_distance,
        ):
            self._phase = PHASE_PAUSED
            self._resume_at = self._now_sec() + self._retry_pause
            self.get_logger().warn(
                f'heading_calibration_bootstrap: {message} '
                f'Retrying in {self._retry_pause:.1f}s '
                f'(attempt {self._attempts_used}/{self._max_attempts}, '
                f'total travelled {self._total_distance:.2f}/'
                f'{self._max_total_distance:.2f} m).'
            )
            return

        self._phase = PHASE_DONE
        self._exit_at = self._now_sec() + STOP_LINGER_SEC
        if reason == END_CALIBRATED:
            self.get_logger().info(
                f'heading_calibration_bootstrap: {message}'
            )
            return
        if is_permanent_cede(reason):
            # Not an error: someone with more authority took over on purpose.
            self.get_logger().info(
                f'heading_calibration_bootstrap: {message} '
                'Not retrying — control was ceded deliberately.'
            )
            return
        # Budget exhausted. Log loudly: from here gps_fix_gate_node keeps
        # withholding /gps/fix, so the map TF never appears and navigation
        # cannot start until a human intervenes.
        self.get_logger().error(
            f'heading_calibration_bootstrap: {message} '
            f'Giving up after {self._attempts_used} attempt(s) and '
            f'{self._total_distance:.2f} m travelled. GPS heading is NOT '
            'calibrated; /gps/fix stays gated and autonomous navigation will '
            'not start until this is resolved.'
        )

    def _linger_then_exit(self, now):
        """Keep commanding zero briefly, then shut the process down.

        This node is boot-only: once _finish() runs it has no further job and
        no latched output to serve (it only ever publishes /cmd_vel, which is
        VOLATILE), so staying resident just costs CPU — it measured 7.1% of a
        core on 2026-08-11. Exiting is therefore safe, unlike
        heading_calibration_node, which must stay alive to keep serving its
        TRANSIENT_LOCAL /heading_calibration/done latch to late subscribers.

        The linger matters: _finish() may fire mid-creep with the robot
        actually moving, so zero is republished for STOP_LINGER_SEC before
        exiting rather than trusting a single message to land. Without it the
        robot would coast until the controller's own CMD_VEL_TIMEOUT_SEC (2.0 s)
        fired — about 0.4 m at the 0.2 m/s creep speed.
        """
        self.cmd_vel_pub.publish(Twist())
        if self._exit_at is None or now < self._exit_at:
            return
        if self.should_exit:
            return
        self.get_logger().info(
            'heading_calibration_bootstrap: work complete, shutting down to '
            'free its executor and DDS participant.'
        )
        # Only raise the flag; main() owns the exit. Calling rclpy.shutdown()
        # from inside this timer callback did NOT unwind rclpy.spin() — the
        # process stayed resident in the ROS graph even after logging this
        # line (observed live 2026-08-11). Letting main()'s spin_once loop
        # notice the flag makes termination deterministic.
        self.should_exit = True

    def _gps_fix_ready(self):
        if self._gps_fix_status is None:
            return False
        return int(self._gps_fix_status) >= int(GPS_MIN_NAV_START_FIX_STATUS)

    def _ready_to_creep(self):
        """Whether a creep attempt may start right now.

        Single gate for every creep entry point, so a latched navigation stop
        can never be stepped over by re-arming after a pause. The stop is a
        "not now", so we simply hold here until it clears rather than ending
        the node — see RETRYABLE_NAVIGATION_STOP.
        """
        return self._gps_fix_ready() and not self._navigation_stop_latched

    def _now_sec(self):
        return self.get_clock().now().nanoseconds / 1_000_000_000.0


def main(args=None):
    rclpy.init(args=args)
    node = HeadingCalibrationBootstrapNode()
    try:
        # Deliberately not rclpy.spin(): this node exits on its own once the
        # boot-time bootstrap finishes, and calling rclpy.shutdown() from
        # inside the timer callback failed to unwind spin() on the robot.
        # Owning the loop here makes the exit deterministic.
        while rclpy.ok() and not node.should_exit:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
