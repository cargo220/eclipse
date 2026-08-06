#!/usr/bin/env python3
"""Person search-and-park node.

Nav2로 구조 대상 GPS 목적지에 도착한 뒤 /person_park/start 트리거를 받으면
카메라로 사람을 찾아 접근해서 지정 거리(park_distance_m)까지 다가가 정지한다.

gps_waypoint_commander.py --(Nav2 도착)--> person_park_node --(성공/실패)--> 원격조종 복귀
로 이어지는 자율주행 시퀀스의 마지막 단계.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection3DArray

from eclipse_pkg.person_park_logic import (
    SearchSweepTracker,
    approach_speed,
    filter_point,
    normalize_angle,
    point_in_odom,
    target_from_robot,
)


STATE_IDLE = 'IDLE'
STATE_SEARCHING = 'SEARCHING'
STATE_APPROACHING = 'APPROACHING'
STATE_ALIGNING_REAR = 'ALIGNING_REAR'
STATE_REVERSING_TO_PARK = 'REVERSING_TO_PARK'
STATE_PARKED = 'PARKED'
STATE_FAILED = 'FAILED'

SEARCH_RADIUS_M = 0.30            # m, 실차 시험 후 변경 예정
SEARCH_LINEAR_VEL = 0.09          # m/s, 원형 탐색 전진 속도
SEARCH_ANGULAR_VEL = SEARCH_LINEAR_VEL / SEARCH_RADIUS_M

PARK_DISTANCE_M = 0.30            # 사람과 로봇 후면 사이 목표 간격
CAMERA_FORWARD_OFFSET_M = 0.27    # base_link -> 전면 카메라
REAR_OVERHANG_M = 0.57            # base_link -> 후면 탑승부 끝
STAGING_DISTANCE_M = 1.50         # 후면 정렬을 시작할 사람 중심 거리
DETECTION_STALE_SEC = 0.6         # 연속 탐지로 인정할 최대 갱신 간격
APPROACH_LOST_TIMEOUT_SEC = 2.0   # 접근 중 이 시간 이상 탐지를 잃으면 재탐색
DETECTION_CONFIRM_COUNT = 4       # 이 횟수만큼 연속 탐지한 뒤 접근 시작
PERSON_FILTER_ALPHA = 0.25        # 사람 odom 위치 EMA 계수
PERSON_MAX_JUMP_M = 0.75          # 한 프레임에서 허용할 최대 위치 변화

APPROACH_ALIGN_ANGLE_RAD = 0.35   # 약 20도. 이보다 많이 틀어져 있으면 회전만 하고 전진 안 함
APPROACH_KP_ANGULAR = 1.2
APPROACH_KP_LINEAR = 0.4
APPROACH_MAX_ANGULAR = 0.5
APPROACH_MAX_LINEAR = 0.22        # 실차 시험 후 변경 예정
APPROACH_MIN_LINEAR = 0.10        # 실차 시험 후 변경 예정
REAR_ALIGN_TOLERANCE_RAD = 0.12
REAR_ALIGN_CONFIRM_COUNT = 5
PARK_TIMEOUT_SEC = 45.0

# 10 Hz: eclipse_test_controller의 0.5초 cmd_vel timeout보다 충분히 빠르다.
CONTROL_PERIOD_SEC = 0.1
PERSON_CLASS_NAME = 'person'


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def optical_to_base(x: float, y: float, z: float):
    """카메라 optical frame(X 우측, Y 하단, Z 전방) -> base_link 방향(X 전방, Y 좌측).

    yolo_3d_node.py의 _optical_to_link와 동일한 변환식(REP-103).
    """
    forward = z
    left = -x
    return forward, left


class PersonParkNode(Node):
    """Nav2 도착 후 사람을 찾아 접근/주차하는 상태머신 노드."""

    def __init__(self) -> None:
        super().__init__('person_park_node')

        self.declare_parameter('park_distance_m', PARK_DISTANCE_M)
        self.declare_parameter('search_radius_m', SEARCH_RADIUS_M)
        self.declare_parameter('search_linear_vel', SEARCH_LINEAR_VEL)
        self.declare_parameter(
            'camera_forward_offset_m', CAMERA_FORWARD_OFFSET_M
        )
        self.declare_parameter('rear_overhang_m', REAR_OVERHANG_M)
        self.declare_parameter('staging_distance_m', STAGING_DISTANCE_M)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel/person')

        self.park_distance_m = float(
            self.get_parameter('park_distance_m').value
        )
        self.search_radius_m = max(
            0.05, float(self.get_parameter('search_radius_m').value)
        )
        self.search_linear_vel = max(
            0.01, float(self.get_parameter('search_linear_vel').value)
        )
        self.search_angular_vel = self.search_linear_vel / self.search_radius_m
        self.camera_forward_offset_m = float(
            self.get_parameter('camera_forward_offset_m').value
        )
        self.rear_overhang_m = float(
            self.get_parameter('rear_overhang_m').value
        )
        self.staging_distance_m = float(
            self.get_parameter('staging_distance_m').value
        )
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)

        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(
            Bool, '/person_park/start', self._start_callback, qos_reliable
        )
        self.create_subscription(
            Detection3DArray,
            '/yolo/detections_3d',
            self._detections_callback,
            10,
        )
        self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_callback, 20
        )

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.autonomy_active_pub = self.create_publisher(
            Bool,
            '/drive/autonomy_active',
            10,
        )
        self.status_pub = self.create_publisher(
            String,
            '/person_park/status',
            10,
        )

        self.state = STATE_IDLE
        self.state_entered_time = self._now_sec()

        self.last_person_forward = None
        self.last_person_left = None
        self.last_person_time = None
        self.filtered_person_odom = None
        self.detection_confirm_count = 0

        self.robot_x = None
        self.robot_y = None
        self.robot_yaw = None
        self.search_sweep = SearchSweepTracker()
        self.rear_align_confirm_count = 0

        self.create_timer(CONTROL_PERIOD_SEC, self._control_loop)

        self.get_logger().info(
            f'person_park_node ready. park_distance={self.park_distance_m}m, '
            f'search_radius={self.search_radius_m}m'
        )

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _start_callback(self, msg: Bool) -> None:
        if not msg.data:
            return
        if self.state not in (STATE_IDLE, STATE_PARKED, STATE_FAILED):
            self.get_logger().warn(
                'person_park already running; ignoring duplicate start trigger'
            )
            return
        self._enter_state(STATE_SEARCHING)

    def _odom_callback(self, msg: Odometry) -> None:
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _detections_callback(self, msg: Detection3DArray) -> None:
        for det in msg.detections:
            class_name = det.id or ''
            if det.results:
                class_name = det.results[0].hypothesis.class_id or class_name
            if class_name.strip().lower() != PERSON_CLASS_NAME:
                continue

            forward, left = optical_to_base(
                det.bbox.center.position.x,
                det.bbox.center.position.y,
                det.bbox.center.position.z,
            )
            forward += self.camera_forward_offset_m
            if (
                self.robot_x is None
                or self.robot_y is None
                or self.robot_yaw is None
            ):
                return

            now = self._now_sec()
            detection_gap = (
                math.inf
                if self.last_person_time is None
                else now - self.last_person_time
            )
            if detection_gap > DETECTION_STALE_SEC:
                self.detection_confirm_count = 0
                self.filtered_person_odom = None

            measured_odom = point_in_odom(
                self.robot_x,
                self.robot_y,
                self.robot_yaw,
                forward,
                left,
            )
            filtered, accepted = filter_point(
                self.filtered_person_odom,
                measured_odom,
                PERSON_FILTER_ALPHA,
                PERSON_MAX_JUMP_M,
            )
            if not accepted:
                return

            self.filtered_person_odom = filtered
            self.last_person_forward = forward
            self.last_person_left = left
            self.last_person_time = now
            self.detection_confirm_count += 1
            return  # 한 명만 있다고 가정 — 첫 person 탐지만 사용

    # ------------------------------------------------------------------
    # Control loop
    # ------------------------------------------------------------------

    def _control_loop(self) -> None:
        if self.state == STATE_SEARCHING:
            self._do_searching()
        elif self.state == STATE_APPROACHING:
            self._do_approaching()
        elif self.state == STATE_ALIGNING_REAR:
            self._do_aligning_rear()
        elif self.state == STATE_REVERSING_TO_PARK:
            self._do_reversing_to_park()
        # IDLE/PARKED/FAILED: 아무 것도 안 함 (상태 진입 시 이미 정지 명령을 보냄)

        self._publish_status()

    def _do_searching(self) -> None:
        if self.robot_yaw is None:
            self._publish_twist(0.0, 0.0)
            return

        if (
            self._has_fresh_detection(DETECTION_STALE_SEC)
            and self.detection_confirm_count >= DETECTION_CONFIRM_COUNT
        ):
            self.get_logger().info('Person found. Switching to APPROACHING.')
            self._enter_state(STATE_APPROACHING)
            return

        lap_completed = self.search_sweep.update(self.robot_yaw)
        if lap_completed:
            if self.search_sweep.complete:
                self.get_logger().warn(
                    'Both 360-degree searches completed without a person.'
                )
                self._enter_state(STATE_FAILED)
                return
            self.get_logger().info(
                'First 360-degree search completed; reversing direction.'
            )

        direction = self.search_sweep.direction
        self._publish_twist(
            self.search_linear_vel,
            direction * self.search_angular_vel,
        )

    def _do_approaching(self) -> None:
        if not self._has_fresh_detection(APPROACH_LOST_TIMEOUT_SEC):
            self.get_logger().warn(
                'Lost person while approaching. Returning to search.'
            )
            self._enter_state(STATE_SEARCHING)
            return

        target = self._filtered_target_metrics()
        if target is None:
            self._publish_twist(0.0, 0.0)
            return
        forward, left, distance = target

        if distance <= self.staging_distance_m:
            self.get_logger().info(
                f'Person staging distance reached: {distance:.2f}m.'
            )
            self._enter_state(STATE_ALIGNING_REAR)
            return

        bearing = math.atan2(left, forward)
        angular = clamp(
            APPROACH_KP_ANGULAR * bearing,
            -APPROACH_MAX_ANGULAR,
            APPROACH_MAX_ANGULAR,
        )
        if abs(bearing) > APPROACH_ALIGN_ANGLE_RAD:
            linear = 0.0  # 방향부터 맞춘 뒤에 전진한다
        else:
            linear = approach_speed(
                distance - self.staging_distance_m,
                APPROACH_KP_LINEAR,
                APPROACH_MIN_LINEAR,
                APPROACH_MAX_LINEAR,
            )
        self._publish_twist(linear, angular)

    def _do_aligning_rear(self) -> None:
        heading_error = self._rear_heading_error()
        if heading_error is None:
            self._publish_twist(0.0, 0.0)
            return

        if abs(heading_error) <= REAR_ALIGN_TOLERANCE_RAD:
            self.rear_align_confirm_count += 1
            self._publish_twist(0.0, 0.0)
            if self.rear_align_confirm_count >= REAR_ALIGN_CONFIRM_COUNT:
                self._enter_state(STATE_REVERSING_TO_PARK)
            return

        self.rear_align_confirm_count = 0
        angular = clamp(
            APPROACH_KP_ANGULAR * heading_error,
            -APPROACH_MAX_ANGULAR,
            APPROACH_MAX_ANGULAR,
        )
        self._publish_twist(0.0, angular)

    def _do_reversing_to_park(self) -> None:
        if self._elapsed_in_state() > PARK_TIMEOUT_SEC:
            self.get_logger().warn('Rear parking timed out.')
            self._enter_state(STATE_FAILED)
            return

        target = self._filtered_target_metrics()
        heading_error = self._rear_heading_error()
        if target is None or heading_error is None:
            self._publish_twist(0.0, 0.0)
            return

        _, _, distance = target
        rear_gap = distance - self.rear_overhang_m
        if rear_gap <= self.park_distance_m:
            self.get_logger().info(
                f'Rear parked with person gap {max(0.0, rear_gap):.2f}m.'
            )
            self._enter_state(STATE_PARKED)
            return

        angular = clamp(
            APPROACH_KP_ANGULAR * heading_error,
            -APPROACH_MAX_ANGULAR,
            APPROACH_MAX_ANGULAR,
        )
        if abs(heading_error) > APPROACH_ALIGN_ANGLE_RAD:
            linear = 0.0
        else:
            linear = -approach_speed(
                rear_gap - self.park_distance_m,
                APPROACH_KP_LINEAR,
                APPROACH_MIN_LINEAR,
                APPROACH_MAX_LINEAR,
            )
        self._publish_twist(linear, angular)

    # ------------------------------------------------------------------
    # State transitions
    # ------------------------------------------------------------------

    def _enter_state(self, new_state: str) -> None:
        self.state = new_state
        self.state_entered_time = self._now_sec()
        self.get_logger().info(f'person_park state -> {new_state}')

        if new_state in (STATE_PARKED, STATE_FAILED):
            self._publish_twist(0.0, 0.0)
            # 성공/실패 모두 자율주행 시퀀스 종료 -> 원격조종으로 복귀.
            self._publish_autonomy_active(False)
        elif new_state == STATE_SEARCHING:
            self._publish_autonomy_active(True)
            self.last_person_forward = None
            self.last_person_left = None
            self.last_person_time = None
            self.filtered_person_odom = None
            self.detection_confirm_count = 0
            if self.robot_yaw is not None:
                self.search_sweep.reset(self.robot_yaw)
        elif new_state == STATE_ALIGNING_REAR:
            self.rear_align_confirm_count = 0

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _has_fresh_detection(self, max_age_sec: float) -> bool:
        if self.last_person_time is None:
            return False
        return (self._now_sec() - self.last_person_time) <= max_age_sec

    def _elapsed_in_state(self) -> float:
        return self._now_sec() - self.state_entered_time

    def _filtered_target_metrics(self):
        if (
            self.filtered_person_odom is None
            or self.robot_x is None
            or self.robot_y is None
            or self.robot_yaw is None
        ):
            return None
        return target_from_robot(
            self.robot_x,
            self.robot_y,
            self.robot_yaw,
            self.filtered_person_odom[0],
            self.filtered_person_odom[1],
        )

    def _rear_heading_error(self):
        if (
            self.filtered_person_odom is None
            or self.robot_x is None
            or self.robot_y is None
            or self.robot_yaw is None
        ):
            return None

        # 전방이 사람 반대쪽을 향하면 로봇 후면이 사람을 향한다.
        desired_forward_yaw = math.atan2(
            self.robot_y - self.filtered_person_odom[1],
            self.robot_x - self.filtered_person_odom[0],
        )
        return normalize_angle(desired_forward_yaw - self.robot_yaw)

    def _publish_twist(self, linear: float, angular: float) -> None:
        twist = Twist()
        # 후면 주차 상태에서만 음수 선속도를 허용한다.
        if self.state == STATE_REVERSING_TO_PARK:
            twist.linear.x = min(0.0, linear)
        else:
            twist.linear.x = max(0.0, linear)
        twist.angular.z = angular
        self.cmd_vel_pub.publish(twist)

    def _publish_autonomy_active(self, active: bool) -> None:
        msg = Bool()
        msg.data = active
        self.autonomy_active_pub.publish(msg)

    def _publish_status(self) -> None:
        msg = String()
        msg.data = self.state
        self.status_pub.publish(msg)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PersonParkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
