"""ROS2 gamepad teleoperation node for TARS manual driving."""

import json
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float32, Int32, String

from eclipse_pkg.drive_control import (
    DriveControlConfig,
    DriveController,
    DriveInput,
    axis_value,
    button_pressed,
    clamp,
    normalize_trigger,
)


def bool_param(node: Node, name: str, default: bool) -> bool:
    node.declare_parameter(name, default)
    return bool(node.get_parameter(name).value)


def int_param(node: Node, name: str, default: int) -> int:
    node.declare_parameter(name, default)
    return int(node.get_parameter(name).value)


def float_param(node: Node, name: str, default: float) -> float:
    node.declare_parameter(name, default)
    return float(node.get_parameter(name).value)


def str_param(node: Node, name: str, default: str) -> str:
    node.declare_parameter(name, default)
    return str(node.get_parameter(name).value)


def build_reference_marker_payload(position_m: float, sequence: int, button: int) -> dict:
    return {
        "event": "line_cross",
        "key": f"button_{button}",
        "label": f"{position_m:.1f}m",
        "position_m": float(position_m),
        "sequence": int(sequence),
        "source": "gamepad",
    }


class GamepadDriveNode(Node):
    """Convert a ROS Joy message into a safety-gated Twist command."""

    def __init__(self):
        super().__init__('gamepad_drive')

        self.joy_topic = str_param(self, 'joy_topic', '/joy')  # 게임패드 입력 topic
        self.cmd_vel_topic = str_param(self, 'cmd_vel_topic', '/cmd_vel')  # 속도 명령 출력 topic
        self.drive_state_topic = str_param(
            self,
            'drive_state_topic',
            '/drive/state',
        )  # 운전 상태 출력 topic
        self.height_allowed_topic = str_param(
            self,
            'height_allowed_topic',
            '/drive/height_allowed',
        )  # 높낮이 판단 허용 출력 topic
        self.height_step_topic = str_param(
            self,
            'height_step_topic',
            '/drive/height_step_mm',
        )  # 수동 높낮이 step 출력 topic
        self.reference_marker_topic = str_param(
            self,
            'reference_marker_topic',
            '/reference/marker',
        )  # 기준선 marker 출력 topic
        self.reference_marker_position_topic = str_param(
            self,
            'reference_marker_position_topic',
            '/reference/marker_position_m',
        )  # PlotJuggler용 기준선 위치 숫자 topic
        self.reference_marker_sequence_topic = str_param(
            self,
            'reference_marker_sequence_topic',
            '/reference/marker_sequence',
        )  # PlotJuggler용 기준선 sequence 숫자 topic
        self.reference_marker_event_code_topic = str_param(
            self,
            'reference_marker_event_code_topic',
            '/reference/marker_event_code',
        )  # PlotJuggler용 기준선 event 숫자 topic
        self.reference_segment_distance_topic = str_param(
            self,
            'reference_segment_distance_topic',
            '/reference/segment_distance_m',
        )  # PlotJuggler용 마지막 기준선 구간 거리 topic
        self.reference_segment_elapsed_topic = str_param(
            self,
            'reference_segment_elapsed_topic',
            '/reference/segment_elapsed_sec',
        )  # PlotJuggler용 마지막 기준선 구간 시간 topic
        self.reference_segment_speed_topic = str_param(
            self,
            'reference_segment_speed_topic',
            '/reference/segment_speed_mps',
        )  # PlotJuggler용 마지막 기준선 구간 속도 topic
        self.reference_segment_speed_valid_topic = str_param(
            self,
            'reference_segment_speed_valid_topic',
            '/reference/segment_speed_valid',
        )  # PlotJuggler용 기준선 속도 유효 여부 topic

        max_linear_speeds = self._float_list_param(
            'max_linear_speeds',
            [0.2245],
        )  # 단일 최대 선속도 목록
        config = DriveControlConfig(
            max_linear_speeds=tuple(max_linear_speeds),  # 속도 모드별 최대 선속도
            max_angular_speed=float_param(self, 'max_angular_speed', 0.6),  # 최대 각속도
            max_linear_accel=float_param(self, 'max_linear_accel', 0.10),  # 선속도 증가 제한
            max_linear_decel=float_param(self, 'max_linear_decel', 0.25),  # 선속도 감소 제한
            max_angular_accel=float_param(self, 'max_angular_accel', 1.0),  # 각속도 변화 제한
            accel_deadband=float_param(self, 'accel_deadband', 0.05),  # 액셀 무시 구간
            brake_deadband=float_param(self, 'brake_deadband', 0.05),  # 브레이크 무시 구간
            steer_deadband=float_param(self, 'steer_deadband', 0.08),  # 조향 무시 구간
            cruise_linear_tolerance=float_param(
                self,
                'cruise_linear_tolerance',
                0.01,
            ),  # 정속 판단용 선속도 변화 허용값
            cruise_angular_limit=float_param(self, 'cruise_angular_limit', 0.03),  # 직진 판단 각속도 상한
            cruise_min_duration=float_param(self, 'cruise_min_duration', 1.0),  # 정속 지속 시간
            min_height_speed=float_param(self, 'min_height_speed', 0.05),  # 높이 판단 최소 속도
            input_timeout_sec=float_param(self, 'input_timeout_sec', 0.3),  # 입력 timeout 기준
        )
        self.controller = DriveController(config)  # 수동운전 명령 필터

        # Defaults match the Xbox 360 receiver as published by game_controller_node.
        self.axis_steer = int_param(self, 'axis_steer', 3)  # 조향 스틱 축 번호
        self.axis_brake = int_param(self, 'axis_brake', 4)  # 브레이크 트리거 축 번호
        self.axis_accel = int_param(self, 'axis_accel', 5)  # 액셀 트리거 축 번호
        self.button_stop = int_param(self, 'button_stop', 0)  # 정지 버튼 번호
        self.button_enable = int_param(self, 'button_enable', 6)  # 수동운전 enable 버튼 번호
        self.button_disable = int_param(self, 'button_disable', 4)  # 수동운전 disable 버튼 번호
        self.button_deadman = int_param(self, 'button_deadman', 9)  # deadman 버튼 번호
        self.button_speed_mode = int_param(self, 'button_speed_mode', 7)  # 속도 모드 변경 버튼 번호
        self.button_speed_down = int_param(self, 'button_speed_down', 2)  # 버튼식 목표 속도 감소 버튼
        self.button_speed_up = int_param(self, 'button_speed_up', 1)  # 버튼식 목표 속도 증가 버튼
        self.button_speed_reset = int_param(self, 'button_speed_reset', 3)  # 버튼식 목표 속도 0 리셋 버튼
        self.button_linear_step = float_param(self, 'button_linear_step', 0.02)  # 버튼 1회당 선속도 변화량
        self.axis_height_step = int_param(self, 'axis_height_step', 7)  # D-pad 상하 높낮이 축 번호
        self.height_axis_deadband = float_param(self, 'height_axis_deadband', 0.5)  # D-pad 축 입력 판정 기준
        self.height_axis_up_value = float_param(self, 'height_axis_up_value', 1.0)  # D-pad 위쪽 입력 부호
        self.height_step_mm = float_param(self, 'height_step_mm', 5.0)  # 높낮이 버튼 1회당 down 거리 변화량
        self.button_reference_marker = int_param(self, 'button_reference_marker', 5)  # 다음 기준선 marker 버튼
        self.reference_marker_start_m = float_param(self, 'reference_marker_start_m', 0.5)  # 첫 기준선 위치
        self.reference_marker_step_m = float_param(self, 'reference_marker_step_m', 0.5)  # 기준선 간격
        self.reference_marker_count = int_param(self, 'reference_marker_count', 8)  # 기준선 개수

        self.steer_sign = float_param(self, 'steer_sign', 1.0)  # 조향 방향 반전 계수
        self.trigger_idle_value = float_param(self, 'trigger_idle_value', 0.0)  # 트리거 미입력 축 값
        self.trigger_pressed_value = float_param(
            self,
            'trigger_pressed_value',
            -1.0,
        )  # 트리거 완전 입력 축 값
        self.require_enable_button = bool_param(
            self,
            'require_enable_button',
            False,
        )  # enable 버튼을 별도로 요구할지 여부
        self.manual_enabled = not self.require_enable_button  # 현재 수동운전 enable 상태

        self.last_input = DriveInput(enabled=False)  # 마지막으로 해석된 게임패드 입력
        self.button_linear_target = 0.0  # 버튼식 속도 스텝이 유지하는 목표 선속도
        self.last_joy_time: float | None = None  # 마지막 Joy 메시지 수신 시간
        self.previous_buttons: list[int] = []  # rising edge 검출용 직전 버튼 배열
        self.previous_height_axis_direction = 0  # D-pad 높낮이 rising edge 검출 상태
        self.reference_marker_sequence = 0  # `/reference/marker` sequence 번호
        self.reference_marker_index = 0  # 다음에 찍을 기준선 index
        self.marker_state_position_m = 0.0  # PlotJuggler에 유지할 마지막 기준선 위치
        self.marker_state_sequence = 0  # PlotJuggler에 유지할 마지막 기준선 sequence
        self.marker_state_event_code = 0  # PlotJuggler에 유지할 마지막 기준선 event code
        self.segment_state_distance_m = 0.0  # 마지막 기준선 구간 거리
        self.segment_state_elapsed_sec = 0.0  # 마지막 기준선 구간 시간
        self.segment_state_speed_mps = 0.0  # 마지막 기준선 구간 속도
        self.segment_state_speed_valid = False  # 두 marker 이상 찍힌 뒤 true
        self.last_marker_position_m: float | None = None  # 직전 기준선 위치
        self.last_marker_time_sec: float | None = None  # 직전 기준선 ROS 시간

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.drive_state_pub = self.create_publisher(String, self.drive_state_topic, 10)
        self.height_allowed_pub = self.create_publisher(
            Bool,
            self.height_allowed_topic,
            10,
        )
        self.height_step_pub = self.create_publisher(
            Float32,
            self.height_step_topic,
            10,
        )
        self.reference_marker_pub = self.create_publisher(
            String,
            self.reference_marker_topic,
            10,
        )
        self.reference_marker_position_pub = self.create_publisher(
            Float32,
            self.reference_marker_position_topic,
            10,
        )
        self.reference_marker_sequence_pub = self.create_publisher(
            Int32,
            self.reference_marker_sequence_topic,
            10,
        )
        self.reference_marker_event_code_pub = self.create_publisher(
            Int32,
            self.reference_marker_event_code_topic,
            10,
        )
        self.reference_segment_distance_pub = self.create_publisher(
            Float32,
            self.reference_segment_distance_topic,
            10,
        )
        self.reference_segment_elapsed_pub = self.create_publisher(
            Float32,
            self.reference_segment_elapsed_topic,
            10,
        )
        self.reference_segment_speed_pub = self.create_publisher(
            Float32,
            self.reference_segment_speed_topic,
            10,
        )
        self.reference_segment_speed_valid_pub = self.create_publisher(
            Bool,
            self.reference_segment_speed_valid_topic,
            10,
        )
        self.create_subscription(Joy, self.joy_topic, self.joy_callback, 10)

        publish_rate_hz = float_param(self, 'publish_rate_hz', 20.0)
        timer_period = 1.0 / max(1.0, publish_rate_hz)
        self.create_timer(timer_period, self.publish_drive_command)

        self.get_logger().info(
            f'gamepad_drive ready: /joy -> {self.cmd_vel_topic}, '
            f'deadman button={self.button_deadman}, '
            f'reference marker button={self.button_reference_marker}'
        )

    def _float_list_param(self, name: str, default: list[float]) -> list[float]:
        self.declare_parameter(name, default)
        values = self.get_parameter(name).value
        parsed = [float(value) for value in values]
        if not parsed:
            raise ValueError(f'{name} must contain at least one speed value')
        return parsed

    def joy_callback(self, msg: Joy) -> None:
        now_sec = self._now_sec()  # 현재 ROS 시간
        self.last_joy_time = now_sec

        if self._rising_edge(msg.buttons, self.button_reference_marker):
            self._publish_next_reference_marker()

        if (
            len(self.controller.config.max_linear_speeds) > 1
            and self._rising_edge(msg.buttons, self.button_speed_mode)
        ):
            mode = self.controller.next_speed_mode()  # 변경된 속도 모드 번호
            self.button_linear_target = clamp(
                self.button_linear_target,
                -self._current_speed_limit(),
                self._current_speed_limit(),
            )  # 속도 모드 상한이 낮아지면 버튼 목표 속도도 함께 제한
            self.get_logger().info(f'manual speed mode changed: {mode}')

        if self._rising_edge(msg.buttons, self.button_enable):
            self.manual_enabled = True
            self.get_logger().info('manual drive enabled')

        if self._rising_edge(msg.buttons, self.button_disable):
            self.manual_enabled = False
            self.get_logger().info('manual drive disabled')

        deadman_pressed = button_pressed(msg.buttons, self.button_deadman)  # deadman 버튼 입력 여부
        stop_pressed = button_pressed(msg.buttons, self.button_stop)  # 정지 버튼 입력 여부
        if stop_pressed and self.require_enable_button:
            self.manual_enabled = False

        accel = normalize_trigger(
            axis_value(msg.axes, self.axis_accel),
            idle_value=self.trigger_idle_value,
            pressed_value=self.trigger_pressed_value,
            deadband=self.controller.config.accel_deadband,
        )  # 0에서 1 사이로 정규화한 액셀 입력
        brake = normalize_trigger(
            axis_value(msg.axes, self.axis_brake),
            idle_value=self.trigger_idle_value,
            pressed_value=self.trigger_pressed_value,
            deadband=self.controller.config.brake_deadband,
        )  # 0에서 1 사이로 정규화한 브레이크 입력
        steer = self.steer_sign * axis_value(msg.axes, self.axis_steer)  # 방향 보정된 조향 입력
        height_axis_direction = self._height_axis_direction(msg.axes)
        if stop_pressed or brake > 0.0 or not deadman_pressed or not self.manual_enabled:
            self.button_linear_target = 0.0  # 안전 조건이 깨지면 버튼식 목표 속도를 남기지 않는다.
        else:
            self._update_button_linear_target(msg.buttons)
            self._publish_height_step_on_edge(height_axis_direction)
        self.previous_height_axis_direction = height_axis_direction

        target_linear = None
        if abs(self.button_linear_target) > 0.0:
            target_linear = self.button_linear_target

        self.last_input = DriveInput(
            accel=accel,
            brake=brake,
            steer=steer,
            target_linear=target_linear,
            deadman=deadman_pressed,
            stop=stop_pressed,
            enabled=self.manual_enabled,
        )
        self.previous_buttons = list(msg.buttons)

    def _publish_next_reference_marker(self) -> None:
        if self.reference_marker_index >= self.reference_marker_count:
            self.get_logger().warn("No remaining gamepad reference marker.")
            return

        position_m = (
            self.reference_marker_start_m
            + self.reference_marker_index * self.reference_marker_step_m
        )
        self.reference_marker_sequence += 1
        payload = build_reference_marker_payload(
            position_m,
            self.reference_marker_sequence,
            self.button_reference_marker,
        )
        stamp = self.get_clock().now().to_msg()
        payload["stamp_sec"] = int(stamp.sec)
        payload["stamp_nanosec"] = int(stamp.nanosec)
        event_time_sec = float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0
        self._update_reference_segment_state(
            position_m,
            self.reference_marker_sequence,
            1,
            event_time_sec,
        )

        msg = String()
        msg.data = json.dumps(payload, sort_keys=True)
        self.reference_marker_pub.publish(msg)
        self._publish_reference_marker_state()
        self.reference_marker_index += 1
        self.get_logger().info(msg.data)

    def _update_reference_segment_state(
        self,
        position_m: float,
        sequence: int,
        event_code: int,
        event_time_sec: float,
    ) -> None:
        if self.last_marker_position_m is None or self.last_marker_time_sec is None:
            self.segment_state_distance_m = 0.0
            self.segment_state_elapsed_sec = 0.0
            self.segment_state_speed_mps = 0.0
            self.segment_state_speed_valid = False
        else:
            elapsed_sec = event_time_sec - self.last_marker_time_sec
            distance_m = position_m - self.last_marker_position_m
            self.segment_state_distance_m = float(distance_m)
            self.segment_state_elapsed_sec = max(0.0, float(elapsed_sec))
            self.segment_state_speed_valid = self.segment_state_elapsed_sec > 0.0
            if self.segment_state_speed_valid:
                self.segment_state_speed_mps = (
                    self.segment_state_distance_m / self.segment_state_elapsed_sec
                )
            else:
                self.segment_state_speed_mps = 0.0

        self.marker_state_position_m = float(position_m)
        self.marker_state_sequence = int(sequence)
        self.marker_state_event_code = int(event_code)
        self.last_marker_position_m = float(position_m)
        self.last_marker_time_sec = float(event_time_sec)

    def _publish_reference_marker_state(self) -> None:
        position_msg = Float32()
        position_msg.data = float(self.marker_state_position_m)
        self.reference_marker_position_pub.publish(position_msg)

        sequence_msg = Int32()
        sequence_msg.data = int(self.marker_state_sequence)
        self.reference_marker_sequence_pub.publish(sequence_msg)

        event_msg = Int32()
        event_msg.data = int(self.marker_state_event_code)
        self.reference_marker_event_code_pub.publish(event_msg)

        distance_msg = Float32()
        distance_msg.data = float(self.segment_state_distance_m)
        self.reference_segment_distance_pub.publish(distance_msg)

        elapsed_msg = Float32()
        elapsed_msg.data = float(self.segment_state_elapsed_sec)
        self.reference_segment_elapsed_pub.publish(elapsed_msg)

        speed_msg = Float32()
        speed_msg.data = float(self.segment_state_speed_mps)
        self.reference_segment_speed_pub.publish(speed_msg)

        valid_msg = Bool()
        valid_msg.data = bool(self.segment_state_speed_valid)
        self.reference_segment_speed_valid_pub.publish(valid_msg)

    def _update_button_linear_target(self, buttons: list[int]) -> None:
        speed_limit = self._current_speed_limit()
        if self._rising_edge(buttons, self.button_speed_reset):
            self.button_linear_target = 0.0
        if self._rising_edge(buttons, self.button_speed_down):
            self.button_linear_target = max(
                -speed_limit,
                self.button_linear_target - self.button_linear_step,
            )
        if self._rising_edge(buttons, self.button_speed_up):
            self.button_linear_target = min(
                speed_limit,
                self.button_linear_target + self.button_linear_step,
            )

    def _height_axis_direction(self, axes: list[float]) -> int:
        value = axis_value(axes, self.axis_height_step)
        if abs(value) < self.height_axis_deadband:
            return 0
        if value * self.height_axis_up_value > 0:
            return -1  # D-pad 위쪽은 바퀴축을 올리므로 down_mm를 줄인다.
        return 1  # D-pad 아래쪽은 바퀴축을 내리므로 down_mm를 늘린다.

    def _publish_height_step_on_edge(self, direction: int) -> None:
        if direction == 0 or self.previous_height_axis_direction != 0:
            return

        msg = Float32()
        msg.data = float(direction) * self.height_step_mm
        self.height_step_pub.publish(msg)

    def _current_speed_limit(self) -> float:
        return self.controller.config.max_linear_speeds[
            self.controller.speed_mode_index
        ]

    def publish_drive_command(self) -> None:
        now_sec = self._now_sec()  # 현재 ROS 시간
        if self.last_joy_time is None:
            input_age_sec = math.inf  # 아직 입력이 없으면 timeout 상태로 취급
        else:
            input_age_sec = now_sec - self.last_joy_time  # 마지막 입력 이후 지난 시간

        output = self.controller.step(
            self.last_input,
            now_sec=now_sec,
            input_age_sec=input_age_sec,
        )  # 안전 게이트와 rate limit을 통과한 운전 출력

        twist = Twist()
        twist.linear.x = output.linear
        twist.angular.z = output.angular
        self.cmd_vel_pub.publish(twist)

        state_msg = String()
        state_msg.data = output.state
        self.drive_state_pub.publish(state_msg)

        allowed_msg = Bool()
        allowed_msg.data = output.height_allowed
        self.height_allowed_pub.publish(allowed_msg)

        self._publish_reference_marker_state()

    def _rising_edge(self, buttons: list[int], index: int) -> bool:
        if index < 0 or index >= len(buttons):
            return False
        was_pressed = button_pressed(self.previous_buttons, index)
        return bool(buttons[index]) and not was_pressed

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0


def main(args=None):
    rclpy.init(args=args)
    node = GamepadDriveNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
