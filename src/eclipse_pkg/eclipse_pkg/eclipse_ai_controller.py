"""TARS 적응높이 데이터 수집 컨트롤러.

canonical EclipseTestController를 상속하여 모터안전·주행·오도메트리를 재사용하고,
무작위 높이 탐사 FSM과 AI 데이터셋 로깅을 추가한다.

FSM 상태 전이:
  IDLE → 무작위 높이 선택·이동 명령 → DATASET_MOVING
  DATASET_MOVING → 높이 도달 대기 → DATASET_MEASURING
  DATASET_MEASURING → 트랙션 샘플 수집·result 로깅 → IDLE (쿨다운 후 반복)

게이트 조건 (모두 만족해야 탐사 진행):
  - cmd_v >= HEIGHT_MIN_SPEED_FOR_PROBE
  - EKF odom 수신 완료
  - 프로브 접촉 감지 (HEIGHT_REQUIRE_PROBE_CONTACT=True일 때)
  - 쿨다운 경과
  - 수동 높이 개입 없음 (부모 height_state != MANUAL_HEIGHT)
  - 모터 안전 fault 없음

AI 데이터셋 로거는 TARS_AI_DATASET_LOG=1 환경변수 설정 시에만 활성화된다.
로깅 실패는 로봇 동작에 영향을 주지 않는다 (best-effort).
"""

import os
import random
import time

import rclpy

from eclipse_pkg.eclipse_test_controller import (
    EclipseTestController,
    HEIGHT_STATE_MANUAL,
)
from eclipse_pkg.eclipse_ai_config import (
    CONTROL_DT,
    DXL_HEIGHT_FRONT_ID,
    DXL_HEIGHT_IDS,
    DXL_HEIGHT_REAR_ID,
    HEIGHT_CONTROL_DT,
    HEIGHT_DATASET_COOLDOWN_SEC,
    HEIGHT_DATASET_MAX_MM,
    HEIGHT_DATASET_MIN_MM,
    HEIGHT_DATASET_MOVE_TIMEOUT_SEC,
    HEIGHT_DATASET_RESULT_WINDOW_SEC,
    HEIGHT_MIN_SPEED_FOR_PROBE,
    HEIGHT_POSITION_TOLERANCE_TICKS,
    HEIGHT_REQUIRE_PROBE_CONTACT,
    HEIGHT_STATE_DATASET_MEASURING,
    HEIGHT_STATE_DATASET_MOVING,
    HEIGHT_STATE_IDLE,
    HEIGHT_TRACTION_MIN_TRIM_SAMPLES,
    HEIGHT_TRACTION_TRIM_RATIO,
    MIN_CMD_VEL,
    MIN_TRACTION_WHEEL_SPEED,
    PROBE_CONTACT_ANGLE,
    PROBE_CONTACT_TOLERANCE,
)
from eclipse_pkg.ai_dataset_logger import HeightAiDatasetLogger
from eclipse_pkg.height_table import clamp_height_down_mm, height_ticks_for_down_mm
from std_msgs.msg import Float32, String


class EclipseAiController(EclipseTestController):
    """적응높이 데이터 수집 컨트롤러.

    canonical EclipseTestController를 상속하여 모터안전·주행·오도메트리를 재사용하고,
    무작위 높이 탐사 FSM과 AI 데이터셋 로깅을 추가한다.
    부모의 height_state(FIXED_45MM/MANUAL_HEIGHT)와 분리된 ai_height_state를 사용한다.
    """

    def __init__(self):
        super().__init__()

        # 셧다운 시 높이 복귀(탐사 높이→45mm) 비활성화: 부하 걸린 액추에이터의
        # 리프트가 모터 fault를 낼 수 있어 현재 높이 고정만 한다.
        self.height_return_on_shutdown = False

        # --- 적응높이 FSM 상태 (부모의 height_state와 분리) ---
        self.ai_height_state = HEIGHT_STATE_IDLE  # 현재 FSM 상태
        self.dataset_target_down_mm = None  # 현재 탐사 목표 높이
        self.dataset_move_start_time = None  # 높이 이동 시작 시각 (monotonic)
        self.dataset_measure_start_time = None  # 측정 시작 시각 (ROS clock)
        self.dataset_last_result_time = 0.0  # 마지막 결과 기록 시각 (monotonic, 쿨다운용)
        self.dataset_score_samples = []  # 측정 윈도우 트랙션 샘플
        self.dataset_ekf_samples = []  # 측정 윈도우 EKF 속도 샘플

        # --- 트랙션 샘플 버퍼 (dyxel_sync L1008-1056 이식) ---
        self.traction_sample_ready = False  # 유효한 트랙션 샘플 존재 여부
        self.traction_sample_stamp = None  # 트랙션 샘플 계산 시점 (ROS clock)
        self.traction_sample_seq = 0  # feedback_loop마다 증가하는 샘플 시퀀스
        self.traction_sample_ekf_speed = 0.0  # 샘플 시점 EKF 속도
        self.height_last_traction_sample_seq = 0  # 마지막으로 배열에 넣은 샘플 번호

        # --- 프로브 구독 (부모에 없음, dyxel_sync L323 이식) ---
        self.probe_angle = 0.0  # probe 현재 각도
        self.has_probe_angle = False  # /probe/angle 수신 여부
        self.probe_angle_subscription = self.create_subscription(
            Float32,
            "/probe/angle",
            self.probe_angle_callback,
            10,
        )

        # --- AI FSM 상태 발행 ---
        self.ai_height_state_pub = self.create_publisher(
            String,
            "/height/ai_state",
            10,
        )

        # --- AI 데이터셋 로거 (env-gated) ---
        if os.environ.get("TARS_AI_DATASET_LOG") == "1":
            self.ai_dataset_logger = HeightAiDatasetLogger()
            self.ai_dataset_logger.safe_record_episode_metadata(
                run_id=time.strftime("%Y%m%d_%H%M%S"),
                metadata={
                    "capture_mode": "random_probe",
                    "dataset_purpose": "height_policy_training",
                },
                record_type="run_metadata",
            )
            self.get_logger().info(
                "AI 데이터셋 로거 활성화: "
                f"dir={self.ai_dataset_logger.path}"
            )
        else:
            self.ai_dataset_logger = None

        # --- 4번째 타이머: 높이 제어 루프 ---
        self.height_control_timer = self.create_timer(
            HEIGHT_CONTROL_DT,
            self.height_control_loop,
        )

        self.get_logger().info(
            "eclipse-ai controller ready: "
            f"random probe range [{HEIGHT_DATASET_MIN_MM:.0f}, "
            f"{HEIGHT_DATASET_MAX_MM:.0f}] mm, "
            f"control_dt={HEIGHT_CONTROL_DT}s"
        )

    # ------------------------------------------------------------------
    # 부모 피드백 루프 확장
    # ------------------------------------------------------------------
    def feedback_loop(self):
        """부모 피드백 루프 실행 후 트랙션 샘플 시퀀스를 갱신."""
        super().feedback_loop()
        self._update_traction_feedback_sample()

    def _update_traction_feedback_sample(self):
        """feedback_loop마다 트랙션 샘플 유효성과 시퀀스를 갱신.

        dyxel_sync update_traction_feedback_sample (L1008-1021) 이식.
        부모가 이미 self.traction_efficiency를 계산하므로,
        여기서는 시퀀스·타임스탬프만 관리한다.
        """
        if (
            self.has_filtered_odom
            and self.wheel_odom_speed >= MIN_TRACTION_WHEEL_SPEED
        ):
            self.traction_sample_ready = True
            self.traction_sample_stamp = self.get_clock().now()
            self.traction_sample_ekf_speed = self.ekf_speed
            self.traction_sample_seq += 1
        else:
            self.traction_sample_ready = False
            self.traction_sample_stamp = None

    # ------------------------------------------------------------------
    # FSM 디스패치 (dyxel_sync L905-953 이식, 디스패치 수정)
    # ------------------------------------------------------------------
    def height_control_loop(self):
        """5Hz 타이머 콜백. 게이트 체크 후 FSM 상태에 따라 핸들러 호출.

        dyxel_sync와 달리 모든 상태가 올바른 핸들러로 연결된다.
        (dyxel_sync은 HOLD/RECOVERY 상태를 IDLE로 reset하는 버그가 있었음)
        """
        # 수동 높이 개입 시 AI FSM을 IDLE로 reset
        if self.height_state == HEIGHT_STATE_MANUAL:
            if self.ai_height_state != HEIGHT_STATE_IDLE:
                self.get_logger().info(
                    "AI FSM → IDLE: 수동 높이 개입 감지"
                )
                self.ai_height_state = HEIGHT_STATE_IDLE
                self.dataset_target_down_mm = None
            return

        # 게이트 체크
        if not self.height_control_allowed():
            return

        # FSM 디스패치
        if self.ai_height_state == HEIGHT_STATE_IDLE:
            self.height_start_dataset_random_probe()
        elif self.ai_height_state == HEIGHT_STATE_DATASET_MOVING:
            self.height_do_dataset_moving()
        elif self.ai_height_state == HEIGHT_STATE_DATASET_MEASURING:
            self.height_do_dataset_measuring()
        else:
            # 알 수 없는 상태 → IDLE로 복구
            self.get_logger().warn(
                f"AI FSM 알 수 없는 상태: {self.ai_height_state} → IDLE"
            )
            self.ai_height_state = HEIGHT_STATE_IDLE

    def height_control_allowed(self):
        """게이트 체크: 속도, EKF, 프로브, 쿨다운, 모터 안전.

        dyxel_sync height_control_loop 게이트 (L905-953) 이식.
        모든 조건을 만족해야 True를 반환한다.
        """
        # 모터 안전 fault → 탐사 불가
        if self.motor_safety_fault:
            return False

        # 속도 게이트: 저속/정지 시 탐사 skip
        if abs(self.cmd_v) < HEIGHT_MIN_SPEED_FOR_PROBE:
            return False

        # EKF 미수신 → 대기
        if not self.has_filtered_odom:
            return False

        # 프로브 접촉 요구
        if HEIGHT_REQUIRE_PROBE_CONTACT:
            if not self.has_probe_angle:
                return False
            if not self.is_probe_contact_detected():
                return False

        # 쿨다운 중 → 대기
        now_mono = time.monotonic()
        if now_mono - self.dataset_last_result_time < HEIGHT_DATASET_COOLDOWN_SEC:
            return False

        return True

    # ------------------------------------------------------------------
    # FSM 상태 핸들러 (dyxel_sync L1056-1206 이식)
    # ------------------------------------------------------------------
    def height_start_dataset_random_probe(self):
        """IDLE: 무작위 높이 선택 → 이동 명령 → action 로깅 → DATASET_MOVING.

        dyxel_sync height_start_dataset_random_probe (L1120-1170) 이식.
        후보 기반 선택 대신 단순 무작위 범위 선택을 사용한다.
        """
        # 최신 트랙션 샘플 확인
        if self.height_current_traction_sample() is None:
            return

        # 무작위 높이 선택
        target_down_mm = clamp_height_down_mm(
            random.uniform(HEIGHT_DATASET_MIN_MM, HEIGHT_DATASET_MAX_MM)
        )
        source_down_mm = self.fixed_height_down_mm
        delta_down_mm = target_down_mm - source_down_mm
        abs_delta_mm = abs(delta_down_mm)
        if abs_delta_mm <= 1e-9:
            direction = 0.0
        else:
            direction = 1.0 if delta_down_mm > 0.0 else -1.0

        # 상태 갱신
        self.dataset_target_down_mm = target_down_mm
        self.dataset_move_start_time = time.monotonic()
        self.dataset_measure_start_time = None
        self.dataset_score_samples = []
        self.dataset_ekf_samples = []

        # 높이 이동 명령 (non-blocking, FSM이 도달 대기)
        self.write_height_down_mm(target_down_mm)
        self.ai_height_state = HEIGHT_STATE_DATASET_MOVING

        self.get_logger().info(
            f"AI 탐사 시작: target={target_down_mm:.1f} mm "
            f"(source={source_down_mm:.1f}, delta={delta_down_mm:+.1f})"
        )

        # AI action 로깅
        self.record_height_ai_action(
            "dataset_random_probe",
            target_down_mm=target_down_mm,
            base_down_mm=source_down_mm,
            height_command_from_down_mm=source_down_mm,
            height_command_target_down_mm=target_down_mm,
            height_command_delta_down_mm=delta_down_mm,
            height_command_abs_delta_mm=abs_delta_mm,
            height_command_direction=direction,
            height_command_executed=True,
            height_command_name="dataset_random_probe",
            height_command_source="runtime_random",
        )

    def height_do_dataset_moving(self):
        """DATASET_MOVING: 높이 도달 대기 → DATASET_MEASURING.

        dyxel_sync height_do_dataset_moving (L1172-1180) 이식.
        타임아웃 초과 시 IDLE로 abort한다.
        """
        # 타임아웃 체크
        now_mono = time.monotonic()
        if self.dataset_move_start_time is not None:
            elapsed = now_mono - self.dataset_move_start_time
            if elapsed > HEIGHT_DATASET_MOVE_TIMEOUT_SEC:
                self.get_logger().warn(
                    f"AI 탐사 이동 타임아웃 ({elapsed:.1f}s): "
                    f"target={self.dataset_target_down_mm:.1f} mm → IDLE"
                )
                self.ai_height_state = HEIGHT_STATE_IDLE
                self.dataset_target_down_mm = None
                return

        # 높이 도달 체크
        if self.dataset_target_down_mm is None:
            self.ai_height_state = HEIGHT_STATE_IDLE
            return

        front_pos, rear_pos = height_ticks_for_down_mm(self.dataset_target_down_mm)
        target_positions = {
            DXL_HEIGHT_FRONT_ID: front_pos,
            DXL_HEIGHT_REAR_ID: rear_pos,
        }
        reached, _ = self.height_positions_reached(
            target_positions,
            "dataset_moving",
        )
        if not reached:
            return

        # 측정 시작
        self.dataset_score_samples = []
        self.dataset_ekf_samples = []
        self.dataset_measure_start_time = None
        self.ai_height_state = HEIGHT_STATE_DATASET_MEASURING
        self.get_logger().info(
            f"AI 탐사 높이 도달: {self.dataset_target_down_mm:.1f} mm → 측정 시작"
        )

    def height_do_dataset_measuring(self):
        """DATASET_MEASURING: 트랙션 샘플 수집 → result 로깅 → IDLE.

        dyxel_sync height_do_dataset_measuring (L1182-1206) 이식.
        RESULT_WINDOW_SEC 동안 샘플을 모은 후 trimmed-mean 트랙션을 계산하고,
        AI result를 로깅한 뒤 IDLE로 복귀한다.
        """
        current_time = self.get_clock().now()

        # 신선한 트랙션 샘플 추가 (seq 기반 중복 제거)
        self.height_append_fresh_traction_sample(
            self.dataset_score_samples,
            self.dataset_ekf_samples,
        )

        # 측정 윈도우 시작
        if self.dataset_measure_start_time is None:
            self.dataset_measure_start_time = current_time

        # 윈도우 경과 확인
        elapsed = (
            current_time - self.dataset_measure_start_time
        ).nanoseconds / 1e9
        if elapsed < HEIGHT_DATASET_RESULT_WINDOW_SEC:
            return

        # 측정 완료: trimmed-mean 트랙션 계산
        avg_score = self.height_average_traction(self.dataset_score_samples)
        avg_ekf_speed = self.height_average_traction(self.dataset_ekf_samples)
        self.get_logger().info(
            f"AI 탐사 측정 완료: target={self.dataset_target_down_mm:.1f} mm "
            f"traction={avg_score:.3f} ekf_speed={avg_ekf_speed:.3f} "
            f"samples={len(self.dataset_score_samples)}"
        )

        # AI result 로깅
        self.record_height_ai_result_if_due()

        # 상태 reset → IDLE
        self.dataset_score_samples = []
        self.dataset_ekf_samples = []
        self.dataset_measure_start_time = None
        self.dataset_last_result_time = time.monotonic()
        self.ai_height_state = HEIGHT_STATE_IDLE

    # ------------------------------------------------------------------
    # 트랙션 샘플 파이프라인 (dyxel_sync L1008-1056 이식)
    # ------------------------------------------------------------------
    def height_current_traction_sample(self):
        """현재 트랙션 샘플을 반환. 신선도 체크 포함.

        dyxel_sync height_current_traction_sample (L1023-1033) 이식.
        CONTROL_DT + HEIGHT_CONTROL_DT보다 오래된 샘플은 무효로 처리한다.
        """
        if not self.traction_sample_ready or self.traction_sample_stamp is None:
            return None

        sample_age = (
            self.get_clock().now() - self.traction_sample_stamp
        ).nanoseconds / 1e9
        if sample_age < 0.0 or sample_age > (CONTROL_DT + HEIGHT_CONTROL_DT):
            return None

        return self.traction_efficiency, self.traction_sample_ekf_speed

    def height_append_fresh_traction_sample(self, score_samples, ekf_samples):
        """seq 기반 중복 제거로 신선한 트랙션 샘플만 배열에 추가.

        dyxel_sync height_append_fresh_traction_sample (L1035-1047) 이식.
        """
        if self.traction_sample_seq == self.height_last_traction_sample_seq:
            return False

        sample = self.height_current_traction_sample()
        if sample is None:
            return False

        traction_score, ekf_speed = sample
        score_samples.append(traction_score)
        ekf_samples.append(ekf_speed)
        self.height_last_traction_sample_seq = self.traction_sample_seq
        return True

    def height_average_traction(self, values):
        """Trimmed-mean 트랙션 평균 계산.

        dyxel_sync height_average_traction (L1589-1603) 이식.
        HEIGHT_TRACTION_MIN_TRIM_SAMPLES 미만이면 단순 평균을 사용한다.
        """
        if not values:
            return 0.0

        sample_count = len(values)
        if sample_count < HEIGHT_TRACTION_MIN_TRIM_SAMPLES:
            return self.average(values)

        sorted_values = sorted(values)
        trim_count = max(
            1,
            int(round(sample_count * HEIGHT_TRACTION_TRIM_RATIO)),
        )
        if trim_count * 2 >= sample_count:
            return self.average(sorted_values)

        trimmed_values = sorted_values[trim_count:-trim_count]
        return self.average(trimmed_values)

    # ------------------------------------------------------------------
    # AI 데이터셋 통합 (dyxel_sync L832-900 이식)
    # ------------------------------------------------------------------
    def height_ai_state_snapshot(self):
        """현재 로봇 상태를 ~30필드 dict로 반환.

        dyxel_sync height_ai_state_snapshot (L832-881) 이식.
        부모 EclipseTestController의 속성 이름에 맞게 적응.
        AI 로거의 _build_outcome이 delta를 계산하는 데 필요한 키 포함:
          ekf_speed, wheel_odom_speed, traction_efficiency,
          current_std_avg, height_current_down_mm, probe_angle
        """
        current_std_avg = (self.std_l + self.std_r) / 2.0
        current_down_mm = (
            self.dataset_target_down_mm
            if self.dataset_target_down_mm is not None
            else self.fixed_height_down_mm
        )
        return {
            # 주행 명령
            "cmd_v": self.cmd_v,
            "cmd_w": self.cmd_w,
            "cmd_v_active": abs(self.cmd_v) >= MIN_CMD_VEL,
            # AI FSM 상태
            "ai_height_state": self.ai_height_state,
            "height_state": self.height_state,
            "dataset_target_down_mm": self.dataset_target_down_mm,
            "height_current_down_mm": current_down_mm,
            # 속도·트랙션
            "ekf_speed": self.ekf_speed,
            "wheel_odom_speed": self.wheel_odom_speed,
            "traction_efficiency": self.traction_efficiency,
            "has_filtered_odom": self.has_filtered_odom,
            "traction_sample_ready": self.traction_sample_ready,
            "traction_sample_seq": self.traction_sample_seq,
            "wheel_speed_ready": self.wheel_odom_speed >= MIN_TRACTION_WHEEL_SPEED,
            # 프로브
            "probe_required": HEIGHT_REQUIRE_PROBE_CONTACT,
            "has_probe_angle": self.has_probe_angle,
            "probe_angle": self.probe_angle,
            "probe_contact_detected": self.is_probe_contact_detected(),
            # 전류
            "current_std_l": self.std_l,
            "current_std_r": self.std_r,
            "current_std_avg": current_std_avg,
            "current_std_exceed_count": self.current_std_exceed_count,
            "current_rough_count": self.current_rough_count,
            "current_shock_active": self.current_shock_active,
            "current_std_baseline": self.current_std_baseline,
            "current_baseline_sample_count": self.current_baseline_sample_count,
            # 모터 안전
            "motor_safety_fault": self.motor_safety_fault,
            "motor_safety_state": self.motor_safety_state,
            "motor_safety_speed_scale": self.motor_safety_speed_scale,
            # GPS
            "gps_fix_status": self.gps_fix_status,
            "gps_velocity_speed": self.gps_velocity_speed,
        }

    def record_height_ai_action(self, action, **metadata):
        """AI action 기록. 로거 미활성 시 no-op.

        dyxel_sync record_height_ai_action (L883-888) 이식.
        """
        if self.ai_dataset_logger is None:
            return
        self.ai_dataset_logger.safe_record_action(
            action,
            self.height_ai_state_snapshot(),
            metadata,
        )

    def record_height_ai_result_if_due(self):
        """지연 시간이 경과한 pending action의 result를 기록.

        dyxel_sync record_height_ai_result_if_due (L890-893) 이식.
        """
        if self.ai_dataset_logger is None:
            return
        self.ai_dataset_logger.safe_record_result_if_due(
            self.height_ai_state_snapshot(),
        )

    def flush_height_ai_dataset_logger(self, reason):
        """모든 pending result를 즉시 flush하고 로거를 닫음.

        dyxel_sync flush_height_ai_dataset_logger (L895-900) 이식.
        shutdown 시에만 호출한다.
        """
        if self.ai_dataset_logger is None:
            return
        self.ai_dataset_logger.safe_flush_pending_results(
            self.height_ai_state_snapshot(),
            reason,
        )
        self.ai_dataset_logger.close()

    # ------------------------------------------------------------------
    # 프로브 (dyxel_sync L427-430, L998-999 이식)
    # ------------------------------------------------------------------
    def probe_angle_callback(self, msg):
        """프로브 각도 수신 콜백."""
        self.probe_angle = float(msg.data)
        self.has_probe_angle = True

    def is_probe_contact_detected(self):
        """프로브 바닥 접촉 판정.

        dyxel_sync is_probe_contact_detected (L998-999) 이식.
        """
        if not self.has_probe_angle:
            return False
        diff = abs(self.probe_angle - PROBE_CONTACT_ANGLE)
        diff = min(diff, 360.0 - diff)
        return diff <= PROBE_CONTACT_TOLERANCE

    # ------------------------------------------------------------------
    # 오버라이드
    # ------------------------------------------------------------------
    def publish_height_status(self):
        """부모의 높이 상태 발행 + AI FSM 상태를 /height/ai_state에 추가 발행."""
        super().publish_height_status()
        if hasattr(self, "ai_height_state_pub"):
            msg = String()
            msg.data = self.ai_height_state
            self.ai_height_state_pub.publish(msg)

    def shutdown_robot(self):
        """AI 로거 flush 후 부모 shutdown 실행."""
        self.flush_height_ai_dataset_logger("shutdown")
        super().shutdown_robot()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = EclipseAiController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None and rclpy.ok():
            node.get_logger().info("shutdown requested; stopping robot")
    except RuntimeError as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(exc)
    finally:
        if node is not None:
            node.shutdown_robot()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
