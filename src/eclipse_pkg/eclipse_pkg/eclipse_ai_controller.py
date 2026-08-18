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
    AI_BASELINE_READ_WARN_INTERVAL_SEC,
    CONTROL_DT,
    DXL_HEIGHT_FRONT_ID,
    DXL_HEIGHT_IDS,
    DXL_HEIGHT_REAR_ID,
    HEIGHT_BUS_OFFLINE_WARN_INTERVAL_SEC,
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
    PROBE_ANGLE_STALE_SEC,
    PROBE_CONTACT_ANGLE,
    PROBE_CONTACT_TOLERANCE,
)
from eclipse_pkg.ai_dataset_logger import HeightAiDatasetLogger
from eclipse_pkg.height_table import (
    clamp_height_down_mm,
    height_down_mm_for_ticks,
    height_ticks_for_down_mm,
)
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
        self.dataset_base_down_mm = None  # 마지막으로 실측한 현재 높이 기준선 (ora-3 P0-3)
        self.dataset_move_start_time = None  # 높이 이동 시작 시각 (monotonic)
        self.dataset_measure_start_time = None  # 측정 시작 시각 (ROS clock)
        self.dataset_last_result_time = 0.0  # 마지막 결과 기록 시각 (monotonic, 쿨다운용)
        self.dataset_score_samples = []  # 측정 윈도우 트랙션 샘플
        self.dataset_ekf_samples = []  # 측정 윈도우 EKF 속도 샘플

        # --- 게이트 차단 로그 스로틀 (monotonic) ---
        self.height_bus_offline_last_warn_time = 0.0
        self.baseline_read_last_warn_time = 0.0

        # --- 트랙션 샘플 버퍼 (dyxel_sync L1008-1056 이식) ---
        self.traction_sample_ready = False  # 유효한 트랙션 샘플 존재 여부
        self.traction_sample_stamp = None  # 트랙션 샘플 계산 시점 (ROS clock)
        self.traction_sample_seq = 0  # feedback_loop마다 증가하는 샘플 시퀀스
        self.traction_sample_ekf_speed = 0.0  # 샘플 시점 EKF 속도
        self.height_last_traction_sample_seq = 0  # 마지막으로 배열에 넣은 샘플 번호

        # --- 프로브 구독 (부모에 없음, dyxel_sync L323 이식) ---
        self.probe_angle = 0.0  # probe 현재 각도
        self.has_probe_angle = False  # /probe/angle 수신 여부
        # 마지막 /probe/angle 수신 시각 (monotonic). 스테일 판정으로 죽은 센서가
        # 게이트를 영원히 여는 fail-open을 차단한다 (ora-3 P0-5).
        self.probe_angle_recv_time = None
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
        """게이트 체크: 버스, 속도, EKF, 프로브, 쿨다운, 모터 안전.

        dyxel_sync height_control_loop 게이트 (L905-953) 이식.
        모든 조건을 만족해야 True를 반환한다.
        """
        # 모터 안전 fault → 탐사 불가
        if self.motor_safety_fault:
            return False

        # 높이 버스 offline → 탐사 차단 (ora-3 P1-4).
        # 부모가 버스를 offline 래치하면 FSM이 쓰기→타임아웃→재시도를 무한 반복하며
        # 죽은 버스에 5초 주기 명령을 보내게 된다. 여기서 막아야 fail-closed.
        # 부모의 주기 프로브가 버스를 되살리면(_height_bus_note_success) 자동으로 풀린다.
        if self.height_bus_offline:
            now = time.monotonic()
            since_warn = now - self.height_bus_offline_last_warn_time
            if since_warn >= HEIGHT_BUS_OFFLINE_WARN_INTERVAL_SEC:
                self.height_bus_offline_last_warn_time = now
                self.get_logger().warn(
                    "AI 탐사 게이트 차단: 높이 버스 offline "
                    "(부모 프로브가 버스를 되살릴 때까지 탐사 중단)"
                )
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
            # 스테일 데이터는 미수신과 동일 취급 (ora-3 P0-5, fail-closed)
            if not self.probe_angle_is_fresh():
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
        """IDLE에서 실측 기준선 갱신 후 무작위 탐사 사이클을 시작한다.

        dyxel_sync height_start_dataset_random_probe (L1120-1170) 이식.
        후보 기반 선택 대신 단순 무작위 범위 선택을 사용한다.

        계약 포인트 (ora-3 리뷰 P0-3/P0-4 수리):
        - 기준선은 fixed_height_down_mm(상시 45mm 고정값)이 아니라 에피소드 시작
          시점에 서보에서 실측한 현재 높이로 갱신한다. 실측 불가 시 거짓 기준선을
          남기지 않고 탐사를 포기한다 (fail-closed).
        - action 로깅은 dataset_target_down_mm 상태 갱신 "이전"에 한다. 그래야
          action 스냅샷이 이동 전 상태를 담고, result 시점 스냅샷과의 높이 delta가
          진실이 된다 (이전 순서로는 delta가 항등 0으로 퇴화).
        """
        # 최신 트랙션 샘플 확인
        if self.height_current_traction_sample() is None:
            return

        # P0-3: 실제 현 높이 실측 → 기준선 갱신
        actual_down_mm = self.measure_actual_down_mm()
        if actual_down_mm is None:
            now = time.monotonic()
            if now - self.baseline_read_last_warn_time >= AI_BASELINE_READ_WARN_INTERVAL_SEC:
                self.baseline_read_last_warn_time = now
                self.get_logger().warn(
                    "AI 탐사 포기: 현재 높이 실측 실패 "
                    "(높이 서보 읽기 불가 — 거짓 기준선 로깅 방지)"
                )
            return
        self.dataset_base_down_mm = actual_down_mm

        # 무작위 높이 선택
        target_down_mm = clamp_height_down_mm(
            random.uniform(HEIGHT_DATASET_MIN_MM, HEIGHT_DATASET_MAX_MM)
        )
        source_down_mm = actual_down_mm
        delta_down_mm = target_down_mm - source_down_mm
        abs_delta_mm = abs(delta_down_mm)
        if abs_delta_mm <= 1e-9:
            direction = 0.0
        else:
            direction = 1.0 if delta_down_mm > 0.0 else -1.0

        # 높이 이동 명령 (non-blocking, FSM이 도달 대기).
        # 서보 목표만 쓰고 스냅샷 필드는 바꾸지 않으므로 로깅 순서와 무관하다.
        self.write_height_down_mm(target_down_mm)

        # AI action 로깅 — P0-4: 상태 갱신 전에 기록해 delta 진실 보장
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

        # 상태 갱신 (로깅 이후)
        self.dataset_target_down_mm = target_down_mm
        self.dataset_move_start_time = time.monotonic()
        self.dataset_measure_start_time = None
        self.dataset_score_samples = []
        self.dataset_ekf_samples = []
        self.ai_height_state = HEIGHT_STATE_DATASET_MOVING

        self.get_logger().info(
            f"AI 탐사 시작: target={target_down_mm:.1f} mm "
            f"(source={source_down_mm:.1f}, delta={delta_down_mm:+.1f})"
        )

    def measure_actual_down_mm(self):
        """높이 서보 실측 위치를 읽어 down 거리(mm)로 역변환한다.

        ora-3 P0-3 수리의 기준선 소스: 고정값이 아닌 실제 위치를 쓴다.
        읽기 실패(버스 offline 래치 포함) 시 None을 반환하며, 호출 측은
        거짓 기준선을 피하기 위해 탐사를 포기해야 한다 (fail-closed).
        """
        positions = {}
        for dxl_id in (DXL_HEIGHT_FRONT_ID, DXL_HEIGHT_REAR_ID):
            pos = self.read_height_position_strict(dxl_id, "AI 탐사 기준선 실측")
            if pos is None:
                return None
            positions[dxl_id] = pos
        down_mm = height_down_mm_for_ticks(
            positions[DXL_HEIGHT_FRONT_ID],
            positions[DXL_HEIGHT_REAR_ID],
        )
        return clamp_height_down_mm(down_mm)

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
        그 평균을 result_state.window_avg_* 에 실어 AI result를 로깅한 뒤
        IDLE로 복귀한다.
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
        sample_count = len(self.dataset_score_samples)
        self.get_logger().info(
            f"AI 탐사 측정 완료: target={self.dataset_target_down_mm:.1f} mm "
            f"traction={avg_score:.3f} ekf_speed={avg_ekf_speed:.3f} "
            f"samples={sample_count}"
        )

        # 윈도우 평균을 result_state 에 실어 outcome delta 가 순시값이 아니라
        # 측정 구간 평균을 쓰게 한다. 샘플 0이면 키를 안 넣어 순시 폴백.
        result_state = self.height_ai_state_snapshot()
        if sample_count > 0:
            result_state["window_avg_traction_efficiency"] = avg_score
            result_state["window_avg_ekf_speed"] = avg_ekf_speed
            result_state["window_sample_count"] = sample_count
        self.record_height_ai_result_if_due(result_state)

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
          current_std_avg, height_current_down_mm, probe_angle.
        측정 종료 시 record_height_ai_result_if_due가 window_avg_* 를
        이 스냅샷 위에 덮어 outcome after 값으로 쓴다.
        """
        current_std_avg = (self.std_l + self.std_r) / 2.0
        # height_current_down_mm 우선순위: 진행 중 목표 → 마지막 실측 기준선 → 초기 고정값.
        # ora-3 P0-3: 실측 기준선이 있으면 고정값(45mm)을 현재 높이로 속이지 않는다.
        # (기록 경로에서 dataset_base_down_mm은 action 로깅 직전에 항상 갱신되므로
        # 학습 데이터에 남는 값은 실측 우선순위로 결정된다.)
        if self.dataset_target_down_mm is not None:
            current_down_mm = self.dataset_target_down_mm
        elif self.dataset_base_down_mm is not None:
            current_down_mm = self.dataset_base_down_mm
        else:
            current_down_mm = self.fixed_height_down_mm
        probe_age_sec = (
            time.monotonic() - self.probe_angle_recv_time
            if self.probe_angle_recv_time is not None
            else None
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
            "probe_angle_age_sec": probe_age_sec,
            "probe_angle_fresh": self.probe_angle_is_fresh(),
            "probe_angle_stale_sec": PROBE_ANGLE_STALE_SEC,
            "probe_contact_detected": self.is_probe_contact_detected(),
            # 높이 버스/기준선 관측성 (ora-3 P0-3/P1-4)
            "height_bus_offline": self.height_bus_offline,
            "dataset_base_down_mm": self.dataset_base_down_mm,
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

    def record_height_ai_result_if_due(self, state=None):
        """지연 시간이 경과한 pending action의 result를 기록.

        dyxel_sync record_height_ai_result_if_due (L890-893) 이식.
        state를 넘기면 그 dict를 result_state로 쓴다. 측정 핸들러가
        윈도우 평균을 실어 넘길 때 사용한다. 없으면 순시 스냅샷.
        """
        if self.ai_dataset_logger is None:
            return
        if state is None:
            state = self.height_ai_state_snapshot()
        self.ai_dataset_logger.safe_record_result_if_due(state)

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
        """프로브 각도 수신 콜백. 수신 시각을 기록해 스테일 판정의 근거로 쓴다."""
        self.probe_angle = float(msg.data)
        self.has_probe_angle = True
        self.probe_angle_recv_time = time.monotonic()

    def probe_angle_is_fresh(self):
        """마지막 /probe/angle 수신이 PROBE_ANGLE_STALE_SEC 이내인지 판정.

        ora-3 P0-5: Float32에는 헤더 스탬프가 없어 수신 측에서 수신 시각을
        기록해야만 staleness 검사가 가능하다. 시리얼이 죽으면 마지막 각도가
        동결되고, 접촉 판정권이면 게이트가 영원히 통과하던 fail-open을 차단한다.
        """
        if self.probe_angle_recv_time is None:
            return False
        return (time.monotonic() - self.probe_angle_recv_time) <= PROBE_ANGLE_STALE_SEC

    def is_probe_contact_detected(self):
        """프로브 바닥 접촉 판정.

        dyxel_sync is_probe_contact_detected (L998-999) 이식.
        스테일 데이터는 접촉 무효 — 죽은 센서 값으로 "접촉 검증됨" 라벨이
        데이터셋에 남는 것을 막는다 (ora-3 P0-5, fail-closed).
        """
        if not self.has_probe_angle:
            return False
        if not self.probe_angle_is_fresh():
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
