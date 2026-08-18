"""TARS eclipse_ai_controller 설정.

eclipse_test_config의 canonical 값을 재수출하고, 적응높이 데이터 수집 파라미터를 추가한다.
기하·모터안전 값은 eclipse_test_config(실차 기준 0.4788/0.090)를 그대로 사용한다.
dyxel_sync_config의 스테일 기하(0.4555/0.08)는 사용하지 않는다.
"""

from eclipse_pkg.eclipse_test_config import *  # noqa: F401,F403 — canonical 재수출

# === 적응높이 FSM 상태 ===
HEIGHT_STATE_IDLE = "IDLE"  # 높이 탐사 대기 상태
HEIGHT_STATE_DATASET_MOVING = "DATASET_MOVING"  # 무작위 높이로 이동 중인 상태
HEIGHT_STATE_DATASET_MEASURING = "DATASET_MEASURING"  # 이동 완료 후 트랙션 측정 상태

# === 데이터 수집 타이머 ===
HEIGHT_CONTROL_DT = 0.2  # 높이 제어 루프 주기 (5 Hz)

# === 무작위 탐사 파라미터 ===
HEIGHT_DATASET_MIN_MM = 20.0  # 무작위 높이 탐사 최소 down 거리
HEIGHT_DATASET_MAX_MM = 50.0  # 무작위 높이 탐사 최대 down 거리
HEIGHT_DATASET_RESULT_WINDOW_SEC = 1.0  # 측정 윈도우 (트랙션 샘플 수집 시간)
HEIGHT_DATASET_COOLDOWN_SEC = 2.0  # 탐사 간 쿨다운
HEIGHT_DATASET_MOVE_TIMEOUT_SEC = 3.0  # 높이 이동 타임아웃 (초과 시 IDLE 복귀)

# === 게이트 조건 ===
HEIGHT_MIN_SPEED_FOR_PROBE = 0.1  # m/s, 이 이하에서는 탐사 skip
HEIGHT_REQUIRE_PROBE_CONTACT = True  # 높이 판단 전 probe 접촉을 요구할지 여부
PROBE_CONTACT_ANGLE = 0.0  # probe 바닥 접촉 기준 각도 (degrees)
PROBE_CONTACT_TOLERANCE = 3.0  # probe 접촉 판정 허용 오차 (degrees)

# === 프로브 스테일 임계값 (ora-3 리뷰 P0-5) ===
# /probe/angle 마지막 수신이 이 시간(초)보다 오래되면 접촉 판정 무효(fail-closed).
# 프로브 시리얼이 죽었을 때 마지막 각도로 게이트가 영원히 열려 있는 걸 차단한다.
PROBE_ANGLE_STALE_SEC = 0.5

# === 높이 버스 offline 게이트 로깅 (ora-3 리뷰 P1-4) ===
HEIGHT_BUS_OFFLINE_WARN_INTERVAL_SEC = 5.0  # offline 게이트 차단 로그 최소 간격
AI_BASELINE_READ_WARN_INTERVAL_SEC = 5.0  # 기준선 실측 실패 로그 최소 간격

# === 트랙션 평균 ===
HEIGHT_TRACTION_TRIM_RATIO = 0.10  # traction 평균 계산 시 양끝을 버리는 비율
HEIGHT_TRACTION_MIN_TRIM_SAMPLES = 8  # trim 평균을 적용하기 위한 최소 샘플 수

# === 회복/홀드 예약 (미래 확장용, 현재 미사용) ===
# dyxel_sync_config에서 이식한 값. 적응높이 recovery FSM을 재도입할 때 사용.
HEIGHT_RECOVERY_STEP_MM = 5.0  # recovery 후보 사이 높이 간격
HEIGHT_RECOVERY_MAX_STEPS = 2  # recovery에서 확인할 최대 후보 수
HEIGHT_RECOVERY_EKF_TIE_DELTA = 0.01  # EKF 속도 동률로 보는 허용 차이
HEIGHT_RECOVERY_SELECTION_TIE_DELTA = 0.03  # traction 동률로 보는 허용 차이
HEIGHT_EKF_SPEED_DROP_DELTA = 0.05  # EKF 속도 감소로 recovery를 시작하는 기준
HEIGHT_POST_RECOVERY_CHECK_TIME = 1.2  # recovery 후 성능 확인 시간
HEIGHT_HOLD_CHECK_TIME = 1.0  # HOLD 상태에서 성능 평균을 모으는 시간
PRE_CONTACT_TRACTION_THRESHOLD = 0.8  # 접촉 전 traction이 충분하다고 보는 기준
