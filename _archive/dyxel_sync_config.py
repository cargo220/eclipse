"""Runtime constants for the launch-driven Dynamixel controller."""
# LEGACY: dyxel_sync 전용 스테일 기하 설정(윤거 0.4555 / 휠반경 0.08). canonical 실차 기준은 eclipse_test_config(0.4788/0.090). 사용 금지, 참조용 보존.

import math

from eclipse_pkg.current_covariance import CurrentCovarianceConfig


# Dynamixel bus and motor layout.
BAUDRATE = 1000000  # Dynamixel 통신 속도
PROTOCOL_VERSION = 2.0  # Dynamixel 프로토콜 버전
DXL_LEFT_IDS = (2, 3)  # 왼쪽 바퀴 모터 ID 목록
DXL_RIGHT_IDS = (12, 13)  # 오른쪽 바퀴 모터 ID 목록
DXL_ALL_IDS = DXL_LEFT_IDS + DXL_RIGHT_IDS  # 전체 바퀴 모터 ID 목록
DXL_HEIGHT_FRONT_ID = 1  # 앞쪽 높이 조절 모터 ID
DXL_HEIGHT_REAR_ID = 11  # 뒤쪽 높이 조절 모터 ID
DXL_HEIGHT_IDS = (DXL_HEIGHT_REAR_ID, DXL_HEIGHT_FRONT_ID)  # 높이 모터 ID 목록
DEVICENAME = '/dev/wttyOPENCM'  # OpenCM 또는 U2D2 연결 장치 경로

# Robot geometry and wheel/motor conversion.
WHEEL_SEPARATION = 0.4555  # 좌우 바퀴 중심 간 거리
WHEEL_COMMAND_RADIUS = 0.08  # 160mm 바퀴의 속도 명령 변환 반지름
WHEEL_ODOM_RADIUS = 0.08  # 160mm 바퀴의 오도메트리 변환 반지름
MOTOR_DRIVE_GEAR_TEETH = 24.0  # 모터축 구동 기어 잇수
WHEEL_DRIVEN_GEAR_TEETH = 30.0  # 바퀴축 종동 기어 잇수
MOTOR_TO_WHEEL_SPEED_RATIO = MOTOR_DRIVE_GEAR_TEETH / WHEEL_DRIVEN_GEAR_TEETH
VELOCITY_UNIT_RPM = 0.229  # Dynamixel present velocity 1 unit의 rpm 값
CURRENT_UNIT_MA = 2.69  # Dynamixel present current 1 unit의 mA 값
RAD_PER_SEC_TO_DXL_VEL_FACTOR = (
    (60.0 / (2.0 * math.pi)) / VELOCITY_UNIT_RPM
)  # rad/s를 Dynamixel goal velocity 단위로 바꾸는 계수

# Heading hold.
HEADING_HOLD_CMD_W_THRESHOLD = 0.02  # 조향 명령이 있다고 판단하는 각속도 기준
HEADING_HOLD_KP = 0.8  # 직진 유지 yaw 오차 P gain
HEADING_HOLD_MAX_W = 0.3  # 직진 유지 보정 각속도 상한

# Dynamixel operating modes and default loop settings.
VELOCITY_CONTROL_MODE = 1  # 바퀴 모터 속도 제어 모드
POSITION_CONTROL_MODE = 3  # 높이 모터 위치 제어 모드
TORQUE_ENABLE_VAL = 1  # Dynamixel torque on 값
TORQUE_DISABLE_VAL = 0  # Dynamixel torque off 값
CONTROL_DT = 0.09  # 바퀴 제어 루프 주기
CMD_VEL_TIMEOUT_SEC = 0.5  # /cmd_vel 수신이 끊기면 바퀴 명령을 0으로 강제하는 시간
HEIGHT_CONTROL_DT = 0.1  # 높낮이 제어 루프 주기
DEFAULT_VELOCITY_I_GAIN = 1920  # 바퀴 속도 제어 I gain 기본값
DEFAULT_VELOCITY_P_GAIN = 100  # 바퀴 속도 제어 P gain 기본값

# Height optimization.
POS_MIN = 0  # 높이 모터 최소 위치 tick
POS_MAX = 4095  # 높이 모터 최대 위치 tick
HEIGHT_POSITION_LIMITS_BY_ID = {
    DXL_HEIGHT_FRONT_ID: (836, 1407),  # ID 1: min/max position limit tick
    DXL_HEIGHT_REAR_ID: (2671, 2845),  # ID 11: min/max position limit tick
}  # 높이 모터별 EEPROM position limit 안정값
HEIGHT_REQUIRE_PROBE_CONTACT = True  # 높이 판단 전 probe 접촉을 요구할지 여부
HEIGHT_POSITION_TOLERANCE_TICKS = 20  # 목표 높이에 도달했다고 보는 위치 오차
HEIGHT_INITIALIZE_ATTEMPTS = 3  # 높이 초기화 재시도 횟수
HEIGHT_INITIALIZE_TIMEOUT_SEC = 4.0  # 높이 초기화 1회 대기 시간
HEIGHT_SHUTDOWN_TIMEOUT_SEC = 4.0  # 종료 시 높이 이동 대기 시간
HEIGHT_INITIALIZE_RETRY_DELAY_SEC = 0.2  # 높이 초기화 재시도 간격
HEIGHT_POSITION_POLL_SEC = 0.1  # 높이 위치 확인 주기
HEIGHT_HOLD_CHECK_TIME = 1.0  # HOLD 상태에서 성능 평균을 모으는 시간
HEIGHT_POST_RECOVERY_CHECK_TIME = 1.2  # recovery 후 성능 확인 시간
HEIGHT_EKF_SPEED_DROP_DELTA = 0.05  # EKF 속도 감소로 recovery를 시작하는 기준
HEIGHT_RECOVERY_STEP_MM = 5.0  # recovery 후보 사이 높이 간격
HEIGHT_RECOVERY_MAX_STEPS = 2  # recovery에서 확인할 최대 후보 수
HEIGHT_RECOVERY_EKF_TIE_DELTA = 0.01  # EKF 속도 동률로 보는 허용 차이
HEIGHT_RECOVERY_SELECTION_TIE_DELTA = 0.03  # traction 동률로 보는 허용 차이
HEIGHT_TRACTION_TRIM_RATIO = 0.10  # traction 평균 계산 시 양끝을 버리는 비율
HEIGHT_TRACTION_MIN_TRIM_SAMPLES = 8  # trim 평균을 적용하기 위한 최소 샘플 수
MEASURE_TIME = 1.0  # recovery 후보 높이에서 성능을 측정하는 시간
MIN_CMD_VEL = 0.05  # 주행 중이라고 판단하는 최소 명령 속도
MIN_TRACTION_WHEEL_SPEED = 0.02  # traction 계산을 허용하는 최소 wheel odom 속도
PRE_CONTACT_TRACTION_THRESHOLD = 0.8  # 접촉 전 traction이 충분하다고 보는 기준
PRE_CONTACT_TRACTION_WINDOW = 5  # 접촉 전 traction 샘플 저장 개수
PROBE_CONTACT_ANGLE = 0.0  # probe 바닥 접촉 기준 각도
PROBE_CONTACT_TOLERANCE = 3.0  # probe 접촉 판정 허용 오차

# Height controller state names.
HEIGHT_STATE_IDLE = 'IDLE'  # 높이 제어 대기 상태
HEIGHT_STATE_HOLD = 'HOLD'  # 선택된 높이를 유지하며 감시하는 상태
HEIGHT_STATE_RECOVERY_MOVING = 'RECOVERY_MOVING'  # recovery 후보 높이로 이동 중인 상태
HEIGHT_STATE_RECOVERY_MEASURING = 'RECOVERY_MEASURING'  # recovery 후보 성능 측정 상태
HEIGHT_STATE_POST_RECOVERY_CHECK = 'POST_RECOVERY_CHECK'  # recovery 결과 확인 상태

# Current-variation based odometry covariance.
BUFFER_SIZE = 10  # 전류 표준편차 계산용 버퍼 길이
BASE_COV = 0.0018  # 기본 odom twist 공분산
GPS_GOOD_FIX_STATUS = 2  # covariance floor를 허용하는 RTK fix status
GPS_GOOD_WHEEL_ODOM_COV = 0.015  # GPS good 구간에서 wheel odom X covariance 하한
GPS_POSE_COVARIANCE_FLOOR = 0.004  # navsat GPS pose covariance 하한
GPS_FIX_TIMEOUT_SEC = 1.0  # GPS fix 상태 유효 시간
GPS_VELOCITY_TIMEOUT_SEC = 1.0  # GPS velocity 유효 시간
NORMAL_STD = 60.0  # 정상 지형 전류 표준편차 기준
COV_GAIN = 5.0  # 전류 흔들림을 공분산 증가량으로 바꾸는 gain
CURRENT_TERRAIN_SAMPLES = 4  # rough 지형 연속 판단에 필요한 샘플 수
CONTINUOUS_TERRAIN_MAX_COV = 0.5  # 연속 rough 지형에서 허용하는 공분산 상한
CURRENT_BASELINE_ALPHA = 0.01  # 전류 baseline 저역통과 갱신 비율
CURRENT_BASELINE_MARGIN = 1.5  # baseline에 곱하는 정상 지형 여유 배율
CURRENT_BASELINE_MAX_STD = 120.0  # 학습 baseline 상한
CURRENT_BASELINE_STD_STEP_LIMIT = 2.0  # baseline 갱신을 막는 표준편차 급변 기준
CURRENT_BASELINE_MIN_CMD_V = 0.05  # baseline 갱신을 허용하는 최소 명령 속도
CURRENT_BASELINE_MAX_CMD_W = 0.03  # baseline 갱신을 허용하는 최대 명령 각속도
CURRENT_BASELINE_MIN_WHEEL_SPEED = 0.03  # baseline 갱신을 허용하는 최소 wheel 속도
CURRENT_SHOCK_STD_STEP = 3.0  # shock으로 보는 전류 표준편차 증가량
CURRENT_SHOCK_RATIO = 1.8  # shock으로 보는 기준 대비 전류 흔들림 배율
ODOM_COV_LOG_INTERVAL = 2.0  # odom 공분산 로그 출력 간격
MAX_COV = 99.0  # odom twist 공분산 최대값

CURRENT_COVARIANCE_CONFIG = CurrentCovarianceConfig(
    normal_std=NORMAL_STD,
    cov_gain=COV_GAIN,
    terrain_samples=CURRENT_TERRAIN_SAMPLES,
    continuous_max_cov=CONTINUOUS_TERRAIN_MAX_COV,
    baseline_alpha=CURRENT_BASELINE_ALPHA,
    baseline_margin=CURRENT_BASELINE_MARGIN,
    baseline_max_std=CURRENT_BASELINE_MAX_STD,
    baseline_std_step_limit=CURRENT_BASELINE_STD_STEP_LIMIT,
    baseline_min_cmd_v=CURRENT_BASELINE_MIN_CMD_V,
    baseline_max_cmd_w=CURRENT_BASELINE_MAX_CMD_W,
    baseline_min_wheel_speed=CURRENT_BASELINE_MIN_WHEEL_SPEED,
    shock_std_step=CURRENT_SHOCK_STD_STEP,
    shock_ratio=CURRENT_SHOCK_RATIO,
    base_cov=BASE_COV,
    max_cov=MAX_COV,
)

# Signed register conversion.
SIGNED_16BIT_MAX = 0x7FFF  # 16bit signed 양수 최대값
SIGNED_32BIT_MAX = 0x7FFFFFFF  # 32bit signed 양수 최대값
UNSIGNED_16BIT_MAX = 65536  # 16bit unsigned 한 바퀴 값
UNSIGNED_32BIT_MAX = 4294967296  # 32bit unsigned 한 바퀴 값
