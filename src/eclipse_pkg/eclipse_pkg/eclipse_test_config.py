"""Runtime constants for the fixed-height eclipse-test controller."""

import math

from eclipse_pkg.current_covariance import CurrentCovarianceConfig


# Dynamixel bus and motor layout.
BAUDRATE = 1000000
PROTOCOL_VERSION = 2.0
DXL_LEFT_IDS = (2, 3)
DXL_RIGHT_IDS = (12, 13)
DXL_ALL_IDS = DXL_LEFT_IDS + DXL_RIGHT_IDS
DXL_HEIGHT_FRONT_ID = 1
DXL_HEIGHT_REAR_ID = 11
DXL_HEIGHT_IDS = (DXL_HEIGHT_REAR_ID, DXL_HEIGHT_FRONT_ID)
DEVICENAME = '/dev/wttyOPENCM'

# Robot geometry and wheel/motor conversion.
# 조정가능 — 바퀴/기구 튜닝 (상세 목록: robot_specifications/tars_tuning.yaml)
#   반지름·윤거·기어비가 바뀌면 odom·명령 RPM 환산·최대 선속도 한계가 같이 흔들림.
WHEEL_SEPARATION = 0.4788  # 조정가능: 좌우 바퀴 간격(m)
WHEEL_COMMAND_RADIUS = 0.090  # 조정가능: 명령용 바퀴 반지름(m), 직경 180 mm
WHEEL_ODOM_RADIUS = 0.090  # 조정가능: 오도메트리용 바퀴 반지름(m)
MOTOR_DRIVE_GEAR_TEETH = 24.0  # 조정가능: 모터측 기어 이
WHEEL_DRIVEN_GEAR_TEETH = 30.0  # 조정가능: 바퀴측 기어 이
MOTOR_TO_WHEEL_SPEED_RATIO = MOTOR_DRIVE_GEAR_TEETH / WHEEL_DRIVEN_GEAR_TEETH
VELOCITY_UNIT_RPM = 0.229  # Dynamixel 속도 단위 환산 (펌웨어 고정에 가깝)
CURRENT_UNIT_MA = 2.69
RAD_PER_SEC_TO_DXL_VEL_FACTOR = (
    (60.0 / (2.0 * math.pi)) / VELOCITY_UNIT_RPM
)

# Heading hold.
HEADING_HOLD_CMD_W_THRESHOLD = 0.02
HEADING_HOLD_KP = 0.8
HEADING_HOLD_MAX_W = 0.3

# Dynamixel operating modes and default loop settings.
VELOCITY_CONTROL_MODE = 1
POSITION_CONTROL_MODE = 3
TORQUE_ENABLE_VAL = 1
TORQUE_DISABLE_VAL = 0
WHEEL_TORQUE_DISABLE_ON_SHUTDOWN = True
HEIGHT_TORQUE_HOLD_ON_SHUTDOWN = True
# Wheel feedback loop period (GroupSyncRead vel/pwm/current + odom publish).
# Serial bulk reads dominate controller CPU/load — slower is cheaper, but any
# sample-count buffer must scale with CONTROL_DT so wall-time windows stay fixed
# (current std buffer, terrain sample counts, baseline EMA). See helpers below.
#
# History: 2026-08-10 load tuning briefly ran 0.20 s (5 Hz); Lee reverted to
# the long-running 0.125 s (8 Hz) default the same day. Sample-count buffers
# below re-derive automatically from the fixed wall-time reference windows.
CONTROL_DT = 0.125
CONTROL_HZ = 1.0 / CONTROL_DT

# Reference era used only to convert legacy per-sample constants into time-based
# ones when CONTROL_DT changes (do not treat these as live loop rates).
_REF_CONTROL_DT = 0.125
_REF_BUFFER_SIZE = 10  # samples at 8 Hz → 1.25 s current window
_REF_TERRAIN_SAMPLES = 4  # consecutive samples at 8 Hz → 0.5 s
_REF_BASELINE_ALPHA = 0.01  # per-sample EMA at 8 Hz

# 2026-08-09 필드: gap 때문에 0.5→2.0→4.0으로 완화했었음.
# 2026-08-10 load 튜닝 후 추종 중 cmd_vel median~0.05s·긴 gap은 드묾 → 2.0으로 재조정.
# 더 줄이려면 추종 중 max gap 재측정 후. 이상적 목표는 0.5.
# 조정가능 — /cmd_vel 침묵 시 휠 정지 (tars_tuning.yaml § controller_cmd_timeouts)
CMD_VEL_TIMEOUT_SEC = 2.0
HEIGHT_STATUS_DT = 0.5
# Covariance recompute cadence (wall time). Independent of CONTROL_DT; still
# appends current samples every wheel tick into BUFFER_SIZE.
COV_UPDATE_DT = 0.5
DEFAULT_VELOCITY_I_GAIN = 1920
DEFAULT_VELOCITY_P_GAIN = 100

# Dynamixel motor safety limits.
MOTOR_TEMPERATURE_LIMIT_C = 70
MOTOR_TEMPERATURE_WARN_C = 55
MOTOR_TEMPERATURE_STOP_C = 65
MOTOR_PWM_LIMIT = 885
# --- 모터 스톨 → /motor/safety_state 에 "stall" 문자열을 내는 물리 임계 ---
# 조정가능 — recovery STALL 라벨 원천 (tars_tuning.yaml § recovery_stall)
# Recovery StallDetector 는 문자열만 보고, 아래 숫자는 컨트롤러가 라벨을 붙일 때 사용.
# 조건(동시): |cmd|≥MIN_CMD  and  휠속도≤MAX_WHEEL  and  max|PWM|≥PWM_STALL
#   → 유지 중: WARN_STALL_PWM_*  /  DURATION_SEC 이상: FAULT_stall_...
MOTOR_PWM_STALL_THRESHOLD = 500  # 조정가능: PWM 이 이 이상이면 "힘 많이 줌"
MOTOR_PWM_UNIT_PERCENT = 0.113
MOTOR_SHUTDOWN_MASK = 0x3D
MOTOR_BUS_WATCHDOG = 0
MOTOR_BUS_WATCHDOG_UNIT_SEC = 0.02
MOTOR_SAFETY_DT = 0.5  # safety_state 발행 주기(초)
MOTOR_SAFETY_READ_FAILURE_LIMIT = 3
MOTOR_SAFETY_WARN_LOG_INTERVAL_SEC = 2.0
MOTOR_TEMP_WARN_SPEED_SCALE = 0.5
MOTOR_INPUT_VOLTAGE_UNIT_V = 0.1
MOTOR_INPUT_VOLTAGE_WARN_MIN_V = 10.0
MOTOR_INPUT_VOLTAGE_WARN_MAX_V = 15.0
MOTOR_STALL_MIN_CMD_MPS = 0.05  # 조정가능: 명령 속도가 이 이상일 때만 스톨 후보
MOTOR_STALL_MAX_WHEEL_SPEED_MPS = 0.02  # 조정가능: 휠이 이 이하면 "거의 안 돎"
MOTOR_STALL_DURATION_SEC = 1.5  # 조정가능: 후보가 이 시간 이상이면 FAULT_stall

# Fixed height actuator setup for wheel-shape tests.
POS_MIN = 0
POS_MAX = 4095
HEIGHT_POSITION_LIMITS_BY_ID = {
    DXL_HEIGHT_FRONT_ID: (836, 1407),
    DXL_HEIGHT_REAR_ID: (2671, 2845),
}
FIXED_HEIGHT_DOWN_MM = 45.0
HEIGHT_POSITION_TOLERANCE_TICKS = 20
HEIGHT_INITIALIZE_ATTEMPTS = 3
HEIGHT_INITIALIZE_TIMEOUT_SEC = 4.0
HEIGHT_SHUTDOWN_TIMEOUT_SEC = 4.0
HEIGHT_INITIALIZE_RETRY_DELAY_SEC = 0.2
HEIGHT_POSITION_POLL_SEC = 0.1

# Height AI arbitration (policy itself is still a stub that holds the current
# height; see height_ai_policy.py). Inference runs IN-PROCESS on the
# controller's own timer — the standalone height_ai_node was removed
# 2026-08-11 after live measurement showed it cost 8.6% of a core while
# computing nothing, mostly re-deserializing /odometry/filtered that the
# controller already deserializes.
# HEIGHT_STATE_AI itself stays in eclipse_test_controller.py, alongside
# HEIGHT_STATE_FIXED/HEIGHT_STATE_MANUAL (existing pattern: FSM state labels
# live with the FSM, not in this constants module).
HEIGHT_AI_APPLY_DT = HEIGHT_STATUS_DT  # same cadence as publish_height_status
# NOTE: a proposal-staleness timeout used to live here for the standalone
# node. In-process there is no transport, so a proposal cannot be stale.
# Placeholder — no servo rate has been measured yet. Derived conservatively
# from HEIGHT_DATASET_MOVE_TIMEOUT_SEC (eclipse_ai_config.py: up to 30 mm
# expected within 3.0 s, i.e. an implicit ~10 mm/s ceiling); halved for
# margin. Recalibrate once real move-rate data exists.
HEIGHT_AI_MAX_RATE_MM_PER_S = 5.0
HEIGHT_AI_DEADBAND_MM = 0.5
# Serve-side /probe/angle freshness. Same numbers as eclipse_ai_config
# collection gates so train/serve contact labels match.
HEIGHT_AI_PROBE_STALE_SEC = 0.5
HEIGHT_AI_PROBE_CONTACT_ANGLE = 0.0
HEIGHT_AI_PROBE_CONTACT_TOLERANCE = 3.0

# Runtime thresholds shared by wheel odometry and covariance monitoring.
MIN_CMD_VEL = 0.05
MIN_TRACTION_WHEEL_SPEED = 0.02

# Current-variation based odometry covariance.
# Wall-time windows (preserve semantics when CONTROL_DT changes):
CURRENT_BUFFER_WINDOW_SEC = _REF_CONTROL_DT * _REF_BUFFER_SIZE  # 1.25 s
CURRENT_TERRAIN_WINDOW_SEC = _REF_CONTROL_DT * _REF_TERRAIN_SAMPLES  # 0.5 s
# Sample counts filled once per feedback_loop tick:
BUFFER_SIZE = max(4, int(round(CURRENT_BUFFER_WINDOW_SEC / CONTROL_DT)))
CURRENT_TERRAIN_SAMPLES = max(
    2, int(round(CURRENT_TERRAIN_WINDOW_SEC / CONTROL_DT))
)
# Per-sample EMA: keep (updates/sec)*alpha constant in wall time.
# (1/CONTROL_DT)*alpha = (1/_REF_CONTROL_DT)*_REF_BASELINE_ALPHA
CURRENT_BASELINE_ALPHA = min(
    0.25,
    _REF_BASELINE_ALPHA * (CONTROL_DT / _REF_CONTROL_DT),
)
BASE_COV = 0.0018
# GPS_node maps RTK Float/differential to 1 and RTK Fixed to 2.
# Autonomous covariance handling accepts either corrected-GNSS state.
GPS_MIN_GOOD_FIX_STATUS = 1
# Allow RTK Float (1) as the minimum status for starting a goal. RTK Fixed
# (2) remains preferred, but Float operation is explicitly enabled
# (2026-08-10 Lee 결정, docker_2/docker_3 병합).
GPS_MIN_NAV_START_FIX_STATUS = 1
GPS_GOOD_WHEEL_ODOM_COV = 0.015
GPS_POSE_COVARIANCE_FLOOR = 0.004
GPS_FIX_TIMEOUT_SEC = 1.0
GPS_VELOCITY_TIMEOUT_SEC = 1.0
NORMAL_STD = 60.0
COV_GAIN = 5.0
CONTINUOUS_TERRAIN_MAX_COV = 0.5
CURRENT_BASELINE_MARGIN = 1.5
CURRENT_BASELINE_MAX_STD = 120.0
CURRENT_BASELINE_STD_STEP_LIMIT = 2.0
CURRENT_BASELINE_MIN_CMD_V = 0.05
CURRENT_BASELINE_MAX_CMD_W = 0.03
CURRENT_BASELINE_MIN_WHEEL_SPEED = 0.03
CURRENT_SHOCK_STD_STEP = 3.0
CURRENT_SHOCK_RATIO = 1.8
ODOM_COV_LOG_INTERVAL = 2.0
MAX_COV = 99.0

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
SIGNED_8BIT_MAX = 0x7F
SIGNED_16BIT_MAX = 0x7FFF
SIGNED_32BIT_MAX = 0x7FFFFFFF
UNSIGNED_8BIT_MAX = 256
UNSIGNED_16BIT_MAX = 65536
UNSIGNED_32BIT_MAX = 4294967296
