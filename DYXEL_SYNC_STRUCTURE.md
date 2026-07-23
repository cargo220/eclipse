# dyxel_sync.py Structure Notes

이 문서는 `src/eclipse_pkg/eclipse_pkg/dyxel_sync.py`를 읽기 쉽게 나누어 설명한 구조 메모다.
줄 번호는 현재 파일의 흐름을 따라가는 보조 정보이며, 코드 변경 시 함께 갱신한다.

## Code Sections In File Order

### 1~118줄: import와 작은 helper

- ROS2 노드, 메시지 타입, `deque`, Dynamixel SDK, `math`, `time`을 불러온다.
- `TransformStamped`와 `TransformBroadcaster`는 wheel odom pose를 `odom -> base_link` TF로 발행하는 데 사용한다.
- `Imu`는 `/imu/data` heading hold 입력에 사용한다.
- `Bool`은 `/drive/height_allowed` 수동운전 안정 구간 입력에 사용한다.
- `Float32`는 `/probe/angle`, `/height/down_mm`, `/drive/height_step_mm`에 사용한다.
- `Int32`, `String`은 높이 target/present position과 높이 상태 토픽 발행에 사용한다.
- `eclipse_pkg.height_table`에서 height table, 하강량 clamp, tick 보간 helper를 불러온다. `dyxel_sync.py`는 기존 import 호환을 위해 height 상수 이름을 다시 노출하지만, table 보간의 source of truth는 `height_table.py`다.
- `eclipse_pkg.height_recovery_fsm`에서 recovery 후보 생성과 EKF/traction tie-break 선택 helper를 불러온다.
- `eclipse_pkg.heading_hold`에서 quaternion yaw 변환, angle normalize, heading correction helper를 불러온다.
- `eclipse_pkg.current_covariance`에서 current std 기반 odom covariance 상태 계산 helper를 불러온다.
- `eclipse_pkg.ai_dataset_logger`에서 AI 학습 dataset용 best-effort JSONL 로거를 불러온다. 이 로거는 기본 비활성이며 제어 판단에는 값을 되돌려주지 않는다.
- `eclipse_pkg.dyxel_sync_config`에서 런치로 실행되는 controller의 하드웨어 배치, 바퀴 변환값, 제어 주기, 높이 제어 기준, covariance 기준값을 불러온다.
- 바퀴 오도메트리 계산 함수는 작은 수식이라 `dyxel_sync.py` 안의 `## 바퀴 오도메트리 계산` 구역에 둔다.

### ai_dataset_logger.py: AI height policy dataset 로거

- `src/eclipse_pkg/eclipse_pkg/ai_dataset_logger.py`는 ROS나 Dynamixel을 직접 import하지 않는 독립 모듈이다.
- 환경변수 `TARS_AI_DATASET_LOG=1`일 때만 기록한다. 기본값은 비활성이므로 평소 주행에서는 dataset 파일을 만들지 않는다.
- 출력 위치는 기본 `datasets/ai_height_policy/height_ai_dataset_YYYYMMDD_HHMMSS.jsonl`이다. 다른 경로가 필요하면 `TARS_AI_DATASET_DIR=/absolute/or/relative/path`로 바꾼다.
- 기록 단위는 `action`과 `result`다. `action`은 높이 FSM이 어떤 결정을 했는지, `result`는 일정 시간 뒤 EKF speed, traction, current std, height 변화가 어떻게 바뀌었는지 저장한다.
- `safe_record_*()` 계열은 예외를 삼키고 로거를 비활성화한다. 즉 파일 쓰기 실패가 motor command, recovery FSM, ROS callback을 멈추지 않는다.
- 이 로거는 현재 코드 판단을 AI로 대체하지 않는다. 기존 규칙 기반 제어를 그대로 굴리면서 나중에 모델 학습/검증에 쓸 state-action-result 흔적을 모으는 장치다.

### dyxel_sync_config.py: 런타임 상수 테이블

- `dyxel_sync.py`에서 직접 정의하던 통신 포트, 모터 ID, 바퀴 반지름, 제어 주기, 높이 제어 파라미터, current covariance 파라미터를 `src/eclipse_pkg/eclipse_pkg/dyxel_sync_config.py`로 분리했다.
- 이 분리는 controller 로직과 실험 기준값의 위치를 나누기 위한 것이다. 현재 바퀴 변환 기준은 `WHEEL_SEPARATION = 0.4555`, `WHEEL_COMMAND_RADIUS = 0.08`, `WHEEL_ODOM_RADIUS = 0.08`, `MOTOR_TO_WHEEL_SPEED_RATIO = 0.8`이다.
- `dyxel_sync.py`는 런타임 상수 이름을 `dyxel_sync_config.py`에서 import하므로 controller 로직과 실험 기준값 위치가 분리되어 있다.
- 향후 고정 테스트 환경에서 rosbag으로 기본 covariance를 산출하면 우선 `dyxel_sync_config.py`의 covariance 그룹을 갱신한다.

### 120~137줄: Dynamixel control table 주소와 데이터 길이

- 바퀴/높이 모터 제어에 필요한 Dynamixel 주소와 read/write 길이를 정의한다.
- `ADDR_MAX_POSITION_LIMIT = 48`, `ADDR_MIN_POSITION_LIMIT = 52`는 높이 모터의 유효 position command 범위를 시작 시 맞추는 데 사용한다.
- `HEIGHT_POSITION_LIMITS_BY_ID`는 높이 모터별 EEPROM position limit 안정값이다. ID 1은 min/max `836/1407`, ID 11은 min/max `2671/2845`를 시작 시 torque enable 전에 쓴다.
- `ADDR_VELOCITY_I_GAIN = 76`은 바퀴 모터의 내부 Velocity PI gain을 쓰는 시작 주소다.
- `ADDR_GOAL_VELOCITY = 104`는 바퀴 목표 속도 쓰기 주소다.
- `ADDR_PRESENT_CURRENT = 126`, `ADDR_PRESENT_VELOCITY = 128`은 바퀴 feedback read에 사용된다.
- `ADDR_GOAL_POSITION = 116`, `ADDR_PRESENT_POSITION = 132`는 높이 모터 위치 제어에 사용된다.
- `LEN_VELOCITY_GAINS = 4`는 I gain 2바이트와 P gain 2바이트를 연속 주소에 한 번에 쓰기 위한 길이다.

### dyxel_sync_config.py: 통신 포트와 모터 ID

- Dynamixel 통신 속도와 프로토콜 버전을 정의한다.
- 왼쪽 바퀴 ID는 `2`, `3`, 오른쪽 바퀴 ID는 `12`, `13`이다.
- 높이 조절 모터는 `DXL_HEIGHT_FRONT_ID = 1`, `DXL_HEIGHT_REAR_ID = 11`이다.
- `DXL_HEIGHT_IDS = (11, 1)` 순서로 rear/front 모터에 SyncWrite를 수행하지만, 두 모터에는 같은 position이 아니라 table 보간으로 계산한 별도 goal position을 쓴다.
- 현재 포트는 OpenCM udev symlink인 `/dev/wttyOPENCM`이다.

### dyxel_sync_config.py: 로봇 기구/모터 변환값

- `WHEEL_SEPARATION = 0.4555`는 차동/스키드 조향 계산에 사용된다.
- `WHEEL_COMMAND_RADIUS = 0.08`은 지름 160mm 바퀴의 goal velocity 명령 변환 반지름이다.
- `WHEEL_ODOM_RADIUS = 0.08`은 지름 160mm 바퀴의 present velocity 기반 wheel odometry 변환 반지름이다.
- 모터축 구동 기어 24T가 바퀴축 종동 기어 30T를 돌리므로 `MOTOR_TO_WHEEL_SPEED_RATIO = 24 / 30 = 0.8`이다.
- goal velocity 명령은 원하는 바퀴축 속도를 만들기 위해 이 ratio로 나누어 모터 속도로 변환하고, wheel odometry는 Dynamixel present velocity에 이 ratio를 곱해 실제 바퀴축 속도로 변환한다.
- `VELOCITY_UNIT_RPM = 0.229`는 Dynamixel present velocity 단위를 실제 RPM으로 바꾸는 값이다.
- `CURRENT_UNIT_MA = 2.69`는 Dynamixel present current 단위를 mA로 바꾸는 값이다.
- `RAD_PER_SEC_TO_DXL_VEL_FACTOR`는 rad/s 명령을 Dynamixel goal velocity 단위로 바꾸는 계수다.

### dyxel_sync_config.py: IMU heading hold 상수

- `HEADING_HOLD_CMD_W_THRESHOLD = 0.02` 이상 회전 명령이 들어오면 heading hold 목표 yaw를 지운다.
- `HEADING_HOLD_KP = 0.8`은 yaw error를 보정 각속도로 바꾸는 비례 gain이다.
- `HEADING_HOLD_MAX_W = 0.3`은 heading hold가 만들 수 있는 보정 각속도 한계다.

### dyxel_sync_config.py: 기본 제어 모드, loop 주기, Velocity PI gain

- 바퀴 모터는 Velocity Control Mode, 높이 모터는 Position Control Mode로 쓴다.
- `CONTROL_DT = 0.09`는 바퀴 feedback loop 주기다.
- `CMD_VEL_TIMEOUT_SEC = 0.5`는 로봇 controller가 마지막 `/cmd_vel` 이후 바퀴 명령을 0으로 강제하기까지 기다리는 시간이다.
- `HEIGHT_CONTROL_DT = 0.1`은 높이 제어 loop 주기다.
- `DEFAULT_VELOCITY_I_GAIN`, `DEFAULT_VELOCITY_P_GAIN`은 시작 시 모든 바퀴 모터에 GroupSyncWrite로 적용된다.

### dyxel_sync_config.py: 높이 조절 상수와 상태 이름

- `HEIGHT_POSITION_TABLE`, `HEIGHT_MIN_DOWN_MM`, `HEIGHT_MAX_DOWN_MM`, `HEIGHT_INITIAL_DOWN_MM`는 `eclipse_pkg.height_table`에서 가져온다.
- `HEIGHT_POSITION_TABLE`은 `down_mm -> front ID 1 tick / rear ID 11 tick` 보정표다.
- `POS_MAX = 4095`는 Dynamixel X-series 12-bit position limit의 전체 tick 상한이다. 실제 높이 모터 goal position은 `HEIGHT_POSITION_LIMITS_BY_ID`의 ID별 min/max 안으로 다시 제한된다.
- 유효 하강 범위는 `HEIGHT_MIN_DOWN_MM = 20.0`부터 `HEIGHT_MAX_DOWN_MM = 50.0`까지다.
- 현재 table은 실측 안정값 기준으로 `20.0mm: 883/2938`, `25.0mm: 944/2923`, `30.0mm: 1019/2908`, `35.0mm: 1129/2897`, `40.0mm: 1207/2866`, `45.0mm: 1325/2836`, `50.0mm: 1465/2808`이다.
- ID별 position limit은 front ID `1`이 `836~1407`, rear ID `11`이 `2671~2845`다. `45.0mm` table 값은 둘 다 limit 안에 들어가지만, `50.0mm` front tick `1465`는 front max `1407`을 넘으므로 현재 코드에서는 clamp된다.
- `HEIGHT_INITIAL_DOWN_MM = 20.0`은 v3 기구의 초기 하강량이다.
- `HEIGHT_REQUIRE_PROBE_CONTACT = True`라서 active 높이 알고리즘의 첫 recovery는 `/probe/angle` 기반 바닥 접촉이 감지된 뒤 시작된다.
- 바닥 접촉은 한 번 감지되면 `height_bottom_contact_latched`로 저장된다. 이후 `/probe/angle`은 계속 갱신되지만, HOLD/recovery가 angle이 contact 범위 밖으로 움직였다는 이유만으로 다시 닫히지는 않는다.
- `HEIGHT_INITIALIZE_ATTEMPTS = 3`, `HEIGHT_INITIALIZE_TIMEOUT_SEC = 4.0`, `HEIGHT_SHUTDOWN_TIMEOUT_SEC = 4.0`, `HEIGHT_INITIALIZE_RETRY_DELAY_SEC = 0.2`, `HEIGHT_POSITION_POLL_SEC = 0.1`은 시작/종료 시 20mm 위치 명령을 goal register와 present position으로 검증하는 데 사용한다.
- `HEIGHT_HOLD_CHECK_TIME = 1.0`은 HOLD 중 traction/EKF 판단 window다.
- `HEIGHT_POST_RECOVERY_CHECK_TIME = 1.2`는 recovery cycle 후 HOLD로 돌아가기 전 확인 window다.
- `HEIGHT_EKF_SPEED_DROP_DELTA = 0.05`는 active HOLD/POST_RECOVERY_CHECK에서 기준 EKF 속도보다 이 값 이상 낮아졌을 때 recovery를 반복하는 기준이다.
- `HEIGHT_RECOVERY_STEP_MM = 5.0`, `HEIGHT_RECOVERY_MAX_STEPS = 2`는 모드 1에서 현재 위치 기준 `+5mm`, `+10mm` 두 후보를 비교하는 기본값이다. 단, base가 45mm이면 55mm가 불가능하므로 40mm/50mm 후보로 바꿔 비교하고, base가 50mm이면 45mm만 후보로 측정한다.
- `HEIGHT_RECOVERY_EKF_TIE_DELTA = 0.01`은 recovery 후보 EKF 평균 속도 차이가 이 값 이내이면 동급으로 보는 기준이다.
- `HEIGHT_RECOVERY_SELECTION_TIE_DELTA = 0.03`은 EKF 동급 후보의 traction 차이가 이 값 이내이면 동급으로 보고 더 얕은 `down_mm`를 선택하는 기준이다.
- `HEIGHT_TRACTION_TRIM_RATIO = 0.10`, `HEIGHT_TRACTION_MIN_TRIM_SAMPLES = 8`은 traction 판단용 trimmed mean 기준이다.
- `MEASURE_TIME = 1.0`은 recovery 후보 한 높이에서 traction을 측정하는 시간이다.
- `MIN_CMD_VEL`보다 명령 속도가 작으면 높이 판단을 pause하고 현재 height 목표는 유지한다.
- `MIN_TRACTION_WHEEL_SPEED`는 traction 계산에서 wheel speed가 너무 낮을 때 0으로 처리하는 기준이다.
- `PRE_CONTACT_TRACTION_THRESHOLD = 0.8`은 contact latch 없이 HOLD로 진입한 예외 상황에서 기준이 없을 때 쓰는 초기 recovery 기준값이다. 현재 active 접촉 시작 경로는 20mm HOLD에서 이 값을 기다리지 않고 contact 직후 `+5mm` 후보 측정으로 들어간다.
- `PRE_CONTACT_TRACTION_WINDOW = 5`는 contact latch 전 rolling traction/EKF 샘플 개수다.
- `PROBE_CONTACT_ANGLE`, `PROBE_CONTACT_TOLERANCE`는 뻘배 하부가 바닥에 닿은 순간을 `/probe/angle`로 판정하는 기준이다. 실제 기준 각도는 하부 센서 장착 후 캘리브레이션해야 한다.
- active 상태는 `IDLE`, `HOLD`, `RECOVERY_MOVING`, `RECOVERY_MEASURING`, `POST_RECOVERY_CHECK`이다.
- unreachable legacy 상태였던 `MEASURING`, `MOVING`, `TRACK_DOWN`과 관련 scan/track-down 상수는 제거됐다.

### dyxel_sync_config.py: 동적 odom covariance 상수

- 바퀴 전류 표준편차를 보고 `/odom` twist covariance를 동적으로 키우는 데 사용한다.
- `NORMAL_STD = 60.0`은 최근 fixed-height `test-2` 실험 기준을 반영한 current std 하한/fallback 기준이다.
- `CURRENT_BASELINE_ALPHA = 0.01`은 주행 중 지형별 일반 전류 흔들림 baseline을 EMA로 천천히 갱신하는 반영률이다.
- `CURRENT_BASELINE_MARGIN = 1.5`는 학습된 baseline 대비 어느 정도 커졌을 때 current 이벤트 후보로 볼지 정하는 여유 비율이다.
- 실제 current 판단 기준은 `max(NORMAL_STD, current_std_baseline * CURRENT_BASELINE_MARGIN)`이다.
- baseline은 직진 명령, 충분한 wheel speed, 작은 std 변화, non-shock 조건에서만 갱신되고 `60.0~120.0` 범위로 제한된다.
- `CURRENT_TERRAIN_SAMPLES = 4`는 기준 초과가 짧게 이어질 때 순간 충격과 연속 지형 흔들림을 나누는 기준이다.
- `CURRENT_SHOCK_STD_STEP`, `CURRENT_SHOCK_RATIO`는 threshold 진입 순간의 빠른 상승이나 큰 비율 초과를 짧은 충격 후보로 분류하기 위한 guard다.
- `CONTINUOUS_TERRAIN_MAX_COV = 0.5`는 연속 지형에서 current 기반 후보가 `/odom`을 계속 `99.0`까지 올려 휠 속도를 완전히 버리지 않도록 제한하는 상한이다.
- `COV_GAIN = 5.0`은 threshold를 넘은 current std를 shock/raw covariance 증가량으로 바꾸는 gain이다. raw 증가량은 `excess_std**2 * COV_GAIN + 1.0`으로 계산한다.
- `traction_efficiency`와 probe angle은 `/odom` covariance 계산에 사용하지 않는다. EKF 출력으로 EKF 입력 covariance를 다시 바꾸는 순환을 막기 위해서다.
- `MAX_COV`는 동적 covariance 상한이다.

### dyxel_sync_config.py: signed 변환용 상수

- Dynamixel에서 읽은 unsigned 값을 signed 값으로 해석하기 위한 기준값이다.
- present velocity, present current, present position 변환에 사용된다.

### 140~315줄: 노드 초기 상태 변수

- `DxlSyncController` 클래스를 만들고 ROS 노드 이름을 `dxl_sync_controller`로 설정한다.
- 목표 속도, `/cmd_vel` 원본 값, heading hold yaw 상태를 초기화한다.
- wheel odometry pose, 마지막 시간, 전류 버퍼, 전류 표준편차를 초기화한다.
- `current_std_baseline`, `current_rough_count`, `current_shock_active`는 지형별 전류 흔들림 baseline 학습과 `normal / learned_normal / shock / continuous` 분류 상태를 저장한다.
- `height_current_down_mm`은 현재 목표 하강량을 mm 단위로 저장한다.
- `pre_contact_score_samples`, `pre_contact_ekf_samples`는 바닥 접촉 latch 전 주행 중 rolling traction/EKF 샘플을 저장한다. 이 값은 contact 직후 로그와 recovery degraded context로만 쓰고 20mm 후보 측정값이나 HOLD 기준값으로는 넣지 않는다.
- `height_hold_down_mm`, `height_hold_reference_score`, `height_hold_reference_ekf_speed`, `height_has_hold_reference`는 HOLD 기준 위치, 진단/tie-break용 기준 traction, active 판단용 기준 EKF 속도를 저장한다.
- `height_hold_score_samples`, `height_hold_ekf_samples`, `height_hold_measure_start`는 HOLD 중 1초 traction/EKF window를 저장한다.
- `height_recovery_base_down_mm`, `height_recovery_degraded_score`, `height_recovery_degraded_ekf_speed`, `height_recovery_candidates`는 recovery cycle의 기준 위치, 저하 traction/EKF, 후보별 측정값을 저장한다.
- `height_recovery_step_index`, `height_recovery_target_down_mm`, `height_recovery_score_samples`, `height_recovery_ekf_samples`, `height_recovery_measure_start`, `height_recovery_final_move`는 recovery 후보 이동과 측정 상태를 저장한다.
- `height_post_recovery_score_samples`, `height_post_recovery_ekf_samples`, `height_post_recovery_measure_start`는 recovery 후 1.2초 확인 window를 저장한다.
- `ekf_speed`, `wheel_odom_speed`, `traction_efficiency`는 높이 판단과 진단 로그의 핵심 입력이다.
- `traction_sample_ready`, `traction_sample_stamp`, `traction_sample_seq`, `traction_sample_ekf_speed`는 feedback loop가 만든 traction/EKF 묶음이 높이 제어에서 쓸 수 있는 최신 샘플인지 표시한다.
- `height_last_traction_sample_seq`는 같은 feedback 샘플이 HOLD/recovery 측정 배열에 중복 저장되지 않도록 마지막으로 사용한 sequence를 저장한다.
- `has_filtered_odom`은 높이 제어 시작 전 필수 EKF 입력 수신 여부를 저장한다.
- `has_probe_angle`은 현재 probe-gated 높이 탐색 시작 조건에서 `/probe/angle` 수신 여부를 저장한다.
- `height_bottom_contact_latched`는 `/probe/angle`이 contact 범위에 처음 들어온 뒤 높이 알고리즘 시작 조건을 유지하는 latch다.
- `logged_waiting_for_bottom_contact`는 바닥 접촉 대기 로그를 반복 출력하지 않기 위한 상태다.
- `ai_dataset_logger`는 높이 FSM의 결정과 이후 결과를 JSONL로 남기는 선택적 로거다. 환경변수를 켜지 않으면 내부적으로 아무 파일도 만들지 않는다.

### 224~242줄: Dynamixel 포트와 SyncRead/SyncWrite 객체 생성

- `/dev/wttyOPENCM` 포트를 열고 baudrate를 설정한다.
- `GroupSyncWrite`는 바퀴 goal velocity, Velocity PI gain, 높이 goal position을 한 번에 쓰기 위해 사용한다.
- `GroupSyncRead`는 바퀴 present velocity와 present current를 여러 모터에서 한 번에 읽기 위해 사용한다.
- 모든 바퀴 ID를 velocity/current SyncRead 대상에 추가한다.

### 244~290줄: 모터 모드 설정과 torque ON

- 바퀴 모터는 torque off 후 Velocity Mode로 설정한다.
- 높이 모터 `11`, `1`은 `write_dxl_byte()`로 tx/rx 결과를 확인하면서 torque off한다.
- torque off 상태에서 높이 모터의 `Min Position Limit`을 `0`, `Max Position Limit`을 `4095`로 맞춘 뒤 Position Mode로 설정한다.
- `write_velocity_gains()`로 모든 바퀴 모터의 내부 Velocity PI gain을 설정한다.
- 이후 바퀴 모터와 높이 모터 torque를 켜고, `move_height_to_down_mm_verified()`로 높이 모터 2개를 `HEIGHT_INITIAL_DOWN_MM = 20.0`에 해당하는 front/rear table tick으로 이동시킨다.
- 초기 이동 검증은 goal register가 target과 일치하는지 읽고, front/rear present position이 `HEIGHT_POSITION_TOLERANCE_TICKS` 안에 들어올 때까지 timeout/retry한다.

### 292~315줄: ROS2 토픽과 타이머 설정

- `/cmd_vel`을 받아 목표 바퀴 속도를 만든다.
- `/odometry/filtered`에서 EKF 실제 속도를 받는다.
- `/probe/angle`에서 탐침 각도를 받는다.
- `/imu/data`에서 IMU quaternion을 받아 heading hold yaw로 변환한다.
- `/drive/height_allowed`에서 사람이 가속/브레이크/회전 중인지 여부를 반영한 높이 판단 허용값을 받는다.
- `/drive/height_step_mm`에서 게임패드 D-pad 수동 높이 step을 받는다. 양수는 `down_mm` 증가, 음수는 `down_mm` 감소다.
- `/present_current`, `/odom`을 발행한다.
- `/odom`과 같은 wheel odom pose를 `odom -> base_link` TF로 발행하기 위한 `TransformBroadcaster`를 만든다.
- `/height/state`, `/height/target_position`, `/height/present_position`, `/height/down_mm`을 발행한다.
- v3 front/rear 분리 확인용으로 `/height/front/target_position`, `/height/rear/target_position`, `/height/front/present_position`, `/height/rear/present_position`도 발행한다.
- 바퀴 feedback loop, 높이 control loop, 높이 상태 발행 loop를 별도 타이머로 실행한다.

### 319~365줄: ROS callback

- `/cmd_vel` callback은 직선/회전 명령을 저장하고 왼쪽/오른쪽 바퀴 목표 선속도로 바꾼다.
- 회전 명령이 있거나 정지 상태이면 heading hold 목표 yaw를 지운다.
- `/odometry/filtered` callback은 EKF 속도 크기 `ekf_speed`를 갱신한다.
- `/probe/angle` callback은 현재 탐침 각도를 갱신한다.
- `/drive/height_allowed` callback은 수동운전 상태에서 높이 판단을 해도 되는지 저장한다.
- `/drive/height_step_mm` callback은 현재 `height_current_down_mm`에 delta를 더하고 height table 범위로 clamp한 뒤, 진행 중인 dataset/recovery 측정 샘플을 비우고 `manual_height_step` action을 dataset logger에 남긴다.
- `/imu/data` callback은 유효하지 않은 orientation을 거르고 quaternion을 정규화한 뒤 yaw를 갱신한다.

### gamepad_drive.py / drive_control.py: 버튼식 수동운전 입력

- `gamepad_drive.py`는 `/joy`를 `/cmd_vel`, `/drive/state`, `/drive/height_allowed`로 바꾼다.
- 기존 trigger 기반 액셀/브레이크 입력은 유지한다.
- 추가된 버튼식 속도 입력은 2026-07-05 `/joy` 실측 mapping 기준 `button_speed_up = 1`, `button_speed_down = 2`, `button_speed_reset = 3`, `button_linear_step = 0.02`를 기본값으로 쓴다. 안전 관련 기본값은 `button_stop = 0`, `button_speed_mode = 7`, `button_deadman = 10`이다.
- D-pad 상하는 `axis_height_step = 7`을 기본값으로 쓰며, 위쪽은 `/drive/height_step_mm = -5.0`, 아래쪽은 `+5.0`을 한 번 발행한다.
- 버튼식 목표 선속도는 현재 speed mode의 `max_linear_speeds = (0.15, 0.24)` 상한 안에서만 증가한다.
- 기준선 marker는 `button_reference_marker = 5`를 기본값으로 쓰며, 누를 때마다 `/reference/marker`에 `0.5m`부터 `4.0m`까지 `0.5m` 간격의 `line_cross` event를 한 번씩 발행한다.
- 실제 `/cmd_vel` 선속도는 목표값을 바로 덮어쓰지 않고 `DriveController`의 선속도 가속/감속 제한을 통과한다.
- deadman, stop, brake, disable, timeout 조건이 걸리면 버튼식 목표 선속도도 0으로 리셋되고 D-pad 높이 step도 발행되지 않는다.
- deadman은 `/cmd_vel`을 만드는 앞단 안전장치이고, 네트워크 끊김으로 마지막 `/cmd_vel`이 로봇 controller 안에 남는 문제는 `dyxel_sync.py`의 `/cmd_vel` watchdog이 막는다. 마지막 명령 이후 `CMD_VEL_TIMEOUT_SEC`를 넘으면 `cmd_v`, `cmd_w`, `target_l`, `target_r`를 모두 0으로 지우고 0 속도 명령을 Dynamixel에 계속 쓴다.

### 367~624줄: logging helper 메서드

- `log_*()` 메서드는 controller 흐름 중간에 있던 긴 ROS logger 메시지 조립을 한곳으로 모은다.
- height 상태 전환/측정/recovery 진단 로그는 `log_height_*()` 메서드로 분리되어, 제어 함수 안에는 상태 변경과 계산 흐름이 먼저 보이도록 했다.
- Dynamixel register read/write 실패, SyncWrite 실패, height 초기화 검증 실패 로그는 전용 helper에서 메시지를 만든다.
- `log_dynamic_covariance()`는 기존처럼 utility 구역에 남아 있으며, 일정 주기 covariance 진단 로그만 담당한다.
- 이 정리는 로그 출력 문자열과 출력 조건을 바꾸지 않는 가독성 리팩터링이다.

### 626~646줄: Velocity PI gain SyncWrite

- Velocity I gain과 P gain을 4바이트 배열로 만든다.
- 모든 바퀴 모터 ID에 같은 gain 데이터를 추가한다.
- `GroupSyncWrite`로 한 번에 gain을 쓴다.

### 648~714줄: AI dataset logging helper 메서드

- `height_ai_state_snapshot()`은 AI dataset에 남길 현재 상태를 한 dict로 모은다.
- snapshot에는 명령 속도, 높이 FSM 상태, 현재/hold/recovery 높이, recovery 후보 수, EKF speed, wheel odom speed, traction, traction sample ready/seq, probe contact, current std/covariance 상태가 들어간다.
- `record_height_ai_action()`은 높이 FSM이 결정을 내리는 지점에서 호출된다. 예: `height_pause_low_speed`, `height_recovery_start`, `height_recovery_candidate_move`, `height_recovery_select`, `height_post_recovery_repeat`, `height_reset_search`.
- `record_height_ai_result_if_due()`는 `feedback_loop()` 끝에서 호출된다. action 이후 기본 1초가 지나면 최신 snapshot과 action 당시 snapshot을 묶어 `result` record를 쓴다.
- `flush_height_ai_dataset_logger()`는 종료 시 아직 결과가 닫히지 않은 action을 `shutdown` reason으로 마무리하고 파일을 닫는다.
- 이 구역의 함수들은 제어 상태를 바꾸지 않는다. dataset 기록이 실패하면 `ai_dataset_logger` 내부에서 비활성화되고 FSM은 계속 진행된다.

### 716~800줄: 높이 제어 메인 loop

- 로봇 명령 속도가 `MIN_CMD_VEL`보다 작으면 높이 판단 sample을 pause하고 현재 height 목표는 유지한다.
- 저속/정지 pause가 처음 감지된 순간에는 `height_pause_low_speed` action이 dataset에 남는다.
- `RECOVERY_MEASURING` 중 pause되면 partial sample을 버리고 `RECOVERY_MOVING`으로 되돌려, 재출발 후 같은 후보 높이를 다시 측정한다.
- `POST_RECOVERY_CHECK` 중 pause되면 partial post-check sample을 버리고 `HOLD`로 돌아가, 재출발 후 새 HOLD window로 다시 판단한다.
- `/drive/height_allowed`가 `false`이면 높이 후보 측정과 HOLD 판단을 멈추고 현재 높이를 유지한다.
- `/drive/height_step_mm` 수동 명령은 `height_allowed`와 별도다. 수동 step이 들어오면 현재 높이 목표를 즉시 갱신하고 dataset/recovery 측정 window를 비운 뒤 `manual_height_step` action/result 기록 대상으로 삼는다.
- EKF odometry가 아직 없으면 높이 제어를 시작하지 않는다.
- `HEIGHT_REQUIRE_PROBE_CONTACT = True`이므로 `/probe/angle` 수신을 요구한다.
- 바닥 접촉 latch가 아직 없으면 fresh traction/EKF 샘플이 있을 때 rolling pre-contact 샘플을 계속 모은다.
- 현재 `/probe/angle`이 contact 범위가 아니면 HOLD 측정 window를 초기화하고 기다린다.
- `/probe/angle`이 contact 범위에 처음 들어오면 바닥 접촉을 latch하고, `IDLE`에서는 20mm HOLD를 열지 않고 즉시 `+5mm` recovery 후보 이동을 시작한다.
- 이후 angle은 계속 갱신하되 HOLD/recovery gate를 다시 닫는 데 쓰지 않는다.
- contact latch 이후 `IDLE`에 남아 있는 예외 상황에서만 `HOLD`로 들어가 현재 `down_mm`를 hold 위치로 삼는다.
- active 상태는 `HOLD`, `RECOVERY_MOVING`, `RECOVERY_MEASURING`, `POST_RECOVERY_CHECK` 처리 함수로 분기한다.

### 802~901줄: pause, probe contact 판정, fresh traction 샘플, 첫 recovery

- `height_clear_pause_measurements()`는 저속/정지 pause와 manual-drive pause가 공유하는 sample 정리 helper다.
- `height_pause_for_low_speed()`는 `cmd_v`가 낮을 때 현재 height motor 목표를 유지하고 판단 sample만 비운다.
- `height_pause_for_manual_drive()`는 `/drive/height_allowed`가 `false`일 때 측정 샘플을 비우고 현재 높이를 유지한다.
- 수동운전 pause가 처음 감지된 순간에는 `height_pause_manual_drive` action을 dataset에 남긴다.
- `is_probe_contact_detected()`는 `abs(probe_angle - PROBE_CONTACT_ANGLE) <= PROBE_CONTACT_TOLERANCE`로 현재 angle의 contact 여부를 판정한다.
- `height_latch_bottom_contact()`는 최초 contact 판정 시 `height_bottom_contact_latched`를 켜고 latch 당시 angle을 로그로 남긴다.
- `update_traction_feedback_sample()`은 feedback loop가 계산한 `traction_efficiency`와 같은 시점의 EKF 속도를 sequence/timestamp와 함께 저장한다.
- `height_current_traction_sample()`은 sample ready 상태, timestamp 존재, age가 `CONTROL_DT + HEIGHT_CONTROL_DT` 이하인지 확인한다.
- `height_append_fresh_traction_sample()`은 같은 `traction_sample_seq`를 두 번 저장하지 않고, fresh sample일 때만 traction/EKF 배열에 append한다.
- `height_record_pre_contact_sample()`은 contact latch 전 rolling traction/EKF 샘플도 같은 fresh-sample helper를 통해 저장한다.
- `height_start_bottom_contact_recovery()`는 pre-contact rolling 평균을 로그/진단 context로 남기되 base 후보와 HOLD 기준값에는 넣지 않고, 현재 `down_mm + 5mm`를 첫 recovery 측정 목표로 보낸다.
- bottom contact 직후 recovery는 `height_recovery_start` action에 `recovery_reason="bottom_contact"`로 남는다.

### 903~974줄: HOLD 중 기준 EKF 속도 감시와 recovery 시작

- `height_do_hold()`는 wheel speed가 충분하고 fresh traction/EKF sample이 있을 때만 `HEIGHT_HOLD_CHECK_TIME = 1.0s` window에 샘플을 넣는다.
- HOLD 측정 window의 시작 시간은 함수 진입 시간이 아니라 첫 fresh sample이 실제로 append된 시간이다.
- traction과 EKF speed 평균은 `height_average_traction()`을 사용한다. 샘플이 충분하면 양끝 10% trimmed mean, 부족하면 일반 평균이다.
- 현재 active 접촉 시작 경로에서는 contact 직후 `+5mm` recovery를 시작하므로, 20mm HOLD에서 `0.8` 이하를 기다리지 않는다. 첫 의미 있는 EKF HOLD 기준값은 recovery 후보 선택 결과로 설정된다.
- hold 기준이 아직 없는 경우의 `0.8` 판단은 legacy/fallback 경로로 남아 있다.
- HOLD 중 EKF 평균 속도가 기존 기준보다 좋아지면 `height_hold_reference_ekf_speed`를 즉시 올리고 현재 `down_mm`를 새 hold 위치로 저장한다.
- HOLD 중 EKF 평균 속도가 기준보다 `HEIGHT_EKF_SPEED_DROP_DELTA = 0.05 m/s` 이상 낮아지면 recovery cycle을 시작한다.
- HOLD에서 시작한 recovery는 `height_recovery_start` action에 `recovery_reason="initial_low_traction"` 또는 `recovery_reason="hold_ekf_drop"`로 남는다.
- traction 평균은 후보 선택 tie-break와 진단 로그에 남기지만, active HOLD recovery trigger는 EKF 평균 속도를 기준으로 한다.

### 976~1237줄: recovery cycle과 POST_RECOVERY_CHECK

- `height_start_recovery()`는 현재 위치를 base로 저장한다. 일반 HOLD/post-check recovery에서는 이미 측정한 저하 traction과 EKF 평균 속도를 base 후보값으로 넣는다.
- `height_start_recovery()`는 recovery 시작 action을 남긴 뒤 후보 이동 함수로 들어간다. metadata에는 recovery reason, degraded score/EKF speed, base down mm, base 후보 포함 여부가 들어간다.
- bottom-contact 직후 recovery는 `include_base_candidate=False`로 시작하므로 20mm를 후보로 측정하지 않고, `base + 5mm`, `base + 10mm` 후보부터 측정한다.
- `height_recovery_candidate_down_mms()`는 기존 controller 메서드 이름을 유지하되, 실제 후보 생성은 `eclipse_pkg.height_recovery_fsm.recovery_candidate_down_mms()`에 위임한다. base가 40mm 이하이면 `base + 5mm`, `base + 10mm`를 쓰고, base가 45mm이면 55mm가 불가능하므로 `40mm`, `50mm`를 쓴다. base가 50mm이면 45mm만 측정한다.
- `height_move_to_next_recovery_candidate()`는 후보를 차례로 명령한다. 모든 목표는 `20.0~50.0mm`로 clamp되고, 이미 측정한 중복 후보는 건너뛴다.
- 후보 높이로 실제 이동 명령을 낼 때는 `height_recovery_candidate_move` action을 남긴다.
- `height_do_recovery_moving()`은 front/rear 위치 오차가 `HEIGHT_POSITION_TOLERANCE_TICKS` 이하가 될 때까지 기다린다.
- 후보 위치 도착 뒤 recovery 측정 시작 시각은 `None`으로 두고, 첫 fresh traction/EKF sample이 append된 순간부터 `MEASURE_TIME = 1.0s`를 잰다.
- `height_do_recovery_measuring()`은 각 후보에서 fresh traction/EKF speed만 모으고 trimmed mean으로 평균을 계산한다.
- `height_finish_recovery_cycle()`은 base와 이번 cycle 후보 중 EKF 평균 속도가 가장 높은 후보군을 먼저 고른다. 후보 선택 계산은 `eclipse_pkg.height_recovery_fsm.select_recovery_candidate()`에 위임한다.
- EKF 최고값과 `0.01 m/s` 이내인 후보는 동급으로 보고, 그 후보군 안에서 traction 최고값과 `0.03` 이내인 후보를 다시 동급으로 본 뒤 더 얕은 `down_mm`를 선택한다.
- 모든 후보 EKF 속도가 `0.0 m/s`이면 recovery 측정이 무효라고 보고 시작 base 높이로 돌아간 뒤 HOLD로 복귀하며, hold 기준값은 만들지 않는다.
- 무효 후보로 base 높이에 복귀할 때는 `height_recovery_invalid_return` action을 남긴다.
- 선택된 후보의 EKF 평균 속도는 `height_hold_reference_ekf_speed` 기준값으로 설정된다. 이 기준은 이전 기준보다 낮아질 수도 있으며, 다음 post-check에서는 선택 후보의 실제 유지 성능을 다시 확인한다.
- 선택 위치가 degraded EKF speed보다 높으면 recovery 로그를 `improved`, 아니면 `not_improved`로 남긴다. 이 값은 로그 기준이고, 이동 위치는 EKF 평균 속도 우선, traction 보조, 얕은 높이 우선 순서로 고른다.
- 후보를 선택하면 `height_recovery_select` action을 남긴다. metadata에는 선택된 down mm, score, EKF speed, EKF gain, `improved/not_improved` 결과가 들어간다.
- 선택 위치로 이동한 뒤 `POST_RECOVERY_CHECK`로 들어간다.
- `height_do_post_recovery_check()`는 첫 fresh sample부터 `HEIGHT_POST_RECOVERY_CHECK_TIME = 1.2s` 동안 traction과 EKF speed를 다시 모아 trimmed mean으로 평균을 낸다.
- post-check EKF 평균이 기존 EKF 기준보다 높으면 `height_hold_reference_ekf_speed`와 진단용 traction 기준을 올린다.
- post-check EKF 평균이 기준보다 `0.05 m/s` 이상 낮으면 recovery cycle을 반복한다.
- post-check EKF 평균이 기준 대비 `0.05 m/s` 안쪽이면 `HOLD`로 복귀하고 다음 HOLD window를 새로 연다.
- post-check에서 다시 나빠졌으면 `height_post_recovery_repeat`, 안정이면 `height_post_recovery_hold` action을 남긴다.

### 1239~1289줄: 높이 제어 helper, trimmed mean, reset

- `height_reset_hold_monitor()`는 HOLD 1초 측정 window를 초기화한다.
- `height_average_traction()`은 traction 샘플이 `HEIGHT_TRACTION_MIN_TRIM_SAMPLES = 8`개 이상이면 정렬 후 하위 10%와 상위 10%를 제거하고 평균을 낸다. 샘플이 부족하면 일반 평균을 쓴다.
- `height_reset_search()`는 active recovery 상태와 측정 버퍼를 초기화하고 높이 모터 2개를 `HEIGHT_INITIAL_DOWN_MM = 20.0`으로 보낸다.
- 저속/정지 pause는 `height_reset_search()`를 호출하지 않는다. 초기 높이 복귀는 명시 reset이나 종료 경로에서만 수행한다.

### 1291~1598줄: 높이 모터 position write/read, 초기화 검증, telemetry 발행

- `write_dxl_byte()`는 높이 모터 mode/torque 설정 시 개별 ID의 tx/rx 실패와 Dynamixel error를 로그로 남긴다.
- `write_dxl_4byte()`는 높이 모터 position limit 같은 4바이트 register 설정을 개별 ID별로 확인한다.
- `write_height_position_limits()`는 torque enable 전에 ID별 max/min position limit를 4바이트 register로 쓴다.
- `clamp_height_down_mm()`과 `height_ticks_for_down_mm()`은 기존 controller 메서드 이름을 유지하되, 실제 계산은 `eclipse_pkg.height_table` helper에 위임한다.
- `height_ticks_for_down_mm()`은 table에서 `down_mm`를 clamp하고 front/rear tick을 선형 보간한다.
- `write_height_down_mm()`은 목표 하강량을 front/rear tick으로 바꾼 뒤 `write_height_positions()`로 ID 1과 ID 11에 별도 goal position을 쓴다.
- `write_height_positions()`는 position을 ID별 height position limit 안으로 제한하고, SyncWrite 실패나 exception을 감지해 boolean으로 반환한다.
- `write_height_position_direct()`는 SyncWrite 후 goal register가 target과 다를 때 해당 ID에 개별 `write4ByteTxRx()` fallback을 수행한다.
- `read_height_register_4byte()`, `read_height_position_strict()`, `read_height_goal_position()`은 goal/present register를 fallback 없이 읽어 초기/종료 위치 검증에 사용한다.
- `move_height_to_down_mm_verified()`는 target down mm를 쓰고, 각 높이 모터의 goal register와 present position을 확인한다. goal register가 다르면 direct fallback 후 재확인하고, 실패하면 최대 `HEIGHT_INITIALIZE_ATTEMPTS`만큼 재시도한다.
- `read_height_positions()`은 front ID 1과 rear ID 11의 present position을 각각 읽고 signed 값으로 변환한다.
- 읽기 실패나 Dynamixel error가 있으면 현재 target position을 대신 사용한다.
- `height_position_error_ticks()`은 front/rear 중 더 큰 목표 대비 tick 오차를 반환한다.
- `publish_height_status()`는 rosbag 분석을 위해 높이 상태, legacy rear target/present position, front/rear target/present position, target down mm를 계속 발행한다.

### 1600~1620줄: IMU heading hold helper

- `quaternion_to_yaw()`는 ROS quaternion orientation을 yaw 각도로 변환한다. 실제 계산은 `eclipse_pkg.heading_hold.quaternion_to_yaw()`에 위임한다.
- `normalize_angle()`은 yaw error를 `-pi`부터 `pi` 범위로 정규화한다. 실제 계산은 `eclipse_pkg.heading_hold.normalize_angle()`에 위임한다.
- `calculate_heading_hold_correction()`은 직진 명령 중 현재 yaw를 목표로 잠그고, yaw error에 비례한 제한된 보정 각속도를 반환한다. 실제 계산은 `eclipse_pkg.heading_hold.calculate_heading_hold_correction()`에 위임한다.
- 정지, 회전 명령, IMU yaw 미수신 상태에서는 heading hold 목표를 지우고 보정값 `0.0`을 반환한다.

### 1623~1787줄: 바퀴 feedback loop

- 모든 바퀴의 present velocity와 present current를 읽는다.
- 왼쪽/오른쪽 그룹 평균 속도와 평균 전류를 계산한다.
- 좌우 전류 버퍼에 현재 전류값을 저장한다.
- heading hold 보정 각속도를 왼쪽/오른쪽 목표 선속도에 반영한다.
- 목표 선속도를 Dynamixel goal velocity 단위로 변환해 보낸다.
- present velocity 기반으로 wheel odometry를 계산한다. 선속도/각속도 계산과 pose 적분은 `dyxel_sync.py` 안의 `## 바퀴 오도메트리 계산` 구역에서 처리한다.
- `wheel_odom_speed`를 저장하고, time delta가 정상일 때 `update_traction_feedback_sample()`로 높이 제어용 traction/EKF sample metadata를 갱신한다.
- EKF odom을 아직 받지 않았거나 wheel speed가 너무 낮으면 traction 값은 진단용으로만 남고 height sample ready 상태는 꺼진다.
- wheel odom pose로 `/odom` 메시지를 만들고 같은 pose를 `odom -> base_link` TF로 발행한다.
- `/odom.twist.twist.linear.y`는 0.0으로 발행해 직진/정지 테스트의 nonholonomic lateral velocity 제약으로 사용한다.
- 전류 표준편차 기반 후보를 계산한다.
- 전류 후보는 고정 `NORMAL_STD`만 쓰지 않고, 주행 중 학습된 baseline에 margin을 곱한 effective threshold를 함께 사용한다.
- `/odom` X/Yaw twist covariance는 `BASE_COV + current_delta` 구조로 정한다.
- `/odom` Y lateral twist covariance는 `BASE_COV`로 고정해 `linear.y = 0.0` 제약을 EKF가 사용할 수 있게 한다.
- `/odom`과 `/present_current`를 발행한다.
- `/present_current` 발행 뒤 `record_height_ai_result_if_due()`를 호출해 action 이후 일정 시간이 지난 결과를 최신 feedback 상태로 닫는다.

### 1794~1933줄: 유틸리티 함수

- `signed_value()`는 unsigned 값을 signed 값으로 바꾼다.
- `read_wheel_feedback()`은 present velocity/current를 읽고 실제 속도 m/s와 전류 mA로 변환한다.
- 오른쪽 바퀴는 물리 방향 차이를 맞추기 위해 velocity를 반전한다.
- `average()`는 샘플 평균을 계산한다.
- `calculate_traction_efficiency()`는 `ekf_speed / wheel_odom_speed`를 계산한다.
- wheel speed가 너무 낮으면 traction 값을 0으로 처리한다.
- `calculate_dynamic_odom_cov()`는 current 기반 후보로 기본 dynamic covariance를 만든다.
- `gps_adjusted_wheel_x_covariance()`는 GPS fix와 GPS velocity가 최근 1초 안에 모두 good이면 `/odom` X 속도 covariance를 최소 `GPS_GOOD_WHEEL_ODOM_COV = 0.015`까지 올린다.
- `calculate_current_cov_delta()`는 기존 controller 메서드 이름을 유지하되, 전류 흔들림 baseline과 기준 초과 연속 샘플 수 계산은 `eclipse_pkg.current_covariance.calculate_current_covariance()`에 위임한다.
- `learned_normal` 모드는 `NORMAL_STD`보다 크지만 학습된 지형 baseline 범위 안에 있는 흔들림으로 보고 current delta를 0으로 둔다.
- `shock` 모드에서는 기존 제곱 비례 current delta를 그대로 사용해 순간 요철/장애물 충격에서 큰 covariance를 허용한다.
- `continuous` 모드에서는 current 기반 delta만 `CONTINUOUS_TERRAIN_MAX_COV - BASE_COV`로 제한해 연속 지형에서 휠 속도를 완전히 버리지 않게 한다.
- `log_dynamic_covariance()`는 일정 주기로 current 기반 covariance 계산 상태, baseline 갱신/보류 이유, traction/probe 진단값, GPS-good 여부와 최종 wheel X covariance를 로그로 남긴다.
- `int_to_bytes()`는 Dynamixel 4바이트 쓰기용 배열을 만든다.

### 1936~1972줄: main 종료 처리

- ROS2 노드를 실행한다.
- 종료 시 모든 바퀴 목표 속도를 0으로 쓴다.
- 높이 모터 2개를 `move_height_to_down_mm_verified()`로 `HEIGHT_INITIAL_DOWN_MM = 20.0`에 해당하는 front/rear table tick까지 이동시키고 도착을 확인한다.
- 바퀴 모터와 높이 모터 2개의 torque를 끈다.
- `flush_height_ai_dataset_logger("shutdown")`는 종료 시 아직 delay 결과가 닫히지 않은 AI dataset action을 shutdown 결과로 저장하고 파일을 닫는다.
- 바퀴 모터 LED를 끄고 노드를 destroy한 뒤 ROS context가 아직 살아 있을 때만 `rclpy.shutdown()`을 호출한다.

## Robot Operation By Functional Flow

### 1. 시작 시 Dynamixel 준비

- 사용할 포트와 모터 ID는 `dyxel_sync_config.py`에서 가져온다.
- `__init__()`에서 포트를 열고 SyncRead/SyncWrite 객체를 만든다.
- 바퀴 모터는 Velocity Mode, 높이 모터 2개는 Position Mode로 설정한 뒤 torque를 켠다.
- `write_velocity_gains()`가 바퀴 모터의 내부 Velocity PI gain을 모든 바퀴에 한 번에 쓴다.

### 2. 명령 속도에서 바퀴 목표 속도 생성과 heading hold 보정

- `cmd_vel_callback()`은 `/cmd_vel`의 선속도와 각속도를 저장하고 왼쪽/오른쪽 바퀴 목표 선속도로 변환한다.
- `imu_callback()`은 `/imu/data` quaternion에서 yaw를 계산해 heading hold feedback 값으로 저장한다.
- `calculate_heading_hold_correction()`은 직진 중 yaw error에 따른 heading hold 보정 각속도를 계산한다.
- `feedback_loop()`는 heading hold 보정 각속도를 왼쪽/오른쪽 목표 선속도에 반영한다.
- `feedback_loop()`는 목표 선속도를 Dynamixel goal velocity 단위로 바꿔 각 바퀴에 보낸다.

### 3. 실제 바퀴 속도와 전류 읽기

- `feedback_loop()`는 네 개 바퀴의 present velocity/current를 읽고 좌우 그룹 평균을 만든다.
- 좌우 전류 버퍼에 현재값을 저장해 이후 표준편차 계산에 사용한다.
- `read_wheel_feedback()`은 Dynamixel raw velocity/current를 실제 속도 m/s와 전류 mA로 변환한다.

### 3-1. Wheel odom pose와 TF 발행

- feedback loop는 present velocity 기반으로 `x`, `y`, `th` wheel odom pose를 적분한다.
- `/odom` 메시지는 `frame_id = odom`, `child_frame_id = base_link`로 발행한다.
- 같은 stamp, position, yaw orientation을 `TransformBroadcaster`로 `odom -> base_link` TF에 발행한다.
- 이 TF는 `world_frame = map`인 EKF가 내는 `map -> odom`과 연결되어 `map -> base_link` 체인을 만들기 위한 입력이다.

### 4. EKF 실제 속도 받기

- `filtered_odom_callback()`은 `/odometry/filtered`에서 EKF 속도 크기를 계산해 `ekf_speed`에 저장한다.
- 이 값은 실제 로봇 몸체가 얼마나 움직이는지에 가까운 기준으로 사용된다.

### 5. Traction efficiency 계산

- `feedback_loop()`는 wheel odometry 선속도 절댓값을 `wheel_odom_speed`로 저장하고 traction을 갱신한다.
- `calculate_traction_efficiency()`의 계산식은 `ekf_speed / wheel_odom_speed`다.
- wheel speed가 `MIN_TRACTION_WHEEL_SPEED`보다 작으면 traction을 0으로 처리한다.
- 이 값은 바퀴 회전이 실제 전진으로 얼마나 잘 변환되는지 나타낸다.
- `update_traction_feedback_sample()`은 traction 값과 같은 feedback 시점의 EKF 속도, timestamp, sequence를 저장한다.
- 높이 FSM은 이 sequence가 새롭고 sample age가 `CONTROL_DT + HEIGHT_CONTROL_DT` 이하일 때만 측정 배열에 넣는다.

### 6. Probe angle로 바닥 접촉 latch 잡기

- `probe_angle_callback()`은 `/probe/angle`로 현재 탐침 각도를 계속 갱신한다.
- `height_control_loop()`는 `/probe/angle`을 아직 받지 못하면 높이 판단을 시작하지 않는다.
- 바닥 접촉 latch가 없으면 rolling pre-contact traction/EKF 샘플을 모으면서 현재 `/probe/angle`을 contact 기준과 비교한다.
- contact가 아니면 HOLD 측정 window를 열지 않고 기다린다.
- contact이면 latch를 켜고, `IDLE`에서는 즉시 `height_start_bottom_contact_recovery()`로 들어가 20mm HOLD 측정을 건너뛴다.
- probe 접촉 확인은 `height_control_loop()`의 bottom-contact gate와 `height_latch_bottom_contact()`에서 직접 처리한다.

### 7. fresh sample 기반 HOLD 기준값과 1초 trimmed mean으로 recovery trigger 판단

- `height_do_hold()`는 HOLD 중 wheel speed가 충분하고 fresh traction/EKF sample이 있을 때만 `HEIGHT_HOLD_CHECK_TIME = 1.0s` 동안 샘플을 모으고 trimmed mean을 계산한다.
- 같은 feedback sample sequence는 한 번만 저장하므로, feedback loop와 height loop 주기가 어긋나도 같은 traction 값이 중복 평균에 들어가지 않는다.
- HOLD window 시간은 첫 fresh sample이 append된 순간부터 잰다.
- hold 기준이 아직 없을 때의 `0.8` 판단은 legacy/fallback 경로다. active contact-start 경로는 이미 contact 순간 `+5mm` recovery를 시작했기 때문에 20mm HOLD에서 이 판단을 기다리지 않는다.
- EKF 평균 속도가 기존 기준보다 좋아지면 기준값을 즉시 올리고 현재 위치를 hold 위치로 저장한다.
- 기준 대비 EKF 평균 속도가 `0.05 m/s` 이상 낮으면 recovery cycle을 시작한다.

### 8. recovery 후보 비교

- `height_start_recovery()`는 일반 recovery 시작 시 현재 위치와 HOLD 또는 post-check에서 이미 측정한 degraded traction/EKF 평균을 base 후보로 저장한다. bottom-contact 직후 recovery는 base 후보를 제외하고 `+5mm`부터 측정한다.
- `height_move_to_next_recovery_candidate()`는 후보 목록을 순서대로 목표 위치로 쓴다. 이미 측정된 중복 후보는 건너뛴다.
- `height_recovery_candidate_down_mms()`의 모드 1 후보 목록은 base가 40mm 이하이면 `base + 5mm`, `base + 10mm`, base가 45mm이면 `40mm`, `50mm`, base가 50mm이면 `45mm`다.
- `height_do_recovery_moving()`은 목표 위치에 도달하면 recovery 측정 상태로 전환한다. 무효 recovery 후 base로 돌아가는 이동이면 도착 후 바로 HOLD로 복귀한다.
- `height_do_recovery_measuring()`은 각 후보에서 첫 fresh sample부터 `MEASURE_TIME = 1.0s` 동안 traction과 EKF speed를 모아 trimmed mean으로 평균을 낸다.
- `height_finish_recovery_cycle()`은 모든 후보 EKF 속도가 `0.0 m/s`이면 일반 recovery는 시작 base 높이로 돌아간다. bottom-contact 직후처럼 base 후보를 제외한 recovery에서는 측정된 후보 중 가장 얕은 위치로 돌아가 HOLD로 복귀한다. 그 외에는 EKF 평균 속도가 가장 높은 후보를 우선하고, EKF 차이가 `0.01 m/s` 이내인 후보군에서 traction 차이가 `0.03` 이내이면 더 얕은 `down_mm`를 선택한다. 선택 후보의 EKF 평균 속도는 다음 post-check의 기준값으로 저장된다.

### 9. POST_RECOVERY_CHECK로 회복 결과 확인

- `height_start_post_recovery_check()`는 선택된 후보 위치에 도달하면 `POST_RECOVERY_CHECK` 상태를 시작한다.
- `height_do_post_recovery_check()`는 첫 fresh sample부터 1.2초 동안 traction과 EKF speed를 다시 모아 trimmed mean을 계산한다.
- 1.2초 EKF 평균 속도가 hold EKF 기준보다 좋으면 기준을 올리고 결과를 로그로 남긴다.
- EKF 평균 속도가 기준보다 `0.05 m/s` 이상 낮으면 recovery를 반복한다. 그렇지 않으면 `HOLD`로 복귀한다.

### 10. 전류 기반 wheel odometry 신뢰도 조정

- current covariance 상수는 `dyxel_sync_config.py`에서 가져온다.
- feedback loop에서 좌우 전류 흔들림 평균 `avg_std`를 계산한다.
- `NORMAL_STD = 60.0`은 기준 하한으로 유지하고, 실제 판단 기준은 주행 중 학습된 `current_std_baseline`에 margin을 적용한 `effective_std`를 사용한다.
- `current_mode=learned_normal`은 현재 지형에서 일반적인 흔들림으로 학습된 범위 안에 있으므로 current 기반 covariance를 키우지 않는다.
- `current_mode=shock`는 threshold 진입 초기에 std가 빠르게 상승하거나 매우 크게 튄 경우로 보고 큰 covariance를 허용한다.
- `current_mode=continuous`는 갯벌/흙길처럼 오래 지속되는 흔들림으로 보고 current 기반 covariance를 `CONTINUOUS_TERRAIN_MAX_COV` 근처로 제한해 휠 속도 신뢰도를 낮춘다.
- baseline 갱신은 버퍼가 충분히 채워지고, 직진 명령이며, wheel speed가 충분하고, std 변화가 급격하지 않은 non-shock 구간에서만 수행한다.
- `odom_cov` 로그의 `baseline`, `effective_std`, `baseline_updates`, `baseline_updated`, `baseline_reason`, `rough_count`, `gps_good`, `wheel_x_cov`로 adaptive 동작 여부를 확인한다.
- 기본 증가는 `current_delta`만 사용하고, GPS-good 구간에서는 wheel X covariance에만 `0.015` floor를 추가 적용한다.
- `/odom`의 yaw 속도 covariance에는 `BASE_COV + current_delta`를 적용하고, 전진 속도 covariance에는 GPS-good floor가 반영된 값을 적용한다. lateral 속도 0 제약 covariance에는 `BASE_COV`를 적용한다.
- `traction_efficiency = ekf_speed / wheel_odom_speed`와 probe angle은 `/odom` covariance를 바꾸지 않는다. EKF 출력으로 EKF 입력 covariance를 다시 조정하는 순환을 피하기 위해서다.
- 목적은 current std가 커질 때 EKF가 wheel odometry를 중간 수준으로 덜 믿게 하되, EKF/navsat 이상이나 probe 각도 보정 오류가 wheel covariance를 증폭하지 않게 하는 것이다.

### 11. 종료 시 안전 정지

- `main()`은 ROS2 노드를 실행하고 KeyboardInterrupt를 처리한다.
- 종료 시 모든 바퀴 goal velocity를 0으로 쓴다.
- 높이 모터 2개를 `HEIGHT_INITIAL_DOWN_MM = 20.0`으로 보내고 goal/present position 검증이 끝날 때까지 기다린다.
- 바퀴 모터와 높이 모터 2개의 torque를 끄고 바퀴 LED를 끈다.
- 노드를 destroy하고 ROS context가 아직 살아 있을 때만 ROS2를 종료한다.

## Height Control State Flow

```text
IDLE
  조건: cmd_v 충분함, EKF 수신됨
  probe 조건: probe angle 수신 필요
  contact 전 측정: fresh traction/EKF 샘플이면 rolling sample 저장
  gate: 바닥 접촉 latch가 없으면 HOLD 측정 window를 열지 않음
  latch: /probe/angle이 contact 범위에 처음 들어오면 바닥 접촉 latch를 켬
  전환: latch 직후 20mm HOLD를 건너뛰고 base+5mm recovery 후보로 이동

HOLD
  동작: 현재 down_mm 유지
  감시: 첫 fresh sample부터 1초 traction/EKF trimmed mean 계산
  probe angle: 접촉 이후에도 계속 갱신되며, angle이 contact 범위 밖으로 움직였다는 이유만으로 HOLD/recovery gate를 닫지는 않음
  초기 시작: active contact-start 경로에서는 contact 순간 바로 recovery가 시작되고, 첫 의미 있는 기준값은 선택 위치 post-check에서 잡힘
  fallback: hold_reference가 없는 예외 경로에서만 0.8 기준으로 초기 recovery 여부 판단
  기준 상승: EKF 평균 속도가 hold_reference_ekf보다 높으면 기준을 즉시 올림
  recovery trigger: EKF 평균 속도가 hold_reference_ekf보다 0.05 m/s 이상 낮으면 recovery 시작

RECOVERY_MOVING
  동작: 이번 cycle 후보 또는 cycle 최종 선택 위치로 이동
  전환: 후보 위치에 도달하면 RECOVERY_MEASURING
  전환: 최종 선택 위치에 도달하면 POST_RECOVERY_CHECK

RECOVERY_MEASURING
  동작: 후보 위치에서 첫 fresh sample부터 1초 traction/EKF speed trimmed mean 측정
  후보: 일반 recovery의 base traction/EKF speed는 HOLD 또는 post-check에서 측정한 degraded 값을 사용
  후보: bottom-contact 직후 recovery는 20mm base 후보를 제외하고 base+5mm부터 측정
  후보: base 40mm 이하는 base+5mm/base+10mm
  후보: base 45mm는 40mm/50mm
  후보: base 50mm는 45mm
  전환: 모든 후보 측정 후 cycle 내 EKF 평균 속도 우선으로 위치 선택
  선택: 최고 EKF와 0.01 m/s 이내인 후보군에서 traction을 비교
  선택: traction 최고값과 0.03 이내인 후보는 동급으로 보고 더 얕은 down_mm 선택
  예외: 모든 후보 EKF 속도가 0.0 m/s이면 일반 recovery는 시작 base로, base 제외 recovery는 가장 얕은 측정 후보로 돌아가 HOLD 복귀

POST_RECOVERY_CHECK
  동작: 선택 위치에서 첫 fresh sample부터 1.2초 traction/EKF speed trimmed mean 측정
  기준: 기존 hold_reference_ekf와 비교
  기준 상승: 1.2초 EKF 평균이 hold_reference_ekf보다 높으면 기준을 올림
  반복: 1.2초 EKF 평균이 기준보다 0.05 m/s 이상 낮으면 recovery 반복
  전환: 기준 대비 trigger 안쪽이면 HOLD 복귀

```

## Height Recovery Mode Notes

### Mode 1: Active Code

- 현재 `dyxel_sync.py`에 구현된 방식이다.
- base가 20mm, 25mm, 30mm, 35mm, 40mm이면 아래 방향으로 `+5mm`, `+10mm`를 측정한다.
- base가 45mm이면 `+10mm` 후보가 55mm가 되어 범위를 벗어나므로 `40mm`, `50mm` 위/아래 후보를 측정한다.
- 후보가 선택되면 그 cycle에서 측정한 선택 후보 EKF 평균 속도를 새 HOLD 기준으로 설정한다.
- 50mm에서 HOLD 또는 POST_RECOVERY_CHECK EKF 평균 속도가 기준값보다 `0.05 m/s` 이상 낮으면 45mm를 측정한다. 45mm가 더 좋으면 45mm로 이동하고, 50mm가 더 좋으면 50mm에 남는다.

### Mode 2: Deferred Design Only

- 아직 코드에 구현하지 않은 보류 설계다.
- 20mm부터 내려가는 전체 recovery를 아래 방향 `+5mm/+10mm` 탐색이 아니라 현재 base 기준 `-5mm/+5mm` 로컬 탐색으로 바꾼다.
- 경계에서는 가능한 후보만 쓴다. 20mm는 25mm만, 25~45mm는 `base - 5mm`와 `base + 5mm`, 50mm는 45mm만 후보가 된다.
- 이 모드를 구현하면 45mm만 따로 위/아래 탐색하는 모드 1 특수 처리는 의미가 작아진다.

## Current Key Assumptions

- 높이 모터는 같은 goal position을 받지 않는다. `down_mm` 목표를 front ID 1과 rear ID 11의 개별 table tick으로 보간해 쓴다.
- front ID 1은 하강량이 커질수록 tick이 증가하고, rear ID 11은 하강량이 커질수록 tick이 감소한다.
- 높이 위치 판단은 front/rear present position을 모두 읽고 목표 대비 더 큰 tick 오차를 사용한다.
- IDLE에서 `/probe/angle`로 바닥 접촉이 처음 감지되면 20mm HOLD 감시를 시작하지 않고 즉시 `+5mm` recovery 후보 측정을 시작한다.
- 바닥 접촉 latch 이후에도 `/probe/angle`은 계속 갱신되는 연속 센서값으로 남으며, 향후 지형/보정 판단에 사용할 수 있다.
- contact 전 rolling traction/EKF 샘플은 로그/진단 context로만 쓰며, 20mm 후보 측정값이나 HOLD 기준값으로 recovery 후보군에 넣지 않는다.
- 높이 FSM의 traction/EKF 배열은 feedback loop가 만든 fresh sample metadata를 통과한 값만 저장한다. `/odometry/filtered` 수신 전 초기값, wheel speed 부족 샘플, 오래된 timestamp, 이미 사용한 sequence는 평균에 들어가지 않는다.
- 첫 contact recovery는 25mm와 30mm 후보를 측정해 선택한다.
- active HOLD/recovery 반복 기준은 traction이 아니라 EKF 평균 속도다. traction은 EKF 동급 후보 tie-break와 진단 로그에 남긴다.
- 모드 1 recovery cycle은 base가 40mm 이하일 때 현재 위치, `+5mm`, `+10mm`를 비교하고, base가 45mm일 때 현재 위치, `40mm`, `50mm`를 비교한다. base가 50mm일 때는 현재 50mm 측정값과 45mm 후보를 비교한다.
- `0.05 m/s` EKF drop 기준은 HOLD와 POST_RECOVERY_CHECK에서 recovery 반복 여부를 결정하는 실험값이다. 이동 위치 선택은 EKF 평균 속도를 먼저 보고, 최고 EKF와 `0.01 m/s` 이내인 후보군 안에서 traction을 비교한다. traction 최고값과 `0.03` 이내인 후보들은 동급으로 보고 더 얕은 `down_mm`를 선택한다.
- 모든 recovery 후보 EKF 속도가 `0.0 m/s`이면 측정 무효로 보고 시작 base 높이로 돌아가며 hold 기준값은 만들지 않는다.
- recovery 후에는 1.2초 EKF speed trimmed mean으로 선택 후보의 기준 EKF 속도와 다시 비교한다. 기준보다 `0.05 m/s` 이상 낮으면 recovery를 반복한다.
- v3 active path에는 `MEASURING`, `MOVING`, `TRACK_DOWN` legacy 상태가 남아 있지 않다.
- traction 판단 평균은 active 경로의 주 기준이 아니라 EKF 동률 후보 tie-break와 진단용 2차 신호로 남긴다.
- 모든 height command는 `20.0~50.0mm`로 제한되며, 50mm 이상은 명령하지 않는다.
- `/height/down_mm`은 table 기반 target lowering height를 그대로 발행한다.
- `/height/target_position`과 `/height/present_position` legacy 토픽은 rear ID 11 값을 담고, front/rear 분리값은 `/height/front/*`, `/height/rear/*` 토픽으로 발행한다.
- heading hold는 직진 명령 중 `/imu/data` yaw를 기준으로만 보정한다. 회전 명령이나 정지 상태에서는 목표 yaw를 지운다.
- 오른쪽 바퀴는 물리 방향 차이를 맞추기 위해 feedback velocity를 반전하고 goal velocity 명령도 부호를 반대로 보낸다.
- probe angle은 odom covariance를 키우지 않는다. 높이 제어 접촉 판단과 진단 로그에만 사용한다.
- current 기반 covariance 후보만 `/odom` X/Yaw covariance에 사용한다.
- AI dataset 로거는 판단을 대신하지 않고 기존 FSM의 action/result를 남긴다. 학습 데이터 수집을 켜려면 실행 환경에서 `TARS_AI_DATASET_LOG=1`을 명시해야 한다.
- dataset 결과값은 action 직후 즉시 정답을 붙이지 않고, 기본 1초 뒤 최신 feedback snapshot과 비교해 만든다. 그래서 recovery 선택이 실제로 EKF speed, traction, current std를 어떻게 바꿨는지 나중에 볼 수 있다.
- `NORMAL_STD = 60.0`은 absolute hard-floor로 남기고, 지형별 baseline은 주행 중 EMA로만 보정한다.
- adaptive baseline이 실제 충격까지 일반 지형으로 먹어버리는지 여부는 `current_mode`, `baseline_updated`, `baseline_reason`, `/odom.twist.covariance[0]` 로그로 다음 실주행에서 확인해야 한다.
