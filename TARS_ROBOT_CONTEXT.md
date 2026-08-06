# TARS Robot Project Context

이 문서는 TARS 갯벌 구조 로봇 프로젝트의 설계 맥락을 유지하기 위한 작업 메모다.
코드를 수정하거나 새 노드를 설계할 때 먼저 이 파일을 읽고, 실제 하드웨어 설계와 충돌하지 않도록 한다.

## Project Goal

TARS 프로젝트는 갯벌에서 고립된 사람을 구조하기 위한 로봇을 개발하는 프로젝트다.
최종 목표는 로봇이 일반 지형, 갯벌 지형, 바다 지형에서 모두 앞으로 이동할 수 있게 만드는 것이다.

지형별 기본 목표는 다음과 같다.

- 일반 지형: 기본 주행 상태. 로봇 시작 시 기본값으로 본다.
- 갯벌 지형: 바퀴가 헛도는 상황에서 바퀴축을 더 아래로 내려, 고정형 바퀴날이 추진력을 얻을 수 있는 뻘 깊이를 찾는다.
- 바다 지형: 로봇이 부력으로 뜬 상태를 가정한다. 전진 추진 방식은 아직 미정이다.
- 비상 상황: 추후 지형 탈출 로직을 별도로 작성할 예정이다.

## Mechanical Assumptions

- 로봇 하부에는 배 형태의 부력/지지 구조가 있다. 이 구조는 갯벌과 물에서 몸체가 쉽게 가라앉지 않도록 돕는다.
- 최종 구동계는 4륜이다.
- 좌측 앞/뒤 바퀴는 같은 속도 명령을 받고, 우측 앞/뒤 바퀴도 같은 속도 명령을 받는다.
- 조향은 좌우 바퀴 그룹의 속도 차이를 이용하는 차동/스키드 조향으로 본다.
- 바퀴날은 고정형이다. 코드에서 날 전개/수납 제어는 필요 없다.
- 이전 단일 축 이동 모터 모델은 기구적으로 4개 바퀴축을 동시에 위아래로 움직이는 장치로 보았다.
- 현재 canonical 주 컨트롤러는 `eclipse_test_controller.py`다(고정높이 45mm·모터 안전 풀세트·기하 0.090/0.4788·setup.py·launch·젯슨 실차 배포). 적응높이/AI 데이터 수집은 `eclipse_ai_controller.py`로 재포팅 완료(로컬 검증, Jetson 미배포) — `eclipse_test_controller`를 상속해 모터 안전을 공유하고 무작위 높이 탐사(20~50mm)로 트랙션·EKF 데이터를 JSONL로 수집한다. `dyxel_sync.py`는 과거 적응높이/AI 데이터 수집 실험 컨트롤러(legacy, 미배포·미등록·미검증)로 참조용으로만 보존한다.
- 현재는 position 값이 커질수록 바퀴축이 아래로 내려간다고 가정한다. 실제 조립 후 방향과 한계값은 반드시 검증해야 한다.
- 도면 파일: `로봇 설계 도면.png`

## Ground Probe Sensor

로봇 전면 하부에는 지면 접촉 판이 있으며, 프로젝트에서는 이 판을 "탐침"이라고 정의한다.
탐침은 갯벌 또는 지면에 닿으면 로봇 몸체 쪽으로 올라가고, 지면이 묽어질수록 아래로 내려간다.
탐침이 최대 변위에 도달하면 현재 위치가 물 또는 매우 묽은 지형일 가능성이 높다고 판단할 수 있다.

탐침 축에는 아두이노로 읽을 각도 센서를 추가한다.
사용 예정 센서는 `SME360AP-05DP-XY`이며 데이터시트 파일은 `1-5_SME360AP-05DP-XY_데이타_쉬트.pdf`다.
이 센서는 비접촉식 0~360도 절대 회전각 엔코더로, 탐침 축이 얼마나 회전했는지 측정하는 용도로 사용한다.
현재는 Analog 출력 방식으로 진행한다.
아두이노 테스트 스케치는 `arduino/probe_sensor/probe_sensor.ino`에 있다.
ROS2 수신 노드는 `src/eclipse_pkg/eclipse_pkg/probe_sensor.py`에 있다.

데이터시트 기준 주요 특징은 다음과 같다.

- 구동 전압: 5V ± 0.5V
- 소비 전류: 약 10mA
- 출력: PWM 또는 Analog 옵션
- 출력 해상도: 최대 12bit
- 측정 범위: 0~360도, 연속 측정
- 방수 등급: IP65
- 핀: VCC, OUT, GND

초기 배선 가정은 다음과 같다.

- VCC: Arduino 5V
- OUT: Arduino A1
- GND: Arduino GND

코드 설계 시 탐침 센서는 특정 각도에서 지형을 딱 나누는 분류기로 사용하지 않는다.
현재 테스트 구조에서는 하부에 장착한 probe 각도로 뻘배 바닥 접촉 순간을 먼저 판정한다.
접촉이 한 번 감지되면 `dyxel_sync.py`는 그 접촉을 latch해서 높낮이 알고리즘 시작 조건으로 사용한다.
접촉 전에는 20mm 위치에서 rolling traction/EKF 샘플만 모으고, 접촉 latch 순간에는 20mm HOLD 판단을 열지 않고 바로 `+5mm` recovery 후보 측정으로 들어간다.
그 이후에도 `/probe/angle`은 계속 갱신되는 연속 센서값으로 유지하며, angle이 contact 범위 밖으로 움직였다는 이유만으로 HOLD/recovery gate를 다시 닫지는 않는다.
탐침 각도는 EKF 기반 실제 속도와 목표/명령 속도의 차이에서 발생한 속도 오차에 연속적으로 영향을 주는 보정 계수로도 사용할 수 있다.
즉, `hard_ground_angle`과 `soft_ground_angle` 사이의 탐침 각도를 0.0~1.0 사이 값으로 정규화하고, 그 값을 속도 오차 보정 gain에 곱하는 방향으로 설계한다.
다른 에이전트가 이 코드를 수정할 때도 탐침을 "지형 라벨 분류기"가 아니라 "각도 기반 연속 속도 보정 입력"으로 이해해야 한다.
정확한 각도 방향, `hard_ground_angle`, `soft_ground_angle`, 보정 gain은 실제 조립 후 아두이노 측정값으로 캘리브레이션해야 한다.

현재 ROS2 토픽은 다음과 같다.

- `/probe/raw`: Arduino ADC 원시값
- `/probe/voltage`: 센서 출력 전압
- `/probe/angle`: 탐침 축 각도
- `/probe/state`: 현재는 디버깅용 단순 상태값이다. 최종 제어 로직에서는 `/probe/angle` 기반 연속 보정 계수를 우선한다.
- `/probe/connected`: ROS2 노드 기준 아두이노 연결 상태
- `/probe/arduino_state`: 아두이노 스케치가 보낸 장치 상태. 지형 판정이 아니라 `OK`, `ERROR` 같은 장치/통신 상태로 본다.

`probe_sensor.py`는 아두이노가 없어도 런치가 죽지 않도록 주기적으로 재연결을 시도한다.
실제 탐침 센서가 도착했으므로 가상 데이터 발행 경로는 제거했고, 노드는 실제 Arduino serial CSV만 읽는다.
최종 속도 보정은 ROS2 노드의 `/probe/state` 임계값 분류가 아니라 `/probe/angle`의 연속값을 기준으로 한다. Arduino 스케치는 측정값과 장치 상태만 전송한다.
현재 probe Arduino firmware는 OUT 선을 `A1`로 읽는다. Jetson의 `/dev/ttyPROBE`에서 `raw,voltage,angle_deg,arduino_state` 형식의 serial 출력과 ROS `/probe/*` 발행을 확인한 상태다.

## Motor ID Plan

현재 `eclipse-ai` 코드 기준의 임시 ID 계획은 다음과 같다.

- 왼쪽 바퀴 모터: `2`, `3`
- 오른쪽 바퀴 모터: `12`, `13`
- front 높이 모터: `1`
- rear 높이 모터: `11`

주의: 이전 v2/초기 설계 메모에는 바퀴 ID `23, 3` / `22, 2`, 바퀴 ID `12~15`, 또는 높이 모터 `16`, `17`이 남아 있을 수 있다. 현재 canonical 주 컨트롤러 `eclipse_test_controller.py`(및 legacy `dyxel_sync.py`) 기준으로는 위 ID가 우선이다.

## Terrain Detection Direction

초기 상태는 일반 지형이다.
이후 자동 판별은 다음 신호를 조합하는 방향이 적합하다.

- `/cmd_vel` 명령 속도 대비 `/odometry/filtered` 실제 속도 저하
- wheel odometry와 GPS/EKF 속도 차이
- 모터 전류 증가 또는 전류 변동성 증가
- 탐침 각도 변화와 최대 변위 여부
- 일정 시간 이상 미끄러짐이 지속되는지 여부

갯벌 판단의 핵심은 "바퀴가 빠르게 돌지만 실제 이동 속도가 안 나오는 상태"다.
이 상태가 감지되면 바퀴축을 낮춰 최적 추진층을 찾는 로직으로 넘어간다.
물 판단은 탐침이 최대 변위에 가까운지, 바퀴/속도 신호가 지면 접촉을 잃은 상태와 맞는지 함께 확인하는 방향이 좋다.

## Sensor Fusion Notes

현재 센서 구성은 대략 다음 흐름이다.

- `eclipse_test_controller.py`(canonical 주 컨트롤러, 고정높이 45mm·모터 안전 풀세트): 바퀴 모터 제어, wheel odometry 발행, 모터 전류 발행. `dyxel_sync.py`는 과거 적응높이/AI 데이터 수집 실험 산물(legacy, 미배포·미검증)이다.
- `GPS_node.py`: NGII VRS NTRIP RTCM 수신/주입, UBX NAV-PVT/NAV-STATUS와 NMEA GGA 파싱, `/gps/fix`와 `/gps/vel` 발행
- `iahrs.py`: IMU yaw rate와 quaternion orientation 데이터 발행
- `robot_localization`: wheel odometry, GPS, IMU를 융합해 `/odometry/filtered` 발행
- 적응높이/AI 데이터 수집은 `eclipse_ai_controller.py`로 재포팅 완료(로컬 검증, Jetson 미배포). `eclipse_test_controller` 상속·모터안전 공유·무작위 높이 탐사(20~50mm)·JSONL 로깅(env-gated `TARS_AI_DATASET_LOG=1`). `dyxel_sync.py`는 직접 부활하지 않는다.

일반 지형 측정에서도 IMU 속도 드리프트가 크게 나타났다.
따라서 IMU 선가속도 기반 속도는 주행 판단 기준으로 강하게 믿지 않는 것이 좋다.
현재 운용 기준에서 IMU는 속도 추정용이 아니라 자세 보조, 특히 EKF용 yaw angular velocity와 직진 보정용 yaw orientation 용도로 사용한다.
`/imu/velocity`는 기본 런치/PlotJuggler 경로에서 제거했고, EKF는 `/imu/data`의 yaw rate만 융합한다.
`linear_acceleration` 값은 `/imu/data` 메시지에 남을 수 있지만 EKF 융합 대상은 아니다.

GPS는 `GPS_node.py`에서 RTK Fixed가 잡히는 것으로 확인되었다.
현재 GPS 노드는 NTRIP 기능을 내부에서 처리한다.

## Current Code Map

- `src/eclipse_pkg/eclipse_pkg/dyxel_sync.py`(legacy, 미배포·미검증)
  - 현재는 4륜 차동/스키드 조향 기준이다.
  - 왼쪽 바퀴 그룹은 ID `2`, `3`, 오른쪽 바퀴 그룹은 ID `12`, `13`을 사용한다.
  - canonical 주 컨트롤러 `eclipse_test_controller.py`는 지름 180mm 바퀴 기준 `WHEEL_COMMAND_RADIUS = 0.090`, `WHEEL_ODOM_RADIUS = 0.090`을 사용한다(출처 `eclipse_test_config.py`). 모터축 24T 기어가 바퀴축 30T 기어를 구동하므로 `MOTOR_TO_WHEEL_SPEED_RATIO = 0.8`을 명령/odom 변환에 반영한다. legacy `dyxel_sync.py`는 스테일 기하(0.08/0.4555)를 그대로 둔 채 보존만 한다.
  - `/cmd_vel`을 받아 바퀴 속도를 계산하고 `/odom`, `/present_current`를 발행한다.
  - `PresentCurrent` 메시지는 아직 2필드 구조이므로 좌/우 바퀴 그룹 평균 전류를 발행한다.
  - 높이 모터는 front `ID 1`, rear `ID 11`이며, `20.0~50.0mm` 하강량을 front/rear tick table로 각각 변환해 제어한다.
  - active 높이 경로는 `/probe/angle` 기반 뻘배 바닥 접촉 latch를 gate로 삼는다. contact 전 20mm에서는 rolling traction/EKF 샘플만 모으고, contact latch 순간 20mm HOLD 판단 없이 `+5mm` recovery 후보로 이동한다. 일반 HOLD/post-check recovery는 mode 1에서 base가 40mm 이하이면 현재/base, `+5mm`, `+10mm` 후보를 비교한다. contact 직후 첫 recovery만 base 20mm 후보를 제외하고 25mm/30mm를 측정한다. base가 45mm이면 55mm가 불가능하므로 40mm/50mm 위아래 후보를 비교한다. 후보 선택과 HOLD/post-check 반복 판단은 EKF 평균 속도를 우선하며, traction은 EKF 동급 후보 tie-break와 진단 로그에 남긴다. 선택 후보의 EKF 평균 속도를 새 HOLD 기준으로 설정하고, 이후 HOLD 또는 `POST_RECOVERY_CHECK` 평균 EKF 속도가 기준보다 `0.05 m/s` 이상 낮아지면 recovery를 반복한다.

- `src/eclipse_pkg/eclipse_pkg/GPS_node.py`
  - 새 GPS 노드다.
  - `RTS2.ngii.go.kr` NGII VRS NTRIP 서버에서 RTCM 보정 데이터를 받아 GPS 모듈에 직접 주입한다.
  - UBX `NAV-PVT`, UBX `NAV-STATUS`, NMEA `GGA`를 파싱해 RTK 상태를 진단한다.
  - VRS 서버에 GPS 수신기의 GGA 문장을 주기적으로 되돌려 보낸다.
  - `/gps/fix`, `/gps/vel`을 발행한다.

- `src/eclipse_pkg/eclipse_pkg/probe_sensor.py`
  - 아두이노가 보내는 탐침 센서 CSV를 읽는 ROS2 노드다.
  - 아두이노 출력 형식은 `raw,voltage,angle_deg,arduino_state`다.
  - `/probe/raw`, `/probe/voltage`, `/probe/angle`, `/probe/state`, `/probe/connected`, `/probe/arduino_state`를 발행한다.
  - 실제 Arduino serial 입력이 없으면 주기적으로 재연결을 시도한다.

- `src/eclipse_pkg/eclipse_pkg/gamepad_drive.py`, `src/eclipse_pkg/eclipse_pkg/drive_control.py`
  - `/joy`를 안전 게이트가 적용된 `/cmd_vel`, `/drive/state`, `/drive/height_allowed`, `/drive/height_step_mm`로 바꾸는 수동운전 경로다.
  - 2026-07-05 `/joy` 실측 mapping에서 `button_stop = 0`, `button_speed_up = 1`, `button_speed_down = 2`, `button_speed_reset = 3`, `button_speed_mode = 7`, `button_deadman = 10`을 사용한다.
  - 속도 버튼은 목표 선속도를 한 번 누를 때마다 `0.02 m/s`씩 조정한다. 실제 `/cmd_vel` 출력은 기존 가속/감속 제한을 통과하므로 목표값까지 부드럽게 따라간다.
  - D-pad 상하는 `axis_height_step = 7` 기준으로 위쪽 `-5.0 mm`, 아래쪽 `+5.0 mm` 높이 step을 한 번 발행한다.
  - deadman이 풀리거나 stop/brake/disable/timeout 조건이 들어오면 버튼식 목표 속도도 0으로 리셋한다.

- `src/eclipse_pkg/launch/description.launch.py`
  - 새 런치 경로에서는 `gps_node`를 사용한다.
  - 기존 `ntrip_client` 노드와 기존 `gps` 노드는 제거했다.
  - 기본값은 기존 keyboard teleop 유지다. 게임패드 운용 시 `enable_gamepad_drive:=true enable_joy_node:=true enable_keyboard_teleop:=false`를 함께 넘긴다.

## Open Questions

- 바다 지형에서 떠 있는 상태의 추진 방식은 아직 미정이다.
- 4륜 각 바퀴 모터의 실제 물리 배치와 회전 방향은 하드웨어 조립 후 확인해야 한다.
- front/rear 높이 모터의 position 방향과 안전 한계값은 실제 기구에서 계속 검증해야 한다.
- 탐침 각도 센서의 실제 출력 옵션이 PWM인지 Analog인지 확인해야 한다.
- 탐침 각도에서 `hard_ground_angle`, `soft_ground_angle`, 각도 증가 방향을 실험 데이터로 캘리브레이션해야 한다.
- 탐침 기반 속도 보정 gain과 속도 오차 계산 방식은 실험 데이터 기반으로 조정해야 한다.

## Experimental Values To Determine

이 섹션은 `src/eclipse_pkg` 내부 파일을 기준으로, 실제 주행/센서 실험을 통해 확정해야 하는 값을 모은 것이다.
`__pycache__`의 `.pyc` 파일은 생성된 바이트코드이므로 실험값 원천에서 제외한다.
아래 값들은 코드에 이미 들어 있거나 설정 파일에 노출된 값이며, 확정 전까지는 하드웨어 기준값이 아니라 실험 후보값으로 본다.

### Dynamixel Wheel Control

출처: `src/eclipse_pkg/eclipse_pkg/eclipse_test_config.py`(canonical). legacy `dyxel_sync.py`/`dyxel_sync_config.py`는 스테일 기하(0.4555/0.08)를 참조용으로 보존한다.

- 바퀴 모터 포트 `DEVICENAME = /dev/wttyOPENCM`: OpenCM udev symlink 기준이다. 현재 확인된 실제 커널 노드는 `/dev/ttyACM0`이지만, 코드에서는 안정적인 symlink를 사용한다.
- 통신 속도 `BAUDRATE = 1000000`: 연결 안정성, 패킷 손실 여부를 실제 배선 길이와 허브 구성에서 확인해야 한다.
- 바퀴 모터 ID `DXL_LEFT_IDS = (2, 3)`, `DXL_RIGHT_IDS = (12, 13)`: 실제 좌/우/전/후 배치와 코드의 좌우 그룹이 일치하는지 확인해야 한다.
- 오른쪽 바퀴 명령/피드백 부호: 코드에서는 오른쪽 그룹 명령을 음수로 보내고, 오른쪽 피드백을 반전해서 읽는다. 실제 전진 명령에서 네 바퀴가 모두 전진 방향으로 도는지 확인해야 한다.
- 바퀴 명령 반지름 `WHEEL_COMMAND_RADIUS = 0.090`: 지름 180mm 바퀴의 목표 속도 변환값이다(canonical 실차 기준).
- 바퀴 odometry 반지름 `WHEEL_ODOM_RADIUS = 0.090`: 지름 180mm 바퀴에서 present velocity를 실제 wheel odometry 속도로 변환하기 위한 값이다(canonical 실차 기준).
- 모터-바퀴축 속도비 `MOTOR_TO_WHEEL_SPEED_RATIO = 24 / 30 = 0.8`: goal velocity 명령은 이 값으로 나누어 모터 속도로 변환하고, odometry는 Dynamixel present velocity에 이 값을 곱해 바퀴축 속도로 변환한다.
- 좌우 바퀴 간격 `WHEEL_SEPARATION = 0.4788`: 실차 기준 좌우 바퀴 중심 간 거리 478.8 mm 기준이다.
- Dynamixel 속도 단위 `VELOCITY_UNIT_RPM = 0.229`: 사용 모터 모델이 이 단위를 쓰는지 최종 확인해야 한다.
- Dynamixel 전류 단위 `CURRENT_UNIT_MA = 2.69`: 사용 모터 모델의 control table 기준과 일치하는지 확인해야 한다.

### Dynamixel Internal Velocity PI

출처: `src/eclipse_pkg/eclipse_pkg/dyxel_sync.py`

- Velocity I Gain 기본값 `DEFAULT_VELOCITY_I_GAIN = 1920`: 갯벌 주행에서 헛돎, 응답 지연, 진동을 보며 조정해야 한다.
- Velocity P Gain 기본값 `DEFAULT_VELOCITY_P_GAIN = 100`: 갯벌 주행에서 목표 속도 추종성과 떨림을 보며 조정해야 한다.
- Gain 쓰기 주소 `ADDR_VELOCITY_I_GAIN = 76`, `ADDR_VELOCITY_P_GAIN = 78`, 길이 `LEN_VELOCITY_GAINS = 4`: 주소는 X-series 기준으로 작성되어 있으므로 실제 모터 모델 control table과 일치하는지 확인해야 한다.
- 현재 구조는 시작 시 GroupSyncWrite로 모든 바퀴 모터에 PI gain을 한 번 적용한다. 주행 중 gain 변경이 필요할지는 실험 결과로만 판단한다.

### Wheel Odometry And Current-Based Covariance

출처: `src/eclipse_pkg/eclipse_pkg/dyxel_sync.py`, `src/eclipse_pkg/config/ekf.yaml`

- 제어 루프 주기 `CONTROL_DT = 0.09`: 실제 통신 지연과 ROS 타이머 주기 흔들림을 로그로 확인해야 한다.
- 전류 표준편차 버퍼 `BUFFER_SIZE = 10`: 갯벌에서 슬립을 너무 늦게/빠르게 감지하지 않는지 확인해야 한다.
- 기본 twist covariance `BASE_COV = 0.0018`: 최근 fixed-height `test-2` 실험 기준에 맞춘 `/odom` 기본 twist covariance다.
- GPS-good wheel covariance floor `GPS_GOOD_WHEEL_ODOM_COV = 0.015`: RTK fix와 GPS velocity가 최신일 때 wheel odom 전진 속도 covariance가 너무 낮게 유지되지 않도록 하는 하한값이다.
- GPS pose covariance floor `GPS_POSE_COVARIANCE_FLOOR = 0.004`: `navsat_transform_node`의 GPS pose covariance가 과도하게 낮게 들어오는 것을 막기 위해 `/odometry/gps_raw`를 보정해 `/odometry/gps`로 다시 발행한다.
- 정상 전류 흔들림 기준 `NORMAL_STD = 60.0`: 최근 fixed-height `test-2` 실험 기준을 반영한 current std fallback 기준이다.
- 학습 baseline margin `CURRENT_BASELINE_MARGIN = 1.5`: 현재 지형 baseline 대비 이 비율을 넘을 때 current event 후보로 본다.
- 연속 지형 covariance cap `CONTINUOUS_TERRAIN_MAX_COV = 0.5`: 지속적인 current vibration에서 wheel odom을 완전히 버리지 않으면서 영향도를 낮추기 위한 현재 추천값이다.
- 공분산 증가 계수 `COV_GAIN = 5.0`, 상한 `MAX_COV = 99.0`: shock 상황에서 EKF가 wheel odometry를 충분히 낮게 신뢰하도록 current std 초과량을 covariance 증가량으로 변환한다.
- `ekf.yaml`의 `odom0_mahalanobis_threshold = 3.0`, `imu0_mahalanobis_threshold = 3.0`, `odom1_mahalanobis_threshold = 3.0`: 실제 GPS 튐/IMU 튐/바퀴 슬립에서 데이터가 과하게 버려지거나 과하게 통과되지 않는지 확인해야 한다.
- `ekf.yaml`의 `process_noise_covariance`: 현재 값은 분석 결과 기반으로 보이나, 실제 갯벌 주행 로그로 x/y/vx/vy/yaw 계열 값을 다시 검증해야 한다.

### Height Control And Mudflat Search

출처: `src/eclipse_pkg/eclipse_pkg/dyxel_sync.py`

- 높이 모터 ID: front `DXL_HEIGHT_FRONT_ID = 1`, rear `DXL_HEIGHT_REAR_ID = 11`.
- 높이 모터 제어 모드 `POSITION_CONTROL_MODE = 3`: 실제 모터와 기구가 위치 제어 모드에서 필요한 토크/속도를 내는지 확인해야 한다.
- 높이 위치 범위 `POS_MIN = 0`, `POS_MAX = 4095`, 홈 `POS_HOME = 0`: 전체 Dynamixel tick 범위다. 실제 goal position은 ID별 안정 limit인 front `836~1407`, rear `2671~2845` 안으로 다시 clamp된다.
- 하강량 table `HEIGHT_POSITION_TABLE`: `20.0~50.0mm` 하강량을 front/rear tick으로 변환한다.
- 초기 하강량 `HEIGHT_INITIAL_DOWN_MM = 20.0`: 시작과 reset/shutdown 시 table의 20mm 위치로 복귀한다.
- 현재 height table:
  - `20.0mm`: front `883`, rear `2938`
  - `25.0mm`: front `944`, rear `2923`
  - `30.0mm`: front `1019`, rear `2908`
  - `35.0mm`: front `1129`, rear `2897`
  - `40.0mm`: front `1207`, rear `2866`
  - `45.0mm`: front `1325`, rear `2836`
  - `50.0mm`: front `1465`, rear `2808`
- 현재 ID별 limit에서는 `45.0mm` 목표는 front/rear 모두 limit 안에 들어간다. `50.0mm`의 front table 값 `1465`는 front max `1407`을 넘으므로, limit을 바꾸기 전에는 front goal이 `1407`로 clamp된다.
- 위치별 측정 시간 `MEASURE_TIME = 1.0`: recovery 후보 한 높이에서 traction 평균을 측정하는 시간이다. 실제 속도 안정화 시간이 1초로 충분한지 확인해야 한다.
- 주행 시작 기준 `MIN_CMD_VEL = 0.05`: 낮은 속도 명령에서 탐색이 불필요하게 시작/중단되지 않는지 확인해야 한다.
- HOLD 측정 시간 `HEIGHT_HOLD_CHECK_TIME = 1.0`, recovery 후 확인 시간 `HEIGHT_POST_RECOVERY_CHECK_TIME = 1.2`: EKF speed 판단 window로 충분한지 실험으로 확인해야 한다.
- recovery 후보 간격 `HEIGHT_RECOVERY_STEP_MM = 5.0`, 후보 수 `HEIGHT_RECOVERY_MAX_STEPS = 2`: mode 1의 현재/base, `+5mm`, `+10mm` 비교, 45mm의 40mm/50mm 경계 탐색, 50mm의 45mm 재측정이 갯벌 조건에 충분한지 검증해야 한다.
- EKF speed 저하 기준 `HEIGHT_EKF_SPEED_DROP_DELTA = 0.05 m/s`: HOLD와 POST_RECOVERY_CHECK에서 기준 EKF 속도보다 이 값 이상 낮아질 때 recovery를 반복하는 실험 후보값이다.
- active 경로는 `/probe/angle`로 뻘배 바닥 접촉이 처음 감지되어 latch되면 20mm traction window를 열지 않고 바로 `+5mm` recovery 후보 측정으로 들어간다. 이후 HOLD에서는 기준 EKF 속도 대비 저하가 확인될 때 recovery cycle로 들어간다.
### Probe Sensor Calibration

출처: `src/eclipse_pkg/eclipse_pkg/probe_sensor.py`, `src/eclipse_pkg/config/probe_sensor.yaml`

- 탐침 포트 `port = /dev/ttyPROBE`: 실제 udev 이름과 연결 안정성을 확인해야 한다.
- 탐침 baudrate `115200`: Arduino 스케치와 ROS 노드 설정이 일치해야 한다.
- 시리얼 timeout `serial_timeout = 0.02`, publish 주기 `timer_period = 0.05`, 재연결 주기 `reconnect_period = 2.0`: 실제 Arduino 출력 주기와 통신 끊김 상황에서 적절한지 확인해야 한다.
- 탐침 토픽 prefix `/probe`: `dyxel_sync.py`는 `/probe/angle`을 구독하므로 prefix 변경 시 함께 맞춰야 한다.
- 지면 분류 기준 `ground_max_deg = 25.0`, `mudflat_max_deg = 70.0`, `water_min_deg = 100.0`: 현재 분류용 후보값이며 실제 탐침 각도 로그로 다시 정해야 한다.
- 접촉 감지 기준 `PROBE_CONTACT_ANGLE = 0.0`, 허용 오차 `PROBE_CONTACT_TOLERANCE = 3.0`: `dyxel_sync.py`가 `/probe/angle`로 뻘배 바닥 접촉을 latch하는 기준이므로 실험으로 확정해야 한다.

### GPS, NTRIP, And NavSat Transform

출처: `src/eclipse_pkg/eclipse_pkg/GPS_node.py`, `src/eclipse_pkg/config/navsat_transform_node.yaml`, `src/eclipse_pkg/launch/description.launch.py`

- 새 GPS 노드 포트 `port = /dev/ttyGPS`, baudrate `38400`: `description.launch.py`와 `GPS_node.py` 기본값 기준이다. 실제 GPS 모듈 설정과 맞는지 확인해야 한다.
- NTRIP 서버 `RTS2.ngii.go.kr`, 포트 `2101`, mountpoint `VRS-RTCM32`: NGII VRS 기준이다. 현장 위치와 계정 권한에 맞는 mountpoint인지 확인해야 한다.
- NTRIP 계정 파라미터 `ntrip_user = tars260223`, `ntrip_pass = ngii`: 현재 실험 기본값으로 코드와 launch에 들어 있다.
- VRS용 GGA 전송 주기 `gga_interval = 1.0`: NMEA GGA가 수신되어야 VRS 서버로 위치 문장을 되돌려 보낼 수 있다.
- GPS frame은 `gps_link`다. `base_link -> gps_link` static transform은 `x=0.2896`, `y=0.045`, `z=0.0`, `rpy=0 0 0`이다.
- `navsat_transform_node.yaml`의 `magnetic_declination_radians = 0.1396`: 실험 지역 기준 자기 편각과 맞는지 확인해야 한다.
- `yaw_offset = 0.0`: 실제 로봇 전방, GPS heading, EKF heading 정렬 상태를 보고 조정해야 한다.
- `frequency = 30.0`: EKF/navsat 처리 주기가 센서 입력률과 맞는지 확인해야 한다.

### IMU Attitude Aid

출처: `src/eclipse_pkg/eclipse_pkg/iahrs.py`, `src/eclipse_pkg/config/ekf.yaml`, `src/eclipse_pkg/launch/description.launch.py`

- IMU 포트 `/dev/ttyIMU`, baudrate `115200`: 실제 udev 이름과 센서 설정값이 맞는지 확인해야 한다.
- IMU frame은 `imu_link`다. `base_link -> imu_link` static transform은 `x=0.2853`, `y=0.0`, `z=0.0`, `rpy=0 0 0`이다.
- IMU 설정 명령 `al=5`, `av=1.0`, `zv=0.1`, `sd=0x00A8`, `sp=100`, `c=5`: IAHRS 장치 매뉴얼과 실측 출력 형식에 맞는지 확인해야 한다.
- IMU 타이머 주기 `0.01`: 실제 센서 출력률과 ROS 처리 부하를 확인해야 한다.
- EMA 필터 계수 `alpha = 0.2`: 가속도 응답성과 노이즈 사이의 균형을 실험으로 조정해야 한다.
- IMU 속도 추정과 `/imu/velocity` 발행은 현재 운용 경로에서 제거했다.
- GPS 기반 IMU 속도 드리프트 감지는 제거했다. 속도 판단은 wheel odometry, GPS, EKF 결과를 중심으로 본다.
- `ekf.yaml`의 `imu0_config`는 yaw angular velocity만 true로 두고, linear acceleration은 false로 둔다.
- 기본 IMU 공분산 `BASE_AV_COV = [4.99e-04, 8.86e-04, 1.65e-04]`, `BASE_LA_COV = [2.14e-02, 5.92e-03, 1.70e-02]`: 실험 로그 기반으로 EKF 결과가 안정적인지 검증해야 한다.
- iAHRS 매뉴얼 기준 quaternion 출력이 확인되어 `/imu/data.orientation`에 반영한다. 실제 출력 순서와 yaw 안정성은 실측으로 확인해야 한다.

### URDF And Launch Geometry

출처: `src/eclipse_pkg/urdf/robot.urdf`, `src/eclipse_pkg/launch/description.launch.py`

- URDF 바퀴 반지름 `0.090`: 현재 시각 모델, command radius, odometry radius가 모두 지름 180mm 바퀴 기준으로 맞춰져 있다(canonical 실차 기준). 실제 모터축과 바퀴축 사이의 24:30 기어비는 `MOTOR_TO_WHEEL_SPEED_RATIO`로 별도 반영한다.
- URDF 좌/우 바퀴 위치 `y = ±0.2394`: `eclipse_test_config.py`의 `WHEEL_SEPARATION = 0.4788`에 맞춘 시각 모델 기준이다(canonical 실차 기준).
- `base_link`는 뻘배 중심을 기준으로 잡고, 센서 높이는 모두 같은 높이로 보아 static TF의 z를 0으로 둔다.
- `base_footprint -> base_link` 높이 `0.090`과 `base_link` visual 크기 `0.2 0.2 0.1`은 URDF 시각 모델에만 남아 있으며, 현재 launch는 `base_footprint` TF를 발행하지 않는다.
- 카메라 링크 위치 `0.1 0 0.05`: 실제 카메라를 쓰는 경우 장착 위치를 다시 측정해야 한다.

### Package And Launch Selection

출처: `src/eclipse_pkg/setup.py`, `src/eclipse_pkg/launch/description.launch.py`

- `description.launch.py`에서 실행되는 주요 노드는 `gps_node`, `iahrs`, `ekf_node`, `navsat_transform_node`, `dyxel_sync`, `probe_sensor`, `plotjuggler`, `teleop`이다.
- `setup.py`에는 `linear`, `gps` entry point가 남아 있다. 기본 런치에서 쓰는 노드와 실험 실행 명령이 어긋나지 않도록 주의해야 한다.
- `probe_sensor.yaml`은 실제 Arduino probe sensor용 설정 파일이다.

## Latest iAHRS / Heading Hold Update

This section supersedes older IMU notes that describe `/imu/data` as orientation-free.

- Manual checked: `IAHRS_manual_rb_sda_ob_v_dn_2.0.1_210607.pdf`.
- iAHRS Sync data bitmask now uses `sd=0x00A8`.
- `sd=0x00A8` means `Gyro(0x0008) + Accel-g(0x0020) + Quaternion(0x0080)`.
- Expected sync value order is gyro xyz, gravity-removed acceleration xyz, then quaternion `(r, v0, v1, v2)`.
- ROS `Imu.orientation` stores the same quaternion as `x=v0`, `y=v1`, `z=v2`, `w=r`.
- `iahrs.py` still publishes angular velocity, so `ekf.yaml` can keep yaw angular velocity fusion unchanged.
- EKF still does not fuse IMU linear acceleration.
- EKF does not yet fuse IMU yaw orientation by default. That should wait until yaw stability is checked around motors, frame metal, and field wiring.
- `dyxel_sync.py` now subscribes to `/imu/data`, converts quaternion to yaw, and uses it only for straight-driving heading hold.
- Heading hold starts only when `cmd_v` is high enough and `abs(cmd_w)` is below the straight-driving threshold.
- If the user commands rotation, the stored heading target is cleared and a new target is locked after the robot returns to straight driving.
- Experimental values added in `dyxel_sync.py`: `HEADING_HOLD_CMD_W_THRESHOLD = 0.02`, `HEADING_HOLD_KP = 0.8`, `HEADING_HOLD_MAX_W = 0.3`.
- Experimental value added in `iahrs.py`: `BASE_ORI_COV = [1.0e-02, 1.0e-02, 5.0e-02]`.
- `sp=100` remains a 100 ms iAHRS sync period; if heading correction feels delayed, this period should be tested against communication stability.

## Development Reminders

- 하드웨어 ID를 바꿀 때는 바퀴 모터와 front/rear 높이 모터 ID 충돌을 먼저 확인한다.
- 갯벌 로직에서 wheel odometry만 믿으면 안 된다. 실제 이동 판단은 GPS/EKF 속도를 우선한다.
- IMU 속도와 가속도 기반 속도 추정은 제어 판단의 주 신호로 쓰지 않는다.
- IMU는 EKF에서 yaw angular velocity 중심으로만 사용한다.
- 새 GPS 노드는 `/gps/fix`를 기본 발행 토픽으로 유지해야 EKF 설정과 연결된다.
- 설계가 바뀌면 이 문서를 먼저 업데이트해서 코드 수정 방향과 맞춘다.
