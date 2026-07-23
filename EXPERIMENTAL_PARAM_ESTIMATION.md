# Experimental Parameter Estimation

이 문서는 `scripts/estimate_experimental_params.py`로 로봇 실험값을 추정하는 절차를 정리한다.
목표는 실험값을 감으로 늘리는 것이 아니라, rosbag 로그에서 후보값과 근거를 반복적으로 뽑아 관리하는 것이다.

## Core Rule

컨트롤러는 주행 중에 실험값을 학습하지 않는다.

```text
rosbag 기록
-> 오프라인 추정 스크립트 실행
-> YAML/Markdown 리포트 확인
-> 반복 실험으로 값 비교
-> 충분히 안정적인 값만 코드 또는 ROS parameter에 반영
```

## Current Estimator

스크립트:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/estimate_experimental_params.py --bag <bag_uri_or_db3>
```

기본 모드는 `odom_cov`다. 전체 모드 확인:

```bash
python3 scripts/estimate_experimental_params.py --help
```

## Local Web Analyzer

터미널에서 같은 명령을 반복 실행하고 YAML을 복사하는 대신, 로컬 웹페이지로 rosbag
분석을 실행할 수 있다. 이 웹 도구는 새 분석식을 만들지 않고
`scripts/estimate_experimental_params.py`를 backend로 호출한 뒤 추천값만 카드로
정리한다.

실행:

```bash
cd /home/lee/eclipse-v3
python3 scripts/experimental_param_web.py --host 127.0.0.1 --port 8765
```

브라우저:

```text
http://127.0.0.1:8765
```

지원 입력:

```text
rosbag folder path
.db3 path
mode
scenario
distance_m
elapsed_sec
```

`.db3`만 단독으로는 ROS2 rosbag topic/type 정보를 안정적으로 확인할 수 없으므로,
같은 폴더에 `metadata.yaml`이 없으면 웹 도구는 분석을 실행하지 않고 명확한 오류를
보여준다. `.db3` 파일 옆에 `metadata.yaml`이 있으면 rosbag 폴더를 분석 대상으로
사용한다.

스톱워치 기반 실제 속도는 다음 두 방식으로 넣을 수 있다.

1. UI에서 `elapsed_sec`를 직접 입력한다.
2. rosbag 폴더 바로 아래에 양수 소수 이름의 하위 폴더를 하나 만든다.

예:

```text
rosbag2_2026_07_06-22_41_14/
  metadata.yaml
  rosbag2_2026_07_06-22_41_14_0.db3
  3.59/
```

이 경우 웹 도구는 `3.59`를 자동으로 `elapsed_sec` 후보로 읽는다. `distance_m`의 기본
의도는 현재 0.5m 직진 stopwatch 실험에 맞춘 `0.5`다.

주요 표시 카드:

```text
manual_reference_status
manual_reference_speed_mps
base_cov_candidate_from_manual_reference
normal_current_std
gps_velocity_speed_variance
continuous_max_cov_candidate
cov_gain_candidate_low_confidence
wheel_odom_median_error_mps
ekf_median_error_mps
```

추천값을 만들 sample이 부족하면 카드에 `값 없음`과
`manual_reference_status=insufficient_drive_samples`가 표시된다. 이 경우 rosbag은
분석 실행 자체는 성공했지만, 해당 mode의 튜닝 근거로 쓰기에는 부족한 run으로 본다.

API 확인 예:

```bash
curl -s http://127.0.0.1:8765/api/health

curl -s 'http://127.0.0.1:8765/api/detect-elapsed?bag_path=/home/lee/eclipse-v3/rosbag2_2026_07_06-22_41_14'

curl -s http://127.0.0.1:8765/api/analyze \
  -H 'Content-Type: application/json' \
  -d '{
    "bag_path": "/home/lee/eclipse-v3/rosbag2_2026_07_06-22_41_14",
    "mode": "odom_cov",
    "scenario": "normal",
    "distance_m": 0.5,
    "auto_detect_elapsed": true
  }'
```

2026-07-06 검증에 사용한 0.5m stopwatch rosbag:

| rosbag | detected elapsed_sec | note |
|---|---:|---|
| `rosbag2_2026_07_06-22_41_14` | `3.59` | recommendation cards shown |
| `rosbag2_2026_07_06-22_41_42` | `3.59` | recommendation cards shown |
| `rosbag2_2026_07_06-22_42_06` | `3.39` | `insufficient_drive_samples` |
| `rosbag2_2026_07_06-22_43_01` | `3.53` | recommendation cards shown |
| `rosbag2_2026_07_06-22_44_02` | `3.39` | recommendation cards shown |

모드 목록:

```text
odom_cov: dyxel_sync.py의 /odom covariance, current_std, traction_efficiency, slip 후보 추정
probe: /probe/angle만으로 hard/soft/contact angle 후보 추정
height: 높이 제어 실험값 추정 계획과 필요한 추가 토픽 출력
heading: heading hold gain 추정 계획과 필요한 추가 토픽 출력
imu: /imu/data에서 IMU measurement covariance 후보 추정
gps: /gps/fix, /gps/vel, /odometry/gps_velocity에서 GPS measurement covariance 후보 추정
ekf_process: /odom과 GPS/IMU/EKF residual로 EKF process_noise_covariance 후보 추정
reference_speed: 선택 진단용 수동 marker 속도와 wheel/EKF/GPS 속도 비교
all: 모든 모드 리포트를 한 번에 출력
```

기본 입력 토픽:

```text
/cmd_vel
/present_current
/odom
/odometry/filtered
/probe/angle
```

`/cmd_vel`은 연속 발행 토픽이 아니라 마지막 명령이 유지되는 명령 이벤트로 처리한다.
스크립트는 `/cmd_vel`을 선형 보간하지 않고 zero-order hold로 해석한다.
첫 `/cmd_vel` 메시지 이전 구간은 명령을 알 수 없는 구간으로 보고 기본 분석에서 제외한다.

프로브가 아직 조립되지 않은 상태에서는 `odom_cov` 분석에서 `/probe/angle`이 없어도 된다.
이 경우 probe angle 관련 통계와 추천값만 `unknown`으로 남는다.

`all`, `heading`, `imu`, `gps` 모드는 추가로 아래 토픽을 확인한다.

```text
/imu/data
/gps/fix
/gps/vel
/odometry/gps
/odometry/gps_velocity
```

`reference_speed`는 선택 진단 모드에서만 수동 기준선 marker를 사용한다.

```text
/reference/marker
```

주요 출력:

```text
current_std 통계
traction_efficiency 통계
slip_ratio 통계
probe_angle 통계
slip_cov_scale 후보
```

## Covariance Tuning Order

공분산 추정은 아래 순서로 한다. 앞 단계가 흔들리면 뒤 단계의 residual이 다른 원인을 대신 설명하게 된다.

```text
1. 고정 wheel geometry와 정상 주행 bag 확인
2. wheel odom measurement covariance의 BASE_COV/NORMAL_STD 후보 확인
3. IMU/GPS 원자료 measurement covariance 후보 확인
4. EKF process_noise_covariance 후보 확인
5. 선택적으로 marker 기반 speed sanity check 수행
6. Mahalanobis threshold는 마지막에 residual reject 증상으로만 조정
7. height FSM이 보는 EKF speed 안정성 재확인
```

### 1. wheel geometry와 정상 주행 bag

먼저 정상 노면 직진 bag의 실험 조건이 고정되어 있는지 확인한다.

이 단계에서 확인할 것:

```text
WHEEL_ODOM_RADIUS, WHEEL_SEPARATION은 bag metadata의 고정 기구값과 일치하는지
wheel shape, fixed height, command, 지면 조건이 기록되어 있는지
GPS velocity와 EKF speed가 같은 구간에서 publish되는지
```

`WHEEL_ODOM_RADIUS`는 추정하지 않는다. 실제 기구 치수로 고정한 뒤, 속도 신호가 이상하게 흔들릴 때만 marker 기반 `reference_speed` mode로 sanity check를 수행한다.

### 2. wheel odom measurement covariance

`odom_cov`로 정상 노면의 wheel odom 입력 covariance를 먼저 본다. 이 단계에서 `BASE_COV`와 `NORMAL_STD`의 첫 후보를 만든다.

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode odom_cov \
  --scenario normal \
  --drive-source cmd_hold \
  --output-md estimates/02_odom_cov.md
```

0.5m 구간을 스톱워치로 잰 경우에는 rosbag을 읽은 뒤 터미널에서 통과 시간을 입력해
wheel odom, EKF speed, GPS velocity의 기준속도 오차 후보를 함께 볼 수 있다.
사람이 누르는 스톱워치 값은 기본 `±0.1s` 오차 범위로 해석한다.

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode odom_cov \
  --scenario normal \
  --drive-source cmd_hold \
  --prompt-manual-reference \
  --output-md estimates/02_odom_cov.md
```

입력값은 속도가 아니라 `0.5m`를 지나간 시간이다. 예를 들어 `4.0`을 입력하면
기준속도는 `0.5 / 4.0 = 0.125 m/s`로 계산된다. 자동 실행에서는
`--manual-reference-elapsed-sec 4.0`처럼 직접 넘길 수 있다.
스톱워치 오차 가정은 `--manual-reference-time-uncertainty-sec`로 바꿀 수 있다.

이 단계에서 정할 것:

```text
BASE_COV 후보
NORMAL_STD 후보
current 기반 dynamic_cov가 정상 주행에서 과하게 커지지 않는지
GPS status 2 구간에서 wheel odom 영향이 충분히 줄어드는지
slip/rough terrain에서 current 기반 wheel odom covariance가 충분히 커지는지
```

현재 active controller는 `/odom` X forward covariance에 current 기반 `dynamic_cov`를 기본으로 쓰고,
GPS status가 `2`이며 `/odometry/gps_velocity`가 fresh할 때는 `GPS_GOOD_WHEEL_ODOM_COV = 0.015`
하한을 적용한다. `/odom` Yaw covariance는 current 기반 `dynamic_cov`를 그대로 사용한다.

### 3. 센서 measurement covariance

그 다음 `imu`, `gps`를 본다. 이 단계는 EKF 내부 예측 문제가 아니라 센서 메시지 자체의 신뢰도 문제를 분리한다.

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/imu_static_YYYYMMDD_HHMMSS \
  --mode imu \
  --scenario static \
  --output-md estimates/02_imu_static.md

python3 scripts/estimate_experimental_params.py \
  --bag rosbags/gps_static_YYYYMMDD_HHMMSS \
  --mode gps \
  --scenario static \
  --output-md estimates/02_gps_static.md
```

고정할 것:

```text
IMU yaw rate covariance가 너무 낙관적인지
GPS receiver covariance와 실제 정지 산포가 같은 규모인지
GPS velocity variance가 선택 구간에서 실제 속도 흔들림보다 작게 잡히지 않았는지
```

이 단계가 끝나기 전에는 `process_noise_covariance`를 바꾸지 않는다.

### 4. EKF process noise

마지막에 `ekf_process`를 실행한다. 이 모드는 measurement covariance가 어느 정도 맞는다는 전제에서 wheel odom 예측 모델이 외부 기준과 얼마나 어긋나는지 본다.

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/gps_straight_YYYYMMDD_HHMMSS \
  --mode ekf_process \
  --scenario straight \
  --start 5.0 \
  --end 20.0 \
  --output-md estimates/04_ekf_process.md
```

해석 순서:

```text
vx: GPS velocity odom 기준이면 우선 사용
vyaw: IMU yaw rate covariance가 먼저 합리적이어야 의미 있음
x/y: GPS position covariance와 navsat frame이 먼저 안정적이어야 의미 있음
yaw: EKF 출력과 다시 비교하므로 낮은 신뢰도 후보
```

### 5. 선택 speed sanity check

속도 신호가 서로 크게 어긋나는 경우에만 `reference_speed`로 marker 기반 확인을 수행한다.

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/reference_marker_YYYYMMDD_HHMMSS \
  --mode reference_speed \
  --scenario straight \
  --output-md estimates/05_reference_speed_check.md
```

이 모드는 config 후보값을 직접 만들지 않는다.

### 6. Mahalanobis threshold

Mahalanobis threshold는 covariance 후보를 먼저 본 뒤에 조정한다. threshold를 먼저 바꾸면 센서 covariance가 너무 작아서 reject되는 문제와 실제 이상치 reject 문제가 섞인다.

조정 기준:

```text
정상 센서가 계속 reject된다 -> covariance가 너무 작은지 먼저 확인, 그 다음 threshold 검토
GPS jump가 계속 통과된다 -> GPS covariance와 position jump를 먼저 확인, 그 다음 odom1 threshold 검토
wheel slip이 계속 통과된다 -> /odom dynamic_cov와 current mode를 먼저 확인, 그 다음 odom0 threshold 검토
```

### 6. height FSM 영향 확인

마지막에는 `/odometry/filtered` speed가 height FSM 기준으로 안정적인지 확인한다.

```text
EKF speed 지연이 너무 크면 process noise 또는 measurement covariance가 과하게 보수적일 수 있다.
EKF speed가 튀면 GPS velocity covariance, IMU yaw rate covariance, Mahalanobis gate를 다시 본다.
HEIGHT_EKF_SPEED_DROP_DELTA = 0.05 기준보다 노이즈가 크면 height recovery가 과하게 반복될 수 있다.
```

## Covariance Estimator Modes

### `odom_cov`

목적:

```text
BASE_COV 후보
전류 흔들림 기반 /odom twist covariance 후보
NORMAL_STD 후보
CONTINUOUS_TERRAIN_MAX_COV 후보
COV_GAIN low-confidence sweep 시작점
traction_efficiency 정상 범위
```

사용 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode odom_cov \
  --scenario normal \
  --drive-source cmd_hold \
  --manual-reference-elapsed-sec 4.0 \
  --output-yaml estimates/normal_odom_cov.yaml \
  --output-md estimates/normal_odom_cov.md
```

`--manual-reference-elapsed-sec`는 기본 `0.5m` 기준의 스톱워치 통과 시간이다.
거리 기준을 바꾸려면 `--manual-reference-distance-m`을 함께 지정한다.
사람 손으로 잰 시간은 기본 `±0.1s` 오차로 보고, 결과의 `reference_uncertainty`와 각 signal의
`median_error_range_mps`에서 속도 해석 범위를 확인한다.

### `imu`

목적:

```text
/imu/data angular_velocity_covariance 후보
EKF가 실제로 쓰는 yaw rate covariance 후보
quaternion norm 이상 여부 확인
```

정지 bag 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/imu_static_YYYYMMDD_HHMMSS \
  --mode imu \
  --scenario static \
  --output-yaml estimates/imu_static_covariance.yaml \
  --output-md estimates/imu_static_covariance.md
```

회전 bag 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/imu_rotation_YYYYMMDD_HHMMSS \
  --mode imu \
  --scenario rotation \
  --output-md estimates/imu_rotation_check.md
```

해석:

```text
ekf_used_yaw_rate_covariance_z = 현재 ekf.yaml이 쓰는 IMU yaw rate covariance 후보
angular_velocity_covariance = x/y/z 각속도 분산 후보
linear_acceleration_covariance = 메시지 후보값이지만 현재 EKF는 acceleration을 fuse하지 않음
```

### `gps`

목적:

```text
NavSatFix position covariance 후보
GPS velocity speed_variance 후보
/odometry/gps_velocity.twist.covariance[0] 확인
```

정지 GPS bag 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/gps_static_YYYYMMDD_HHMMSS \
  --mode gps \
  --scenario static \
  --output-yaml estimates/gps_static_covariance.yaml \
  --output-md estimates/gps_static_covariance.md
```

일정 속도 직진 bag 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/gps_straight_YYYYMMDD_HHMMSS \
  --mode gps \
  --scenario straight \
  --start 5.0 \
  --end 20.0 \
  --output-md estimates/gps_straight_covariance.md
```

해석:

```text
navsatfix_observed_static_position_covariance_xy = 정지 bag에서 lat/lon 산포를 m^2로 바꾼 후보
navsatfix_receiver_covariance_xy_median = GPS 수신기가 메시지에 넣은 covariance 중앙값
gps_velocity_speed_variance = 선택 구간의 GPS velocity variance 후보
```

움직이는 bag 전체를 넣으면 실제 가감속까지 분산에 섞인다. `--start`, `--end`로 정지 또는 등속 구간을 잘라서 보는 것이 좋다.

### `ekf_process`

목적:

```text
EKF process_noise_covariance 대각선 후보
wheel odom 예측과 외부 기준 사이의 모델 오차 확인
vx, vyaw, x/y, yaw 후보를 분리해 출력
```

GPS velocity가 있는 직진 bag 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/gps_straight_YYYYMMDD_HHMMSS \
  --mode ekf_process \
  --scenario straight \
  --start 5.0 \
  --end 20.0 \
  --output-md estimates/ekf_process_gps_velocity.md
```

해석:

```text
vx source가 wheel_odom_vx_minus_gps_velocity_odom_vx이면 우선 기준
vx source가 wheel_odom_speed_minus_ekf_speed_low_confidence이면 낮은 신뢰도
vyaw는 wheel odom yaw_rate와 IMU yaw_rate 차이로 계산
x/y는 wheel odom pose와 /odometry/gps pose 차이에서 constant offset을 제거한 뒤 계산
yaw는 wheel odom yaw와 EKF yaw 차이라 낮은 신뢰도 후보
```

`ekf_process` 결과는 `ekf.yaml`의 `process_noise_covariance`에 바로 붙여 넣는 값이 아니다. 반복 bag에서 같은 규모가 나오는지 보고, 현재값과 비교해 배율 조정 후보로 사용한다.

### `reference_speed`

목적:

```text
사람이 누른 기준선 marker 시간으로 선택 확인 속도를 만들고 wheel odom, EKF speed, GPS velocity와 비교
```

사용 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/reference_marker_YYYYMMDD_HHMMSS \
  --mode reference_speed \
  --scenario straight \
  --output-md estimates/reference_speed_comparison.md
```

이 모드는 covariance를 직접 추천하지 않는다. 속도 신호가 서로 크게 어긋날 때 원인을 확인하는 sanity check로만 사용한다.

## Rosbag Analysis Helper

단일 bag을 빠르게 분석할 때는 wrapper를 쓸 수 있다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
scripts/analyze_rosbag.sh full_YYYYMMDD_HHMMSS -- --mode all
```

wrapper는 최신 rosbag 또는 지정한 rosbag을 찾아 `scripts/estimate_experimental_params.py`를 실행하고, Markdown/YAML 리포트를 `reports/rosbag_analysis/<bag_name>/` 아래에 저장한다.
marker 기반 속도 비교가 필요할 때만 `/reference/marker` topic을 사용하는 `reference_speed` 모드를 별도로 수행한다.

## Recommended Checklist

### 0. 공통 기록 포맷 확인

기록 명령:

```bash
scripts/record_full_bag.sh
```

또는 직접 실행:

```bash
mkdir -p rosbags
ros2 bag record -a -o rosbags/full_$(date +%Y%m%d_%H%M%S)
```

현재 단계에서는 `-a`로 모든 토픽을 짧게 기록한다.
용량은 조금 늘지만 GPS/navsat/EKF/probe 문제를 나중에 다시 확인할 수 있고, 필요한 토픽을 빠뜨릴 위험이 줄어든다.

우리 로봇은 `/cmd_vel`을 한 번만 발행해도 그 속도를 유지한다.
따라서 정식 추정용 bag은 아래 순서로 기록한다.

```text
rosbag 녹화 시작
-> recorder가 /cmd_vel을 구독한 뒤 직진 /cmd_vel 1회 발행
-> 일정 속도 직진 유지
-> 정지 /cmd_vel 1회 발행
-> 녹화 중단
```

확인할 점:

```text
/odom.twist.twist.linear.x가 wheel odom 속도인지
/odometry/filtered.twist.twist.linear가 EKF 속도인지
/present_current.data1/data2가 좌/우 평균 전류인지
/probe/angle이 실제 탐침 각도인지
```

### 1. 정상 단단한 지면 직진

목적:

```text
NORMAL_STD 후보
정상 traction_efficiency 범위
probe hard angle 후보
```

실행 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode odom_cov \
  --scenario normal \
  --drive-source cmd_hold \
  --output-yaml estimates/normal_hard.yaml \
  --output-md estimates/normal_hard.md
```

해석:

```text
base_cov_candidate = speed_residual_sq p90 기반 BASE_COV 후보
normal_current_std = current_std p95 후보
normal_traction_efficiency_p10 = 정상 직진 traction 하한 후보
hard_angle_deg = probe angle 중앙값 후보
```

녹화 시작 전에 이미 이동 명령이 들어간 bag은 `/cmd_vel` 명령 구간을 복원할 수 없다.
이런 bag은 보조 분석으로만 사용하고, 아래처럼 휠 odom 속도 기준으로 분석한다.

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode odom_cov \
  --scenario normal \
  --drive-source odom \
  --output-md estimates/normal_hard_odom_source.md
```

### 2. 무른 지형 또는 갯벌 직진

목적:

```text
probe soft angle 후보
효율 저하 구간의 slip_ratio 분포
```

실행 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode odom_cov \
  --scenario soft \
  --output-yaml estimates/soft_ground.yaml \
  --output-md estimates/soft_ground.md
```

해석:

```text
soft_angle_deg = probe angle 중앙값 후보
slip_ratio가 정상 지면보다 커지는지 확인
```

### 3. 탐침 접촉 단독 실험

목적:

```text
PROBE_CONTACT_ANGLE 후보
탐침 zero/direction 문제 확인
```

실행 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode probe \
  --scenario contact \
  --output-yaml estimates/probe_contact.yaml \
  --output-md estimates/probe_contact.md
```

해석:

```text
contact_angle_deg = 접촉 상태 probe angle 중앙값 후보
```

### 4. Slip 또는 헛돎 구간

목적:

```text
slip_cov_scale 후보
current_std와 slip_ratio 중 어느 신호가 더 잘 설명하는지 비교
```

실행 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode odom_cov \
  --scenario slip \
  --output-yaml estimates/slip_test.yaml \
  --output-md estimates/slip_test.md
```

해석:

```text
continuous_max_cov_candidate = rough/slip speed_residual_sq 분위값 기반 continuous covariance 상한 후보
cov_gain_candidate_low_confidence = current 초과량과 speed_residual_sq 관계에서 계산한 sweep 시작점
slip_cov_scale_candidate는 바로 코드에 넣는 값이 아니다.
cov_gain_candidate_low_confidence도 바로 코드에 넣는 값이 아니다.
반복 실험에서 비슷한 범위가 나오는지 먼저 확인한다.
```

### 5. 전체 상태 리포트

목적:

```text
현재 bag이 어떤 추정 모드에 충분한지 한 번에 확인
아직 미구현 모드에서 어떤 토픽이 필요한지 확인
```

실행 예:

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode all \
  --scenario mixed \
  --output-yaml estimates/full_test_all.yaml \
  --output-md estimates/full_test_all.md
```

해석:

```text
odom_cov/probe는 실제 통계를 출력한다.
height/heading/imu/gps는 현재 필요한 추가 토픽과 planned estimates를 출력한다.
```

## Segment Cutting

bag 안에서 일부 구간만 쓰고 싶으면 상대 시간을 지정한다.

```bash
python3 scripts/estimate_experimental_params.py \
  --bag rosbags/full_YYYYMMDD_HHMMSS \
  --mode odom_cov \
  --start 12.0 \
  --end 28.0 \
  --scenario normal \
  --output-md estimates/mixed_12_28.md
```

`--start`, `--end`는 bag에서 선택된 첫 토픽 timestamp 기준 상대 초 단위다.

## Filter Parameters

기본 필터:

```text
--drive-source cmd_hold
--min-cmd-v 0.05
--max-abs-cmd-w 0.03
--min-wheel-speed 0.02
--current-window 10
```

의미:

```text
drive-source=cmd_hold: /cmd_vel을 마지막 명령 유지 방식으로 해석하고 명령 없는 구간 제외
drive-source=odom: /cmd_vel을 무시하고 wheel odom 속도만으로 주행 구간 선택
min-cmd-v: 정지 또는 너무 느린 구간 제외
max-abs-cmd-w: 회전 명령 구간 제외
min-wheel-speed: traction_efficiency 계산 불안정 구간 제외
current-window: dyxel_sync.py의 전류 std rolling window와 맞춤
```

## Relation To dyxel_sync.py

현재 컨트롤러의 covariance 구조:

```text
current_delta = 전류 흔들림 기반 covariance 증가 후보
current_dynamic_cov = BASE_COV + current_delta

if GPS status == 2 and GPS velocity is fresh:
    odom_x_cov = max(current_dynamic_cov, GPS_GOOD_WHEEL_ODOM_COV)
else:
    odom_x_cov = current_dynamic_cov

odom_yaw_cov = current_dynamic_cov
```

중요한 점:

```text
probe angle은 covariance를 단독으로 키우지 않는다.
GPS good 조건은 전진 속도 X covariance에만 적용한다.
GPS 상태가 낮거나 GPS velocity가 끊기면 wheel odom은 current 기반 fallback으로 돌아간다.
```

## Values To Compare Across Runs

반복 실험에서 아래 값들이 비슷한지 본다.

```text
base_cov_candidate
normal_current_std
normal_traction_efficiency_p10
continuous_max_cov_candidate
cov_gain_candidate_low_confidence
hard_angle_deg
soft_angle_deg
contact_angle_deg
slip_cov_scale_candidate
```

값이 실험마다 크게 바뀌면 코드에 넣지 않는다.
먼저 센서 장착, 배선, 지형 구간 선택, 속도 조건이 안정적인지 확인한다.

## Known Limits

현재 스크립트는 첫 버전이다.

```text
rosbag 구간 라벨은 사람이 scenario/start/end로 지정해야 한다.
/cmd_vel은 zero-order hold로 처리하지만, 녹화 전에 발행된 명령은 복원할 수 없다.
probe angle wrap-around 0/360 보정은 아직 자동 처리하지 않는다.
height/heading/imu/gps는 mode로 분리되어 있으나 아직 계획 리포트 단계다.
height position별 traction curve 추정은 height 관련 토픽이 생긴 뒤 구현한다.
YAML 결과를 컨트롤러가 자동 로드하지는 않는다.
```

다음 확장 후보:

```text
여러 YAML 결과를 합쳐 평균/분산 비교
probe hard/soft angle 자동 병합
height control step/measure time 추정
experimental_params.yaml 자동 갱신
```
