# EKF 끊김 해결 인수인계서

**Workspace:** `/home/lee/eclipse-test-2`  
**Package:** `eclipse_pkg` + `robot_localization`  
**Date:** 2026-07-17  
**Status:** 진단·수정 착수 전 핸드오프 (증상 재현·원인 분류 필요)

---

## 1. 문제 정의

현장/실기에서 **EKF가 자주 끊기는** 현상이 있다.  
“끊김”이 아래 중 **어느 형태인지** 먼저 구분해 기록해야 한다.

| 증상 유형 | 관측 예 | 의미 |
|-----------|---------|------|
| A. 출력 토픽 정지 | `/odometry/filtered` hz 급락·0 | EKF 노드 자체 또는 입력 전부 타임아웃 |
| B. TF 끊김 | `map`/`odom` → `base_link` 경고, RViz 점프 | `publish_tf` 경로 또는 world frame 문제 |
| C. 속도/자세 튐 후 한동안 이상 | 속도 스파이크, 마할라노비스 reject 후 편향 | 센서 이상치·공분산·Mahalanobis |
| D. 입력 센서 단절 | `/odom`, `/imu/data`, `/gps/*` 중 일부 단절 | 드라이버·시리얼·QoS·전원 |
| E. 하류 사용처 단절 | 컨트롤러 로그 `ekf_speed` 고정/0 | 구독 QoS·콜백 미수신 (EKF는 살아 있음) |

**다음 세션 목표:** 유형 A~E 중 무엇인지 rosbag + 로그로 확정 → 원인 1~2개로 좁힌 뒤 최소 수정.

---

## 2. 현재 아키텍처 (건드릴 파일)

```
/odom  (eclipse_test_controller 휠 오도메트리)
/imu/data  (iahrs_driver)
/gps/fix, /gps/vel  (gps_node @ /dev/ttyGPS)
        │
        ▼
navsat_transform_node  →  /odometry/gps_raw
        │
gps_pose_covariance_odom (floor 0.004) → /odometry/gps
gps_velocity_odom → /odometry/gps_velocity
        │
        ▼
ekf_filter_node (robot_localization)
        │
        ▼
/odometry/filtered  (+ TF: world_frame=map, publish_tf=true)
```

| 역할 | 경로 |
|------|------|
| EKF 파라미터 | `src/eclipse_pkg/config/ekf.yaml` |
| NavSat 변환 | `src/eclipse_pkg/config/navsat_transform_node.yaml` |
| 런치 | `src/eclipse_pkg/launch/description.launch.py` |
| GPS pose 공분산 바닥 | `src/eclipse_pkg/eclipse_pkg/gps_pose_covariance_odom.py` |
| GPS 속도 odom | `src/eclipse_pkg/eclipse_pkg/gps_velocity_odom.py` |
| 휠 odom + EKF 구독 | `src/eclipse_pkg/eclipse_pkg/eclipse_test_controller.py` |
| GPS 드라이버 | `src/eclipse_pkg/eclipse_pkg/GPS_node.py` |

### 2.1 `ekf.yaml` 융합 요약 (2026-07-17 기준)

| 입력 | 토픽 | 융합 상태 |
|------|------|-----------|
| odom0 | `/odom` | vx, vy, vyaw |
| imu0 | `/imu/data` | vyaw only (`imu0_relative: true`) |
| odom1 | `/odometry/gps` | pose X only |
| odom2 | `/odometry/gps_velocity` | vx only |

- `frequency: 30.0`, `two_d_mode: true`
- `world_frame: map` (GPS 글로벌 정렬 의도)
- 모든 입력 `*_mahalanobis_threshold: 3.0`
- **`sensor_timeout` 미설정** → `robot_localization` 기본값(보통 **0.1 s**) 사용 가능
- 가속도·orientation 직접 융합 없음 (과거 분석 노트와 일치)

### 2.2 런치 연결 주의점

`description.launch.py`:

- `navsat_transform_node` 출력 remap: `/odometry/gps` → **`/odometry/gps_raw`**
- `gps_pose_covariance_odom`: raw → **`/odometry/gps`** (floor `0.004`)
- EKF는 **floor 적용 후** `/odometry/gps` 를 봄
- IMU 노드: `iahrs` / `iahrs_driver`
- GPS: `port: /dev/ttyGPS`

---

## 3. 이미 알려진 배경 (끊김과 혼동하지 말 것)

| 이력 | 내용 | 끊김과의 관계 |
|------|------|----------------|
| 2026-07-07 GPS pose cov floor 0.004 | 갯벌 bag replay에서 EKF vx 오차 개선 | **정확도** 튜닝, 단절 해결 아님 |
| vy=0 제거 실험 | vx는 좋아지고 lateral vy 폭발 | 융합 구성 변경 시 재발 위험 |
| GPS pose 완전 제거 | EKF speed drift 악화 | odom1 제거 금지 (검증 없이) |
| 2026-05 IR/EKF | historical; 새 Official IR Round 금지 | AGENTS.md |
| process_noise | 분석 기반 값 고정 | 끊김 1차 원인으로 바로 손대지 말 것 |

**원칙 (AGENTS / progress):** 공분산·process noise는 **반복 bag/마커 근거 없이** 바꾸지 않는다.  
끊김 이슈는 **타임아웃·입력 단절·Mahalanobis 과다 거절·TF/frame·QoS** 를 먼저 본다.

---

## 4. 우선 의심 원인 (가설 순위)

### H1. `sensor_timeout` 과다 엄격 (고우선)

- 설정에 `sensor_timeout` 없음 → 기본 ~0.1 s 가능.
- `/odom`·`/imu`·GPS 경로 중 하나가 10 Hz 이하이거나 순간 지터면 EKF가 해당 센서를 **만료** 처리.
- GPS 속도 체인은 fix/vel 단절 시 간헐 발행 중단 → odom2 공백.

**확인:** EKF 로그 `did not receive a message from ... within the sensor timeout` 유사 문구.  
**후보 수정:** `sensor_timeout: 0.5`~`1.0` 명시 후 재측정 (값 확정은 bag 근거).

### H2. Mahalanobis threshold 3.0 과다 거절

- 휠 슬립·GPS 점프·IMU 스파이크 시 측정치 전부 reject → 출력이 process model만으로 가거나 “죽은 듯” 보임.
- 특히 odom1(GPS pose X) + odom2(GPS vx) 동시 이상 시 체감 큼.

**확인:** `ros2 topic echo /diagnostics` 또는 EKF debug, reject 카운트.  
**후보:** threshold 완화는 **마지막**; 먼저 입력 공분산·GPS 상태 확인.

### H3. GPS 체인 단절 (`gps_node` / fix quality)

- `/dev/ttyGPS` 재연결, NMEA 파싱 공백, `STATUS_NO_FIX`.
- `gps_velocity_odom`: valid fix 없으면 **publish 안 함**; wheel sign 없으면 nonzero 속도 미발행.
- `navsat_transform` ↔ EKF 순환: filtered heading 의존 → 초기/단절 시 연쇄 지연.

**확인:** `/gps/fix` status, `/odometry/gps`·`/odometry/gps_velocity` hz 동시 플롯.

### H4. IMU (`iahrs`) 단절·프레임

- yaw rate만 쓰지만 토픽 자체 단절 시 timeout.
- `imu0_relative: true` + 재시작 시 relative 기준 리셋 → 순간 점프.

### H5. 휠 `/odom` 공백·타임스탬프

- 컨트롤러 부하/DXL 통신 지연 시 stamp 점프.
- 시계 불일치(시스템 time vs sensor) 시 EKF 내부 지연 버퍼 이상.

### H6. `world_frame: map` + TF

- GPS 사용 시 map 월드 의도. TF tree 깨지면 하류(RViz/다른 노드)만 “끊김”으로 오인.
- 진짜 EKF 출력은 살아 있는데 TF만 문제인 경우 분리 진단 필요.

### H7. QoS 불일치

- GPS 경로 BEST_EFFORT vs EKF 기본 RELIABLE 등.
- 무선으로 랩탑에서 보면 끊겨 보이지만 **온보드**는 정상인 경우 많음.  
  → **진단은 Jetson 온보드 기준** (DOMAIN 로컬).

### H8. CPU 부하 (YOLO TRT 병행 시)

- `ENABLE_YOLO_TRT=true` 시 description + TRT 동시. EKF 자체보다 센서 콜백/USB 지연 유발 가능.
- 끊김 재현 시 YOLO on/off A/B 권장.

---

## 5. 진단 플레이북 (다음 세션 순서)

### 5.0 증상 한 줄 고정

작업 시작 시 사용자/로그에서 채움:

```text
증상: (A/B/C/D/E)
재현: (정지 중 / 직진 / 회전 / GPS 약전계 / YOLO on)
주기: (N초에 1회 / 연속)
관측 위치: (Jetson 온보드 / 랩탑 RViz)
```

### 5.1 온보드 실시간 체크 (수정 전)

Jetson 컨테이너/`description` 기동 후:

```bash
# 입력·출력 주기
ros2 topic hz /odom
ros2 topic hz /imu/data
ros2 topic hz /gps/fix
ros2 topic hz /gps/vel
ros2 topic hz /odometry/gps
ros2 topic hz /odometry/gps_velocity
ros2 topic hz /odometry/filtered

# 노드 생존
ros2 node list | grep -E 'ekf|navsat|gps|iahrs|eclipse_test'

# TF
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo odom base_link
```

**판정 가이드:**

| 관찰 | 다음 |
|------|------|
| 입력 정상, filtered 만 죽음 | H1/H2/H6, EKF 로그 |
| `/odom` 또는 `/imu` 동반 죽음 | H4/H5 드라이버 |
| GPS 계열만 죽음, filtered 는 약화 | H3, timeout |
| 온보드 OK, 랩탑만 끊김 | 무선/도메인 — EKF 버그 아님 |

### 5.2 짧은 rosbag (필수 토픽)

```bash
ros2 bag record -o ekf_dropout_$(date +%Y%m%d_%H%M%S) \
  /odom /imu/data /gps/fix /gps/vel \
  /odometry/gps_raw /odometry/gps /odometry/gps_velocity \
  /odometry/filtered /tf /tf_static \
  /diagnostics
```

재현 구간 전후 30 s 이상. progress에 bag 경로 기록.

### 5.3 로그 키워드

```text
sensor timeout
Mahalanobis
Could not transform
Message filter
navsat
GPS
iahrs
```

### 5.4 오프라인 비교 (기존 분석 자산 재사용)

- 과거: `analysis/rosbag2_*_analysis.md` 의 `ekf_process` 모드
- 새 bag에 대해: filtered vs wheel vs gps_velocity 시계열 정렬
- “끊김” 시각에 **어느 입력이 먼저 사라졌는지** 표시

### 5.5 A/B 실험 (한 번에 하나만)

1. YOLO TRT off vs on  
2. `sensor_timeout` 명시 전후 (코드 변경 시 progress + 최소 diff)  
3. odom2(GPS velocity) 일시 비활성 (yaml 주석) — 끊김이 GPS 속도 의존인지  
4. odom1 Mahalanobis 완화 또는 GPS pose 단절 시 동작 확인  

**금지:** process_noise·휠 기하·COV 상수를 “감”으로 동시 변경.

---

## 6. 수정 후보 (원인 확정 후만)

우선순위 제안:

1. **`ekf.yaml`에 `sensor_timeout` 명시** (예: 0.5~1.0) + 필요 시 `print_diagnostics: true`
2. GPS/IMU 드라이버 재연결·baud·udev (`/dev/ttyGPS`) 안정화
3. `gps_velocity_odom` 의 fix/wheel_sign 게이트 완화 여부 (의도 문서화 후)
4. Mahalanobis threshold 입력별 재조정 (bag reject rate 근거)
5. 2단 EKF 분리 (local odom EKF + map/GPS EKF) — 큰 설계 변경, 후순위
6. YOLO와 description 프로세스/CPU 격리 — 부하 입증 시

코드 변경 전 **사용자 승인** (AGENTS.md).  
Jetson 반영: SFTP/sync → docker colcon `eclipse_pkg` → live 재기동.

---

## 7. 성공 기준

- 재현 시나리오에서 `/odometry/filtered` 가 **연속 hz ≥ 목표(예: ≥15 Hz, 이상적으로 ~30)** 유지
- 의도적 GPS outage 시: 속도 추정은 휠+IMU로 degrade, **완전 정지/NaN 없음** (정책 합의 후)
- TF `map`/`odom`→`base_link` 경고 폭주 없음
- 동일 조건 rosbag 전후 비교 1회 이상 progress에 기록
- 공분산 튜닝이 필요하면 **별 goal** 로 분리 (본 이슈 = continuity)

---

## 8. 환경 상수

| 항목 | 값 |
|------|-----|
| Jetson | `tars@10.10.1.43` |
| Laptop | `10.10.1.19` |
| 대표 DOMAIN | 27 (YOLO 세션; description은 실행 스크립트 확인) |
| 원격 workspace | `/home/tars/eclipse-test-2` |
| 실행 | `./scripts/run_jetson_description.sh` (± `ENABLE_YOLO_TRT=true`) |
| SSH | paramiko password auth — **비밀번호 파일/로그 금지** |

---

## 9. 다음 세션 체크리스트 (복붙용)

```text
[ ] 증상 유형 A~E 확정 + 재현 조건 기록
[ ] 온보드 hz: odom, imu, gps fix/vel, odom/gps*, filtered
[ ] EKF/navsat/gps/iahrs 로그 키워드 수집
[ ] 끊김 구간 rosbag 1개 이상
[ ] 입력 중 누가 먼저 끊겼는지 타임라인
[ ] H1 sensor_timeout 여부 확인 (설정 vs 기본값)
[ ] YOLO on/off A/B (해당 시)
[ ] 원인 1개에 대한 최소 패치 제안 → Lee 승인
[ ] 패치 후 동일 재현 시나리오 통과 + progress/PROGRESS_YYYY_MM_DD.md
```

---

## 10. 관련 progress / 분석 링크

- `progress/PROGRESS_2026_07_07.md` — GPS pose cov 0.004, EKF replay 표
- `progress/PROGRESS_2026_07_05.md` — 마커 구간 EKF speed 비교
- `docs/clay_covariance_test_plan.md` — 공분산 실험 프레임 (끊김 이슈와 분리)
- `analysis/rosbag2_*_analysis.md` — ekf_process 모드 참고
- AGENTS.md — IR historical, 공분산 근거 없는 변경 금지

---

## 11. 한 줄 요약

**EKF “끊김”은 공분산 미세조정 문제가 아니라, 입력 타임아웃·GPS 체인 공백·Mahalanobis 과다 거절·TF/무선 오인 가능성이 크다. 온보드 hz + rosbag으로 유형을 확정한 뒤 `sensor_timeout`/드라이버/입력 게이트를 최소 수정으로 고친다.**

---

## 12. 다음 세션 시작 프롬프트 (복붙용)

```text
Mission:
eclipse-test-2 에서 EKF 출력 연속성을 안정화한다. 공분산/정확도 튜닝과 분리된 continuity 이슈다.

Current Goal:
EKF “끊김” 증상을 유형 A~E 중 하나로 확정하고, 온보드 hz + rosbag으로 원인 후보를 1~2개로 좁힌 뒤, 최소 패치 1안을 Lee 승인 후 적용·재검증한다. 코드 변경 전 진단 증거를 progress에 남긴다.

First context to inspect:
- /home/lee/eclipse-test-2/docs/ekf_dropout_handoff.md
- /home/lee/eclipse-test-2/AGENTS.md
- /home/lee/eclipse-test-2/progress/PROGRESS_2026_07_17.md
- /home/lee/eclipse-test-2/src/eclipse_pkg/config/ekf.yaml
- /home/lee/eclipse-test-2/src/eclipse_pkg/launch/description.launch.py
- /home/lee/eclipse-test-2/src/eclipse_pkg/eclipse_pkg/gps_pose_covariance_odom.py
- /home/lee/eclipse-test-2/src/eclipse_pkg/eclipse_pkg/gps_velocity_odom.py

Scope:
- In scope: 증상 분류, 온보드 topic hz/TF/로그, 필수 토픽 rosbag, H1–H8 좁히기, 승인된 최소 수정(우선 sensor_timeout / 드라이버·게이트), progress 기록.
- Out of scope: process_noise·휠 기하·COV 상수 감 튜닝, Official IR Round 재개, YOLO TRT 기능 확장, 2단 EKF 대규모 재설계, 비밀/비밀번호 파일 기록.

Constraints:
- AGENTS.md: 코드 수정 전 짧은 계획 + Lee 승인.
- 진단은 Jetson 온보드 기준 (랩탑 무선 끊김과 혼동 금지). Jetson: tars@10.10.1.43, workspace /home/tars/eclipse-test-2.
- SSH password는 파일/로그/progress에 쓰지 말 것.
- 한 번에 A/B 변수 하나만. YOLO on/off는 부하 가설 검증용.
- 공분산 floor 0.004 및 과거 GPS pose 제거 실험 결론을 뒤집지 말 것 (끊김 ≠ accuracy 튜닝).

Done when:
- 증상 유형 A~E + 재현 조건 한 줄이 handoff/progress에 고정됨.
- 끊김 구간 rosbag 경로 1개 이상 + “어느 입력이 먼저 끊겼는지” 타임라인.
- 원인 1~2개와 최소 패치 제안이 증거와 연결됨.
- 승인된 패치가 있으면 동일 재현 시나리오에서 /odometry/filtered 연속성 개선이 관측되고 progress에 기록됨.
- 승인 전이면 패치 미적용 상태로 진단 결과만 남겨도 목표 완료.

Stop if:
- 온보드 재현이 불가능하고 추정만으로 코드를 바꿔야 함.
- process_noise/휠 기하/COV 동시 변경이 “해결”로 요구됨.
- SSH/하드웨어 접근 불가로 bag·hz를 못 모음 → 사용자에게 재현 데이터 요청.

Handoff:
중단 시 docs/ekf_dropout_handoff.md §5 체크리스트의 첫 미완료 항목부터. bag 경로와 마지막 판정 표를 progress에 남긴다.
```

### 짧은 시작 문장 (한 줄)

“`docs/ekf_dropout_handoff.md`를 읽고 EKF 끊김을 A~E로 분류한 뒤 온보드 hz·rosbag으로 원인 1~2개를 좁혀. 코드는 승인 후에만 최소 수정.”
