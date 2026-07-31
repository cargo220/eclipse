# Eclipse — 부서별 담당 색인 (DEPARTMENTS)

이 문서는 eclipse 리포의 전체 코드·스크립트·문서·에셋을 **부서별 담당(departmental ownership)**으로 매핑한다. Orca에서 부서별 worktree를 생성해 각 worktree의 OpenCode 에이전트가 "내 부서 파일"을 즉시 파악할 수 있도록 한다.

## 제약: ROS 빌드 레이아웃 유지

`src/`는 ROS2 colcon(ament_python) 워크스페이스다. `src/eclipse_pkg/eclipse_pkg/*.py`의 디렉토리 중첩은 패키지명과 1:1로 묶여 있어, 노드를 부서 폴더로 옮기면 `colcon build`와 Python import가 깨진다. 따라서 **ROS 노드는 `src/` 원위치를 유지**하고, 이 색인으로 소유권만 선언한다. 비-빌드 콘텐츠(scripts/docs/analysis 등)의 물리 재배치는 Phase 2(별도 감사 후)로 연기했다.

## 요약

| 부서 | ROS 노드 | 비고 |
|---|---|---|
| 1. 인식·비전 (Perception) | 2 | YOLO, realsense |
| 2. 제어·구동 (Control & Drive) | 8 | canonical 주 컨트롤러 + 적응높이 AI 수집 + 구동·조향·휠오도 |
| 3. 내비게이션·측위 (Navigation) | 5 | GPS, EKF, navsat, 웨이포인트, 자율주행 patrol |
| 4. 센서·하드웨어 (Sensors & Hardware) | 3 | IMU, 프로브, 전류 공분산 |
| 5. 상태·FSM & 데이터/AI (State, Data & AI) | 3 | 높이회복 FSM, 데이터셋 로깅/분석 |
| 6. 운영·배포 (Ops & Deploy) | 0 (스크립트/런치 중심) | Jetson 빌드/런, docker, bringup |

ROS 노드·모듈 21개(모두 `src/eclipse_pkg/eclipse_pkg/`, config helper 2개 포함), 스크립트 31개(`scripts/`).

---

## 1. 인식·비전 (Perception & Vision)

ROS 노드 (`src/eclipse_pkg/eclipse_pkg/`):
- `yolo_3d_node.py`, `yolo_detect_node.py`

스크립트 (`scripts/`):
- YOLO 실행/점검: `run_yolo_check.sh`, `run_yolo_docker_check.sh`, `run_yolo_trt_docker_check.sh`, `run_yolo_trt_live.sh`
- YOLO 셋업: `setup_yolo_ros.sh`, `setup_jetson_yolo.sh`, `run_jetson_yolo.sh`
- 디버그/뷰: `foxglove_yolo_debug.sh`, `rqt_yolo_debug.sh`, `view_yolo_h264.sh`
- Jetson 싱크: `sync_yolo_class_names_to_jetson.py`, `sync_yolo_class_names_to_jetson.sh`, `sync_yolo_threshold_to_jetson.py`
- 센서 점검: `run_realsense_check.sh`

런치: `launch/yolo_detect.launch.py`, `launch/realsense_d435.launch.py`
에셋: `yolov8n.pt` (weights), yolo docker (`docker/`)
참조(제외): `src/yolo_ros/` (3rd-party, GPL-3.0, .gitignore)

## 2. 제어·구동 (Control & Drive)

ROS 노드:
- `eclipse_test_controller.py`, `eclipse_test_config.py`(canonical 주 컨트롤러, 고정높이 45mm·모터 안전·0.090/0.4788·setup.py/launch/젯슨 실차 배포), `eclipse_ai_controller.py`, `eclipse_ai_config.py`(적응높이 AI 데이터 수집, eclipse_test_controller 상속·모터안전 공유·무작위 높이 탐사 20~50mm·JSONL 로깅, 로컬 검증 완료·Jetson 미배포), `drive_control.py`, `gamepad_drive.py`, `heading_hold.py`, `wheel_odometry.py`

퇴역(legacy, 노드 카운트 제외): `dyxel_sync.py`, `dyxel_sync_config.py` → `_archive/` (데이터 수집 로직은 `eclipse_ai_controller`로 재포팅 완료)

메시지: `src/eclipse_pkg_msgs/msg/PresentCurrent.msg` (모터 전류)
문서: `DYXEL_SYNC_STRUCTURE.md`(legacy 참조)

## 3. 내비게이션·측위 (Navigation & Localization)

ROS 노드:
- `GPS_node.py`, `gps_velocity_odom.py`, `gps_pose_covariance_odom.py`, `gps_waypoint_commander.py`, `gps_patrol_commander.py`(Nav2 단일 목표/웨이포인트 순찰 루프 커맨더, setup.py 등록·런치 미통합)

RTK 보정(NTRIP)은 `GPS_node.py`에 내장 (별도 `ntrip_client` 패키지 없음)
설정 (`src/eclipse_pkg/config/`): `navsat_transform_node.yaml`, `ekf.yaml`, `nav2_params_mudflat.yaml`
문서: `gps-16481.md`, `docs/ekf_dropout_handoff.md`

## 4. 센서·하드웨어 (Sensors & Hardware)

ROS 노드:
- `iahrs.py` (IMU), `probe_sensor.py`, `current_covariance.py`

임베디드: `arduino/probe_sensor/`
설정: `src/eclipse_pkg/config/probe_sensor.yaml`
에셋: `1-5_SME360AP-05DP-XY_데이타_쉬트.pdf` (모터 데이타시트), `로봇 설계 도면.png`
문서: `docs/hardware_procurement_handoff.md`

## 5. 상태·FSM & 데이터/AI (State, Data & AI)

ROS 노드:
- `height_recovery_fsm.py`, `height_table.py`, `ai_dataset_logger.py`

스크립트 (`scripts/`):
- height-AI 파이프라인: `audit_height_ai_log_readiness.py`, `check_height_ai_data_acceptance_gate.py`, `convert_height_ai_dataset_to_lerobot.py`, `fit_height_result_baseline.py`, `preflight_height_ai_capture.py`, `report_height_dataset_quality.py`
- 파라미터 추정: `estimate_experimental_params.py`, `experimental_param_web.py`, `experimental_param_web.html`
- 로그/분석: `rosbag_data_calculator.py`, `analyze_rosbag.sh`

데이터: `datasets/`, `rosbags/`, `analysis/`, `estimates/`, `reports/`
문서: `EXPERIMENTAL_PARAM_ESTIMATION.md`, `docs/clay_covariance_test_plan.md`

## 6. 운영·배포 (Ops & Deploy)

스크립트 (`scripts/`):
- Jetson: `build_jetson_image.sh`, `build_jetson_workspace.sh`, `run_jetson_description.sh`, `run_jetson_launch.sh`
- 기록: `record_full_bag.sh`, `laptop_teleop_record.sh`

인프라: `docker/`, `bin/`
런치: `launch/tars_autonomy.launch.py`, `launch/description.launch.py`
URDF: `src/eclipse_pkg/urdf/robot.urdf`
문서: `LINUX_TEST_HANDOFF.md`, `TARS_ROBOT_CONTEXT.md`, `AGENTS.md`, `README.md`, `progress/`

---

## Orca 워크플로우

1. Orca에서 `/home/lee/eclipse` 열기 (프로젝트 = git 리포)
2. 부서별 worktree 생성 (예: `perception`, `control`, `nav`, `hardware`, `data-ai`, `ops`)
3. 각 worktree의 OpenCode 에이전트는 이 색인에서 자기 부서 노드/스크립트를 확인
4. `/model`로 모델 선택 (`alibaba/glm-5.2` | `alibaba/deepseek-v4-pro` | `alibaba/qwen-max`)
5. 작업 후 diff 리뷰 → ship(commit/push) → archive

> ROS 노드는 `src/eclipse_pkg/eclipse_pkg/` 원위치에서 수정한다. 부서 폴더로 옮기지 않는다.
