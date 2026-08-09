# docker_2 ↔ docker_3 병합 프롬프트 (2026-08-09 밤 세션에서 작성)

> **이 문서의 목적**: 이 병합 작업을 이어갈 에이전트 세션이 처음부터 다시 diff를
> 뜨지 않고 바로 실행할 수 있게 하는 완전한 지시문. 아래 "그대로 실행" 절부터
> 시작해도 된다.

## 배경

오늘 밤 `ewooni_docker_3`에서 GPS/EKF yaw 방향 불일치 버그를 고치고 실차로
검증했다(정북 5m 테스트, calibration→gate→navsat lock 순서 확인, Nav2가 목표를
정상 accept). 그 과정에서 `ewooni_docker_2`(이우니, 자율주행 메인 워크스페이스)와
`ewooni_docker_3`(Lee, GPS-goal + 비전/costmap 튜닝)가 며칠간 각자 다른 우선순위로
갈라진 걸 발견했다. 이 문서는 그 diff 전체를 정리하고 병합 순서를 제안한다.

**중요**: 두 워크스페이스는 같은 Jetson(`~/ewooni_docker_2`, `~/ewooni_docker_3`)에
나란히 있다. `diff -u`로 바로 비교 가능, 별도로 파일을 끌어올 필요 없음.

## 그대로 실행 — 우선순위 1: yaw 타이밍 버그 cherry-pick (안전, 검증 완료)

이 부분만 먼저 docker_2에 이식할 것. 나머지(우선순위 2, 3)는 아래 "보류" 절 참고.

### 1. `heading_calibration_node.py` — 병합 필요, 단순 복사 금지

**docker_2가 docker_3보다 더 정교하다**: 5개 heading 샘플을 circular mean으로
평균 내고(`HEADING_SAMPLE_COUNT=5`, `circular_mean_yaw()`), 직진 중일 때만
calibrate한다(`MIN_FORWARD_COMMAND_MPS=0.10`, `MAX_STRAIGHT_ANGULAR_COMMAND_RPS=0.05`,
`/cmd_vel` 구독). docker_3은 이 로직이 없다(첫 heading 샘플 1개로 즉시 calibrate).

**docker_3이 docker_2에 없는 것**: `/heading_calibration/done` 신호 발행 —
navsat_transform_node가 자기 datum을 lock하는 시점을 이 calibration 완료 이후로
미루기 위한 신호. 이게 오늘 고친 버그의 핵심이다.

**할 일**: docker_2의 `_heading_callback`(5샘플 평균 + 직진 게이트 로직 유지)에,
docker_3의 `done_pub` publisher(`CALIBRATION_DONE_QOS` = RELIABLE+TRANSIENT_LOCAL)와
`_set_pose_response_callback` 끝의 `self.done_pub.publish(Empty())` 호출을 추가한다.
두 로직을 합친 최종본을 만들 것 — 어느 한쪽 파일을 그대로 덮어쓰면 안 됨.

### 2. 신규 파일: `gps_fix_gate_node.py` — docker_2에 없음, 그대로 추가

`ewooni_docker_3/src/eclipse_pkg/eclipse_pkg/gps_fix_gate_node.py`를 docker_2의
같은 경로에 복사. 순수 함수 `gate_should_pass`만 있는 얇은 노드라 충돌 위험 없음.

### 3. `description.launch.py` — navsat_transform_node remap 1줄

docker_2의 `('/gps/fix', '/gps/fix')`를 `('/gps/fix', '/gps/fix_gated')`로 변경.
(단, docker_2의 `description.launch.py`는 `gps_pose_covariance_odom`/
`gps_velocity_odom` 노드 배치가 docker_3과 다를 수 있으니 remap 라인만 정확히
바꾸고 나머지 구조는 건드리지 말 것 — diff로 정확한 위치 재확인.)

### 4. `tars_autonomy.launch.py` — gps_fix_gate_node 노드 추가

`heading_calibration_node` 옆에 `gps_fix_gate_node` Node 추가(주석 4c 패턴,
docker_3 파일 참고). **주의**: docker_2의 이 파일은 `gps_commander_node`에
`error_log_dir` 파라미터가 있다 — docker_3처럼 이걸 지우지 말고 유지할 것
(아래 "보류" 절 참고, 이건 docker_2가 의도적으로 갖고 있는 기능).

### 5. `setup.py` — entry_point 1줄

`'gps_fix_gate_node = eclipse_pkg.gps_fix_gate_node:main'` 추가. **주의**:
docker_2에는 `person_park_node` entry가 있다 — 지우지 말 것(docker_3은 8/7에
의도적으로 제거했지만 그건 docker_3만의 결정, docker_2엔 적용 안 함).

### 6. 테스트

`test_gps_fix_gate_node.py`(docker_3 그대로 복사) +
`test_heading_calibration_node.py`에 done 신호 회귀 케이스 추가(docker_3 참고,
단 docker_2의 5샘플 평균 관련 기존 테스트가 있다면 유지하며 추가만 할 것).

### 검증

- `colcon build --packages-up-to eclipse_pkg` (격리된 build-base로, 라이브
  install_trt 직접 건드리지 말 것 — `docker run --rm` 패턴, 오늘 밤 로그 참고).
- `pytest` 통과 확인.
- **실차 배포는 Lee 승인 후, 로봇이 안전한 공간에 있고 사람이 지켜볼 때만.**

## 보류 — 우선순위 2/3: 이번엔 손대지 않음 (각각 별도 판단 필요)

### Nav2 behavior_server / BT 트리 (docker_3만 있음)

docker_3은 `behavior_plugins: ["wait"]`로 Spin/BackUp을 완전히 제거하고
커스텀 `tars_navigate_w_recovery.xml` / `tars_navigate_through_poses_w_recovery.xml`을
쓴다. docker_2엔 이 섹션 자체가 없다(Nav2 기본 동작 recovery 사용,
`navigate_w_replanning_only_if_goal_is_updated.xml` 사용). **이건 버그 수정이
아니라 안전 설계 결정** — docker_2가 같은 정책을 원하는지 이우니 님과 먼저
합의 필요. docker_3에서 오늘 고친 "Nav2 목표 거부" 버그는 사실 이 커스텀
behavior_plugins 제한이 만든 것일 수 있어, docker_2엔 애초에 이 버그가 없을 수도
있다(확인 안 됨).

### costmap/voxel 튜닝 (docker_3만 있음, 8/7~8/8 비전 세션 산물)

`min_obstacle_height -0.20→-0.10`, `inflation_radius 0.55→0.30`,
`global_frame: odom→map`, `pointcloud_filter_node` 신규 파이프라인
(`/camera/camera/depth/color/points`→`/camera/points_filtered`),
`transform_tolerance` 완화. docker_2가 같은 카메라 장착 기하·CPU 지연 문제를
겪고 있는지 먼저 확인 후 포팅 여부 판단할 것 — 오늘 건과 무관.

### docker_2에만 있고 docker_3이 잃어버린 것 (역병합 여부 판단 필요)

- 파일 기반 에러 로그(`error_log_dir`, `_log_error`→`goal_errors.log`) —
  docker_3의 `gps_waypoint_commander.py`가 이 기능을 제거했다. 되살릴지 판단.
- `/clicked_point` Foxglove 3D 클릭 목표 — docker_3이 제거. 되살릴지 판단.
- `person_park_node` — docker_3이 8/7에 의도적으로 제거(parking 로직 삭제
  커밋). docker_2엔 아직 있음 — **이건 되살리지 말 것**, docker_3의 의도적
  결정.

## 원본 diff 재현 명령 (필요시 재확인용)

```bash
ssh tars@<jetson-ip>  # IP는 세션마다 다름, Lee에게 확인
diff -u ~/ewooni_docker_2/src/eclipse_pkg/eclipse_pkg/heading_calibration_node.py \
        ~/ewooni_docker_3/src/eclipse_pkg/eclipse_pkg/heading_calibration_node.py
diff -u ~/ewooni_docker_2/src/eclipse_pkg/eclipse_pkg/gps_waypoint_commander.py \
        ~/ewooni_docker_3/src/eclipse_pkg/eclipse_pkg/gps_waypoint_commander.py
diff -u ~/ewooni_docker_2/src/eclipse_pkg/launch/tars_autonomy.launch.py \
        ~/ewooni_docker_3/src/eclipse_pkg/launch/tars_autonomy.launch.py
diff -u ~/ewooni_docker_2/src/eclipse_pkg/config/nav2_params_mudflat.yaml \
        ~/ewooni_docker_3/src/eclipse_pkg/config/nav2_params_mudflat.yaml
diff -u ~/ewooni_docker_2/src/eclipse_pkg/setup.py \
        ~/ewooni_docker_3/src/eclipse_pkg/setup.py
diff -u ~/ewooni_docker_2/src/eclipse_pkg_msgs/CMakeLists.txt \
        ~/ewooni_docker_3/src/eclipse_pkg_msgs/CMakeLists.txt
```

## 참고 — 오늘 밤 세션에서 같이 확인된 것 (병합과 별개, 알아두면 좋음)

- `eclipse_test_config.py`의 `CMD_VEL_TIMEOUT_SEC`을 필드 테스트 중 0.5→2.0→5.0으로
  실험했다. **Lee가 5.0으로 유지하기로 명시적으로 결정함(2026-08-09 세션 종료 시점
  확인, 의도적 결정 — 원복 아님).** `controller_server`의 CPU 기반 `/cmd_vel` gap
  문제가 근본적으로 해결되기 전까지는 5.0 유지가 맞다. 나중에 그 CPU 문제를 고치면
  0.5로 되돌리는 걸 다시 검토할 것 — 그 전까지는 임의로 되돌리지 말 것.
- `controller_server`가 실제 경로 추종 중 가끔 0.5초 이상 `/cmd_vel` gap을 내는
  CPU 예산 문제가 확인됐다(gamepad_drive 경합과는 별개, 근본 원인 미해결).
  이것도 별도 튜닝 과제.
- gamepad_drive/joy_node가 `/cmd_vel`에 지속적으로 0속도를 발행해서, 수동으로
  `ros2 topic pub`으로 cmd_vel을 직접 보낼 때 경합이 생긴다는 것도 확인됨
  (실제 코드 버그 아님, 다중 publisher 토픽의 정상적인 특성 — 수동 테스트 시
  gamepad_drive를 꺼야 한다는 걸 기억할 것).
