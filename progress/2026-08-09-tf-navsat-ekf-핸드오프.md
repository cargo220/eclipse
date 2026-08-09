# 2026-08-09 — TF/navsat/EKF 방향 불일치 조사 핸드오프

> **이 문서의 목적**: 다른 에이전트 세션이 이 조사를 그대로 이어갈 수 있게 하는 완전한
> 핸드오프. 상세 경과는 `progress/PROGRESS_2026_08_09.md`(같은 폴더)에 있고, 이 문서는
> **현재 상태 + 재개 절차 + 다음 순서** 중심.
> 작성 시점 상태: **스택 종료됨**(세션 종료로 내림). 재개 시 아래 "스택 기동"부터.

---

## 1. 문제 정의

새로 만든 위경도 기반 네비게이션 목표(`/navigation/gps_goal`)를 실차로 3회 테스트한
결과, **명령한 지리적 방향과 실제 로봇 이동 방향이 불일치**하는 패턴이 나왔다.

| 시도 | 목표 방향 | 실제 이동 방향 | 일치? |
|---|---|---|---|
| 1 | 동남 5m | 북서 | ✗ |
| 2 | 북서 5m | 북서 | ✓ |
| 3 | 동남 5m | 북서 | ✗ |

**고정된 회전 오차가 아니다** — 그랬다면 세 번 다 똑같이 틀어져야 하는데 하나는
맞았다. `/fromLL`(위경도→map 좌표 변환) 자체는 거리 기준으로 매번 정확했다(예:
북쪽 5m 목표 → map 좌표 델타 약 5.95m). 문제는 위치 계산이 아니라 **로봇이 스스로
믿는 "내가 지금 어느 쪽을 보고 있는가"(yaw)가 목표 좌표 체계와 어긋난다**는 데 있다.

## 2. 핵심 가설 (검증 필요)

`heading_calibration_node`(GPS 모션 기반 절대 heading으로 EKF yaw를 1회 보정,
`/set_pose` 사용)는 3차 시도 **전에 정상적으로 발동**했다(로그로 확인: "Aligned EKF
yaw to GPS motion-based heading"). 그런데도 3차는 틀렸다 — 즉 "heading_calibration이
발동했는가"는 원인이 아니다.

**가설**: `heading_calibration_node`는 EKF의 yaw만 `/set_pose`로 고친다. 반면
`/fromLL`(그리고 `/odometry/gps`)은 `navsat_transform_node`가 처리하는데, 이 노드는
`wait_for_datum: false` 설정 때문에 **첫 GPS fix 시점에 자기만의 내부 방향 기준을
한 번 확정**하고 이후 EKF가 어떻게 보정되든 그 기준을 갱신하지 않는다. 즉:

- EKF의 yaw (로봇이 스스로 인식하는 방향) → heading_calibration이 사후 보정
- navsat_transform의 내부 방향 기준 (위경도 변환에 쓰임) → **아무도 사후 보정 못 함**

이 둘이 서로 다른 시점에 독립적으로 고정되어 어긋나면, `_prepare_map_goal`이
(보정된) EKF 기준으로 목표까지의 yaw를 계산하는데 목표 좌표 자체는 (보정 안 된)
navsat_transform 기준으로 만들어진 거라 결과가 틀어질 수 있다.

**부가 단서**: 부팅 시 `navsat_transform_node`가 다음 에러를 ~4초간 15회 이상
연속으로 낸다:
```
[navsat_transform_node]: Could not obtain map -> base_link transform.
Will not remove offset of navsat device from robot's origin
```
이 순간이 datum 확정 시점과 겹친다면, GPS 안테나 장착 오프셋(base_link 기준 전방
0.2896m·측면 0.045m, `description.launch.py`의 `base_to_gps_tf` 참조)을 제대로
제거하지 못한 채 datum이 잡혔을 가능성이 있다 — 매 부팅 방향 정합성이 달라지는
원인 중 하나로 의심된다.

## 3. 관련이지만 별개인 발견 — TF 이중 발행 (시도했으나 원복, 손대지 말 것)

2026-08-07 감사가 짚었던 "base_link의 TF 부모가 둘"(EKF의 `map->base_link` vs
`eclipse_test_controller`의 `odom->base_link`) 문제를 오늘 고치려고
`eclipse_test_controller.py:310`의 `create_timer(TF_PUBLISH_DT,
self.publish_odom_tf)`를 비활성화했다.

**결과: 더 나빠졌다.** `map -> base_link` 조회가 부팅 트랜지언트가 아니라
**지속적으로** 실패하기 시작함. 이는 **EKF의 `world_frame: map / publish_tf: true`
설정이 실제로는 `map->base_link`를 직접 발행하지 못하고 있다**는 뜻이다. 지금까지
시스템이 굴러간 건 `eclipse_test_controller`의 `odom->base_link`가 (아마 어딘가의
`map->odom`과 체인으로 엮여) 우회적으로 `map->base_link`를 성립시켜준 덕분이었을
가능성이 크다. 즉시 원복했고 현재는 정상(트랜지언트만 있는) 상태다.

**→ TF 이중 발행 fix를 다시 시도하기 전에, 왜 EKF가 `map->base_link`를 직접 못
발행하는지부터 별도로 규명해야 한다.** 원인 모른 채 재시도하면 똑같이 깨진다.

## 4. 환경·접속 정보

| 항목 | 값 |
|---|---|
| Jetson SSH | IP는 세션마다 바뀜(오늘만 `10.10.1.43` → `172.20.10.7` → `10.10.1.43` 세 번 바뀜, Wi-Fi 핫스팟 전환 때문으로 추정) — **Lee에게 현재 IP 확인 필수**. 비밀번호는 위키 허브 `AGENTS.md` 참조. |
| 메인 컨테이너 | `eclipse_test3_autonomy_live` (`--rm`이라 죽으면 자동 삭제) |
| YOLO 사이드카 | `eclipse_test3_yolo_trt` |
| Jetson 워크스페이스 | `~/ewooni_docker_3` (호스트) → 컨테이너 내 `/workspaces/eclipse-test-2` |
| ROS_DOMAIN_ID | 27 |
| 로컬 셸에서 직접 ROS2 사용 가능 여부 | `/opt/ros/humble` 로컬에도 설치돼 있음. Jetson과 같은 네트워크(핑 되는 상태)면 `ROS_DOMAIN_ID=27`만 맞추고 **표준 ROS2 타입**(FromLL 등)은 로컬에서 바로 조회 가능. 단 `eclipse_pkg_msgs` 같은 **커스텀 인터페이스는 로컬에 없어서 안 됨** — 이건 `docker exec`로 컨테이너 안에서 호출해야 함(scp로 빌드 산출물 옮기려 하면 심볼릭 링크 깨짐, 하지 말 것). |

### 스택 기동/중지
```bash
# 기동 (nohup 필수 — SSH 세션이 완전히 분리 안 되고 hang할 수 있음, background로 넘어가도 정상)
ssh tars@<IP> 'cd ~/ewooni_docker_3 && nohup env ENABLE_YOLO_TRT=true ENABLE_FOXGLOVE=true \
  bash scripts/run_jetson_autonomy.sh start > /tmp/stack_start.log 2>&1 & echo LAUNCHED'
# 중지
ssh tars@<IP> 'cd ~/ewooni_docker_3 && bash scripts/run_jetson_autonomy.sh stop'
```
- **재빌드 필요할 때(신규 srv/msg 추가 등)**: `REBUILD_ECLIPSE_PKG=true`를 위 환경변수에
  추가해도 되지만, 이게 YOLO TRT 사이드카 컨테이너의 torch/cuda 사전 점검 통과에
  의존해서 **조용히 실패할 수 있다**(재빌드 안 됐는데 스택은 뜸). 신뢰할 수 있는 방법은
  사이드카를 거치지 않고 직접 빌드:
  ```bash
  ssh tars@<IP> 'docker run --rm --network host --ipc host \
    -v ~/ewooni_docker_3:/workspaces/eclipse-test-2 eclipse-test-2:humble \
    bash -lc "source /opt/ros/humble/setup.bash && cd /workspaces/eclipse-test-2 && \
    colcon build --packages-up-to eclipse_pkg --symlink-install \
    --build-base build_trt --install-base install_trt"'
  ```
  `Summary: 2 packages finished`가 나오는지 반드시 확인.
- **순수 파이썬/yaml 변경**(신규 인터페이스 없이 `.py`/`.yaml` 수정만)은 재빌드 불필요,
  스택 재시작만으로 반영됨(`colcon --symlink-install`이 src를 직접 심볼릭링크).
- **컨테이너를 `docker restart`하면 `docker exec`에 ROS PATH가 안 잡힌다** —
  `source /opt/ros/humble/setup.bash`를 먼저 하고 나서
  `source /workspaces/eclipse-test-2/install_trt/setup.bash`.

## 5. 재개 후 계획

### Phase 1 — EKF의 map->base_link 직접 발행 실패 원인 규명
- `ekf.yaml` 설정(`world_frame: map`, `two_d_mode: true`, `publish_tf: true`)이
  robot_localization 이 버전에서 기대대로 동작하는지 최소 재현으로 격리 테스트.
- `ekf_node` 자체 로그에 조용히 씹히는 경고가 있는지 `--ros-args --log-level debug`로
  기동해서 확인.
- `ros2 topic info -v /tf`로 실제 어느 노드가 어떤 frame pair를 발행하는지 재확인
  (이 세션에서 `ros2 topic echo /tf`, `ros2 topic hz /tf`가 discovery 문제로 계속
  실패했다 — `docker exec` 안에서 daemon stop 후 재시도할 것).

### Phase 2 — navsat_transform과 EKF 방향 기준 통합
Phase 1이 해결된 뒤:
- (a) GPS 첫 fix(=datum 확정) 전에 이미 올바른 절대 yaw가 잡히도록 순서 변경 검토
  (예: `heading_calibration`을 datum 확정 전에 먼저 수행하거나, `yaw_offset`을
  사전에 실측값으로 고정).
- (b) 혹은 `/fromLL` 결과에 사후 보정을 적용하는 방법(더 복잡하고 오류 여지 많음,
  (a)가 안 될 때만 고려).

### Phase 3 — 재검증
- 같은 5m 대각선 테스트(북, 남, 동, 서 각각 단독 방향으로, 대각선 말고 단일 축으로
  하는 게 사람이 육안으로 판단하기 쉬움)를 반복해서 명령 방향과 실제 이동 방향이
  **매번** 일치하는지 확인.
- `GPS_MIN_GOOD_FIX_STATUS`로 완화해둔 게이트(RTK Fixed 없이도 위경도 목표 허용)를
  이대로 유지할지 Lee와 재확인 — 방향 문제가 해결돼도 위치 오차(DGNSS hacc 수 m)는
  별개 리스크.

## 6. 오늘 만든/바꾼 파일 (전부 유지된 상태, 원복한 건 §3의 TF 타이머 건 하나뿐)

- `eclipse_pkg_msgs/srv/GpsGoal.srv` (신규)
- `eclipse_pkg_msgs/CMakeLists.txt` (GpsGoal.srv 등록)
- `eclipse_pkg/package.xml` (geographic_msgs 의존성 추가)
- `eclipse_pkg/eclipse_pkg/gps_waypoint_commander.py` (`/navigation/gps_goal` 서비스,
  `/fromLL` 연동, `GPS_MIN_GOOD_FIX_STATUS` 완화)
- `eclipse_pkg/launch/description.launch.py` (`heading_min_speed_mps: 0.15`)
- `eclipse_pkg/launch/tars_autonomy.launch.py` (`SetParameter('bond_timeout', 0.0)`)
- `eclipse_pkg/config/nav2_params_mudflat.yaml` (`movement_time_allowance: 30.0`)

모든 변경 파일 옆에 `.bak_*` 백업이 남아있다(예: `gps_waypoint_commander.py.bak_relaxfix`
가 완화 적용 직전 상태). 롤백 필요하면 이걸 참조.

## 7. 주의

- Jetson·실차 파일 수정 전 Lee 승인 필요.
- 실차 동작(goal 전송 등) 전 로봇이 안전한 공간에 있는지, 사람이 지켜보고 있는지 확인.
- ros2 CLI discovery가 이 환경에서 자주 불안정하다 — 한 번 실패를 곧이 믿지 말고
  daemon stop 후 재시도, 또는 `docker logs` 직접 grep으로 교차 확인.
