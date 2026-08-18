#!/usr/bin/env bash
# AI 데이터 수집 스택 on Jetson.
#
# description_ai.launch.py 를 띄운다:
#   GPS/IMU/EKF/navsat + probe_sensor + eclipse_ai_controller + joy/gamepad + plotjuggler.
#
# run_jetson_launch.sh 와의 차이 (의도적):
#   - install_trt/setup.bash 를 source 한다. eclipse_ai_controller·probe_sensor
#     실행파일은 install_trt 에만 있다 (install/ 에는 없음).
#   - eclipse-test-2:humble 이미지를 기본으로 쓴다 (robot_localization 포함;
#     humble-yolo-trt 이미지에는 robot_localization 이 없어 EKF/navsat 불가).
#   - TARS_AI_DATASET_LOG 를 컨테이너로 전달 (기본 1 = JSONL 로깅 활성).
#
# 기본 워크스페이스 (ora-3 리뷰 §0/P1-9 수리 → 2026-08-11 재수리):
#   이 스크립트가 들어있는 워크스페이스를 그대로 쓴다 (run_jetson_autonomy.sh 와 동일
#   방식). 예전에는 트리 경로가 하드코딩돼 있어서, 워크스페이스를 옮길 때마다 스크립트가
#   옛 트리를 계속 가리켰다 — 처음엔 ~/eclipse-test-2, 그 다음엔 ~/ewooni_docker_5.
#   그 결과 "정본 소스"와 "실제 수집을 돌린 바이너리"의 provenance 가 갈렸고, 그것이
#   데이터 계약 오류(액션명 불일치 등)의 근원이었다. 자기 위치 기준으로 두면 워크스페이스를
#   또 복사·전환해도 이 문제가 재발하지 않는다.
#   다른 트리를 쓰려면 ECLIPSE_WORKSPACE 로 명시 오버라이드.
#   주의: eclipse_pkg 을 그 워크스페이스에서 install_trt 로 재빌드한 뒤 사용해야 한다
#         (eclipse_ai_controller·probe_sensor 실행파일은 install_trt 에만 있다).
#
# 사용:
#   ./scripts/run_jetson_description_ai.sh
#   PROBE_PORT=/dev/ttyACM1 ./scripts/run_jetson_description_ai.sh   # 기본은 고정 /dev/ttyPROBE
#   TARS_AI_DATASET_LOG=0 ./scripts/run_jetson_description_ai.sh   # 로깅 비활성
#
# 주의: eclipse_test_controller(description.launch.py) 와 동시 실행 금지
#       (같은 Dynamixel 버스). 실행 전 다른 컨트롤러 컨테이너가 없는지 확인할 것.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="${ECLIPSE_WORKSPACE:-$(cd "$SCRIPT_DIR/.." && pwd)}"
IMAGE="${ECLIPSE_DOCKER_IMAGE:-eclipse-test-2:humble}"
CONTAINER="${ECLIPSE_CONTAINER_NAME:-eclipse_test3_description_ai_live}"
DOMAIN_ID="${ROS_DOMAIN_ID:-27}"
LAUNCH_FILE="description_ai.launch.py"
ENABLE_FRONT_CAMERA="${ENABLE_FRONT_CAMERA:-false}"
FRONT_CAMERA_DEVICE="${FRONT_CAMERA_DEVICE:-/dev/video4}"
PROBE_PORT="${PROBE_PORT:-/dev/ttyPROBE}"
PROBE_BAUDRATE="${PROBE_BAUDRATE:-115200}"
TARS_AI_DATASET_LOG="${TARS_AI_DATASET_LOG:-1}"

if ! command -v docker >/dev/null 2>&1; then
  echo "docker command not found" >&2
  exit 1
fi

if [ ! -d "$WORKSPACE" ]; then
  echo "workspace not found: $WORKSPACE" >&2
  exit 1
fi

if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
  echo "container is already running: $CONTAINER" >&2
  exit 1
fi

cd "$WORKSPACE"

echo "workspace: $WORKSPACE"
echo "image: $IMAGE"
echo "container: $CONTAINER"
echo "ROS_DOMAIN_ID: $DOMAIN_ID"
echo "launch_file: $LAUNCH_FILE"
echo "probe_port: $PROBE_PORT (baud $PROBE_BAUDRATE)"
echo "TARS_AI_DATASET_LOG: $TARS_AI_DATASET_LOG"
echo "enable_front_camera: $ENABLE_FRONT_CAMERA"

docker run --rm --name "$CONTAINER" \
  --network host --ipc host --privileged \
  -e ROS_DOMAIN_ID="$DOMAIN_ID" \
  -e TARS_AI_DATASET_LOG="$TARS_AI_DATASET_LOG" \
  -e ENABLE_FRONT_CAMERA="$ENABLE_FRONT_CAMERA" \
  -e FRONT_CAMERA_DEVICE="$FRONT_CAMERA_DEVICE" \
  -e PROBE_PORT="$PROBE_PORT" \
  -e PROBE_BAUDRATE="$PROBE_BAUDRATE" \
  -v /dev:/dev \
  -v "$WORKSPACE":/workspaces/tars_ws \
  "$IMAGE" \
  bash -lc '
    # 마운트 지점은 워크스페이스 이름에 묶이지 않는 고정 경로를 쓴다. 예전에는
    # /workspaces/ewooni_docker_5 처럼 트리 이름이 박혀 있어, 워크스페이스를 옮기면
    # 호스트 경로와 컨테이너 경로가 서로 다른 트리를 가리키는 것처럼 읽혔다.
    cd /workspaces/tars_ws

    if [ ! -f install_trt/setup.bash ]; then
      echo "workspace install_trt/setup.bash not found; build the TRT install space first" >&2
      echo "(해당 워크스페이스에서 colcon build --merge-install 또는 install_trt 빌드 필요)" >&2
      exit 1
    fi
    source install_trt/setup.bash

    if ! ros2 pkg prefix robot_localization >/dev/null 2>&1; then
      echo "robot_localization package not found in this Docker image." >&2
      echo "Use the eclipse-test-2:humble image (it has robot_localization)." >&2
      exit 1
    fi

    if ! ros2 pkg executables eclipse_pkg 2>/dev/null | grep -q eclipse_ai_controller; then
      echo "eclipse_ai_controller not found in install_trt; rebuild eclipse_pkg into install_trt." >&2
      exit 1
    fi

    exec ros2 launch eclipse_pkg description_ai.launch.py \
      enable_front_camera:="$ENABLE_FRONT_CAMERA" \
      front_camera_device:="$FRONT_CAMERA_DEVICE" \
      probe_port:="$PROBE_PORT" \
      probe_baudrate:="$PROBE_BAUDRATE" \
      "$@"
  ' launch "$@"
