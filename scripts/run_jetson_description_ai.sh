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
# 사용:
#   ./scripts/run_jetson_description_ai.sh
#   PROBE_PORT=/dev/ttyACM1 ./scripts/run_jetson_description_ai.sh   # 기본은 고정 /dev/ttyPROBE
#   TARS_AI_DATASET_LOG=0 ./scripts/run_jetson_description_ai.sh   # 로깅 비활성
#
# 주의: eclipse_test_controller(description.launch.py) 와 동시 실행 금지
#       (같은 Dynamixel 버스). 실행 전 다른 컨트롤러 컨테이너가 없는지 확인할 것.
set -euo pipefail

WORKSPACE="${ECLIPSE_WORKSPACE:-/home/tars/eclipse-test-2}"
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
  -v "$WORKSPACE":/workspaces/eclipse-test-2 \
  "$IMAGE" \
  bash -lc '
    cd /workspaces/eclipse-test-2

    if [ ! -f install_trt/setup.bash ]; then
      echo "workspace install_trt/setup.bash not found; build the TRT install space first." >&2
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
