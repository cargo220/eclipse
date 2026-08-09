#!/usr/bin/env bash
# Jetson smoke: RealSense + thin YOLO 2D/3D for eclipse-test-2.
set -euo pipefail

WORKSPACE="${ECLIPSE_WORKSPACE:-/home/tars/eclipse-test-2}"
IMAGE="${ECLIPSE_DOCKER_IMAGE:-eclipse-test-2:humble-yolo}"
CONTAINER="${ECLIPSE_CONTAINER_NAME:-eclipse_test3_yolo_check}"
DOMAIN_ID="${ROS_DOMAIN_ID:-27}"
MODEL="${YOLO_MODEL:-/workspaces/eclipse-test-2/yolov8n.pt}"
DEVICE="${YOLO_DEVICE:-cpu}"
IMGSZ="${YOLO_IMGSZ:-320}"
START_REALSENSE="${START_REALSENSE:-true}"
HZ_SECONDS="${YOLO_HZ_SECONDS:-8}"
DETECTIONS_WAIT_SEC="${DETECTIONS_WAIT_SEC:-90}"
COLOR_PROFILE="${REALSENSE_COLOR_PROFILE:-424x240x30}"
DEPTH_PROFILE="${REALSENSE_DEPTH_PROFILE:-480x270x30}"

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

echo "workspace: $WORKSPACE"
echo "image: $IMAGE"
echo "model: $MODEL device: $DEVICE imgsz: $IMGSZ"

exec docker run --rm --name "$CONTAINER" \
  --network host --ipc host --privileged \
  -e ROS_DOMAIN_ID="$DOMAIN_ID" \
  -e YOLO_MODEL="$MODEL" \
  -e YOLO_DEVICE="$DEVICE" \
  -e YOLO_IMGSZ="$IMGSZ" \
  -e START_REALSENSE="$START_REALSENSE" \
  -e YOLO_HZ_SECONDS="$HZ_SECONDS" \
  -e DETECTIONS_WAIT_SEC="$DETECTIONS_WAIT_SEC" \
  -e REALSENSE_COLOR_PROFILE="$COLOR_PROFILE" \
  -e REALSENSE_DEPTH_PROFILE="$DEPTH_PROFILE" \
  -v /dev:/dev \
  -v "$WORKSPACE":/workspaces/eclipse-test-2 \
  "$IMAGE" \
  bash -lc '
    set -euo pipefail

    # ROS setup.bash touches optional vars; incompatible with set -u.
    set +u
    if [ -f /opt/ros/humble/setup.bash ]; then
      source /opt/ros/humble/setup.bash
    else
      echo "ROS Humble setup.bash not found" >&2
      exit 1
    fi

    if ! ros2 pkg prefix realsense2_camera >/dev/null 2>&1; then
      echo "realsense2_camera not found; run setup_jetson_yolo.sh" >&2
      exit 1
    fi

    if ! python3 -c "from ultralytics import YOLO" >/dev/null 2>&1; then
      echo "ultralytics not importable" >&2
      exit 1
    fi

    cd /workspaces/eclipse-test-2
    source install/setup.bash
    set -u

    if ! ros2 pkg executables eclipse_pkg | grep -qx "eclipse_pkg yolo_detect_node"; then
      echo "yolo_detect_node missing; rebuild eclipse_pkg" >&2
      exit 1
    fi

    rs_pid=""; yolo_pid=""
    cleanup() {
      if [ -n "${yolo_pid:-}" ]; then kill "$yolo_pid" 2>/dev/null || true; fi
      if [ -n "${rs_pid:-}" ]; then kill "$rs_pid" 2>/dev/null || true; fi
    }
    trap cleanup EXIT

    if [ "${START_REALSENSE}" = true ]; then
      ros2 launch eclipse_pkg realsense_d435.launch.py \
        color_profile:="${REALSENSE_COLOR_PROFILE}" \
        depth_profile:="${REALSENSE_DEPTH_PROFILE}" \
        > /tmp/rs_yolo_docker.log 2>&1 &
      rs_pid=$!
      for _ in $(seq 1 40); do
        if timeout 3 ros2 topic list 2>/dev/null | grep -qx /camera/camera/color/image_raw; then
          break
        fi
        if ! kill -0 "$rs_pid" 2>/dev/null; then
          tail -80 /tmp/rs_yolo_docker.log >&2 || true
          exit 1
        fi
        sleep 1
      done
    fi

    ros2 launch eclipse_pkg yolo_detect.launch.py \
      model:="${YOLO_MODEL}" \
      device:="${YOLO_DEVICE}" \
      imgsz:="${YOLO_IMGSZ}" \
      enable_3d:=true \
      allowed_classes:=person \
      > /tmp/yolo_docker.log 2>&1 &
    yolo_pid=$!

    found=false
    for _ in $(seq 1 "${DETECTIONS_WAIT_SEC}"); do
      if timeout 3 ros2 topic list 2>/dev/null | grep -qx /yolo/detections; then
        found=true
        break
      fi
      if ! kill -0 "$yolo_pid" 2>/dev/null; then
        tail -80 /tmp/yolo_docker.log >&2 || true
        exit 1
      fi
      sleep 1
    done
    if [ "$found" != true ]; then
      tail -80 /tmp/yolo_docker.log >&2 || true
      exit 1
    fi

    ros2 topic list | grep -E "yolo|camera/camera/(color|aligned_depth)" || true
    timeout "${YOLO_HZ_SECONDS}" ros2 topic hz /yolo/detections || true
    timeout 15 ros2 topic echo /yolo/detections --once || true
    if timeout 3 ros2 topic list 2>/dev/null | grep -qx /yolo/detections_3d; then
      timeout "${YOLO_HZ_SECONDS}" ros2 topic hz /yolo/detections_3d || true
      timeout 15 ros2 topic echo /yolo/detections_3d --once || true
    fi
    echo "YOLO docker check finished."
  '
