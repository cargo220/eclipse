#!/usr/bin/env bash
# Smoke-test D435 inside the RealSense Docker image on Jetson.
# Does not start the full eclipse robot stack.
set -euo pipefail

WORKSPACE="${ECLIPSE_WORKSPACE:-/home/tars/Workspaces/Test_ws/eclipse-v3}"
IMAGE="${ECLIPSE_DOCKER_IMAGE:-eclipse-v3:humble-realsense}"
CONTAINER="${ECLIPSE_CONTAINER_NAME:-eclipse_v3_realsense_check}"
DOMAIN_ID="${ROS_DOMAIN_ID:-27}"
HZ_SECONDS="${REALSENSE_HZ_SECONDS:-8}"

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
echo "container: $CONTAINER"
echo "ROS_DOMAIN_ID: $DOMAIN_ID"
echo "hz sample seconds: $HZ_SECONDS"

exec docker run --rm --name "$CONTAINER" \
  --network host --ipc host --privileged \
  -e ROS_DOMAIN_ID="$DOMAIN_ID" \
  -e REALSENSE_HZ_SECONDS="$HZ_SECONDS" \
  -v /dev:/dev \
  -v "$WORKSPACE":/workspaces/eclipse-v3 \
  "$IMAGE" \
  bash -lc '
    set -euo pipefail

    if [ -f /opt/ros/humble/setup.bash ]; then
      source /opt/ros/humble/setup.bash
    elif [ -f /opt/ros/humble/install/setup.bash ]; then
      source /opt/ros/humble/install/setup.bash
    else
      echo "ROS Humble setup.bash not found" >&2
      exit 1
    fi

    if ! ros2 pkg prefix realsense2_camera >/dev/null 2>&1; then
      echo "realsense2_camera not found in image $IMAGE" >&2
      echo "Build: docker build -f docker/jetson_realsense.Dockerfile -t eclipse-v3:humble-realsense ." >&2
      exit 1
    fi

    cd /workspaces/eclipse-v3
    if [ -f install/setup.bash ]; then
      source install/setup.bash
    fi

    echo "Starting realsense_d435.launch.py ..."
    ros2 launch eclipse_pkg realsense_d435.launch.py &
    launch_pid=$!

    cleanup() {
      kill "$launch_pid" 2>/dev/null || true
      wait "$launch_pid" 2>/dev/null || true
    }
    trap cleanup EXIT

    echo "Waiting for color topic..."
    for _ in $(seq 1 30); do
      if ros2 topic list 2>/dev/null | grep -qx /camera/camera/color/image_raw; then
        break
      fi
      sleep 1
    done

    echo "=== topic list (camera) ==="
    ros2 topic list | grep -E "camera|realsense" || true

    echo "=== hz color (${REALSENSE_HZ_SECONDS}s) ==="
    timeout "${REALSENSE_HZ_SECONDS}" ros2 topic hz /camera/camera/color/image_raw || true

    echo "=== hz aligned depth (${REALSENSE_HZ_SECONDS}s) ==="
    timeout "${REALSENSE_HZ_SECONDS}" ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw || true

    echo "RealSense check finished."
  '
