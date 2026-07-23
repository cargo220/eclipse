#!/usr/bin/env bash
# First-time Jetson prep for thin YOLO on eclipse-test-2.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd "$SCRIPT_DIR/.." && pwd)"
BASE_IMAGE="${ECLIPSE_BASE_IMAGE:-eclipse-test-2:humble}"
RS_IMAGE="${ECLIPSE_REALSENSE_IMAGE:-eclipse-test-2:humble-realsense}"
YOLO_IMAGE="${ECLIPSE_DOCKER_IMAGE:-eclipse-test-2:humble-yolo}"

cd "$WORKSPACE"

echo "workspace: $WORKSPACE"
echo "base: $BASE_IMAGE → $RS_IMAGE → $YOLO_IMAGE"

if ! command -v docker >/dev/null 2>&1; then
  echo "docker not found" >&2
  exit 1
fi

if ! docker image inspect "$BASE_IMAGE" >/dev/null 2>&1; then
  echo "missing base image: $BASE_IMAGE" >&2
  exit 1
fi

if [ ! -f "$WORKSPACE/yolov8n.pt" ]; then
  echo "WARN: $WORKSPACE/yolov8n.pt missing" >&2
fi

echo "=== build RealSense layer ==="
docker build -f docker/jetson_realsense.Dockerfile -t "$RS_IMAGE" .

echo "=== build YOLO layer ==="
docker build -f docker/jetson_yolo.Dockerfile -t "$YOLO_IMAGE" .

echo "=== colcon build eclipse_pkg ==="
docker run --rm --network host --ipc host \
  -e HOME=/tmp \
  -v "$WORKSPACE":/workspaces/eclipse-test-2 \
  "$YOLO_IMAGE" \
  bash -lc '
    set -eo pipefail
    set +u
    source /opt/ros/humble/setup.bash
    # setuptools>=71 needs packaging with strip_trailing_zero; base image may ship packaging 21.x
    python3 -m pip install --no-cache-dir "packaging>=23,<26"
    cd /workspaces/eclipse-test-2
    colcon build --packages-select eclipse_pkg --paths src/eclipse_pkg
    source install/setup.bash
    set -u
    ros2 pkg executables eclipse_pkg | grep yolo
    python3 -c "from ultralytics import YOLO; print(\"ultralytics ok\")"
  '

echo
echo "Setup done. Smoke:"
echo "  ECLIPSE_WORKSPACE=$WORKSPACE bash scripts/run_yolo_docker_check.sh"
echo "GPU fallback (if CPU fails / after CUDA torch):"
echo "  YOLO_DEVICE=0 bash scripts/run_yolo_docker_check.sh"
