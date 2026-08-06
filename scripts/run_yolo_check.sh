#!/usr/bin/env bash
# Local native smoke: RealSense (if not already up) + thin yolo_detect_node.
# Does not use Docker or yolo_ros/yolo_bringup.
set -euo pipefail

WORKSPACE="${ECLIPSE_WORKSPACE:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
HZ_SECONDS="${YOLO_HZ_SECONDS:-20}"
COLOR_WAIT_SEC="${YOLO_COLOR_WAIT_SEC:-90}"
DETECTIONS_WAIT_SEC="${YOLO_DETECTIONS_WAIT_SEC:-90}"
ECHO_TIMEOUT_SEC="${YOLO_ECHO_TIMEOUT_SEC:-30}"
START_REALSENSE="${START_REALSENSE:-true}"
MODEL="${YOLO_MODEL:-$WORKSPACE/yolov8n.pt}"
DEVICE="${YOLO_DEVICE:-cpu}"
# Lower-res defaults for faster CPU smoke (override via env).
IMGSZ="${YOLO_IMGSZ:-320}"
COLOR_PROFILE="${REALSENSE_COLOR_PROFILE:-424x240x30}"
# D435 depth often has 480x270; 424x240 is not always available.
DEPTH_PROFILE="${REALSENSE_DEPTH_PROFILE:-480x270x30}"

cd "$WORKSPACE"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ROS Humble not found" >&2
  exit 1
fi
# shellcheck disable=SC1091
set +u
source /opt/ros/humble/setup.bash
if [ -f install/setup.bash ]; then
  source install/setup.bash
fi
set -u

export ROS_DOMAIN_ID="$DOMAIN_ID"

if ! python3 -c "import ultralytics" >/dev/null 2>&1; then
  echo "ultralytics not found. Install: python3 -m pip install --user 'ultralytics>=8.0'" >&2
  exit 1
fi

if ! ros2 pkg prefix eclipse_pkg >/dev/null 2>&1; then
  echo "eclipse_pkg not found. Build: colcon build --packages-select eclipse_pkg" >&2
  exit 1
fi

if ! ros2 pkg executables eclipse_pkg | grep -qx 'eclipse_pkg yolo_detect_node'; then
  echo "yolo_detect_node not installed. Rebuild: colcon build --packages-select eclipse_pkg" >&2
  exit 1
fi

cleanup() {
  if [ -n "${yolo_pid:-}" ]; then kill "$yolo_pid" 2>/dev/null || true; wait "$yolo_pid" 2>/dev/null || true; fi
  if [ -n "${rs_pid:-}" ]; then kill "$rs_pid" 2>/dev/null || true; wait "$rs_pid" 2>/dev/null || true; fi
}
trap cleanup EXIT

if [ "$START_REALSENSE" = true ]; then
  if ! ros2 pkg prefix realsense2_camera >/dev/null 2>&1; then
    echo "realsense2_camera not found while START_REALSENSE=true" >&2
    exit 1
  fi
  echo "Starting realsense_d435.launch.py color_profile:=$COLOR_PROFILE depth_profile:=$DEPTH_PROFILE ..."
  ros2 launch eclipse_pkg realsense_d435.launch.py \
    color_profile:="$COLOR_PROFILE" \
    depth_profile:="$DEPTH_PROFILE" \
    > /tmp/rs_yolo_check.log 2>&1 &
  rs_pid=$!
  echo "Waiting for color topic (up to ${COLOR_WAIT_SEC}s)..."
  color_ok=false
  for i in $(seq 1 "$COLOR_WAIT_SEC"); do
    if timeout 3 ros2 topic list 2>/dev/null | grep -qx /camera/camera/color/image_raw; then
      color_ok=true
      echo "color topic up after ${i}s"
      break
    fi
    if [ -n "${rs_pid:-}" ] && ! kill -0 "$rs_pid" 2>/dev/null; then
      echo "realsense launch exited early; log:" >&2
      tail -80 /tmp/rs_yolo_check.log >&2 || true
      exit 1
    fi
    sleep 1
  done
  if [ "$color_ok" != true ]; then
    echo "color topic not found within ${COLOR_WAIT_SEC}s" >&2
    tail -40 /tmp/rs_yolo_check.log 2>/dev/null || true
    exit 1
  fi
else
  echo "START_REALSENSE=false — expecting existing /camera/camera/color/image_raw"
fi

echo "Starting yolo_detect.launch.py model:=$MODEL device:=$DEVICE imgsz:=$IMGSZ ..."
ros2 launch eclipse_pkg yolo_detect.launch.py \
  model:="$MODEL" \
  device:="$DEVICE" \
  imgsz:="$IMGSZ" \
  > /tmp/yolo_check_yolo.log 2>&1 &
yolo_pid=$!

echo "Waiting for /yolo/detections (up to ${DETECTIONS_WAIT_SEC}s)..."
det_ok=false
for i in $(seq 1 "$DETECTIONS_WAIT_SEC"); do
  if timeout 3 ros2 topic list 2>/dev/null | grep -qx /yolo/detections; then
    det_ok=true
    echo "detections topic up after ${i}s"
    break
  fi
  if ! kill -0 "$yolo_pid" 2>/dev/null; then
    echo "yolo launch exited early; log:" >&2
    tail -80 /tmp/yolo_check_yolo.log >&2 || true
    exit 1
  fi
  if [ $((i % 15)) -eq 0 ]; then
    echo "  still waiting... ${i}s"
    tail -5 /tmp/yolo_check_yolo.log 2>/dev/null || true
  fi
  sleep 1
done
if [ "$det_ok" != true ]; then
  echo "detections topic not found within ${DETECTIONS_WAIT_SEC}s; log:" >&2
  tail -80 /tmp/yolo_check_yolo.log >&2 || true
  exit 1
fi

echo "=== topic list (yolo/depth) ==="
ros2 topic list | grep -E 'yolo|camera/camera/(color|aligned_depth)' || true

echo "=== hz /yolo/detections (${HZ_SECONDS}s) ==="
timeout "${HZ_SECONDS}" ros2 topic hz /yolo/detections || true

echo "=== echo once /yolo/detections ==="
timeout "${ECHO_TIMEOUT_SEC}" ros2 topic echo /yolo/detections --once || true

echo "=== wait /yolo/detections_3d ==="
det3d_ok=false
for i in $(seq 1 30); do
  if timeout 3 ros2 topic list 2>/dev/null | grep -qx /yolo/detections_3d; then
    det3d_ok=true
    echo "detections_3d topic up after ${i}s"
    break
  fi
  sleep 1
done
if [ "$det3d_ok" = true ]; then
  echo "=== hz /yolo/detections_3d (${HZ_SECONDS}s) ==="
  timeout "${HZ_SECONDS}" ros2 topic hz /yolo/detections_3d || true
  echo "=== echo once /yolo/detections_3d ==="
  timeout "${ECHO_TIMEOUT_SEC}" ros2 topic echo /yolo/detections_3d --once || true
else
  echo "WARN: /yolo/detections_3d not found (depth/3d path may be idle)" >&2
fi

echo "YOLO check finished."
