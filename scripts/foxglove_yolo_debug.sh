#!/usr/bin/env bash
# Laptop-side: Foxglove bridge for YOLO JPEG debug only (DOMAIN 27).
# Whitelists /yolo/debug_image/compressed — does not subscribe to color/raw.
#
# Usage:
#   ./scripts/foxglove_yolo_debug.sh
#   ./scripts/foxglove_yolo_debug.sh /yolo/debug_image
#
# Then in Foxglove Studio (or https://app.foxglove.dev):
#   Open connection → Foxglove WebSocket (NOT Rosbridge) → ws://127.0.0.1:8765
#   Add Image panel → topic: /yolo/debug_image/compressed
#
# One viewer only: stop rqt_yolo_debug.sh / other image subs while this runs.
# Do not open color/raw topics in Foxglove.
#
# Install once:
#   sudo apt-get install -y ros-humble-foxglove-bridge
set -euo pipefail

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-27}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd "$SCRIPT_DIR/.." && pwd)"
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$WORKSPACE/docker/fastdds_udp_only.xml}"
unset RMW_FASTRTPS_USE_QOS_FROM_XML

BASE_TOPIC="${1:-/yolo/debug_image}"
COMPRESSED_TOPIC="${BASE_TOPIC}/compressed"
PORT="${FOXGLOVE_PORT:-8765}"
ADDRESS="${FOXGLOVE_ADDRESS:-127.0.0.1}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

if [[ ! -r "$ROS_SETUP" ]]; then
  echo "ROS setup not readable: $ROS_SETUP" >&2
  exit 1
fi

if [[ "${FOXGLOVE_YOLO_DEBUG_REEXEC:-0}" != "1" ]]; then
  export FOXGLOVE_YOLO_DEBUG_REEXEC=1
  exec /bin/bash --noprofile --norc "$0" "$@"
fi

set +u
# shellcheck disable=SC1090
. "$ROS_SETUP"
set -u

if ! ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
  echo "foxglove_bridge not installed. Run:" >&2
  echo "  sudo apt-get install -y ros-humble-foxglove-bridge" >&2
  exit 1
fi

if ! ros2 pkg prefix vision_msgs >/dev/null 2>&1; then
  echo "vision_msgs not installed; Foxglove cannot decode YOLO detections. Run:" >&2
  echo "  sudo apt-get update && sudo apt-get install -y ros-humble-vision-msgs" >&2
  exit 1
fi

# Regex whitelist: only debug JPEG, 3D markers/detections, plus TF and GPS for map navigation.
WHITELIST="['${COMPRESSED_TOPIC}', '/tf', '/tf_static', '/gps/fix', '/goal_pose', '/yolo/detections_3d_markers', '/yolo/detections_3d']"

echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "compressed only: ${COMPRESSED_TOPIC}"
echo "Foxglove WebSocket: ws://${ADDRESS}:${PORT}"
echo "In Foxglove: Image panel → ${COMPRESSED_TOPIC}"
echo "One subscriber: stop rqt_yolo_debug.sh if it is running"
echo "Stop: Ctrl+C"

exec ros2 run foxglove_bridge foxglove_bridge --ros-args \
  -p "port:=${PORT}" \
  -p "address:=${ADDRESS}" \
  -p "topic_whitelist:=${WHITELIST}" \
  -p "service_whitelist:=['']" \
  -p "param_whitelist:=['']" \
  -p "client_topic_whitelist:=['/goal_pose', '/clicked_point', '/initialpose']" \
  -p "send_buffer_limit:=10000000"
