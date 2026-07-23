#!/usr/bin/env bash
# Laptop-side helper: view YOLO JPEG debug over DOMAIN_ID 27.
# Default: /yolo/debug_image/compressed → local raw → rqt_image_view
# Usage: ./scripts/rqt_yolo_debug.sh [/yolo/debug_image]
#
# Prefer ./scripts/foxglove_yolo_debug.sh (direct compressed, no repub).
# Do not run this together with Foxglove — one image subscriber only.
set -euo pipefail

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-27}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
# UDP-only profile matches Jetson containers. Do NOT set
# RMW_FASTRTPS_USE_QOS_FROM_XML=1 — freezes history payload ~35B.
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-/home/lee/eclipse-test-2/docker/fastdds_udp_only.xml}"
unset RMW_FASTRTPS_USE_QOS_FROM_XML

BASE_TOPIC="${1:-/yolo/debug_image}"
COMPRESSED_TOPIC="${BASE_TOPIC}/compressed"
LOCAL_TOPIC="${BASE_TOPIC}_view"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

if [[ ! -r "$ROS_SETUP" ]]; then
  echo "ROS setup not readable: $ROS_SETUP" >&2
  exit 1
fi

if [[ "${RQT_YOLO_DEBUG_REEXEC:-0}" != "1" ]]; then
  export RQT_YOLO_DEBUG_REEXEC=1
  exec /bin/bash --noprofile --norc "$0" "$@"
fi

# ament setup.bash is not set -u safe (AMENT_TRACE_SETUP_FILES, etc.)
set +u
# shellcheck disable=SC1090
. "$ROS_SETUP"
set -u

# Network carries JPEG; expand to local Image for rqt_image_view.
REPUB_PID=""
cleanup() {
  if [[ -n "${REPUB_PID}" ]] && kill -0 "${REPUB_PID}" 2>/dev/null; then
    kill "${REPUB_PID}" 2>/dev/null || true
    wait "${REPUB_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

ros2 run image_transport republish compressed raw --ros-args \
  -r "in/compressed:=${COMPRESSED_TOPIC}" \
  -r "out:=${LOCAL_TOPIC}" &
REPUB_PID=$!
sleep 1

echo "compressed: ${COMPRESSED_TOPIC}"
echo "local view: ${LOCAL_TOPIC}"
echo "note: prefer foxglove_yolo_debug.sh; do not also open Foxglove"
exec ros2 run rqt_image_view rqt_image_view "${LOCAL_TOPIC}"
