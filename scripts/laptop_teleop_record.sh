#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

DOMAIN_ID="${ROS_DOMAIN_ID:-27}"
BAG_DIR="${BAG_DIR:-rosbags}"
LABEL="${1:-bag}"
SAFE_LABEL="$(printf '%s' "${LABEL}" | tr -cd '[:alnum:]_-')"
if [ -z "${SAFE_LABEL}" ]; then
  SAFE_LABEL="bag"
fi

source_if_exists() {
  local setup_file="$1"
  if [ -f "${setup_file}" ]; then
    set +u
    # shellcheck disable=SC1090
    source "${setup_file}"
    set -u
  fi
}

next_bag_path() {
  local index=1
  local candidate
  while true; do
    candidate="$(printf '%s/%s%02d' "${BAG_DIR}" "${SAFE_LABEL}" "${index}")"
    if [ ! -e "${candidate}" ]; then
      printf '%s\n' "${candidate}"
      return 0
    fi
    index=$((index + 1))
  done
}

publish_stop() {
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1 || true
}

cleanup_teleop() {
  if [ -n "${TELEOP_PID:-}" ] && kill -0 "${TELEOP_PID}" 2>/dev/null; then
    kill "${TELEOP_PID}" 2>/dev/null || true
  fi
}

stop_recording() {
  if [ "${STOPPING:-0}" -eq 1 ]; then
    return
  fi
  STOPPING=1
  echo
  echo "Stopping robot command and closing rosbag..."
  publish_stop
  sleep 0.5
  if [ -n "${RECORD_PID:-}" ] && kill -0 "${RECORD_PID}" 2>/dev/null; then
    kill -INT "${RECORD_PID}" 2>/dev/null || true
    wait "${RECORD_PID}" 2>/dev/null || true
  fi
  cleanup_teleop
  echo "Saved rosbag: ${OUTPUT}"
  exit 0
}

source_if_exists "/opt/ros/humble/setup.bash"
source_if_exists "install/setup.bash"

export ROS_DOMAIN_ID="${DOMAIN_ID}"
mkdir -p "${BAG_DIR}"
OUTPUT="$(next_bag_path)"

if ! command -v ros2 >/dev/null 2>&1; then
  echo "ros2 command not found. Source ROS 2 Humble before running this script." >&2
  exit 1
fi

if ! command -v xterm >/dev/null 2>&1; then
  echo "xterm command not found. Install xterm or run teleop in a separate terminal." >&2
  exit 1
fi

if ! ros2 pkg prefix teleop_twist_keyboard >/dev/null 2>&1; then
  echo "teleop_twist_keyboard package not found in the current ROS environment." >&2
  exit 1
fi

trap stop_recording INT TERM
trap cleanup_teleop EXIT

echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "Recording all ROS topics to ${OUTPUT}"
echo "Press Ctrl+C in this terminal to stop recording."

ros2 bag record -a -o "${OUTPUT}" &
RECORD_PID=$!

sleep 2
if ! kill -0 "${RECORD_PID}" 2>/dev/null; then
  wait "${RECORD_PID}"
fi

xterm -T "TARS teleop" -e bash -lc \
  'echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"; ros2 run teleop_twist_keyboard teleop_twist_keyboard' &
TELEOP_PID=$!

if wait "${RECORD_PID}"; then
  echo "Saved rosbag: ${OUTPUT}"
else
  status=$?
  echo "ros2 bag record exited with status ${status}" >&2
  exit "${status}"
fi
