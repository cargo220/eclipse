#!/usr/bin/env bash
# Clone and build mgonzs13/yolo_ros into this workspace (source-only, GPL-3.0).
# Native ROS 2 Humble. Does not start the camera or YOLO nodes.
set -euo pipefail

WORKSPACE="${ECLIPSE_WORKSPACE:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
YOLO_SRC="${WORKSPACE}/src/yolo_ros"
YOLO_REPO="${YOLO_REPO:-https://github.com/mgonzs13/yolo_ros.git}"
YOLO_BRANCH="${YOLO_BRANCH:-main}"

cd "$WORKSPACE"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ROS Humble not found at /opt/ros/humble/setup.bash" >&2
  exit 1
fi
# shellcheck disable=SC1091
set +u
source /opt/ros/humble/setup.bash
set -u

if [ ! -d "$YOLO_SRC/.git" ]; then
  echo "Cloning yolo_ros → $YOLO_SRC"
  git clone --branch "$YOLO_BRANCH" --depth 1 "$YOLO_REPO" "$YOLO_SRC"
else
  echo "yolo_ros already present: $YOLO_SRC"
fi

if ! command -v uv >/dev/null 2>&1; then
  echo "Installing uv (required by yolo_ros launch)..."
  curl -LsSf https://astral.sh/uv/install.sh | sh
  export PATH="${HOME}/.local/bin:${PATH}"
fi

if ! command -v uv >/dev/null 2>&1; then
  echo "uv not on PATH after install; add ~/.local/bin to PATH and re-run." >&2
  exit 1
fi

echo "uv sync in yolo_ros (pins ultralytics)..."
(
  cd "$YOLO_SRC"
  uv sync
)

if command -v rosdep >/dev/null 2>&1; then
  echo "rosdep install (from-paths src)..."
  rosdep install --from-paths src --ignore-src -r -y || true
fi

echo "colcon build yolo packages..."
colcon build --symlink-install --packages-up-to yolo_bringup

echo
echo "Done. Next:"
echo "  source ${WORKSPACE}/install/setup.bash"
echo "  # Terminal A: ros2 launch eclipse_pkg realsense_d435.launch.py"
echo "  # Terminal B: ros2 launch eclipse_pkg yolo_detect.launch.py"
echo "  # Or: bash scripts/run_yolo_check.sh"
