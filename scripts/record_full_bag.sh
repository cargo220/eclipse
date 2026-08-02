#!/usr/bin/env bash
set -euo pipefail

mkdir -p rosbags

if [ -f install/setup.bash ]; then
  # shellcheck disable=SC1091
  source install/setup.bash
fi

stamp="$(date +%Y%m%d_%H%M%S)"
prefix="${1:-test2_full}"
output="rosbags/${prefix}_${stamp}"

echo "Recording all ROS topics to ${output}"
ros2 bag record -a -o "${output}"
