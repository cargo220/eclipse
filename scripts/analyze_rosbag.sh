#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

BAG_DIR="${BAG_DIR:-rosbags}"
REPORT_ROOT="${REPORT_ROOT:-reports/rosbag_analysis}"
ESTIMATOR="${ESTIMATOR:-scripts/estimate_experimental_params.py}"
ESTIMATE_MODE="${ESTIMATE_MODE:-reference_speed}"

usage() {
  cat <<'EOF'
Usage:
  scripts/analyze_rosbag.sh [bag_name_or_path] [-- extra_analyzer_args...]

Examples:
  scripts/analyze_rosbag.sh
  scripts/analyze_rosbag.sh bag01
  scripts/analyze_rosbag.sh rosbags/bag01
  scripts/analyze_rosbag.sh bag01 -- --start 2.0 --end 18.0

Environment:
  BAG_DIR        Default rosbag directory. Default: rosbags
  REPORT_ROOT   Default report root. Default: reports/rosbag_analysis
  ESTIMATOR     Estimator script path. Default: scripts/estimate_experimental_params.py
  ESTIMATE_MODE Estimator mode. Default: reference_speed
EOF
}

source_if_exists() {
  local setup_file="$1"
  if [ -f "${setup_file}" ]; then
    set +u
    # shellcheck disable=SC1090
    source "${setup_file}"
    set -u
  fi
}

latest_bag_path() {
  local latest
  latest="$(
    find "${BAG_DIR}" -maxdepth 1 -mindepth 1 -type d -printf '%T@ %p\n' 2>/dev/null \
      | sort -nr \
      | awk 'NR == 1 {sub(/^[^ ]+ /, ""); print}'
  )"
  if [ -z "${latest}" ]; then
    echo "No rosbag directories found under ${BAG_DIR}." >&2
    exit 1
  fi
  printf '%s\n' "${latest}"
}

resolve_bag_path() {
  local bag_arg="$1"
  if [ -z "${bag_arg}" ]; then
    latest_bag_path
    return
  fi

  if [ -d "${bag_arg}" ]; then
    printf '%s\n' "${bag_arg}"
    return
  fi

  if [ -d "${BAG_DIR}/${bag_arg}" ]; then
    printf '%s\n' "${BAG_DIR}/${bag_arg}"
    return
  fi

  echo "Rosbag directory not found: ${bag_arg}" >&2
  echo "Tried: ${bag_arg} and ${BAG_DIR}/${bag_arg}" >&2
  exit 1
}

safe_name() {
  local value="$1"
  local cleaned
  cleaned="$(printf '%s' "${value}" | tr -cd '[:alnum:]_.-')"
  if [ -z "${cleaned}" ]; then
    cleaned="bag"
  fi
  printf '%s\n' "${cleaned}"
}

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
  usage
  exit 0
fi

BAG_ARG=""
if [ "$#" -gt 0 ] && [ "${1}" != "--" ]; then
  BAG_ARG="$1"
  shift
fi
if [ "${1:-}" = "--" ]; then
  shift
fi
EXTRA_ANALYZER_ARGS=("$@")

source_if_exists "/opt/ros/humble/setup.bash"
source_if_exists "install/setup.bash"

if [ ! -f "${ESTIMATOR}" ]; then
  echo "Estimator script not found: ${ESTIMATOR}" >&2
  exit 1
fi

BAG_PATH="$(resolve_bag_path "${BAG_ARG}")"
if [ ! -f "${BAG_PATH}/metadata.yaml" ]; then
  echo "Selected directory does not look like a rosbag2 directory: ${BAG_PATH}" >&2
  echo "Missing metadata.yaml" >&2
  exit 1
fi

BAG_NAME="$(safe_name "$(basename "${BAG_PATH}")")"
OUTPUT_DIR="${REPORT_ROOT}/${BAG_NAME}"
mkdir -p "${OUTPUT_DIR}"

echo "Rosbag: ${BAG_PATH}"
echo "Report directory: ${OUTPUT_DIR}"
echo "Report name: ${BAG_NAME}"
echo "Estimate mode: ${ESTIMATE_MODE}"
echo

python3 "${ESTIMATOR}" \
  --bag "${BAG_PATH}" \
  --mode "${ESTIMATE_MODE}" \
  --scenario "${BAG_NAME}" \
  --output-md "${OUTPUT_DIR}/${BAG_NAME}_${ESTIMATE_MODE}.md" \
  --output-yaml "${OUTPUT_DIR}/${BAG_NAME}_${ESTIMATE_MODE}.yaml" \
  "${EXTRA_ANALYZER_ARGS[@]}"

echo
echo "Markdown report: ${OUTPUT_DIR}/${BAG_NAME}_${ESTIMATE_MODE}.md"
echo "YAML report: ${OUTPUT_DIR}/${BAG_NAME}_${ESTIMATE_MODE}.yaml"
