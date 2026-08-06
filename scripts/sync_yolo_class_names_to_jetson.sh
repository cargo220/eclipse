#!/usr/bin/env bash
# Sync YOLO class-name fix to Jetson + optional rebuild.
#
# Usage:
#   JETSON_PASSWORD='***' ./scripts/sync_yolo_class_names_to_jetson.sh
#   JETSON_HOST=172.20.10.2 JETSON_PASSWORD='***' REBUILD=true ./scripts/...
#
# Defaults: user=tars host=172.20.10.2 remote=/home/tars/eclipse-test-2
# Password is NOT stored in this file — pass via JETSON_PASSWORD env (or SSH key).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"
JETSON_HOST="${JETSON_HOST:-172.20.10.2}"
JETSON_USER="${JETSON_USER:-tars}"
JETSON_PASSWORD="${JETSON_PASSWORD:-}"
REMOTE_WS="${REMOTE_WS:-/home/tars/eclipse-test-2}"
REBUILD="${REBUILD:-true}"
SSH_TARGET="${JETSON_USER}@${JETSON_HOST}"
SSH_OPTS=(-o ConnectTimeout=12 -o StrictHostKeyChecking=accept-new)

FILES=(
  "src/eclipse_pkg/eclipse_pkg/yolo_detect_node.py"
  "src/eclipse_pkg/launch/yolo_detect.launch.py"
  "scripts/run_yolo_trt_live.sh"
  "scripts/run_jetson_description.sh"
)

if [[ -n "${JETSON_PASSWORD}" ]]; then
  if ! command -v sshpass >/dev/null 2>&1; then
    echo "ERROR: JETSON_PASSWORD set but sshpass not installed." >&2
    echo "  sudo apt install sshpass   OR use SSH keys" >&2
    exit 1
  fi
  export SSHPASS="${JETSON_PASSWORD}"
  SSH=(sshpass -e ssh "${SSH_OPTS[@]}" -o PreferredAuthentications=password -o PubkeyAuthentication=no)
  SCP=(sshpass -e scp "${SSH_OPTS[@]}" -o PreferredAuthentications=password -o PubkeyAuthentication=no)
else
  SSH=(ssh "${SSH_OPTS[@]}")
  SCP=(scp "${SSH_OPTS[@]}")
fi

ssh_cmd() { "${SSH[@]}" "${SSH_TARGET}" "$@"; }

echo "local:  ${LOCAL_WS}"
echo "remote: ${SSH_TARGET}:${REMOTE_WS}"
echo "rebuild:${REBUILD}"
echo "auth:   $([ -n "${JETSON_PASSWORD}" ] && echo password-env || echo ssh-key/agent)"

if ! ssh_cmd "test -d '${REMOTE_WS}'"; then
  echo "ERROR: cannot reach ${SSH_TARGET} or missing ${REMOTE_WS}" >&2
  exit 1
fi

for rel in "${FILES[@]}"; do
  src="${LOCAL_WS}/${rel}"
  [[ -f "${src}" ]] || { echo "ERROR: missing ${src}" >&2; exit 1; }
  ssh_cmd "mkdir -p '${REMOTE_WS}/$(dirname "${rel}")'"
  "${SCP[@]}" "${src}" "${SSH_TARGET}:${REMOTE_WS}/${rel}"
  echo "PUT ${rel}"
done

ssh_cmd "grep -n 'Force COCO/fallback names' '${REMOTE_WS}/src/eclipse_pkg/eclipse_pkg/yolo_detect_node.py' | head -3"

if [[ "${REBUILD}" == "true" ]]; then
  echo "remote colcon build eclipse_pkg..."
  ssh_cmd "docker run --rm --network host \
    -v '${REMOTE_WS}:/workspaces/eclipse-test-2' \
    -w /workspaces/eclipse-test-2 \
    eclipse-test-2:humble-yolo-trt \
    bash -lc 'set -e
      source /opt/ros/humble/setup.bash 2>/dev/null || source /opt/ros/humble/install/setup.bash
      colcon build --packages-select eclipse_pkg --symlink-install
      echo BUILD_EXIT:0
    '"
fi

echo
echo "Done. On Jetson:"
echo "  ENABLE_YOLO_TRT=true REBUILD_ECLIPSE_PKG=false ./scripts/run_jetson_description.sh"
