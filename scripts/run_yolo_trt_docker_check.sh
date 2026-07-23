#!/usr/bin/env bash
# Jetson TensorRT smoke: RealSense (existing image) + YOLO engine (TRT image).
# Requires:
#   - eclipse-test-2:humble-realsense or humble-yolo (camera)
#   - eclipse-test-2:humble-yolo-trt (engine path)
#   - weights under WORKSPACE/weights/tensorrt/*.engine
set -euo pipefail

WORKSPACE="${ECLIPSE_WORKSPACE:-/home/tars/eclipse-test-2}"
RS_IMAGE="${ECLIPSE_RS_IMAGE:-eclipse-test-2:humble-yolo}"
TRT_IMAGE="${ECLIPSE_TRT_IMAGE:-eclipse-test-2:humble-yolo-trt}"
RS_CONTAINER="${ECLIPSE_RS_CONTAINER:-eclipse_test2_rs_trt}"
YOLO_CONTAINER="${ECLIPSE_YOLO_CONTAINER:-eclipse_test2_yolo_trt}"
DOMAIN_ID="${ROS_DOMAIN_ID:-27}"
MODEL="${YOLO_MODEL:-/workspaces/eclipse-test-2/weights/tensorrt/yolov8n_imgsz320_fp16.engine}"
# ROS launch types bare integers as INTEGER; use cuda:N so device stays STRING.
_raw_device="${YOLO_DEVICE:-0}"
if [[ "${_raw_device}" =~ ^[0-9]+$ ]]; then
  DEVICE="cuda:${_raw_device}"
else
  DEVICE="${_raw_device}"
fi
IMGSZ="${YOLO_IMGSZ:-320}"
# Use auto/true/false as plain strings; bare true/false become BOOL in ros2 launch.
FORCE_CPU_NMS="${YOLO_FORCE_CPU_NMS:-auto}"
START_REALSENSE="${START_REALSENSE:-true}"
HZ_SECONDS="${YOLO_HZ_SECONDS:-8}"
DETECTIONS_WAIT_SEC="${DETECTIONS_WAIT_SEC:-120}"
COLOR_PROFILE="${REALSENSE_COLOR_PROFILE:-424x240x30}"
DEPTH_PROFILE="${REALSENSE_DEPTH_PROFILE:-480x270x30}"
REBUILD_PKG="${REBUILD_ECLIPSE_PKG:-true}"

if ! command -v docker >/dev/null 2>&1; then
  echo "docker command not found" >&2
  exit 1
fi

if [ ! -d "$WORKSPACE" ]; then
  echo "workspace not found: $WORKSPACE" >&2
  exit 1
fi

if [ ! -f "${WORKSPACE}/weights/tensorrt/yolov8n_imgsz320_fp16.engine" ] \
  && [ "$MODEL" = "/workspaces/eclipse-test-2/weights/tensorrt/yolov8n_imgsz320_fp16.engine" ]; then
  echo "engine missing: ${WORKSPACE}/weights/tensorrt/yolov8n_imgsz320_fp16.engine" >&2
  exit 1
fi

# Always reclaim our smoke containers so restarts are not blocked by leftovers.
for c in "$RS_CONTAINER" "$YOLO_CONTAINER"; do
  docker rm -f "$c" >/dev/null 2>&1 || true
done
sleep 1
for c in "$RS_CONTAINER" "$YOLO_CONTAINER"; do
  if docker ps --format '{{.Names}}' | grep -qx "$c"; then
    echo "container still running after rm: $c" >&2
    exit 1
  fi
done

echo "workspace: $WORKSPACE"
echo "rs_image: $RS_IMAGE  trt_image: $TRT_IMAGE"
echo "model: $MODEL device: $DEVICE imgsz: $IMGSZ force_cpu_nms: $FORCE_CPU_NMS"

cleanup() {
  docker rm -f "$YOLO_CONTAINER" >/dev/null 2>&1 || true
  docker rm -f "$RS_CONTAINER" >/dev/null 2>&1 || true
}
trap cleanup EXIT

if [ "$START_REALSENSE" = true ]; then
  docker run -d --name "$RS_CONTAINER" \
    --network host --ipc host --privileged \
    -e ROS_DOMAIN_ID="$DOMAIN_ID" \
    -e REALSENSE_COLOR_PROFILE="$COLOR_PROFILE" \
    -e REALSENSE_DEPTH_PROFILE="$DEPTH_PROFILE" \
    -v /dev:/dev \
    -v "$WORKSPACE":/workspaces/eclipse-test-2 \
    "$RS_IMAGE" \
    bash -lc '
      set +u
      source /opt/ros/humble/setup.bash
      cd /workspaces/eclipse-test-2
      if [ -f install/setup.bash ]; then source install/setup.bash; fi
      set -u
      exec ros2 launch eclipse_pkg realsense_d435.launch.py \
        color_profile:="${REALSENSE_COLOR_PROFILE}" \
        depth_profile:="${REALSENSE_DEPTH_PROFILE}"
    ' >/tmp/rs_trt_container.log 2>&1

  echo "waiting for color topic..."
  found_color=false
  for _ in $(seq 1 50); do
    if docker run --rm --network host \
      -e ROS_DOMAIN_ID="$DOMAIN_ID" \
      "$RS_IMAGE" \
      bash -lc 'set +u; source /opt/ros/humble/setup.bash; set -u; \
        timeout 3 ros2 topic list 2>/dev/null | grep -qx /camera/camera/color/image_raw' \
      >/dev/null 2>&1; then
      found_color=true
      break
    fi
    if ! docker ps --format '{{.Names}}' | grep -qx "$RS_CONTAINER"; then
      docker logs "$RS_CONTAINER" 2>&1 | tail -80 >&2 || true
      exit 1
    fi
    sleep 1
  done
  if [ "$found_color" != true ]; then
    docker logs "$RS_CONTAINER" 2>&1 | tail -80 >&2 || true
    echo "color topic not found" >&2
    exit 1
  fi
fi

docker run --rm --name "$YOLO_CONTAINER" \
  --runtime nvidia --network host --ipc host --privileged \
  -e ROS_DOMAIN_ID="$DOMAIN_ID" \
  -e YOLO_MODEL="$MODEL" \
  -e YOLO_DEVICE="$DEVICE" \
  -e YOLO_IMGSZ="$IMGSZ" \
  -e YOLO_FORCE_CPU_NMS="$FORCE_CPU_NMS" \
  -e YOLO_HZ_SECONDS="$HZ_SECONDS" \
  -e DETECTIONS_WAIT_SEC="$DETECTIONS_WAIT_SEC" \
  -e REBUILD_ECLIPSE_PKG="$REBUILD_PKG" \
  -v /dev:/dev \
  -v "$WORKSPACE":/workspaces/eclipse-test-2 \
  "$TRT_IMAGE" \
  bash -lc '
    set -euo pipefail
    set +u
    if [ -f /opt/ros/humble/install/setup.bash ]; then
      source /opt/ros/humble/install/setup.bash
    elif [ -f /opt/ros/humble/setup.bash ]; then
      source /opt/ros/humble/setup.bash
    else
      echo "ROS Humble setup.bash not found" >&2
      exit 1
    fi
    set -u

    python3 -c "import torch; print(\"torch\", torch.__version__, \"cuda\", torch.cuda.is_available()); assert torch.cuda.is_available(), \"cuda false\""
    # Prefer image-pinned numpy==1.23.5 (Dockerfile). Runtime pip only if missing/wrong.
    if ! python3 -c "import numpy as np; v=np.__version__; print('numpy', v); raise SystemExit(0 if v.startswith('1.23.') else 1)"; then
      python3 -m pip install --quiet --timeout 60 "numpy==1.23.5" || true
    fi
    python3 -c "import numpy as np; print(\"numpy\", np.__version__); from ultralytics import YOLO; print(\"ultralytics-ok\")"

    cd /workspaces/eclipse-test-2
    # Keep TRT build out of the CPU/humble-yolo install tree.
    BUILD_BASE="${COLCON_BUILD_BASE:-build_trt}"
    INSTALL_BASE="${COLCON_INSTALL_BASE:-install_trt}"
    if [ "${REBUILD_ECLIPSE_PKG}" = true ] || [ ! -f "${INSTALL_BASE}/setup.bash" ]; then
      # dustynv colcon needs importlib_metadata.EntryPoints + packaging pin.
      python3 -m pip install --quiet --upgrade \
        "packaging>=23,<26" "setuptools>=65,<80" "importlib-metadata>=6,<8" || true
      set +u
      # eclipse_pkg depends on eclipse_pkg_msgs; build both into install_trt.
      colcon build --packages-up-to eclipse_pkg --symlink-install \
        --build-base "$BUILD_BASE" --install-base "$INSTALL_BASE"
      source "${INSTALL_BASE}/setup.bash"
      set -u
    else
      set +u
      source "${INSTALL_BASE}/setup.bash"
      set -u
    fi

    if ! ros2 pkg executables eclipse_pkg | grep -qx "eclipse_pkg yolo_detect_node"; then
      echo "yolo_detect_node missing after build" >&2
      exit 1
    fi

    yolo_pid=""
    cleanup_inner() {
      if [ -n "${yolo_pid:-}" ]; then kill "$yolo_pid" 2>/dev/null || true; fi
    }
    trap cleanup_inner EXIT

    ros2 launch eclipse_pkg yolo_detect.launch.py \
      model:="${YOLO_MODEL}" \
      device:="${YOLO_DEVICE}" \
      imgsz:="${YOLO_IMGSZ}" \
      force_cpu_nms:="${YOLO_FORCE_CPU_NMS}" \
      enable_3d:=true \
      allowed_classes:=person \
      > /tmp/yolo_trt.log 2>&1 &
    yolo_pid=$!

    found=false
    for _ in $(seq 1 "${DETECTIONS_WAIT_SEC}"); do
      if timeout 3 ros2 topic list 2>/dev/null | grep -qx /yolo/detections; then
        found=true
        break
      fi
      if ! kill -0 "$yolo_pid" 2>/dev/null; then
        tail -100 /tmp/yolo_trt.log >&2 || true
        exit 1
      fi
      sleep 1
    done
    if [ "$found" != true ]; then
      tail -100 /tmp/yolo_trt.log >&2 || true
      exit 1
    fi

    ros2 topic list | grep -E "yolo|camera/camera/(color|aligned_depth)" || true
    timeout "${YOLO_HZ_SECONDS}" ros2 topic hz /yolo/detections || true
    timeout 15 ros2 topic echo /yolo/detections --once || true
    if timeout 3 ros2 topic list 2>/dev/null | grep -qx /yolo/detections_3d; then
      timeout "${YOLO_HZ_SECONDS}" ros2 topic hz /yolo/detections_3d || true
      timeout 15 ros2 topic echo /yolo/detections_3d --once || true
    fi
    echo "YOLO TRT docker check finished."
  '

echo "SMOKE_EXIT:$?"
