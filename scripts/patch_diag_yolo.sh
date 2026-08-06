#!/usr/bin/env bash
set -euo pipefail
cd /home/tars/eclipse-test-2

echo "=== remove old patch container ==="
docker rm -f eclipse_diag_fix 2>/dev/null || true

echo "=== start base yolo image ==="
docker run -d --name eclipse_diag_fix eclipse-test-2:humble-yolo sleep 7200

echo "=== install build deps ==="
docker exec eclipse_diag_fix bash -lc '
set -e
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends \
  git build-essential cmake python3-colcon-common-extensions \
  ca-certificates curl unzip
'

echo "=== fetch diagnostics source ==="
docker exec eclipse_diag_fix bash -lc '
set -e
rm -rf /tmp/diag_ws /tmp/diagnostics.zip
mkdir -p /tmp/diag_ws/src
if curl -fsSL -o /tmp/diagnostics.zip https://github.com/ros/diagnostics/archive/refs/heads/humble.zip; then
  unzip -q /tmp/diagnostics.zip -d /tmp/diag_ws/src
  mv /tmp/diag_ws/src/diagnostics-humble /tmp/diag_ws/src/diagnostics
else
  git clone -b humble --depth 1 https://github.com/ros/diagnostics.git /tmp/diag_ws/src/diagnostics
fi
ls /tmp/diag_ws/src/diagnostics
'

echo "=== build diagnostic_updater ==="
docker exec eclipse_diag_fix bash -lc '
set -e
set +u
source /opt/ros/humble/setup.bash
set -u
cd /tmp/diag_ws
colcon build --packages-select diagnostic_updater --cmake-args -DCMAKE_BUILD_TYPE=Release
so=$(find install/diagnostic_updater -name libdiagnostic_updater.so | head -n1)
echo "built so=$so"
test -n "$so"
cp -v "$so" /opt/ros/humble/lib/libdiagnostic_updater.so
ldconfig
ls -la /opt/ros/humble/lib/libdiagnostic_updater.so
ldd /opt/ros/humble/lib/librealsense2_camera.so | grep diagnostic
'

echo "=== pin packaging ==="
docker exec eclipse_diag_fix bash -lc '
set -e
python3 -m pip install --no-cache-dir "packaging>=23,<26"
python3 -c "import packaging,setuptools; print(\"packaging\", packaging.__version__, \"setuptools\", setuptools.__version__)"
rm -rf /tmp/diag_ws /tmp/diagnostics.zip
'

echo "=== commit image ==="
docker commit eclipse_diag_fix eclipse-test-2:humble-yolo
docker rm -f eclipse_diag_fix

echo "=== verify image ==="
docker run --rm eclipse-test-2:humble-yolo bash -lc '
set -e
ls -la /opt/ros/humble/lib/libdiagnostic_updater.so
ldd /opt/ros/humble/lib/librealsense2_camera.so | grep diagnostic
python3 -c "import packaging; print(packaging.__version__)"
'
echo PATCH_OK
