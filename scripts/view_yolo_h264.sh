#!/usr/bin/env bash
# Laptop-side: receive Jetson H.264 RTP/UDP debug preview.
#
# Usage:
#   ./scripts/view_yolo_h264.sh
#   H264_UDP_PORT=5600 ./scripts/view_yolo_h264.sh
#
# Needs: gstreamer1.0-tools + decoder (gstreamer1.0-libav → avdec_h264)
#   sudo apt-get install -y gstreamer1.0-tools gstreamer1.0-libav \
#     gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad
set -euo pipefail

PORT="${H264_UDP_PORT:-5600}"

if ! command -v gst-launch-1.0 >/dev/null 2>&1; then
  echo "gst-launch-1.0 missing. Install gstreamer1.0-tools" >&2
  exit 1
fi

if ! gst-inspect-1.0 avdec_h264 >/dev/null 2>&1; then
  echo "avdec_h264 missing. Install:" >&2
  echo "  sudo apt-get install -y gstreamer1.0-libav" >&2
  exit 1
fi

if ! gst-inspect-1.0 h264parse >/dev/null 2>&1; then
  echo "h264parse missing. Install:" >&2
  echo "  sudo apt-get install -y gstreamer1.0-plugins-bad" >&2
  exit 1
fi

echo "Listening H.264 RTP on UDP port ${PORT}"
echo "Start Jetson live with H264_UDP_ENABLE=true H264_UDP_HOST=<this-laptop-ip>"
echo "Stop: Ctrl+C"

exec gst-launch-1.0 -e \
  udpsrc port="${PORT}" \
    caps='application/x-rtp,media=(string)video,clock-rate=(int)90000,encoding-name=(string)H264,payload=(int)96' \
  ! rtph264depay \
  ! h264parse \
  ! avdec_h264 \
  ! videoconvert \
  ! autovideosink sync=false
