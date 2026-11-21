#!/bin/bash
# AERIXIS · drone camera in its own window over the SIYI IP link (2026-11-19).
#   tools/camera_window.sh [rtsp-url]        default: the A8 mini at 192.168.144.25
# Read-only: it only pulls the camera's RTSP video. It never uses the camera's control port (UDP 37260): the
# Pi's tracker steers the gimbal through it, and the A8 answers only the last sender.
# Low latency: no jitter buffer (latency=0), late frames dropped, shown as they arrive (sync=false).
# Retries by itself when the link drops (cable, range); closing the window or Ctrl+C stops it.
URL=${1:-rtsp://192.168.144.25:8554/main.264}
[ -n "$DISPLAY$WAYLAND_DISPLAY" ] || { echo "No desktop display: run this from your desktop session"; exit 1; }
DEC=avdec_h264
gst-inspect-1.0 vah264dec >/dev/null 2>&1 && DEC=vah264dec        # hardware H.264 decoder when available
LOG=$(mktemp); trap 'rm -f "$LOG"' EXIT
echo "AERIXIS camera window: $URL (decoder $DEC). Close the window or press Ctrl+C to stop."
while true; do
  gst-launch-1.0 rtspsrc location="$URL" latency=0 drop-on-latency=true ! rtph264depay ! h264parse ! "$DEC" \
    ! videoconvert ! autovideosink sync=false >"$LOG" 2>&1
  grep -qiE "window was closed|interrupt" "$LOG" && exit 0
  echo "$(date +%T) stream stopped ($(grep -m1 -iE 'error|could not' "$LOG" | cut -c1-110)); retrying in 2 s"
  sleep 2
done
