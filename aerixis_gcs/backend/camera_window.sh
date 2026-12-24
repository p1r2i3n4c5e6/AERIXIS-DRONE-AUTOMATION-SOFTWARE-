#!/bin/bash
# AERIXIS · drone camera in its own window over the SIYI IP link (2026-11-19).
#   backend/camera_window.sh [rtsp-url]      default: the A8 mini at 192.168.144.25
# Read-only: it only pulls the camera's RTSP video. It never uses the camera's control port (UDP 37260): the
# Pi's tracker steers the gimbal through it, and the A8 answers only the last sender.
# Low latency: no jitter buffer (latency=0), late frames dropped, shown as they arrive (sync=false).
# Retries by itself when the link drops (cable, range); closing the window or Ctrl+C stops it.
URL=${1:-rtsp://192.168.144.25:8554/main.264}
[ -n "$DISPLAY$WAYLAND_DISPLAY" ] || { echo "No desktop display: run this from your desktop session"; exit 1; }
# Decoder chosen from the stream itself (2026-12-09): the A8 sends H.265 on "main.264" when set to H.265 in its
# settings, and a fixed H.264 chain failed with "not-linked" (no picture). decodebin picks the depayloader, parser
# and the best decoder (hardware vah264dec / vah265dec when present) for whatever the camera sends.
# Through an MK15 Wi-Fi hotspot (the camera is behind a gateway) UDP video lost 14-30 % of its packets = blocky picture;
# TCP lost none at 25 fps (measured 2026-12-23). On the HM30 cable the camera is on the laptop's own network: UDP, no buffer.
# With the HM30 on a router (2026-12-24) it is on that network too, but the way there is Wi-Fi: TCP.
HOST=$(echo "$URL" | sed -E 's#^rtsp://([^/@]*@)?([^:/]+).*#\2#')
MODE=(latency=0 drop-on-latency=true)
# The AERIXIS Link app on an MK15 (address outside 192.168.144.x) passes the camera on by TCP only.
WAY=$(ip route get "$HOST" 2>/dev/null); DEV=$(sed -nE '1s/.* dev ([^ ]+).*/\1/p' <<<"$WAY")
if [[ "$HOST" != 192.168.144.* || "$WAY" == *" via "* || -e "/sys/class/net/$DEV/wireless" ]]; then MODE=(protocols=tcp latency=100); fi
LOG=$(mktemp); trap 'rm -f "$LOG"' EXIT
echo "AERIXIS camera window: $URL (H.264 or H.265, decoder chosen automatically). Close the window or press Ctrl+C to stop."
while true; do
  gst-launch-1.0 rtspsrc location="$URL" "${MODE[@]}" ! decodebin \
    ! videoconvert ! autovideosink sync=false >"$LOG" 2>&1
  grep -qiE "window was closed|interrupt" "$LOG" && exit 0
  # Started by a ground station that is gone now (also after a crash): do not keep trying for nobody.
  [ -z "$AERIXIS_GCS_PID" ] || kill -0 "$AERIXIS_GCS_PID" 2>/dev/null || exit 0
  echo "$(date +%T) stream stopped ($(grep -m1 -iE 'error|could not' "$LOG" | cut -c1-110)); retrying in 2 s"
  sleep 2
done
