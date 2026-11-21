#!/bin/bash
# AERIXIS clock hold for the Raspberry Pi 5 (2026-11-18). Run once with sudo:
#     sudo bash install_time_hold_pi.sh            (undo: sudo bash install_time_hold_pi.sh --remove)
#
# Why: the Pi 5 has no battery clock. At boot it resumes from the last saved time and Docker starts the
# AERIXIS container at once; when Wi-Fi then reaches a time server the clock JUMPS (seen +10 min on
# 2026-11-18, 20:25 -> 20:35, while the flight stack was running). The runtime ages its flight-controller
# data and times mission steps with that clock, so a jump in flight (e.g. a phone hotspot coming into
# range) can make fresh data look old -> "vehicle readiness lost" -> mission abort.
#
# What it does:
#   1. aerixis-time.service, at boot: turns NTP on, waits up to 40 s for the time to be set, then turns
#      NTP OFF so the clock never jumps until the next boot.
#   2. 2026-11-19: no internet in the field (the Pi booted 30 min behind and the drone dropped every GCS
#      request). After 5 s without internet time it takes the GCS LAPTOP's time instead, from the Date header
#      of the GCS web server over the SIYI link (GCS_TIME_URL, default http://192.168.144.30:8765/api/ports;
#      change it in /etc/default/aerixis-time). Only forward (this Pi resumes from a saved time in the past),
#      and the GCS must listen on the network (server.py --web-host 0.0.0.0).
#   3. Docker starts after that service, so the flight stack always starts on the final clock.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "Run with sudo: sudo bash $0"; exit 1; }

UNIT=/etc/systemd/system/aerixis-time.service
HELPER=/usr/local/sbin/aerixis-time-once.sh
DROPIN=/etc/systemd/system/docker.service.d/aerixis-time.conf

if [ "${1:-}" = "--remove" ]; then
  systemctl disable aerixis-time.service 2>/dev/null || true
  rm -f "$UNIT" "$HELPER" "$DROPIN"
  systemctl daemon-reload
  timedatectl set-ntp true
  echo "AERIXIS clock hold removed; NTP back on."
  exit 0
fi

cat > "$HELPER" <<'EOF'
#!/bin/bash
# Set the clock once at boot, then hold it (no jumps while AERIXIS flies). Log: journalctl -u aerixis-time
# Sources: internet time (NTP); after 5 s without it, the GCS laptop's clock (Date header over the SIYI link).
GCS_TIME_URL=http://192.168.144.30:8765/api/ports
[ -r /etc/default/aerixis-time ] && . /etc/default/aerixis-time
gcs_time() {   # epoch seconds of the GCS laptop, or nothing
  local hdr
  hdr=$(curl -s -m 2 -o /dev/null -D - "$GCS_TIME_URL" 2>/dev/null | tr -d '\r' | sed -n 's/^[Dd]ate: //p' | head -1)
  [ -n "$hdr" ] && date -d "$hdr" +%s 2>/dev/null
}
timedatectl set-ntp true
source=none
for i in $(seq 1 40); do
  if [ "$(timedatectl show -p NTPSynchronized --value)" = yes ]; then source=internet; break; fi
  if [ "$i" -ge 5 ] && [ -n "$GCS_TIME_URL" ]; then
    t=$(gcs_time)
    # Only forward (60 s slack): without a time source this Pi resumes from its last saved time, in the past.
    if [ -n "$t" ] && [ "$t" -ge $(( $(date +%s) - 60 )) ]; then
      timedatectl set-ntp false
      date -s "@$t" >/dev/null && source="GCS laptop ($GCS_TIME_URL)"
      break
    fi
  fi
  sleep 1
done
# Next boot without any source resumes from here, not from an older save.
[ "$source" != none ] && touch /var/lib/systemd/timesync/clock 2>/dev/null
echo "AERIXIS clock: source=$source after ${i}s, time $(date -Is); holding it until next boot"
timedatectl set-ntp false
EOF
chmod 755 "$HELPER"

cat > "$UNIT" <<EOF
[Unit]
Description=AERIXIS: set the clock once at boot, then hold it (no jumps in flight)
Wants=network-online.target
After=network-online.target
Before=docker.service

[Service]
Type=oneshot
RemainAfterExit=yes
TimeoutStartSec=70
ExecStart=$HELPER

[Install]
WantedBy=multi-user.target
EOF

mkdir -p "$(dirname "$DROPIN")"
cat > "$DROPIN" <<'EOF'
[Unit]
# AERIXIS: start containers only after the clock is set (aerixis-time.service)
Wants=aerixis-time.service
After=aerixis-time.service
EOF

systemctl daemon-reload
systemctl enable aerixis-time.service
echo "Installed. Checking it now (this does not restart Docker or the flight stack):"
"$HELPER"
systemctl start aerixis-time.service || true
systemctl is-enabled aerixis-time.service
timedatectl show -p NTP -p NTPSynchronized
echo "AERIXIS_TIME_HOLD_DONE"
