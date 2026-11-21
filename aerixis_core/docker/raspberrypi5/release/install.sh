#!/usr/bin/env bash
# Install (or update to) this AERIXIS onboard release on a Raspberry Pi 5. Run ON THE PI, in this folder:
#
#   ./install.sh
#
# It checks the Pi, loads the ready-made image (nothing is compiled on the Pi), keeps the previous
# image for rollback, keeps your settings (drone ID, pairing token, staged missions), starts the
# onboard software and shows every link. Safe to run again. Nothing here arms or flies the aircraft.
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"; cd "$HERE"
VERSION="$(cat VERSION)"
IMAGE_FILE="aerixis-onboard-pi5-v$VERSION.tar.gz"
REPO=as2-rescue-onboard
OLD_SETUP="${AERIXIS_OLD_SETUP:-$HOME/aerostack2/docker/raspberrypi5}"
step() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
fail() { printf '\033[1;31m%s\033[0m\n' "$*" >&2; exit 1; }

step "1/7 This computer"
[ "$(uname -m)" = aarch64 ] || fail "This is not a 64-bit ARM computer (uname -m = $(uname -m)). The image is for the Raspberry Pi 5."
command -v docker >/dev/null || fail "Docker is not installed. Install it, then run this again:
  curl -fsSL https://get.docker.com -o get-docker.sh && sudo sh get-docker.sh"
docker compose version >/dev/null 2>&1 || fail "Docker Compose plugin missing: sudo apt install docker-compose-plugin"
docker info >/dev/null 2>&1 || fail "Docker does not answer for user $USER. Add yourself to the docker group, log out and in, then run this again:
  sudo usermod -aG docker $USER"
free_mb=$(df -Pm /var/lib/docker 2>/dev/null | awk 'NR==2{print $4}'); free_mb=${free_mb:-0}
[ "$free_mb" -ge 6000 ] || fail "Only ${free_mb} MB free for Docker; the image needs about 6 GB while loading. Free some space (docker image prune)."
echo "Raspberry Pi: $(tr -d '\0' < /proc/device-tree/model 2>/dev/null || echo unknown), Docker $(docker --version | cut -d' ' -f3 | tr -d ,), ${free_mb} MB free"

step "2/7 Image file"
if docker image inspect "$REPO:pi5-v$VERSION" >/dev/null 2>&1; then
  echo "Image $REPO:pi5-v$VERSION is already on this Pi (built or loaded here before): the file is not needed."
else
  [ -f "$IMAGE_FILE" ] || fail "$IMAGE_FILE is not in this folder."
  sha256sum -c "$IMAGE_FILE.sha256" || fail "The image file is damaged (checksum differs). Copy the release folder again."
fi

step "3/7 Pi set-up for the flight-controller UART and the radios"
CONFIG=/boot/firmware/config.txt; [ -f "$CONFIG" ] || CONFIG=/boot/config.txt
REBOOT=0
if [ -f "$CONFIG" ] && ! grep -q '^dtparam=uart0=on' "$CONFIG"; then
  echo "Enabling uart0 in $CONFIG (needs a reboot)"; echo 'dtparam=uart0=on' | sudo tee -a "$CONFIG" >/dev/null; REBOOT=1
fi
if [ -f /boot/firmware/cmdline.txt ] && grep -q 'console=serial0' /boot/firmware/cmdline.txt; then
  echo "Removing the Linux serial console from the UART (it would talk over PX4)"
  sudo sed -i 's/console=serial0,[0-9]* //' /boot/firmware/cmdline.txt; REBOOT=1
fi
sudo systemctl disable --now serial-getty@ttyAMA0.service 2>/dev/null || true
id -nG | grep -qw dialout || { sudo usermod -aG dialout "$USER"; echo "Added $USER to the dialout group (serial ports)."; }
echo "ok"

step "4/7 Settings (onboard.env)"
if [ -f onboard.env ]; then
  echo "Keeping onboard.env in this folder."
elif [ -f "$OLD_SETUP/onboard.env" ]; then
  cp "$OLD_SETUP/onboard.env" onboard.env; echo "Copied your settings from $OLD_SETUP/onboard.env"
else
  cp onboard.env.example onboard.env
  echo "Created onboard.env from the example: drone ID drone0, system ID 1."
  echo "If this is not drone0, edit onboard.env (AS2_DRONE_ID, AS2_SYSTEM_ID = PX4 MAV_SYS_ID) and run ./aerixis restart."
fi
grep -E '^(AS2_DRONE_ID|AS2_SYSTEM_ID)=' onboard.env | sed 's/ *#.*//'

step "5/7 Load the image (a few minutes)"
if docker image inspect "$REPO:pi5-v$VERSION" >/dev/null 2>&1; then
  echo "Image $REPO:pi5-v$VERSION is already loaded."
else
  gunzip -c "$IMAGE_FILE" | docker load
fi
current="$(docker image inspect "$REPO:pi5" --format '{{.Id}}' 2>/dev/null || true)"
new="$(docker image inspect "$REPO:pi5-v$VERSION" --format '{{.Id}}')"
if [ -n "$current" ] && [ "$current" != "$new" ]; then
  docker tag "$REPO:pi5" "$REPO:pi5-prev"
  echo "Previous image kept as $REPO:pi5-prev (./aerixis rollback goes back to it)."
fi
docker tag "$REPO:pi5-v$VERSION" "$REPO:pi5"

step "6/7 Start"
# Hot-fix files copied into the OLD image after every start would overwrite this release's code.
PATCHES="${AERIXIS_PATCHES:-$HOME/aerixis_patches}"
if [ -d "$PATCHES" ]; then
  mv "$PATCHES" "$PATCHES.before-v$VERSION.$(date +%Y%m%d-%H%M%S)"
  echo "Moved $PATCHES aside (old hot-fixes, already part of this release)."
fi
MAJOR="$(awk '$2=="hailo"{print $1}' /proc/devices)"
touch .env; sed -i '/^HAILO_MAJOR=/d' .env
if [ -n "$MAJOR" ]; then echo "HAILO_MAJOR=$MAJOR" >> .env; echo "AI HAT found (device $MAJOR)."
else echo "AI HAT driver not loaded (no /dev/hailo0): vision will run on the CPU. For the HAT: sudo bash install_hailo_pi.sh"; fi
# Same compose project and service name as the old build set-up: this replaces its container (one
# copy runs, never two) and keeps the as2-data volume with your settings.
docker compose up -d --force-recreate onboard

step "7/7 Links (waiting 90 s)"
sleep 90
./aerixis status || true
echo
./aerixis vision || true
if docker compose exec -T onboard /entrypoint.sh vision status 2>/dev/null | grep -q '"chosen_by": "operator"' \
   && ! docker compose exec -T onboard /entrypoint.sh vision status 2>/dev/null | grep -q 'person-yolo26n-hailo8l'; then
  echo "A detection model was chosen by hand earlier and stays active. For your YOLO26n person model on the AI HAT"
  echo "(and NanoTrack on the HAT too):   ./aerixis vision hat && ./aerixis restart"
fi
echo
echo "Installed AERIXIS onboard v$VERSION. It starts by itself after every reboot."
echo "  control panel:   $(for ip in $(hostname -I); do case "$ip" in *:*) ;; *) printf 'http://%s:8090  ' "$ip" ;; esac; done)"
echo "  pairing token:   ./aerixis token"
echo "  everything else: ./aerixis help"
[ "$REBOOT" = 1 ] && echo "REBOOT NEEDED for the UART change: sudo reboot"
exit 0
