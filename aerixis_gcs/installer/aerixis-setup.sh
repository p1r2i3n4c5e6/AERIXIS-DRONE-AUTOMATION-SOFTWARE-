#!/usr/bin/env bash
# AERIXIS Mission Control - installer (Linux, Ubuntu 22.04 / 24.04). 2026-11-12.
#
#   ./aerixis-setup.sh install   [--user | --prefix DIR] [--components LIST] [--yes] [--service]
#                                [--copilot-from DIR] [--sim-from DIR] [--px4-from DIR] [--link]
#   aerixis-setup add    COMPONENT [same source options]
#   aerixis-setup remove COMPONENT
#   aerixis-setup status
#   aerixis-setup uninstall [--purge]
#
# The ground station is always installed. Optional components (asked during install, or given with
# --components copilot,sim_light,sim_3d):
#   copilot    offline chat model (llama.cpp server + Qwen3-4B, ~2.5 GB): --copilot-from DIR uses an
#              existing folder (runtime/ + models/), otherwise it is downloaded (sha256 checked).
#   sim_light  light simulator, PX4 SIH (no Gazebo, no graphics card)
#   sim_3d     3D simulator, Gazebo Harmonic (strong graphics card)
#              Both need the AERIXIS onboard software and a PX4 1.16 SITL build: --sim-from DIR (an
#              AERIXIS core folder with rescue_ws built) and --px4-from DIR (PX4-Autopilot with
#              build/px4_sitl_default). --build downloads and builds both from source instead
#              (build_simulator.sh: ROS 2 Humble, AERIXIS core from GitHub, PX4 v1.16.1; Ubuntu 22.04,
#              1-2 hours, ~15 GB).
#
# Where things go:
#   program    /opt/aerixis (system, uses sudo) or ~/.local/share/aerixis-app (--user)
#   settings   ~/.config/aerixis (fleet lists, saved missions, components.json)  - kept on uninstall
#   missions   ~/AERIXIS_Missions                                                 - kept on uninstall
#   commands   aerixis-gcs (start + open the window), aerixis-setup (this script)
set -euo pipefail

VERSION_FILE_NAME=VERSION
APP=aerixis
CONFIG_DIR="${XDG_CONFIG_HOME:-$HOME/.config}/aerixis"
HERE="$(cd -- "$(dirname -- "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
COMPONENTS_ALL=(copilot sim_light sim_3d)
# Chat model download (used only without --copilot-from). sha256 from the files used on the AERIXIS
# development laptop (2026-11-01).
LLAMA_URL="${AERIXIS_LLAMA_URL:-https://github.com/ggml-org/llama.cpp/releases/download/b12024/llama-b12024-bin-ubuntu-vulkan-x64.tar.gz}"
LLAMA_SHA="4148fac07cca21f43846edf047d8e87bf610a19d1b9e3a3bc2838188fd727b11"
MODEL_URL="${AERIXIS_MODEL_URL:-https://huggingface.co/unsloth/Qwen3-4B-Instruct-2507-GGUF/resolve/main/Qwen3-4B-Instruct-2507-Q4_K_M.gguf}"
MODEL_SHA="3605803b982cb64aead44f6c1b2ae36e3acdb41d8e46c8a94c6533bc4c67e597"

say()  { printf '\033[1m%s\033[0m\n' "$*"; }
warn() { printf '\033[33m%s\033[0m\n' "$*" >&2; }
die()  { printf '\033[31m%s\033[0m\n' "$*" >&2; exit 1; }

# ---------- options ----------
CMD="${1:-help}"; shift || true
PREFIX="" USER_MODE=0 YES=0 SERVICE=0 LINK=0 PURGE=0 COMPONENTS="" COPILOT_FROM="" SIM_FROM="" PX4_FROM="" TARGET="" BUILD=0
while [ $# -gt 0 ]; do
  case "$1" in
    --user) USER_MODE=1; shift ;;
    --prefix) PREFIX=$2; shift 2 ;;
    --components) COMPONENTS=$2; shift 2 ;;
    --yes|-y) YES=1; shift ;;
    --service) SERVICE=1; shift ;;
    --link) LINK=1; shift ;;            # developer machines: link sources instead of copying
    --purge) PURGE=1; shift ;;
    --copilot-from) COPILOT_FROM=$2; shift 2 ;;
    --sim-from) SIM_FROM=$2; shift 2 ;;
    --px4-from) PX4_FROM=$2; shift 2 ;;
    --build) BUILD=1; shift ;;          # simulators: download + build ROS 2, AERIXIS core and PX4 (2026-11-21)
    copilot|sim_light|sim_3d) TARGET=$1; shift ;;
    *) die "Unknown option: $1 (see: aerixis-setup help)" ;;
  esac
done

# Installed copy of this script finds its prefix from its own location (PREFIX/bin/aerixis-setup).
if [ -z "$PREFIX" ]; then
  if [ -f "$HERE/../etc/aerixis.env" ]; then PREFIX="$(cd "$HERE/.." && pwd)"
  elif [ "$USER_MODE" = 1 ] || { [ "$CMD" != install ] && [ -f "$HOME/.local/share/aerixis-app/etc/aerixis.env" ] && [ ! -f /opt/aerixis/etc/aerixis.env ]; }; then
    PREFIX="$HOME/.local/share/aerixis-app"
  else PREFIX=/opt/aerixis; fi
fi
SUDO=""
writable() { local d=$1; while [ ! -e "$d" ]; do d=$(dirname "$d"); done; [ -w "$d" ]; }
if ! writable "$PREFIX"; then
  command -v sudo >/dev/null || die "$PREFIX is not writable and sudo is missing: use --user"
  SUDO=sudo
fi
run() { $SUDO "$@"; }
ENV_FILE="$PREFIX/etc/aerixis.env"

payload_dir() {
  # Release folder: gcs/ next to this script. Installed: PREFIX/gcs.
  if [ -f "$HERE/gcs/backend/server.py" ]; then echo "$HERE/gcs"; elif [ -f "$PREFIX/gcs/backend/server.py" ]; then echo "$PREFIX/gcs"; else die "No GCS files found next to this installer"; fi
}

env_set() {   # env_set KEY VALUE  (in PREFIX/etc/aerixis.env)
  local key=$1 value=$2 tmp; tmp=$(mktemp)
  [ -f "$ENV_FILE" ] && grep -v "^export $key=" "$ENV_FILE" > "$tmp" || true
  printf 'export %s=%q\n' "$key" "$value" >> "$tmp"
  run install -m 0644 "$tmp" "$ENV_FILE"; rm -f "$tmp"
}
env_unset() { local tmp; tmp=$(mktemp); [ -f "$ENV_FILE" ] && grep -v "^export $1=" "$ENV_FILE" > "$tmp" || true; run install -m 0644 "$tmp" "$ENV_FILE"; rm -f "$tmp"; }

components_json() {   # components_json NAME on|off  (the GCS reads ~/.config/aerixis/components.json)
  mkdir -p "$CONFIG_DIR"
  python3 - "$CONFIG_DIR/components.json" "$1" "$2" "$PREFIX" "$(cat "$PREFIX/gcs/$VERSION_FILE_NAME" 2>/dev/null || echo '')" <<'PY'
import json, sys, time
path, name, state, prefix, version = sys.argv[1:]
try: data = json.load(open(path))
except Exception: data = {}
if name != '-':
    data.setdefault('components', {})[name] = state == 'on'
data['install'] = dict(prefix=prefix, version=version, updated=time.strftime('%Y-%m-%d %H:%M'))
json.dump(data, open(path, 'w'), indent=2)
PY
}

check_system() {
  [ "$(uname -s)" = Linux ] || die "This installer is for Linux. Windows: see INSTALL.md (WSL2)."
  command -v python3 >/dev/null || die "python3 is required"
  python3 -c 'import sys; sys.exit(sys.version_info < (3, 10))' || die "Python 3.10 or newer is required"
  if [ -r /etc/os-release ]; then . /etc/os-release; case "${VERSION_ID:-}" in 22.04|24.04) ;; *) warn "Tested on Ubuntu 22.04 / 24.04; this is ${PRETTY_NAME:-unknown}." ;; esac; fi
}

ask() {   # ask "question" default(y/n) -> 0 = yes
  local q=$1 d=$2 a
  [ "$YES" = 1 ] && { [ "$d" = y ]; return; }
  read -r -p "$q [$( [ "$d" = y ] && echo Y/n || echo y/N )] " a || a=""
  a=${a:-$d}; [[ "$a" =~ ^[Yy] ]]
}

# ---------- ground station ----------
install_gcs() {
  local src; src=$(payload_dir)
  say "Installing AERIXIS Mission Control $(cat "$src/$VERSION_FILE_NAME" 2>/dev/null) to $PREFIX"
  run mkdir -p "$PREFIX/bin" "$PREFIX/etc" "$PREFIX/share"
  if [ "$src" != "$PREFIX/gcs" ]; then
    run rm -rf "$PREFIX/gcs.new"
    run cp -a "$src" "$PREFIX/gcs.new"
    run rm -rf "$PREFIX/gcs"; run mv "$PREFIX/gcs.new" "$PREFIX/gcs"
    run rm -rf "$PREFIX/gcs/config"            # settings live in ~/.config/aerixis
  fi
  [ -f "$ENV_FILE" ] || run install -m 0644 /dev/null "$ENV_FILE"
  if python3 -c 'import pymavlink, serial' 2>/dev/null; then
    say "  Python: this system's python3 already has pymavlink and pyserial"
    env_set AERIXIS_PYTHON "$(command -v python3)"
  else
    say "  Python environment (downloads pymavlink and pyserial once)"
    python3 -c 'import venv, ensurepip' 2>/dev/null || die "Python venv is missing: sudo apt install python3-venv (or: pip install --user pymavlink pyserial)"
    run python3 -m venv "$PREFIX/venv"
    run "$PREFIX/venv/bin/pip" install --quiet --disable-pip-version-check 'pymavlink>=2.4,<3' 'pyserial>=3.5' \
      || die "pip could not install pymavlink / pyserial (internet needed once)"
    env_set AERIXIS_PYTHON "$PREFIX/venv/bin/python"
  fi
  # Per user: '~' is expanded by aerixis-gcs, so every user of a system install has own settings.
  env_set AERIXIS_CONFIG_DIR '~/.config/aerixis'
  env_set AERIXIS_GCS_DIR "$PREFIX/gcs"
  # Commands
  local tmp; tmp=$(mktemp)
  cat > "$tmp" <<EOF
#!/usr/bin/env bash
# AERIXIS Mission Control: start the ground station (if it is not running) and open its window.
#   aerixis-gcs            start + open the window
#   aerixis-gcs --server   run the server in this terminal (used by the login service)
#   aerixis-gcs --stop     stop the server
set -euo pipefail
PREFIX="$PREFIX"
set -a; . "\$PREFIX/etc/aerixis.env"; set +a
export AERIXIS_CONFIG_DIR="\${AERIXIS_CONFIG_DIR/#\\~/\$HOME}"
PORT="\${AERIXIS_PORT:-8765}"; LOGS="\${XDG_STATE_HOME:-\$HOME/.local/state}/aerixis"; mkdir -p "\$LOGS" "\$AERIXIS_CONFIG_DIR"
up() { curl -fsS -o /dev/null --max-time 1 "http://127.0.0.1:\$PORT/api/state" 2>/dev/null; }
server() { exec "\$AERIXIS_PYTHON" "\$PREFIX/gcs/backend/server.py" --web-host "\${AERIXIS_WEB_HOST:-127.0.0.1}" --web-port "\$PORT" \\
  --gateway-host 127.0.0.1 --gateway-port "\${AERIXIS_GATEWAY_PORT:-14550}" --listen-host 0.0.0.0 --listen-port "\${AERIXIS_LISTEN_PORT:-14551}" --diagnostics-port "\${AERIXIS_DIAG_PORT:-14552}"; }
case "\${1:-}" in
  --server) server ;;
  --stop) pkill -f "\$PREFIX/gcs/backend/server.py" && echo "AERIXIS GCS stopped" || echo "not running"; exit 0 ;;
esac
if ! up; then
  nohup "\$0" --server > "\$LOGS/gcs.log" 2>&1 < /dev/null &
  for _ in \$(seq 1 40); do up && break; sleep 0.5; done
  up || { echo "The ground station did not start: see \$LOGS/gcs.log" >&2; exit 1; }
fi
exec "\$PREFIX/gcs/frontend/open_browser_window.sh" "http://localhost:\$PORT/"
EOF
  run install -m 0755 "$tmp" "$PREFIX/bin/aerixis-gcs"; rm -f "$tmp"
  [ "$(readlink -f "${BASH_SOURCE[0]}")" = "$(readlink -f "$PREFIX/bin/aerixis-setup" 2>/dev/null)" ] \
    || run install -m 0755 "${BASH_SOURCE[0]}" "$PREFIX/bin/aerixis-setup"
  if [ -f "$HERE/build_simulator.sh" ] && [ "$(readlink -f "$HERE")" != "$(readlink -f "$PREFIX/bin")" ]; then
    run install -m 0755 "$HERE/build_simulator.sh" "$PREFIX/bin/build_simulator.sh"
  fi
  # Commands on PATH and the menu entry
  if [ -n "$SUDO" ]; then
    run ln -sf "$PREFIX/bin/aerixis-gcs" /usr/local/bin/aerixis-gcs
    run ln -sf "$PREFIX/bin/aerixis-setup" /usr/local/bin/aerixis-setup
    APPS=/usr/share/applications ICONS=/usr/share/icons/hicolor/scalable/apps
  else
    mkdir -p "$HOME/.local/bin"; ln -sf "$PREFIX/bin/aerixis-gcs" "$HOME/.local/bin/aerixis-gcs"; ln -sf "$PREFIX/bin/aerixis-setup" "$HOME/.local/bin/aerixis-setup"
    APPS="$HOME/.local/share/applications" ICONS="$HOME/.local/share/icons/hicolor/scalable/apps"
  fi
  run mkdir -p "$APPS" "$ICONS"
  run install -m 0644 "$PREFIX/gcs/frontend/shared/ui/brand/aerixis-icon.svg" "$ICONS/aerixis.svg"
  tmp=$(mktemp)
  cat > "$tmp" <<EOF
[Desktop Entry]
Type=Application
Name=AERIXIS Mission Control
GenericName=Drone ground control station
Comment=Plan, upload and fly AERIXIS rescue missions
Exec=$PREFIX/bin/aerixis-gcs
Icon=aerixis
Terminal=false
Categories=Science;Engineering;
StartupNotify=true
EOF
  run install -m 0644 "$tmp" "$APPS/aerixis-gcs.desktop"; rm -f "$tmp"
  command -v update-desktop-database >/dev/null && run update-desktop-database "$APPS" >/dev/null 2>&1 || true
  components_json - on
  if [ "$SERVICE" = 1 ]; then install_service; fi
}

install_service() {
  local unit="$HOME/.config/systemd/user/aerixis-gcs.service"
  mkdir -p "$(dirname "$unit")"
  cat > "$unit" <<EOF
[Unit]
Description=AERIXIS Mission Control (ground station server)
After=network-online.target

[Service]
ExecStart=$PREFIX/bin/aerixis-gcs --server
Restart=on-failure
RestartSec=3

[Install]
WantedBy=default.target
EOF
  systemctl --user daemon-reload 2>/dev/null && systemctl --user enable --now aerixis-gcs.service 2>/dev/null \
    && say "  Starts by itself at login (systemd user service aerixis-gcs)" || warn "  systemd user service not enabled (no user systemd here)"
}

# ---------- optional components ----------
fetch() {   # fetch URL FILE SHA256
  local url=$1 out=$2 sha=$3
  if [ -f "$out" ] && echo "$sha  $out" | sha256sum -c --quiet 2>/dev/null; then return 0; fi
  command -v curl >/dev/null || die "curl is required to download $url"
  say "  Downloading $(basename "$out") ..."
  curl -fL --retry 3 -o "$out.part" "$url" || die "Download failed: $url"
  echo "$sha  $out.part" | sha256sum -c --quiet || die "Checksum mismatch for $(basename "$out") - not installed"
  mv "$out.part" "$out"
}

add_copilot() {
  local dst="$PREFIX/llm"
  run mkdir -p "$dst/runtime" "$dst/models"
  if [ -n "$COPILOT_FROM" ]; then
    [ -d "$COPILOT_FROM/runtime" ] && ls "$COPILOT_FROM"/models/*.gguf >/dev/null 2>&1 || die "$COPILOT_FROM must contain runtime/ and models/*.gguf"
    say "Copilot: using $COPILOT_FROM"
    if [ "$LINK" = 1 ]; then run rm -rf "$dst"; run ln -s "$(cd "$COPILOT_FROM" && pwd)" "$dst"
    else run cp -a "$COPILOT_FROM/runtime/." "$dst/runtime/"; run cp -a "$COPILOT_FROM"/models/*.gguf "$dst/models/"; fi
  else
    say "Copilot: downloading the chat runtime and model (~2.5 GB)"
    local cache="$HOME/.cache/aerixis"; mkdir -p "$cache"
    fetch "$LLAMA_URL" "$cache/$(basename "$LLAMA_URL")" "$LLAMA_SHA"
    fetch "$MODEL_URL" "$cache/$(basename "$MODEL_URL")" "$MODEL_SHA"
    run mkdir -p "$dst/runtime/vulkan"; run tar -xzf "$cache/$(basename "$LLAMA_URL")" -C "$dst/runtime/vulkan"
    run cp "$cache/$(basename "$MODEL_URL")" "$dst/models/"
    ldconfig -p 2>/dev/null | grep -q libvulkan.so.1 || warn "  libvulkan1 is missing: sudo apt install libvulkan1 mesa-vulkan-drivers (the model then runs on the GPU or CPU)"
  fi
  env_set AERIXIS_LLM_DIR "$dst"
  components_json copilot on
}

add_sim() {   # add_sim sim_light|sim_3d
  local name=$1
  [ -n "$SIM_FROM" ] || SIM_FROM=$(. "$ENV_FILE"; echo "${AERIXIS_AS2_DIR:-}")
  [ -n "$PX4_FROM" ] || PX4_FROM=$(. "$ENV_FILE"; echo "${PX4_AUTOPILOT_DIR:-}")
  if { [ -z "$SIM_FROM" ] || [ -z "$PX4_FROM" ]; } && [ "$BUILD" = 1 ]; then
    local builder; builder=$(ls "$HERE/build_simulator.sh" "$HERE/linux/build_simulator.sh" "$PREFIX/installer/build_simulator.sh" 2>/dev/null | head -1)
    [ -n "$builder" ] || die "build_simulator.sh is missing from this installation"
    local out; out=$(bash "$builder" $( [ "$name" = sim_3d ] && echo --3d ) | tee /dev/stderr | tail -1)
    case "$out" in AERIXIS_SIM_READY*) ;; *) die "The simulator build did not finish" ;; esac
    SIM_FROM=$(sed -n 's/.*core=\([^ ]*\).*/\1/p' <<<"$out"); PX4_FROM=$(sed -n 's/.*px4=\([^ ]*\).*/\1/p' <<<"$out")
  fi
  [ -n "$SIM_FROM" ] && [ -n "$PX4_FROM" ] || die "The simulators need --sim-from AERIXIS_CORE_DIR and --px4-from PX4_DIR, or --build to download and build them (Ubuntu 22.04, 1-2 h)"
  [ -f "$SIM_FROM/launch/sim.sh" ] && [ -f "$SIM_FROM/rescue_ws/install/setup.bash" ] || die "$SIM_FROM is not a built AERIXIS core (launch/sim.sh, rescue_ws/install)"
  [ -x "$PX4_FROM/build/px4_sitl_default/bin/px4" ] || die "$PX4_FROM has no PX4 SITL build (build/px4_sitl_default/bin/px4)"
  if [ "$name" = sim_light ]; then
    [ -f "$PX4_FROM/build/px4_sitl_default/etc/init.d-posix/airframes/10040_sihsim_quadx" ] || die "This PX4 build has no SIH airframe (10040_sihsim_quadx)"
  else
    command -v gz >/dev/null || die "Gazebo is not installed: sudo apt install gz-harmonic (see gazebosim.org), then run again"
  fi
  env_set AERIXIS_AS2_DIR "$(cd "$SIM_FROM" && pwd)"
  env_set PX4_AUTOPILOT_DIR "$(cd "$PX4_FROM" && pwd)"
  env_set PX4_SITL_DIR "$(cd "$PX4_FROM/.." && pwd)"
  env_set AERIXIS_ARENA_SIM "$PREFIX/gcs/simulation/aerixis_sim"
  components_json "$name" on
  say "$( [ "$name" = sim_light ] && echo 'Light simulator (PX4 SIH)' || echo '3D simulator (Gazebo)') ready"
}

remove_component() {
  local name=$1
  case "$name" in
    copilot) run rm -rf "$PREFIX/llm"; env_unset AERIXIS_LLM_DIR ;;
    sim_light|sim_3d) ;;   # shared onboard software stays until both simulators are removed
    *) die "Unknown component $name" ;;
  esac
  components_json "$name" off
  if [ "$name" != copilot ]; then
    local other; other=$([ "$name" = sim_light ] && echo sim_3d || echo sim_light)
    if ! python3 -c "import json,sys; sys.exit(0 if json.load(open(sys.argv[1])).get('components',{}).get(sys.argv[2]) else 1)" "$CONFIG_DIR/components.json" "$other" 2>/dev/null; then
      env_unset AERIXIS_AS2_DIR; env_unset PX4_AUTOPILOT_DIR; env_unset PX4_SITL_DIR; env_unset AERIXIS_ARENA_SIM
    fi
  fi
  say "$name removed"
}

status() {
  [ -f "$ENV_FILE" ] || { echo "AERIXIS Mission Control is not installed in $PREFIX"; exit 1; }
  echo "AERIXIS Mission Control $(cat "$PREFIX/gcs/$VERSION_FILE_NAME" 2>/dev/null) in $PREFIX"
  echo "Settings: $CONFIG_DIR"
  python3 - "$CONFIG_DIR/components.json" <<'PY'
import json, sys
try: c = json.load(open(sys.argv[1])).get('components', {})
except Exception: c = {}
for name, label in (('copilot', 'Copilot chat model'), ('sim_light', 'Light simulator (PX4 SIH)'), ('sim_3d', '3D simulator (Gazebo)')):
    print(f"  {label:28s} {'installed' if c.get(name) else 'not installed'}")
PY
}

uninstall() {
  [ -f "$ENV_FILE" ] || die "Nothing installed in $PREFIX"
  say "Removing AERIXIS Mission Control from $PREFIX"
  systemctl --user disable --now aerixis-gcs.service 2>/dev/null || true
  rm -f "$HOME/.config/systemd/user/aerixis-gcs.service"
  pkill -f "$PREFIX/gcs/backend/server.py" 2>/dev/null || true
  run rm -f /usr/local/bin/aerixis-gcs /usr/local/bin/aerixis-setup /usr/share/applications/aerixis-gcs.desktop /usr/share/icons/hicolor/scalable/apps/aerixis.svg 2>/dev/null || true
  rm -f "$HOME/.local/bin/aerixis-gcs" "$HOME/.local/bin/aerixis-setup" "$HOME/.local/share/applications/aerixis-gcs.desktop" "$HOME/.local/share/icons/hicolor/scalable/apps/aerixis.svg"
  case "$PREFIX" in /|/usr|/opt|"$HOME") die "Refusing to delete $PREFIX" ;; esac
  run rm -rf "$PREFIX"
  if [ "$PURGE" = 1 ]; then rm -rf "$CONFIG_DIR"; say "Settings removed ($CONFIG_DIR). Missions in ~/AERIXIS_Missions are kept."
  else say "Settings kept in $CONFIG_DIR (aerixis-setup uninstall --purge removes them)"; fi
}

# ---------- commands ----------
case "$CMD" in
  install)
    check_system
    install_gcs
    if [ -z "$COMPONENTS" ] && [ "$YES" = 0 ]; then
      say "Optional components (each can be added or removed later with aerixis-setup):"
      ask "  AERIXIS Copilot - offline chat model, about 2.5 GB?" n && COMPONENTS+="copilot,"
      ask "  Light simulator - PX4 SIH, no Gazebo, any laptop?" n && COMPONENTS+="sim_light,"
      ask "  3D simulator - Gazebo, needs a strong graphics card?" n && COMPONENTS+="sim_3d,"
    fi
    for c in ${COMPONENTS//,/ }; do
      case "$c" in copilot) add_copilot ;; sim_light|sim_3d) add_sim "$c" ;; "") ;; *) die "Unknown component $c" ;; esac
    done
    for c in "${COMPONENTS_ALL[@]}"; do [[ ",$COMPONENTS," == *",$c,"* ]] || components_json "$c" off; done
    say "Done. Start it from the menu (AERIXIS Mission Control) or with: aerixis-gcs"
    ;;
  add) [ -n "$TARGET" ] || die "aerixis-setup add copilot|sim_light|sim_3d"; [ -f "$ENV_FILE" ] || die "Install first"
       case "$TARGET" in copilot) add_copilot ;; *) add_sim "$TARGET" ;; esac
       say "Restart the ground station to use it (aerixis-gcs --stop, then aerixis-gcs)" ;;
  remove) [ -n "$TARGET" ] || die "aerixis-setup remove copilot|sim_light|sim_3d"; remove_component "$TARGET" ;;
  status) status ;;
  uninstall) uninstall ;;
  help|-h|--help) sed -n '2,27p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' ;;
  *) die "Unknown command $CMD (install, add, remove, status, uninstall, help)" ;;
esac
