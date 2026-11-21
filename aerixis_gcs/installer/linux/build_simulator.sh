#!/usr/bin/env bash
# Build the AERIXIS simulator stack from source on Ubuntu 22.04 (2026-11-21).
#
#   build_simulator.sh [--dest DIR] [--core-from DIR] [--repo URL] [--3d] [--jobs N] [--dry-run]
#
# Downloads and builds everything the AERIXIS simulators need:
#   1. ROS 2 Humble (packages.ros.org, apt)                         ~1 GB
#   2. AERIXIS core: this project's GitHub repository (git clone; a private repository asks for your
#      GitHub login, or use --core-from an existing aerixis_core folder)
#   3. Micro XRCE-DDS agent v2.4.2 (github.com/eProsima), PX4 <-> ROS 2
#   4. rosdep dependencies, then colcon: the Aerostack2 packages the aircraft uses + the AERIXIS rescue packages
#   5. PX4-Autopilot v1.16.1 (github.com/PX4) + the AERIXIS SITL patch, PX4's own Ubuntu setup, make px4_sitl_default
#   6. --3d only: Gazebo Harmonic (packages.osrfoundation.org)
# Takes 1-2 hours and about 15 GB. Safe to run again: finished steps are skipped (marker files).
#
# Result: DIR/aerixis/aerixis_core (built) and DIR/PX4-Autopilot-1.16 (SITL build). The last line printed is
#   AERIXIS_SIM_READY core=<dir> px4=<dir>
# which aerixis-setup ("add sim_light --build") reads.
set -euo pipefail

DEST="${AERIXIS_SIM_HOME:-$HOME/aerixis_sim}"
REPO_URL="${AERIXIS_REPO_URL:-https://github.com/p1r2i3n4c5e6/AERIXIS-DRONE-AUTOMATION-SOFTWARE-.git}"
REPO_BRANCH="${AERIXIS_REPO_BRANCH:-main}"
PX4_TAG=v1.16.1
AGENT_TAG=v2.4.2
ROS_DISTRO=humble
CORE_FROM="" WITH_3D=0 DRY=0
JOBS=$(( $(nproc) > 8 ? 4 : ($(nproc) > 2 ? $(nproc) / 2 : 1) ))
# Aerostack2 packages the aircraft and the simulator use (same list as the Raspberry Pi image).
AS2_PACKAGES="as2_platform_pixhawk as2_state_estimator as2_motion_controller as2_behaviors_motion \
as2_behavior_tree as2_mavlink_gateway as2_python_api px4_msgs px4_msgs_old translation_node"

say()  { printf '\033[1m== %s\033[0m\n' "$*"; }
warn() { printf '\033[33m%s\033[0m\n' "$*" >&2; }
die()  { printf '\033[31m%s\033[0m\n' "$*" >&2; exit 1; }
run()  { if [ "$DRY" = 1 ]; then printf '  [dry-run] %s\n' "$*"; else "$@"; fi; }
retry() { local n=0; until "$@"; do n=$((n+1)); [ $n -ge 4 ] && return 1; warn "  failed, retrying ($n/3) in 15 s"; sleep 15; done; }

while [ $# -gt 0 ]; do
  case "$1" in
    --dest) DEST=$2; shift 2 ;;
    --core-from) CORE_FROM=$2; shift 2 ;;
    --repo) REPO_URL=$2; shift 2 ;;
    --3d) WITH_3D=1; shift ;;
    --jobs) JOBS=$2; shift 2 ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) sed -n 2,20p "$0"; exit 0 ;;
    *) die "Unknown option: $1" ;;
  esac
done

# ---------- checks ----------
. /etc/os-release
[ "${VERSION_CODENAME:-}" = jammy ] || die "The simulator build needs Ubuntu 22.04 (jammy); this is ${PRETTY_NAME:-unknown}. On Windows use WSL2 with Ubuntu 22.04."
[ "$(uname -m)" = x86_64 ] || warn "Only tested on x86_64 ($(uname -m) here)."
SUDO=""; [ "$(id -u)" = 0 ] || SUDO=sudo
[ -z "$SUDO" ] || command -v sudo >/dev/null || die "sudo is needed to install ROS 2 and the build tools"
mkdir -p "$DEST"
free_gb=$(df -Pk "$DEST" | awk 'NR==2{print int($4/1048576)}')
[ "$free_gb" -ge 15 ] || [ -f "$DEST/.px4_built" ] || die "Only ${free_gb} GB free in $DEST; the simulator build needs about 15 GB"
export DEBIAN_FRONTEND=noninteractive
APT=(env DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=8 -o Acquire::http::Timeout=30)
done_step() { [ "$DRY" = 1 ] || touch "$DEST/.$1"; }
is_done() { [ -f "$DEST/.$1" ]; }
say "AERIXIS simulator build in $DEST ($JOBS compile jobs$( [ "$WITH_3D" = 1 ] && echo ', with Gazebo'))"

# ---------- 1. ROS 2 Humble ----------
if [ ! -f /opt/ros/$ROS_DISTRO/setup.bash ]; then
  say "1/6 ROS 2 $ROS_DISTRO (apt)"
  run $SUDO "${APT[@]}" update
  run $SUDO "${APT[@]}" install -y curl gnupg lsb-release software-properties-common
  run $SUDO add-apt-repository -y universe
  run $SUDO curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
  run $SUDO sh -c "echo 'deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main' > /etc/apt/sources.list.d/ros2.list"
  run $SUDO "${APT[@]}" update
  run retry $SUDO "${APT[@]}" install -y ros-$ROS_DISTRO-ros-base ros-dev-tools
else
  say "1/6 ROS 2 $ROS_DISTRO already installed"
fi
run $SUDO "${APT[@]}" install -y build-essential cmake git python3-pip python3-colcon-common-extensions python3-rosdep python3-venv rsync

# ---------- 2. AERIXIS core ----------
CORE="$DEST/aerixis/aerixis_core"
if ! is_done core_fetched; then
  if [ -n "$CORE_FROM" ]; then
    say "2/6 AERIXIS core from $CORE_FROM"
    [ -d "$CORE_FROM/framework" ] && [ -d "$CORE_FROM/aerixis" ] || die "$CORE_FROM is not an AERIXIS core folder (framework/, aerixis/)"
    run mkdir -p "$DEST/aerixis"
    run rsync -a --delete --exclude=build --exclude=install --exclude=log --exclude=.git "$CORE_FROM/" "$CORE/"
    [ -d "$CORE_FROM/../sitl" ] && run rsync -a "$CORE_FROM/../sitl/" "$DEST/aerixis/sitl/"
  else
    say "2/6 AERIXIS core from $REPO_URL (a private repository asks for your GitHub login)"
    if [ -d "$DEST/aerixis/.git" ]; then
      run git -C "$DEST/aerixis" pull --ff-only
    else
      run retry git clone --depth 1 --branch "$REPO_BRANCH" "$REPO_URL" "$DEST/aerixis"
    fi
  fi
  done_step core_fetched
fi
[ "$DRY" = 1 ] || [ -d "$CORE/framework" ] || die "No AERIXIS core in $CORE"

set +u; [ "$DRY" = 1 ] && [ ! -f /opt/ros/$ROS_DISTRO/setup.bash ] || source /opt/ros/$ROS_DISTRO/setup.bash; set -u

# ---------- 3. Micro XRCE-DDS agent ----------
if ! is_done agent_built; then
  say "3/6 Micro XRCE-DDS agent $AGENT_TAG"
  run rm -rf "$DEST/src_agent"
  run retry git clone --depth 1 --branch $AGENT_TAG https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$DEST/src_agent"
  run cmake -S "$DEST/src_agent" -B "$DEST/src_agent/build" -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="$CORE/install/px4_microxrce_agent" \
      -DUAGENT_SUPERBUILD=OFF -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON \
      -DUAGENT_LOGGER_PROFILE=OFF -DUAGENT_P2P_PROFILE=OFF -DUAGENT_SOCKETCAN_PROFILE=OFF -DUAGENT_BUILD_TESTS=OFF
  run cmake --build "$DEST/src_agent/build" -j"$JOBS"
  run cmake --install "$DEST/src_agent/build"
  run rm -rf "$DEST/src_agent"
  done_step agent_built
fi

# ---------- 4. dependencies + colcon ----------
if ! is_done core_built; then
  say "4/6 rosdep + build the AERIXIS core (the longest step)"
  run sh -c "$SUDO rosdep init 2>/dev/null || true"
  run retry rosdep update --rosdistro $ROS_DISTRO
  if [ "$DRY" = 1 ]; then
    echo "  [dry-run] rosdep install for: $AS2_PACKAGES + rescue_ws/src"
  else
    paths=$(cd "$CORE" && colcon list --packages-up-to $AS2_PACKAGES --paths-only | sed "s#^#$CORE/#")
    retry rosdep install -y -r --rosdistro $ROS_DISTRO --ignore-src --from-paths $paths "$CORE/rescue_ws/src"
  fi
  run python3 -m pip install --user --retries 8 "pymavlink>=2.4,<3" pyserial
  run sh -c "cd '$CORE' && MAKEFLAGS=-j$JOBS PYTHONNOUSERSITE=1 colcon build --packages-up-to $AS2_PACKAGES \
      --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"
  run sh -c ". '$CORE/install/setup.sh' && cd '$CORE/rescue_ws' && MAKEFLAGS=-j$JOBS PYTHONNOUSERSITE=1 colcon build \
      --base-paths src --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"
  done_step core_built
fi

# ---------- 5. PX4 v1.16.1 SITL ----------
PX4="$DEST/PX4-Autopilot-1.16"
if ! is_done px4_built; then
  say "5/6 PX4 $PX4_TAG SITL (github.com/PX4)"
  if [ ! -d "$PX4/.git" ]; then
    run retry git clone --depth 1 --branch $PX4_TAG --recurse-submodules --shallow-submodules \
        https://github.com/PX4/PX4-Autopilot.git "$PX4"
  fi
  patch="$DEST/aerixis/sitl/px4-v1.16.1-aerixis.patch"
  if [ "$DRY" = 1 ] || [ -f "$patch" ]; then
    run sh -c "cd '$PX4' && (git apply --check '$patch' 2>/dev/null && git apply '$patch' || echo '  AERIXIS patch already applied')"
  else
    warn "  $patch not found: PX4 without the AERIXIS SITL parameters"
  fi
  [ -f "$DEST/aerixis/sitl/run_px4_sitl.sh" ] && run cp "$DEST/aerixis/sitl/run_px4_sitl.sh" "$DEST/run_px4_sitl.sh"
  # PX4's own dependency script (compilers, Python modules, and Gazebo only with --3d).
  sim_tools=(--no-sim-tools); [ "$WITH_3D" = 1 ] && sim_tools=()
  run bash "$PX4/Tools/setup/ubuntu.sh" --no-nuttx "${sim_tools[@]}"
  run sh -c "cd '$PX4' && make -j$JOBS px4_sitl_default"
  done_step px4_built
fi

# ---------- 6. Gazebo Harmonic (3D only) ----------
if [ "$WITH_3D" = 1 ] && ! command -v gz >/dev/null; then
  say "6/6 Gazebo Harmonic"
  run $SUDO curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  run $SUDO sh -c "echo 'deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main' > /etc/apt/sources.list.d/gazebo-stable.list"
  run $SUDO "${APT[@]}" update
  run retry $SUDO "${APT[@]}" install -y gz-harmonic
  run sh -c "cd '$PX4' && make -j$JOBS px4_sitl_default"    # rebuild: the Gazebo bridge now finds gz
else
  say "6/6 Gazebo: $( [ "$WITH_3D" = 1 ] && echo 'already installed' || echo 'skipped (light simulator only)')"
fi

say "Simulator stack ready"
echo "AERIXIS_SIM_READY core=$CORE px4=$PX4"
