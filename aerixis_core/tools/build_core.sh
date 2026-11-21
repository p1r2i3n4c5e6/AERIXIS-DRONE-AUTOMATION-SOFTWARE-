#!/usr/bin/env bash
# Build the AERIXIS core (2026-11-13, after the feature-folder reorganization).
#
#   tools/build_core.sh            main workspace (framework, drone_link, flight_controller) + rescue packages
#   tools/build_core.sh main       only the main workspace
#   tools/build_core.sh rescue     only the rescue packages (rescue_ws, links to aerixis/<feature>/)
#   tools/build_core.sh main as2_core as2_behavior_tree   only these main-workspace packages
#
# C++ packages built before the move remember their old source folder: the first build of each
# after the move needs --cmake-clean-cache, which this script adds once (marker: build/.moved_2026-11-13).
# Small jobs (MAKEFLAGS -j4, 2 workers): bigger parallel builds froze this laptop before.
set -euo pipefail
REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
WHAT="${1:-all}"; shift || true
set +u; source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"; set -u
export MAKEFLAGS="${MAKEFLAGS:--j4}" PYTHONNOUSERSITE=1    # the user's ~/.local setuptools breaks egg_info
if [ "$WHAT" = all ] || [ "$WHAT" = main ]; then
  cd "$REPO"
  extra=(); [ -f build/.moved_2026-11-13 ] || extra=(--cmake-clean-cache)
  sel=(); [ $# -gt 0 ] && sel=(--packages-select "$@")
  colcon build --parallel-workers 2 "${sel[@]}" "${extra[@]}" --cmake-args -DCMAKE_BUILD_TYPE=Release
  [ ${#sel[@]} -eq 0 ] && touch build/.moved_2026-11-13
fi
if [ "$WHAT" = all ] || [ "$WHAT" = rescue ]; then
  set +u; source "$REPO/install/setup.bash"; set -u
  cd "$REPO/rescue_ws" && colcon build --base-paths src --parallel-workers 2
fi
echo "Build done ($WHAT)."
