#!/usr/bin/env bash
# Build the Raspberry Pi 5 onboard image on this laptop, check it, and make the release folder
# (2026-11-14). One command, start to finish:
#
#   ~/aerostack2/tools/build_onboard_release.sh
#
# Watch it live from another terminal:   tail -f ~/.local/share/aerixis/logs/pi5_release_build.log
#
# Steps: 1 build linux/arm64 (reuses everything already compiled; from scratch several hours under
# emulation), 2 check the image (runs it under arm64 emulation: ROS packages, AERIXIS code, HailoRT,
# vision command), 3 release folder ~/AERIXIS_onboard_release/v<VERSION>/ (tools/make_onboard_release.sh).
set -euo pipefail
REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
VERSION="$(cat "$REPO/VERSION")"
TAG="as2-rescue-onboard:pi5-v$VERSION"
LOG="${AERIXIS_BUILD_LOG:-$HOME/.local/share/aerixis/logs/pi5_release_build.log}"
mkdir -p "$(dirname "$LOG")"
exec > >(tee -a "$LOG") 2>&1
say() { printf '\n==> [%s] %s\n' "$(date +%H:%M:%S)" "$*"; }

say "1/3 Building $TAG for the Raspberry Pi 5 (linux/arm64)"
cd "$REPO"
docker buildx build --platform linux/arm64 -f docker/raspberrypi5/Dockerfile.onboard \
    --build-arg MAKE_JOBS=4 --build-arg COLCON_WORKERS=3 -t "$TAG" --load --progress=plain .

say "2/3 Checking the image under arm64 emulation"
check() {   # run one command inside the image, as the Pi would (no devices, no network needed)
  docker run --rm --platform linux/arm64 --entrypoint /bin/bash "$TAG" -c \
    "source /opt/ros/humble/setup.bash && source /opt/as2/install/setup.bash && source /opt/as2/rescue_ws/install/setup.bash && $1"
}
check 'echo "version $(cat /opt/as2/VERSION), $(uname -m)"'
check 'for p in as2_platform_pixhawk as2_behavior_tree as2_behaviors_motion as2_mavlink_gateway px4_msgs as2_rescue_runtime as2_mission_manager as2_rescue_planner as2_a8_tracker as2_rescue_rate_gate as2_rescue_avoidance; do ros2 pkg prefix $p >/dev/null || { echo "MISSING $p"; exit 1; }; done; echo "all 11 onboard packages installed"'
check 'test -x /opt/as2/install/as2_behavior_tree/lib/as2_behavior_tree/as2_behavior_tree_node && test -x /opt/as2/install/px4_microxrce_agent/bin/MicroXRCEAgent && echo "tree runner and XRCE-DDS agent present"'
check 'cd /tmp && python3 -c "import as2_rescue_planner.coverage as c; assert c.EDGE_MARGIN_M == 1.0; print(\"planner has the lane-edge fix\")"'
check '/opt/tracker-venv/bin/python -c "import hailo_platform, cv2, numpy; print(\"tracker env: HailoRT\", hailo_platform.__version__ if hasattr(hailo_platform, \"__version__\") else \"ok\", \"OpenCV\", cv2.__version__)"'
check 'hailortcli --version'
check 'd=$(ros2 pkg prefix as2_a8_tracker)/share/as2_a8_tracker/tracker; ls $d/models/person-yolo26n-hailo8l-640x640/model.hef $d/model/nano/hailo/nano_search.hef >/dev/null && echo "HAT person model and NanoTrack HEFs shipped"'
check 'A8_MODEL_LIBRARY=/tmp/lib /entrypoint.sh vision status' || check 'A8_MODEL_LIBRARY=/tmp/lib python3 "$(ros2 pkg prefix as2_a8_tracker)/share/as2_a8_tracker/tracker/src/model_library.py" status'
check 'test ! -d /opt/as2/rescue_ws/src/as2_rescue_runtime/test && echo "no test files in the image"'
docker image inspect "$TAG" --format 'image {{.Id}}  {{.Architecture}}  {{.Size}} bytes'

say "3/3 Release folder"
"$REPO/tools/make_onboard_release.sh" --force
ROOT="${AERIXIS_ONBOARD_RELEASE:-$HOME/AERIXIS_onboard_release}"
sed -i "s/IMAGE_CHECK_RESULT/passed on $(date +%Y-%m-%d): 11 onboard packages, tree runner, XRCE-DDS agent, lane-edge fix, HailoRT and tracker environment, HAT model and NanoTrack files, vision command, no test files/" \
    "$ROOT/v$VERSION/RELEASE_NOTES.md"

say "Done: ~/AERIXIS_onboard_release/v$VERSION (also ~/AERIXIS_onboard_release/latest)"
