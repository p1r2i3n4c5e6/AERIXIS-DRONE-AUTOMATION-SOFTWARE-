#!/usr/bin/env bash
# Make the onboard release folder for the Raspberry Pi 5 from an image built on this laptop (2026-11-14).
#
#   tools/make_onboard_release.sh            ->  ~/AERIXIS_onboard_release/v<VERSION>/  (+ "latest" link)
#   tools/make_onboard_release.sh --force    replace an existing folder of the same version
#   tools/make_onboard_release.sh --from pi@10.209.175.84   take the image from a Pi that built it
#                                                            (native build, ~1 h instead of hours here)
#
# Needs the image as2-rescue-onboard:pi5-v<VERSION> (build it first, see docker/raspberrypi5/README.md):
#   docker buildx build --platform linux/arm64 -f docker/raspberrypi5/Dockerfile.onboard \
#       --build-arg MAKE_JOBS=4 --build-arg COLCON_WORKERS=3 -t as2-rescue-onboard:pi5-v$(cat VERSION) --load .
set -euo pipefail
FORCE=0; FROM=""
while [ $# -gt 0 ]; do
  case "$1" in --force) FORCE=1 ;; --from) FROM="${2:?--from needs user@host}"; shift ;; *) echo "unknown option $1" >&2; exit 2 ;; esac
  shift
done
if [ -n "$FROM" ]; then docker_() { ssh -o BatchMode=yes "$FROM" docker "$@"; }; else docker_() { docker "$@"; }; fi
REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
VERSION="$(cat "$REPO/VERSION")"
TAG="as2-rescue-onboard:pi5-v$VERSION"
ROOT="${AERIXIS_ONBOARD_RELEASE:-$HOME/AERIXIS_onboard_release}"
OUT="$ROOT/v$VERSION"
SRC="$REPO/docker/raspberrypi5"
docker_ image inspect "$TAG" >/dev/null 2>&1 || { echo "Image $TAG not found${FROM:+ on $FROM}: build it first." >&2; exit 1; }
ARCH="$(docker_ image inspect "$TAG" --format '{{.Architecture}}')"
[ "$ARCH" = arm64 ] || { echo "Image $TAG is $ARCH, not arm64: it would not run on a Raspberry Pi." >&2; exit 1; }
NOTES="$SRC/release/RELEASE_NOTES_v$VERSION.md"
[ -f "$NOTES" ] || { echo "Write $NOTES first (what changed, what was tested)." >&2; exit 1; }
if [ -e "$OUT" ] && [ "$FORCE" != 1 ]; then
  echo "$OUT already exists. Raise VERSION, or use --force to replace it." >&2; exit 1
fi
rm -rf "$OUT.tmp"; mkdir -p "$OUT.tmp"
echo "== Saving $TAG${FROM:+ from $FROM} (several hundred MB compressed, a few minutes)"
if [ -n "$FROM" ]; then
  ssh -o BatchMode=yes "$FROM" "docker save '$TAG' | gzip -6" > "$OUT.tmp/aerixis-onboard-pi5-v$VERSION.tar.gz"
else
  docker save "$TAG" | gzip -6 > "$OUT.tmp/aerixis-onboard-pi5-v$VERSION.tar.gz"
fi
gzip -t "$OUT.tmp/aerixis-onboard-pi5-v$VERSION.tar.gz" || { echo "The image file is damaged (transfer cut?): run again." >&2; exit 1; }
(cd "$OUT.tmp" && sha256sum "aerixis-onboard-pi5-v$VERSION.tar.gz" > "aerixis-onboard-pi5-v$VERSION.tar.gz.sha256")
cp "$SRC/release/install.sh" "$SRC/release/aerixis" "$SRC/release/copy_to_pi.sh" "$SRC/release/compose.yaml" \
   "$SRC/release/README.md" "$SRC/onboard.env.example" "$SRC/install_hailo_pi.sh" "$REPO/VERSION" "$OUT.tmp/"
cp "$NOTES" "$OUT.tmp/RELEASE_NOTES.md"
chmod +x "$OUT.tmp/install.sh" "$OUT.tmp/aerixis" "$OUT.tmp/copy_to_pi.sh"
{ echo "version:   $VERSION"
  echo "built:     $(docker_ image inspect "$TAG" --format '{{.Created}}') on ${FROM:-$(hostname)}"
  echo "packed:    $(date '+%Y-%m-%d %H:%M %Z') on $(hostname)"
  echo "image:     $TAG  $(docker_ image inspect "$TAG" --format '{{.Id}}')"
  echo "platform:  linux/$ARCH (Raspberry Pi 5), ROS 2 Humble, HailoRT $(grep -m1 -o 'HAILORT_VERSION=[0-9.]*' "$SRC/Dockerfile.onboard" | cut -d= -f2)"
  echo "source:    $REPO (AeroStack2 upstream $(git -C "$REPO" rev-parse --short HEAD 2>/dev/null || echo unknown) + AERIXIS, uncommitted work tree)"
} > "$OUT.tmp/BUILT_ON"
rm -rf "$OUT"; mv "$OUT.tmp" "$OUT"
ln -sfn "v$VERSION" "$ROOT/latest"
cat > "$ROOT/README.md" <<TXT
# AERIXIS onboard releases (Raspberry Pi 5)

Each folder is one complete release of the drone's onboard software: the ready-made image and the
scripts to install and run it. \`latest\` points at the newest one (now: v$VERSION).

    cd latest && ./copy_to_pi.sh <user>@<pi-address>     # from this laptop to the Pi
    # then on the Pi:   cd ~/AERIXIS_onboard_release/v$VERSION && ./install.sh

Read \`latest/README.md\` for the steps and \`latest/RELEASE_NOTES.md\` for what changed and what was tested.
New release: raise ~/aerostack2/VERSION, build the image, write the release notes, then run
~/aerostack2/tools/make_onboard_release.sh
TXT
echo "Release v$VERSION is in $OUT:"; ls -la "$OUT" | grep -v '^total'
