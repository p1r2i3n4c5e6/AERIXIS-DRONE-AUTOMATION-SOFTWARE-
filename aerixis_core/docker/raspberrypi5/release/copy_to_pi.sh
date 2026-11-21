#!/usr/bin/env bash
# Copy this release folder from the laptop to a Raspberry Pi over the network (run ON THE LAPTOP):
#
#   ./copy_to_pi.sh <user>@<pi-address>        e.g.  ./copy_to_pi.sh ubuntu@192.168.1.42
#
# It copies into ~/AERIXIS_onboard_release/v<version>/ on the Pi (resumes if the link drops) and
# prints the one command to run there. A USB stick works too: copy this whole folder.
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PI="${1:?give the Pi as <user>@<address>, e.g. ubuntu@192.168.1.42}"
VERSION="$(cat "$HERE/VERSION")"
ssh "$PI" "mkdir -p ~/AERIXIS_onboard_release/v$VERSION"
EXCLUDE=()
if ssh "$PI" docker image inspect "as2-rescue-onboard:pi5-v$VERSION" >/dev/null 2>&1; then
  echo "The Pi already has image v$VERSION (it built it): copying the scripts only, not the 850 MB image file."
  EXCLUDE=(--exclude "aerixis-onboard-pi5-v$VERSION.tar.gz")
fi
if ssh "$PI" command -v rsync >/dev/null 2>&1 && command -v rsync >/dev/null; then
  rsync -avP --partial "${EXCLUDE[@]}" "$HERE/" "$PI:AERIXIS_onboard_release/v$VERSION/"     # resumes after a dropped link
else
  for f in "$HERE"/*; do
    case "$(basename "$f")" in "aerixis-onboard-pi5-v$VERSION.tar.gz") [ ${#EXCLUDE[@]} -gt 0 ] && continue ;; esac
    scp "$f" "$PI:AERIXIS_onboard_release/v$VERSION/"
  done
fi
echo
echo "Copied. First install of v$VERSION on this Pi (not needed when only scripts changed):"
echo "  ssh -t $PI 'cd ~/AERIXIS_onboard_release/v$VERSION && ./install.sh'"
echo "Check it:  ssh -t $PI 'cd ~/AERIXIS_onboard_release/v$VERSION && ./aerixis status && ./aerixis vision'"
