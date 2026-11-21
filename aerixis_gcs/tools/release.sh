#!/usr/bin/env bash
# Make a new AERIXIS release and keep it, version by version (2026-11-13).
#
#   tools/release.sh            build the .deb, the Windows .exe and the .tar.gz for the version in VERSION,
#                               then file them + a code snapshot in ~/AERIXIS_backups:
#                                 releases/v<version>/        the installers + checksums
#                                 code_backups/v<version>/    ground station + AERIXIS core source (no logs, no model)
#   tools/release.sh --force    replace an existing release folder of the same version
#
# Raise the number in VERSION first (e.g. 1.2.0 -> 1.2.1); an existing version is never overwritten silently.
set -euo pipefail
GCS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
CORE="${AERIXIS_CORE:-$HOME/aerostack2}"
BACKUPS="${AERIXIS_BACKUPS:-$HOME/AERIXIS_backups}"
VERSION=$(cat "$GCS/VERSION")
REL="$BACKUPS/releases/v$VERSION"; CODE="$BACKUPS/code_backups/v$VERSION"
if [ -e "$REL" ] && [ "${1:-}" != --force ]; then
  echo "Release v$VERSION already exists in $REL. Raise VERSION, or use --force to replace it." >&2; exit 1
fi
echo "== Building AERIXIS Mission Control v$VERSION"
if command -v npm >/dev/null && [ -f "$GCS/frontend/gui3/package.json" ]; then   # GUI 3: ship only its built dist/
  echo "== GUI 3 (React + three.js)"
  (cd "$GCS/frontend/gui3" && { [ -d node_modules ] || npm ci --no-audit --no-fund; } && npm run build)
elif [ ! -f "$GCS/frontend/gui3/dist/index.html" ]; then
  echo "GUI 3 is not built and npm is missing: the packages will not have /gui3/." >&2
fi
bash "$GCS/tools/build_deb.sh"
bash "$GCS/tools/build_windows.sh"
bash "$GCS/tools/build_release.sh"
mkdir -p "$REL" "$CODE"
cp "$GCS/dist/aerixis-gcs_${VERSION}_all.deb"* "$GCS/dist/AERIXIS-Mission-Control-Setup-$VERSION.exe"* \
   "$GCS/dist/aerixis-gcs-$VERSION-linux.tar.gz"* "$REL/"
echo "== Code snapshot"
tar -C "$(dirname "$GCS")" -czf "$CODE/aerixis_gcs.tar.gz" --exclude='*/__pycache__' \
    --exclude="$(basename "$GCS")/dist" --exclude="$(basename "$GCS")/flight_logs" --exclude="$(basename "$GCS")/copilot_model" \
    --exclude="$(basename "$GCS")/mission_records" --exclude="$(basename "$GCS")/legacy" --exclude='*/node_modules' "$(basename "$GCS")"
tar -C "$(dirname "$CORE")" -czf "$CODE/aerostack2_source.tar.gz" --exclude='*/__pycache__' \
    --exclude="$(basename "$CORE")/build" --exclude="$(basename "$CORE")/install" --exclude="$(basename "$CORE")/log" \
    --exclude="$(basename "$CORE")/rescue_ws/build" --exclude="$(basename "$CORE")/rescue_ws/install" --exclude="$(basename "$CORE")/rescue_ws/log" \
    "$(basename "$CORE")"
date '+%Y-%m-%d %H:%M' > "$REL/BUILT_ON"
echo "Release v$VERSION saved:"; ls -la "$REL" "$CODE" | grep -v '^total'
