#!/usr/bin/env bash
# Build the public download of AERIXIS Mission Control (2026-11-12):
#   dist/aerixis-gcs-<version>-linux.tar.gz  (+ .sha256)
# containing install.sh (installer/aerixis-setup.sh), INSTALL.md and gcs/ (the ground station).
#
#   tools/build_release.sh [--out DIR]
#
# Never packed: config/ (fleet lists with drone tokens, saved missions, simulation settings),
# backups (*.before_*), logs, flight logs, build/test leftovers, caches. The check at the end fails
# the build if anything that looks like a secret is still inside.
set -euo pipefail
GCS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$GCS/dist"
[ "${1:-}" = --out ] && OUT=$2
VERSION=$(cat "$GCS/VERSION")
NAME="aerixis-gcs-$VERSION-linux"
STAGE=$(mktemp -d); trap 'rm -rf "$STAGE"' EXIT
mkdir -p "$STAGE/$NAME/gcs" "$OUT"

rsync -a "$GCS/" "$STAGE/$NAME/gcs/" \
  --exclude '/config/' --exclude '/dist/' --exclude '/flight_analysis/' --exclude '/flight_logs/' --exclude '/copilot_model/' --exclude '/mission_records/' --exclude '/legacy/' --exclude '/tools/' --exclude '/build/' --exclude '/output/' \
  --exclude '/tmp/' --exclude '/tests/' --exclude '/installer/' --exclude '*.egg-info/' --exclude '__pycache__/' \
  --exclude '*.before_*' --exclude '*.pyc' --exclude '*.log' --exclude '*.tgz' --exclude '*.zip.part' \
  --exclude '.git/' --exclude '.claude/' --exclude '.pytest_cache/' --exclude 'node_modules/' --exclude '/fc_usb_profiles/'
mkdir -p "$STAGE/$NAME/gcs/config"
install -m 0755 "$GCS/installer/aerixis-setup.sh" "$STAGE/$NAME/install.sh"
install -m 0644 "$GCS/installer/INSTALL.md" "$STAGE/$NAME/INSTALL.md"
install -m 0755 "$GCS/installer/linux/build_simulator.sh" "$STAGE/$NAME/build_simulator.sh"

# Secret check: drone pairing tokens, panel PINs, private keys must never be published.
if grep -rIlE '"token"\s*:\s*"[^"]{8,}|BEGIN (RSA |EC |OPENSSH )?PRIVATE KEY|AS2_PANEL_PIN=[0-9a-zA-Z]' "$STAGE/$NAME" >/dev/null; then
  grep -rIlE '"token"\s*:\s*"[^"]{8,}|BEGIN (RSA |EC |OPENSSH )?PRIVATE KEY|AS2_PANEL_PIN=[0-9a-zA-Z]' "$STAGE/$NAME" >&2
  echo "Refusing to build: the files above look like they contain secrets" >&2; exit 1
fi
find "$STAGE/$NAME" -name 'fleet*.json' -o -name 'onboard.env' -o -name 'simulation.json' | grep . && { echo "Refusing: private config inside" >&2; exit 1; }

tar -C "$STAGE" -czf "$OUT/$NAME.tar.gz" "$NAME"
(cd "$OUT" && sha256sum "$NAME.tar.gz" > "$NAME.tar.gz.sha256")
echo "Built $OUT/$NAME.tar.gz ($(du -h "$OUT/$NAME.tar.gz" | cut -f1))"
