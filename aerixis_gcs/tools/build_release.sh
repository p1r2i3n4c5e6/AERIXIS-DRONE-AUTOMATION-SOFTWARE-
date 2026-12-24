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
. "$(dirname -- "${BASH_SOURCE[0]}")/build_common.sh"
NAME="aerixis-gcs-$VERSION-linux"
STAGE=$(mktemp -d); trap 'rm -rf "$STAGE"' EXIT
copy_program "$STAGE/$NAME/gcs"
mkdir -p "$STAGE/$NAME/gcs/config"
install -m 0755 "$GCS/installer/aerixis-setup.sh" "$STAGE/$NAME/install.sh"
install -m 0644 "$GCS/installer/INSTALL.md" "$STAGE/$NAME/INSTALL.md"
install -m 0755 "$GCS/installer/linux/build_simulator.sh" "$STAGE/$NAME/build_simulator.sh"

check_no_secrets "$STAGE/$NAME"
tar -C "$STAGE" -czf "$OUT/$NAME.tar.gz" "$NAME"
(cd "$OUT" && sha256sum "$NAME.tar.gz" > "$NAME.tar.gz.sha256")
echo "Built $OUT/$NAME.tar.gz ($(du -h "$OUT/$NAME.tar.gz" | cut -f1))"
