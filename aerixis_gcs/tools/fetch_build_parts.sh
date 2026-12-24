#!/usr/bin/env bash
# Download once what the installers carry (Windows Python, window library) and check every file (2026-12-24).
#   tools/fetch_build_parts.sh              fills ~/.cache/aerixis-build (or $AERIXIS_PARTS); files already there are only checked
# The list with checksums and addresses: tools/build_parts.txt. The build itself needs no internet afterwards.
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PARTS="${AERIXIS_PARTS:-$HOME/.cache/aerixis-build}"
mkdir -p "$PARTS"
fetch() {   # sha256 file address
  local file="$PARTS/$2"
  if [ -f "$file" ] && echo "$1  $file" | sha256sum -c --quiet 2>/dev/null; then echo "there    $2"; return; fi
  mkdir -p "$(dirname "$file")"
  curl -fsSL --proto '=https' --retry 4 --max-time 300 -o "$file.part" "$3"
  echo "$1  $file.part" | sha256sum -c --quiet || { rm -f "$file.part"; echo "WRONG CHECKSUM, deleted: $2" >&2; return 1; }
  mv "$file.part" "$file"; echo "fetched  $2"
}
export -f fetch; export PARTS
grep -v '^#' "$HERE/build_parts.txt" | xargs -P 4 -L 1 bash -c 'fetch "$@"' _
# proxy_tools has no wheel: only its two source files are used, nothing of it is run here.
tar -xzf "$PARTS/win-wheels/proxy_tools_src/proxy_tools.tar.gz" -C "$PARTS/win-wheels/proxy_tools_src"
(cd "$PARTS/win-wheels" && awk '!/^#/ && $2 ~ /^win-wheels\/[^\/]+\.whl$/ {sub("win-wheels/", "", $2); print $1 "  " $2}' "$HERE/build_parts.txt" > SHA256SUMS && sha256sum -c --quiet SHA256SUMS)
echo "Build parts complete in $PARTS"
