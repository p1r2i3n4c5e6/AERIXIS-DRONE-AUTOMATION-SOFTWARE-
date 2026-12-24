#!/usr/bin/env bash
# Shared by build_deb.sh, build_windows.sh and build_release.sh (2026-12-24). Source it, do not run it.
GCS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PARTS="${AERIXIS_PARTS:-$HOME/.cache/aerixis-build}"      # filled by tools/fetch_build_parts.sh
OUT="$GCS/dist"
VERSION=$(tr -d '[:space:]' < "$GCS/VERSION")             # 1.5.0, or 1.5.0-beta.7 for a test version
[[ "$VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+(-beta\.([0-9]+))?$ ]] || { echo "VERSION must look like 1.5.0 or 1.5.0-beta.7, not '$VERSION'" >&2; exit 1; }
BETA="${BASH_REMATCH[2]:-0}"
DEB_VERSION="${VERSION/-beta./\~beta.}"                   # dpkg counts 1.5.0~beta.7 as older than 1.5.0
VERSION4="${VERSION%%-*}.$BETA"                           # Windows wants four plain numbers

# The program itself, without this computer's settings, tokens, records and logs.
copy_program() { mkdir -p "$1"; rsync -a --exclude-from="$GCS/tools/pack_excludes.txt" "${@:2}" "$GCS/" "$1/"; }

# Drone pairing tokens, panel PINs and private keys must never be published.
check_no_secrets() {
  local found
  found=$(grep -rIlE '"token"\s*:\s*"[^"]{8,}|BEGIN (RSA |EC |OPENSSH |ENCRYPTED )?PRIVATE KEY|AS2_PANEL_PIN=[0-9a-zA-Z]|gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{30,}' "$1" || true)
  found+=$(find "$1" \( -name 'fleet*.json' -o -name 'onboard.env' -o -name 'simulation.json' -o -name 'accounts.json' -o -name '*.key' -o -name '*.jks' -o -name '*.pass' \) -printf '\n%p')
  [ -z "$(tr -d '[:space:]' <<<"$found")" ] || { printf 'Refusing: these files look private:\n%s\n' "$found" >&2; exit 1; }
}

licence_of_aerostack2() {
  local f
  for f in "$GCS/../aerostack2/LICENSE" "$GCS/../aerixis_core/LICENSE" "$HOME/aerostack2/LICENSE"; do
    if [ -f "$f" ]; then cp "$f" "$1/AeroStack2-BSD-3-Clause.txt"; return; fi
  done
  echo "AeroStack2 planner code: BSD 3-Clause - https://github.com/aerostack2/aerostack2" > "$1/AeroStack2-BSD-3-Clause.txt"
}

# The window library (pywebview and its three helpers) for both systems, from the same checked wheels.
unpack_window_library() {
  local w
  (cd "$PARTS/win-wheels" && sha256sum -c --quiet SHA256SUMS) || { echo "Build parts missing or changed in $PARTS/win-wheels: run tools/fetch_build_parts.sh" >&2; exit 1; }
  for w in "$@"; do python3 -m zipfile -e "$PARTS"/win-wheels/$w-*.whl "$DEST/"; done
  cp -r "$PARTS/win-wheels/proxy_tools_src/proxy_tools-0.1.0/proxy_tools" "$DEST/"
  rm -rf "$DEST"/*.dist-info "$DEST"/*.data
}

while [ $# -gt 0 ]; do case "$1" in
  --out) OUT=$2; shift 2 ;;
  --stage-only) STAGE_ONLY=1; shift ;;
  *) echo "unknown option $1" >&2; exit 2 ;;
esac; done
mkdir -p "$OUT"; OUT="$(cd -- "$OUT" && pwd)"      # makensis runs in another folder: a relative one would not be found
