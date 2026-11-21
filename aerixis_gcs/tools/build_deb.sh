#!/usr/bin/env bash
# Build dist/aerixis-gcs_<version>_all.deb (2026-11-12): AERIXIS Mission Control for Ubuntu 22.04 / 24.04.
#
#   tools/build_deb.sh [--out DIR]
#
# Installs:  /opt/aerixis/gcs            the ground station (read-only; settings in ~/.config/aerixis)
#            /opt/aerixis/installer      setup wizard (Tk) + chat-model downloader
#            /opt/aerixis/lib/python     pymavlink (MAVLink v2 messages only, pure Python)
#            /opt/aerixis/licences       licence notices of the bundled parts
#            /usr/bin/aerixis-gcs, aerixis-setup, menu entries "AERIXIS Mission Control" + "AERIXIS Setup", icons
# The first start of each user opens the setup wizard (components, desktop icon).
set -euo pipefail
GCS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$GCS/dist"; [ "${1:-}" = --out ] && OUT=$2
VERSION=$(cat "$GCS/VERSION")
PYMAV="${AERIXIS_PYMAVLINK:-$(python3 -c 'import os,pymavlink; print(os.path.dirname(pymavlink.__file__))')}"
ROOT=$(mktemp -d); trap 'rm -rf "$ROOT"' EXIT
P="$ROOT/opt/aerixis"
mkdir -p "$P/gcs" "$P/installer" "$P/lib/python/pymavlink/dialects/v20" "$P/licences" "$ROOT/usr/bin" "$ROOT/DEBIAN" \
         "$ROOT/usr/share/applications" "$ROOT/usr/share/icons/hicolor/scalable/apps" \
         "$ROOT/usr/share/icons/hicolor/192x192/apps" "$ROOT/usr/share/icons/hicolor/512x512/apps" "$ROOT/usr/share/doc/aerixis-gcs"

# Ground station (same exclusions as the public archive: no settings, tokens, logs, backups).
rsync -a "$GCS/" "$P/gcs/" \
  --exclude '/config/' --exclude '/dist/' --exclude '/flight_analysis/' --exclude '/flight_logs/' --exclude '/copilot_model/' --exclude '/mission_records/' --exclude '/legacy/' --exclude '/tools/' --exclude '/build/' --exclude '/output/' \
  --exclude '/tmp/' --exclude '/tests/' --exclude '/installer/' --exclude '*.egg-info/' --exclude '__pycache__/' \
  --exclude '*.before_*' --exclude '*.pyc' --exclude '*.log' --exclude '*.tgz' --exclude '.git/' --exclude '.claude/' \
  --exclude '.pytest_cache/' --exclude 'node_modules/' --exclude '/fc_usb_profiles/' --exclude '/as2_ground_control/' \
  --exclude '/resource/' --exclude 'setup.py' --exclude 'setup.cfg' --exclude 'package.xml'
install -m 0644 "$GCS/installer/aerixis_setup_gui.py" "$GCS/installer/fetch_copilot.py" "$P/installer/"
install -m 0755 "$GCS/installer/linux/build_simulator.sh" "$P/installer/"   # simulator from source (2026-11-21)
# pymavlink: only what the GCS imports (MAVLink v2 common messages); fastcrc optional (pure-Python CRC).
install -m 0644 "$PYMAV/__init__.py" "$P/lib/python/pymavlink/"
install -m 0644 "$PYMAV/dialects/__init__.py" "$P/lib/python/pymavlink/dialects/"
install -m 0644 "$PYMAV/dialects/v20/__init__.py" "$PYMAV/dialects/v20/common.py" "$P/lib/python/pymavlink/dialects/v20/"
# Application window: pywebview (+ bottle, proxy_tools, typing_extensions), Linux parts only.
WEBVIEW_SITE="${AERIXIS_WEBVIEW_SITE:-$HOME/.cache/aerixis-build/pywebview/site}"
[ -d "$WEBVIEW_SITE/webview" ] || { echo "pywebview missing in $WEBVIEW_SITE (see tools/build_windows.sh notes)" >&2; exit 1; }
cp -r "$WEBVIEW_SITE/webview" "$WEBVIEW_SITE/proxy_tools" "$WEBVIEW_SITE/bottle.py" "$WEBVIEW_SITE/typing_extensions.py" "$P/lib/python/"
rm -rf "$P/lib/python/webview/lib" "$P/lib/python/webview/platforms/"{winforms,edgechromium,mshtml,cocoa,android,cef}.py
find "$P/lib/python" -name '__pycache__' -prune -exec rm -rf {} +
# Licence notices
cp "$GCS/../aerostack2/LICENSE" "$P/licences/AeroStack2-BSD-3-Clause.txt" 2>/dev/null || true
for f in "$PYMAV"/../pymavlink-*.dist-info/{LICENSE,COPYING,LICENSE.txt}; do [ -f "$f" ] && cp "$f" "$P/licences/pymavlink-LGPL-3.0.txt"; done
[ -f "$P/licences/pymavlink-LGPL-3.0.txt" ] || echo "pymavlink is licensed under the GNU LGPL v3: https://github.com/ArduPilot/pymavlink" > "$P/licences/pymavlink-LGPL-3.0.txt"
cat > "$P/licences/README.txt" <<'EOF'
Bundled third-party parts and their licences:
  AeroStack2 (planner code)     BSD 3-Clause            AeroStack2-BSD-3-Clause.txt
  pymavlink (MAVLink messages)  GNU LGPL v3             pymavlink-LGPL-3.0.txt
  Leaflet (maps)                BSD 2-Clause            https://leafletjs.com
  pywebview (app window)        BSD 3-Clause            https://pywebview.flowrl.com
  bottle, proxy_tools           MIT / BSD               https://pypi.org
  three.js (3D views)           MIT                     https://threejs.org
Downloaded only when chosen in the setup wizard:
  llama.cpp (chat runtime)      MIT                     https://github.com/ggml-org/llama.cpp
  Qwen3-4B-Instruct-2507        Apache 2.0              https://huggingface.co/Qwen
EOF

# Commands, menu entries, icons
install -m 0755 "$GCS/installer/linux/aerixis-gcs" "$ROOT/usr/bin/aerixis-gcs"
printf '#!/bin/sh\n# AERIXIS Setup: choose the optional parts (AI Copilot, simulators) and the desktop icon.\nexec /usr/bin/aerixis-gcs --setup\n' > "$ROOT/usr/bin/aerixis-setup"
chmod 0755 "$ROOT/usr/bin/aerixis-setup"
install -m 0644 "$GCS/frontend/shared/ui/brand/aerixis-icon.svg" "$ROOT/usr/share/icons/hicolor/scalable/apps/aerixis.svg"
install -m 0644 "$GCS/frontend/shared/ui/brand/aerixis-icon-192.png" "$ROOT/usr/share/icons/hicolor/192x192/apps/aerixis.png"
install -m 0644 "$GCS/frontend/shared/ui/brand/aerixis-icon-512.png" "$ROOT/usr/share/icons/hicolor/512x512/apps/aerixis.png"
cat > "$ROOT/usr/share/applications/aerixis-gcs.desktop" <<'EOF'
[Desktop Entry]
Type=Application
Name=AERIXIS Mission Control
GenericName=Drone ground control station
Comment=Plan, upload and fly AERIXIS rescue missions; simulate without a drone
Exec=/usr/bin/aerixis-gcs
Icon=aerixis
Terminal=false
Categories=Science;Engineering;
Keywords=drone;GCS;PX4;rescue;simulation;
StartupNotify=true
StartupWMClass=aerixis-gcs
Actions=Setup;

[Desktop Action Setup]
Name=AERIXIS Setup (components)
Exec=/usr/bin/aerixis-setup
EOF
cat > "$ROOT/usr/share/applications/aerixis-setup.desktop" <<'EOF'
[Desktop Entry]
Type=Application
Name=AERIXIS Setup
Comment=Choose the AERIXIS components: AI Copilot, light simulator, 3D simulator
Exec=/usr/bin/aerixis-setup
Icon=aerixis
Terminal=false
Categories=Settings;
EOF
cp "$GCS/installer/INSTALL.md" "$ROOT/usr/share/doc/aerixis-gcs/README.md"

SIZE=$(du -sk "$ROOT" --exclude DEBIAN | cut -f1)
cat > "$ROOT/DEBIAN/control" <<EOF
Package: aerixis-gcs
Version: $VERSION
Section: science
Priority: optional
Architecture: all
Depends: python3 (>= 3.10), python3-tk, python3-serial, python3-gi, gir1.2-webkit2-4.1 | gir1.2-webkit2-4.0, curl
Recommends: chromium-browser | google-chrome-stable | microsoft-edge-stable | firefox, xdg-user-dirs, libvulkan1
Suggests: qgroundcontrol
Installed-Size: $SIZE
Maintainer: AERIXIS <noreply@aerixis.local>
Homepage: https://github.com/p1r2i3n4c5e6/AERIXIS-DRONE-AUTOMATION-SOFTWARE-
Description: AERIXIS Mission Control - ground station for AERIXIS rescue drones
 Plan rescue missions on a map (KML, drawn area, or around the drones), upload one
 behaviour tree per drone, follow them live, diagnose problems in plain words.
 Optional parts chosen in the setup wizard on first start: the offline AI
 Copilot (chat in any language) and the light (PX4 SIH) or 3D (Gazebo)
 simulators, which QGroundControl connects to like real drones.
EOF
cat > "$ROOT/DEBIAN/postinst" <<'EOF'
#!/bin/sh
set -e
command -v update-desktop-database >/dev/null && update-desktop-database -q /usr/share/applications || true
command -v gtk-update-icon-cache >/dev/null && gtk-update-icon-cache -q -t -f /usr/share/icons/hicolor || true
exit 0
EOF
cp "$ROOT/DEBIAN/postinst" "$ROOT/DEBIAN/postrm"
cat > "$ROOT/DEBIAN/prerm" <<'EOF'
#!/bin/sh
# Stop running ground-station servers of this package (user settings in ~/.config/aerixis stay).
pkill -f /opt/aerixis/gcs/backend/server.py 2>/dev/null || true
exit 0
EOF
chmod 0755 "$ROOT/DEBIAN/postinst" "$ROOT/DEBIAN/postrm" "$ROOT/DEBIAN/prerm"
find "$ROOT/opt" "$ROOT/usr" -type d -exec chmod 0755 {} + ; find "$ROOT/opt" "$ROOT/usr/share" -type f -exec chmod 0644 {} + ; chmod 0755 "$ROOT"/usr/bin/* "$ROOT"/opt/aerixis/gcs/*.sh "$ROOT"/opt/aerixis/gcs/simulation/aerixis_sim/*.sh 2>/dev/null || true
# Secrets must never be packed.
if grep -rIlE '"token"\s*:\s*"[^"]{8,}|BEGIN (RSA |EC |OPENSSH )?PRIVATE KEY' "$ROOT/opt" >/dev/null; then
  echo "Refusing: files look like they contain secrets" >&2; exit 1
fi
mkdir -p "$OUT"
fakeroot dpkg-deb --build -Zxz "$ROOT" "$OUT/aerixis-gcs_${VERSION}_all.deb" >/dev/null
(cd "$OUT" && sha256sum "aerixis-gcs_${VERSION}_all.deb" > "aerixis-gcs_${VERSION}_all.deb.sha256")
echo "Built $OUT/aerixis-gcs_${VERSION}_all.deb ($(du -h "$OUT/aerixis-gcs_${VERSION}_all.deb" | cut -f1))"
