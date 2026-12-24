#!/usr/bin/env bash
# Build dist/AERIXIS-Mission-Control-Setup-<version>.exe (2026-11-12) on Linux with NSIS (sudo apt install nsis).
#
#   tools/build_windows.sh [--stage-only] [--out DIR]
#
# The .exe carries everything: the official Windows embeddable Python 3.11 (downloaded once to
# ~/.cache/aerixis-build/python-win), pymavlink (MAVLink v2 subset) + pyserial, the ground station,
# the launcher (AERIXIS.pyw), icons. The AI Copilot is downloaded during installation if chosen.
set -euo pipefail
STAGE_ONLY=0
. "$(dirname -- "${BASH_SOURCE[0]}")/build_common.sh"
PYZIP="${AERIXIS_WIN_PYTHON:-$PARTS/python-win/python-3.11.9-embed-amd64.zip}"
PYZIP_SHA=009d6bf7e3b2ddca3d784fa09f90fe54336d5b60f0e0f305c37f400bf83cfd3b
[ -f "$PYZIP" ] || { echo "Windows Python runtime missing: run tools/fetch_build_parts.sh" >&2; exit 1; }
echo "$PYZIP_SHA  $PYZIP" | sha256sum -c --quiet || { echo "Windows Python runtime checksum mismatch" >&2; exit 1; }
SITE="${AERIXIS_SITE:-$(python3 -c 'import os,serial; print(os.path.dirname(os.path.dirname(serial.__file__)))')}"
PYMAV="${AERIXIS_PYMAVLINK:-$(python3 -c 'import os,pymavlink; print(os.path.dirname(pymavlink.__file__))')}"
STAGE="${AERIXIS_WIN_STAGE:-$OUT/windows-stage}"
rm -rf "$STAGE"; mkdir -p "$STAGE/python" "$STAGE/lib/pymavlink/dialects/v20" "$STAGE/installer" "$STAGE/licences"

# 1. Python (official embeddable build); the ._pth file sets the import path (no registry, no PATH).
unzip -q "$PYZIP" -d "$STAGE/python"
printf 'python311.zip\n.\n..\\lib\n..\\gcs\n..\\installer\nimport site\n' > "$STAGE/python/python311._pth"
# 2. Libraries: pymavlink (only the MAVLink v2 common messages the GCS imports) + pyserial (pure Python).
cp "$PYMAV/__init__.py" "$STAGE/lib/pymavlink/"
cp "$PYMAV/dialects/__init__.py" "$STAGE/lib/pymavlink/dialects/"
cp "$PYMAV/dialects/v20/__init__.py" "$PYMAV/dialects/v20/common.py" "$STAGE/lib/pymavlink/dialects/v20/"
cp -r "$SITE/serial" "$STAGE/lib/serial"
# Application window: pywebview + pythonnet (WebView2) and their helpers.
DEST="$STAGE/lib" unpack_window_library bottle cffi clr_loader pycparser pythonnet pywebview typing_extensions
rm -rf "$STAGE/lib/webview/platforms/"{gtk,qt,cocoa,android,cef}.py "$STAGE/lib/webview/lib/pywebview-android.jar"
find "$STAGE/lib" -name '__pycache__' -prune -exec rm -rf {} +
# 3. Ground station (no settings, tokens, logs, backups) + launcher + Copilot downloader + what Windows has to allow.
copy_program "$STAGE/gcs" --exclude '/simulation/' --exclude '*.sh'
cp "$GCS/installer/windows/AERIXIS.pyw" "$STAGE/AERIXIS.pyw"
cp "$GCS/installer/fetch_copilot.py" "$GCS/installer/windows/windows_setup.py" "$STAGE/installer/"
# 4. Licence, guide, notices.
cat > "$STAGE/LICENCE.txt" <<'EOF'
AERIXIS Mission Control is ground-station software for AERIXIS rescue drones.

It is not certified for flight. You are responsible for every flight: follow the drone rules of your
country, keep people clear, test with the propellers removed first, and keep a pilot with a radio
transmitter ready to take control.

Bundled open-source parts keep their own licences (see the licences folder): Python (PSF licence),
pymavlink (GNU LGPL v3), pyserial (BSD), pywebview (BSD 3-Clause), AeroStack2 planner code (BSD 3-Clause),
Leaflet (BSD 2-Clause). Downloaded only if chosen: llama.cpp (MIT), Qwen3-4B-Instruct-2507 (Apache 2.0).

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.
EOF
sed 's/$/\r/' "$GCS/installer/INSTALL.md" > "$STAGE/INSTALL.txt"
cp "$STAGE/python/LICENSE.txt" "$STAGE/licences/Python-PSF.txt" 2>/dev/null || true
licence_of_aerostack2 "$STAGE/licences"
echo "pymavlink: GNU LGPL v3 - https://github.com/ArduPilot/pymavlink" > "$STAGE/licences/pymavlink-LGPL-3.0.txt"
cp "$SITE"/pyserial-*.dist-info/LICENSE.txt "$STAGE/licences/pyserial-BSD.txt" 2>/dev/null || echo "pyserial: BSD - https://github.com/pyserial/pyserial" > "$STAGE/licences/pyserial-BSD.txt"
# 5. Icon and installer artwork from the AERIXIS logo.
python3 - "$GCS/frontend/shared/ui/brand/aerixis-icon-512.png" "$STAGE" <<'PY'
import sys
from PIL import Image, ImageDraw, ImageFont
logo, stage = Image.open(sys.argv[1]).convert('RGBA'), sys.argv[2]
logo.save(stage + '/aerixis.ico', sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
side = Image.new('RGB', (164, 314))                             # Welcome / Finish page picture: AERIXIS navy
d = ImageDraw.Draw(side)
for y in range(314):                                            # soft vertical gradient
    d.line([(0, y), (164, y)], fill=(11 - y // 60, 43 - y // 16, 88 - y // 9))
d.rectangle([(0, 0), (3, 314)], fill=(31, 194, 201))            # teal edge
side.paste(logo.resize((112, 112)), (26, 40), logo.resize((112, 112)))
try:
    font = ImageFont.truetype('/usr/share/fonts/truetype/ubuntu/Ubuntu-B.ttf', 17)
    small = ImageFont.truetype('/usr/share/fonts/truetype/ubuntu/Ubuntu-R.ttf', 11)
except OSError:
    font = small = ImageFont.load_default()
d.text((82, 176), 'AERIXIS', fill='white', font=font, anchor='mm')
d.text((82, 198), 'Mission Control', fill=(190, 225, 230), font=small, anchor='mm')
side.save(stage + '/wizard.bmp')
head = Image.new('RGB', (150, 57), 'white')                      # top-right of the inner pages
head.paste(logo.resize((44, 44)), (100, 6), logo.resize((44, 44)))
head.save(stage + '/header.bmp')
PY
check_no_secrets "$STAGE"
echo "Staged the Windows files in $STAGE ($(du -sh "$STAGE" | cut -f1))"
[ "$STAGE_ONLY" = 1 ] && exit 0
# makensis: the system one (sudo apt install nsis), or Ubuntu's package unpacked without installing
# (apt-get download nsis nsis-common; dpkg-deb -x each into ~/.cache/aerixis-build/nsis).
MAKENSIS=$(command -v makensis || true)
if [ -z "$MAKENSIS" ] && [ -x "$PARTS/nsis/usr/bin/makensis" ]; then
  MAKENSIS="$PARTS/nsis/usr/bin/makensis"; export NSISDIR="$PARTS/nsis/usr/share/nsis" NSISCONFDIR="$PARTS/nsis/etc"
fi
[ -n "$MAKENSIS" ] || { echo "makensis is missing: sudo apt install nsis   (then run this again)" >&2; exit 1; }
EXE="$OUT/AERIXIS-Mission-Control-Setup-$VERSION.exe"
"$MAKENSIS" -V2 -WX -DVERSION="$VERSION" -DVERSION4="$VERSION4" -DSIZE_KB="$(du -sk "$STAGE" | cut -f1)" -DSTAGE="$STAGE" -DOUTFILE="$EXE" \
  "$GCS/installer/windows/aerixis.nsi"
(cd "$OUT" && sha256sum "$(basename "$EXE")" > "$(basename "$EXE").sha256")
echo "Built $EXE ($(du -h "$EXE" | cut -f1))"
