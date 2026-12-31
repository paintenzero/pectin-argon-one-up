#!/bin/bash
# Build the user-session desktop, Metal and HEVC tests on a Mac. No device access.
set -euo pipefail
cd "$(dirname "$0")/../.."
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != --driver-tests ) ]]; then
    echo "Usage: $0 [--driver-tests]" >&2
    exit 2
fi
mkdir -p build/tests
out=$(mktemp -d "$PWD/build/tests/frames.XXXXXXXX")
app="$out/PectinFrames.app"
mkdir -p "$app/Contents/MacOS"
xcrun clang -O2 -Wall -Wextra -Werror -Wno-deprecated-declarations -fobjc-arc -arch arm64 \
    -mmacosx-version-min=14 -framework Foundation -framework AppKit -framework QuartzCore \
    -framework Metal -framework IOKit -framework AVFoundation -framework VideoToolbox \
    -framework CoreMedia -framework CoreVideo tests/pi/oneup_performance.m -o "$app/Contents/MacOS/PectinFrames"
cat > "$app/Contents/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>CFBundleName</key><string>PectinFrames</string>
  <key>CFBundleDisplayName</key><string>Pectin Frame Test</string>
  <key>CFBundleIdentifier</key><string>local.pectin.frametest</string>
  <key>CFBundleVersion</key><string>5</string>
  <key>CFBundleShortVersionString</key><string>5.0</string>
  <key>CFBundleExecutable</key><string>PectinFrames</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>LSUIElement</key><true/>
  <key>NSHighResolutionCapable</key><true/>
  <key>LSMinimumSystemVersion</key><string>14.0</string>
</dict>
</plist>
PLIST
plutil -lint "$app/Contents/Info.plist"
codesign --force --sign - "$app"
codesign --verify --strict --verbose=2 "$app"
ditto -c -k --keepParent "$app" "$out/PectinFrames.zip"
shasum -a256 "$out/PectinFrames.zip"
if [[ $# = 1 ]]; then
    # Link the same test as make test-graphics, without sanitizer overhead on the Pi.
    ROOT="$PWD/graphics"
    OUT="$PWD/build/graphics/out"
    SDK="$(xcrun --show-sdk-path)"
    diagnostics="$PWD/build/tests/graphics/libdiagnostics.a"
    if [[ ! -s "$diagnostics" || ! -s "$OUT/lib/libmfv3d.a" ]]; then
        echo 'Build the Arm graphics libraries and run make test-graphics first.' >&2
        exit 1
    fi
    source "$ROOT/flags.sh"
    read -ra libs < "$OUT/mesa.libs"
    xcrun clang $CFLAGS -Werror -Wl,-dead_strip tests/graphics/test_mfws.c -o "$out/mfws" \
        "$OUT/lib/libmfv3d.a" "$diagnostics" "$OUT/lib/libpectin_mesa.a" "${libs[@]}" -framework IOKit
    codesign --verify --strict "$out/mfws"
    shasum -a 256 "$out/mfws"
fi
