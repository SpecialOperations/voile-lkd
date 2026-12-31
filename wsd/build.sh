#!/bin/sh
# Build wsd (native arm64, ad-hoc signed, no entitlements).
set -eu
S=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$S/bin"
MACOS_MIN="${MACOSX_DEPLOYMENT_TARGET:-15.0}"
clang -arch arm64 "-mmacosx-version-min=$MACOS_MIN" -fobjc-arc -O2 -Wall -Wno-deprecated-declarations -o "$S/bin/wsd" "$S/wsd.m" \
  -framework Cocoa -framework Metal -framework MetalFX -framework QuartzCore -framework Carbon -framework AudioToolbox -framework CoreAudio -framework IOKit -framework IOSurface -framework AVFoundation -framework CoreMedia -framework CoreVideo
codesign -s - -f "$S/bin/wsd"
codesign -d --entitlements - "$S/bin/wsd" 2>&1 | tail -2
shasum -a 256 "$S/wsd.m" "$S/wsd_protocol.h" "$S/bin/wsd"
