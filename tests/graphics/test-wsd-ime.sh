#!/bin/sh
# Hidden window, private socket pair, no input source changes or system events.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
clang -arch arm64 -fobjc-arc -O2 -Wall -Wno-deprecated-declarations -o "$tmp/ime" "$here/wsd-ime.m" \
  -framework Cocoa -framework Metal -framework MetalFX -framework QuartzCore -framework Carbon \
  -framework AudioToolbox -framework CoreAudio -framework IOKit -framework IOSurface \
  -framework AVFoundation -framework CoreMedia -framework CoreVideo
"$tmp/ime"
