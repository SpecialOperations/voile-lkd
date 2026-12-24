#!/bin/sh
set -eu
DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
OUT="${1:-$DIR/obelisk_csc.dll}"
CC="${MINGW_CC:-x86_64-w64-mingw32-gcc}"
"$CC" -O2 -s -Wall -Wextra -shared \
    "$DIR/obelisk_csc.c" "$DIR/obelisk_csc.def" \
    -o "$OUT" \
    -lole32 -lstrmiids -luuid -Wl,--kill-at
ls -la "$OUT"
