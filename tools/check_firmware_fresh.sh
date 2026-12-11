#!/bin/sh
# Are the bundles in firmware/ built from the firmware source as it is now? Compares what the ESP32 builds compile
# (the runtime and its ESP32 project, the radio's project and what it shares) at the commit firmware/manifest.json records with this checkout.
# Exit 0: current; 1: older than the source (it lists the commits since); 2: can't tell (no such commit here: a
# shallow clone, or a commit that was never pushed).
cd "$(dirname "$0")/.."
m=$(python3 -c "import json;print(json.load(open('firmware/manifest.json'))['commit'])") || exit 2
base=${m%%+*}
[ "$base" != "$m" ] && echo "firmware/ was built from $base with changes on top (${m#*+}): it can't be matched to a commit exactly"
git cat-file -e "$base^{commit}" 2>/dev/null || { echo "firmware/ was built from $base, which this checkout doesn't have (fetch the history?)"; exit 2; }
set -- ':(glob)runner/*.c' ':(glob)runner/*.h' runner/fc runner/link/esp32 runner/link/pframe.c runner/link/pframe.h runner/link/nrf24.c runner/link/nrf24.h \
  ':(exclude,glob)runner/fc/test_*' ':(exclude,glob)runner/fc/*.wasm' ':(exclude,glob)runner/fc/*.sh' ':(exclude)runner/fc/board_wasm.c'
if git diff --quiet "$base" -- "$@"; then
  [ "$base" = "$m" ] && { echo "firmware/ is current: built from $base, and the firmware source hasn't changed since"; exit 0; }
  exit 1
fi
echo "firmware/ is older than the firmware source: built from $base; changed since:"
git log --oneline "$base"..HEAD -- "$@" | sed 's/^/  /'
git diff --quiet HEAD -- "$@" || echo "  (and uncommitted changes)"
exit 1
