#!/bin/sh
# From this computer to the drone's Raspberry Pi: the Pi's programs built here (tools/build_pi_cross.sh, zig), the
# source and LiftLab's folder there (runner/pi/suite/install.sh: ~/liftlab, the control panel, the services).
#   sh tools/deploy_pi.sh pi@raspberrypi.local            build, copy, install; the running programs are restarted
# While the drone's program runs it refuses (--force: anyway).
#   sh tools/deploy_pi.sh pi@raspberrypi.local --no-build    (build on the Pi instead: ssh ... liftlab build)
# The design's file is LiftLab's (the Pi's Install, step Camera), not copied from here.
set -e
HOST=$1; [ -n "$HOST" ] || { echo "usage: sh tools/deploy_pi.sh USER@HOST [--no-build] [--force]"; exit 2; }
cd "$(dirname "$0")/.."
BUILD=1; FORCE=; for a in "$@"; do case $a in --no-build) BUILD=;; --force) FORCE=1;; esac; done
# (not while the drone flies: this stops its programs)
if [ -z "$FORCE" ] && ssh "$HOST" 'command -v liftlab >/dev/null && liftlab status --json' 2>/dev/null | grep -q "program running\""; then
  echo "the drone's program runs: Stop motors first (or --force)"; exit 1
fi
if [ -n "$BUILD" ]; then
  # What was built, aside and looked at: the tests build the same programs for this computer, in the same places
  sh tools/build_pi_cross.sh; OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT; cp runner/pi/dfb_pi runner/pi/dfb_flow runner/link/dfb_link runner/jobs/dfb_jobs "$OUT"/
  for p in dfb_pi dfb_flow dfb_link dfb_jobs; do
    case $(od -An -tx1 -N20 "$OUT/$p" | tr -d ' \n') in 7f454c46*2800) ;; *) echo "$p isn't built for the Pi (the tests running at the same time?): nothing sent, try again"; exit 1;; esac
  done
fi
# the source (under runner/, as it is in this folder: what git tracks and new files it doesn't ignore), then the built
# program beside it. (macOS tar: no Mac metadata, which the Pi's tar would warn about file by file.)
TARX=; if tar --version 2>/dev/null | grep -q bsdtar; then TARX="--no-mac-metadata --no-xattrs"; fi
git ls-files -z -c -o --exclude-standard runner | COPYFILE_DISABLE=1 xargs -0 tar $TARX -c -f - | ssh "$HOST" 'mkdir -p ~/liftlab/src.new && tar -x -f - -C ~/liftlab/src.new && rm -rf ~/liftlab/src.old && { [ ! -d ~/liftlab/src/runner ] || mv ~/liftlab/src ~/liftlab/src.old; } && mv ~/liftlab/src.new ~/liftlab/src && rm -rf ~/liftlab/src.old'
if [ -n "$BUILD" ]; then
  scp -q "$OUT"/dfb_pi "$OUT"/dfb_flow "$HOST":liftlab/src/runner/pi/
  scp -q "$OUT"/dfb_link "$HOST":liftlab/src/runner/link/
  scp -q "$OUT"/dfb_jobs "$HOST":liftlab/src/runner/jobs/
  ssh "$HOST" 'mkdir -p ~/liftlab/bin && for p in pi/dfb_pi pi/dfb_flow link/dfb_link jobs/dfb_jobs; do b=~/liftlab/bin/$(basename $p); cp ~/liftlab/src/runner/$p $b.new && mv $b.new $b; done'
fi
ssh "$HOST" 'sh ~/liftlab/src/runner/pi/suite/install.sh && for p in $(liftlab status --json | python3 -c "import json,sys; print(\" \".join(p[\"name\"] for p in json.load(sys.stdin)[\"programs\"] if p[\"state\"] == \"active\"))"); do liftlab restart "$p"; done; liftlab status'
