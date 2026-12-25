#!/bin/sh
# Builds dfb_jobs, which runs the person's own jobs: one on the drone's computer, one on the ground (docs/jobs.md).
# The bridge (runner/ground/wifi_bridge.py) builds it by itself on the ground computer; tools/deploy_pi.sh, the Pi's.
set -e
cd "$(dirname "$0")"
${CC:-cc} -std=gnu11 -O2 -Wall -Wextra -Wno-format-nonliteral -o dfb_jobs.new.$$ dfb_jobs.c jobs_core.c ../rn.c -lm -lpthread
mv dfb_jobs.new.$$ dfb_jobs
echo "built dfb_jobs"
