#!/bin/sh
# Builds the drone's link program, dfb_link: one at each end (runner/link/dfb_link.c, docs/drone-link.md).
# The bridge (runner/ground/wifi_bridge.py) builds it by itself on the ground computer; tools/deploy_pi.sh, the Pi's.
set -e
cd "$(dirname "$0")"
${CC:-cc} -std=gnu11 -O2 -Wall -Wextra -Wno-format-nonliteral -I.. -o dfb_link.new.$$ dfb_link.c dlink.c pframe.c nrf24.c mqtt_min.c ../pi/serial_baud.c -lm -lpthread
mv dfb_link.new.$$ dfb_link
echo "built dfb_link"
