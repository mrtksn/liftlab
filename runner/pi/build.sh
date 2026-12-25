#!/bin/sh
# Builds the Pi's programs: dfb_pi.c, the companion beside the ESP32's runtime (its link, the FC lab's port, the Pi's
# own program: fc/rt_core.c; the flow camera's readings and a rangefinder; what is around it, nav/near_core.c), and dfb_flow (the downward camera's optical
# flow). On the Pi:
#   sh runner/pi/build.sh && ./runner/pi/dfb_pi --link /dev/serial0 --nav drone.dnc --range tof250:/dev/i2c-1:0x52
set -e
cd "$(dirname "$0")"
${CC:-cc} -O2 -Wall -Wextra -Wno-unused-parameter -DRT_OUT_CAP=32 -I.. -I../fc -o dfb_pi \
  dfb_pi.c serial_baud.c flow_in.c range_tof250.c ../nav/near_core.c ../fc/rt_core.c ../fc/file_rx.c ../rn.c ../rn_link.c -lm -lpthread
echo "built dfb_pi"
# the downward camera's optical flow (dfb_flow.c, fc/flow_core.c): Linux only (V4L2)
if [ "$(uname)" = Linux ] || [ -n "$CC" ]; then
  ${CC:-cc} -O2 -Wall -Wextra -I../fc -o dfb_flow dfb_flow.c frame_out.c grey_jpeg.c ../fc/flow_core.c -lm -lpthread && echo "built dfb_flow"
fi
