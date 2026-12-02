#!/bin/sh
# Builds the Pi's programs: dfb_pi.c with the navigation, the learning and the health supervisor (fc/nav_core.c,
# fc/learn_core.c, fc/super_core.c), the cargo (fc/cargo_core.c, latch_hw.c), the step runner and the Pi's built-in program (rn_builtin_pi.c),
# the radio's ends (radio_serial.c: an ExpressLRS receiver; radio_udp.c with fc/plink.c: Wi-Fi; radio_pserial.c with fc/pframe.c: a serial line). On the Pi:
#   sh runner/pi/build.sh && ./runner/pi/dfb_pi --nav drone.dnc --airframe drone.dfa --pi drone.dlc --gps /dev/ttyUSB0
set -e
cd "$(dirname "$0")"
${CC:-cc} -pthread -O2 -Wall -Wextra -Wno-unused-parameter -I.. -I../fc -o dfb_pi \
  dfb_pi.c serial_baud.c radio_session.c radio_serial.c radio_udp.c radio_pserial.c radio_nrf24.c ../fc/lmux.c ../fc/radio_mux.c latch_hw.c ../fc/cargo_core.c ../fc/nav_core.c ../fc/map_core.c ../fc/autotune_core.c ../fc/learn_core.c ../fc/spin_core.c ../fc/super_core.c ../fc/fc_core.c ../fc/tlm_core.c ../fc/tlm_crsf.c ../fc/radio_link.c ../fc/tlm_sources.c ../fc/crsf.c ../fc/plink.c ../fc/pframe.c ../fc/clink.c ../fc/nrf24.c ../fc/rc_core.c ../fc/pickup_core.c ../fc/fleet_core.c ../fc/file_rx.c ../rn_host.c ../rn.c ../rn_link.c ../fc/mqtt_min.c flow_in.c range_tof250.c rn_builtin_pi.c ../fc/rt_core.c -lm
echo "built dfb_pi"
# the downward camera's optical flow (dfb_flow.c, fc/flow_core.c): Linux only (V4L2)
if [ "$(uname)" = Linux ] || [ -n "$CC" ]; then
  ${CC:-cc} -O2 -Wall -Wextra -I../fc -o dfb_flow dfb_flow.c frame_out.c ../fc/flow_core.c -lm && echo "built dfb_flow"
fi
