#!/bin/sh
# Builds the runner and runs every check: the data bus (fc/bus.c), the compiled formulas against the originals (JavaScript runner and C
# runner as WebAssembly), the drone's loading steps (rn_host.c), the link framing (C and the Pi's Python) and the
# flight code (fc/, flying airframes exported from the simulator), the navigation, the telemetry and radio (CRSF), and
# the Pi program end to end behind pseudo-terminals, the cargo task's latches, and the command module (runner/ground)
# alone and with the drone, over ExpressLRS and over Wi-Fi (UDP).
# Needs node, a C compiler, and clang with the wasm32 target for the WebAssembly build.
set -e
cd "$(dirname "$0")"
T=${TMPDIR:-/tmp}/dfb-runner-test; mkdir -p "$T"
./build_wasm.sh
node ../tools/check_formulas.js
node ../tools/host_test_data.js "$T"
cc -O2 -Wall -Wextra -o "$T/test_rnhost" rn.c rn_host.c test_rnhost.c -lm
"$T/test_rnhost" "$T/builtin.rnp" "$T/edit.rnp" "$T/nan.rnp" "$T/trap.rnp" "$T/sig.rnp" "$T/calls.bin"
python3 -c "import sys; sys.path.insert(0, 'pi'); from send_program import frame; open('$T/pyframe.bin', 'wb').write(frame(1, bytes((i * 7 + 3) & 255 for i in range(1000))))"
cc -O2 -Wall -Wextra -o "$T/test_link" rn.c rn_link.c test_link.c -lm
"$T/test_link" "$T/pyframe.bin"
fc/build_wasm.sh
node ../tools/test_rt_program.js "$T"
node ../tools/test_fc_bench.js
node ../tools/test_position_hold.js
node ../tools/test_position_hold_pi.js
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_rt_flow" fc/test_rt_flow.c -lm
"$T/test_rt_flow"
cc -O2 -Wall -Wextra -Wno-unused-parameter -I. -Ifc -o "$T/test_rt" fc/test_rt.c fc/rt_core.c rn.c -lm
"$T/test_rt" "$T"
cc -O2 -Wall -Wextra -I. -o "$T/test_bus" fc/test_bus.c fc/bus.c
"$T/test_bus"
node ../tools/prog_test_data.js "$T"
cc -O2 -Wall -Wextra -I. -o "$T/test_prog" fc/test_prog.c fc/prog_core.c fc/bus.c rn_host.c rn.c -lm
"$T/test_prog" "$T/prog.rnp"
cc -O2 -Wall -Wextra -I. -o "$T/test_fc" fc/test_fc.c fc/fc_core.c rn_host.c rn.c rn_builtin.c -lm
"$T/test_fc" fc/testdata
cc -O2 -Wall -Wextra -I. -o "$T/test_level" fc/test_level.c fc/fc_core.c fc/fc_text.c rn_host.c rn.c rn_builtin.c -lm
"$T/test_level" fc/testdata
cc -O2 -Wall -Wextra -I. -o "$T/test_file_rx" fc/test_file_rx.c fc/file_rx.c fc/tlm_core.c fc/fc_core.c rn_host.c rn.c rn_builtin.c -lm
"$T/test_file_rx"
cc -O2 -Wall -Wextra -I. -o "$T/test_spin" fc/test_spin.c fc/spin_core.c fc/fc_core.c rn_host.c rn.c rn_builtin.c -lm
"$T/test_spin"
cc -O2 -Wall -Wextra -I. -o "$T/test_flow" fc/test_flow.c fc/flow_core.c -lm
"$T/test_flow"
cc -O2 -Wall -Wextra -o "$T/test_flow_in" pi/test_flow_in.c pi/flow_in.c -lm
"$T/test_flow_in"
cc -O2 -Wall -Wextra -o "$T/test_frame_out" pi/test_frame_out.c pi/frame_out.c -lm
"$T/test_frame_out"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_map" fc/test_map.c fc/map_core.c rn.c -lm
"$T/test_map"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_who" fc/test_who.c fc/rc_core.c fc/pickup_core.c -lm
"$T/test_who"
cc -O2 -Wall -Wextra -I. -o "$T/test_nav" fc/test_nav.c fc/nav_core.c fc/map_core.c fc/fc_core.c rn_host.c rn.c rn_builtin.c -lm
"$T/test_nav" fc/testdata
cc -O2 -Wall -Wextra -I. -o "$T/test_cargo" fc/test_cargo.c fc/cargo_core.c fc/tlm_core.c fc/tlm_crsf.c fc/radio_link.c fc/tlm_sources.c fc/crsf.c fc/rc_core.c fc/pickup_core.c -lm
"$T/test_cargo"
cc -O2 -Wall -Wextra -I. -o "$T/test_tlm" fc/test_tlm.c fc/tlm_core.c fc/tlm_crsf.c fc/radio_link.c fc/tlm_sources.c fc/crsf.c fc/rc_core.c fc/pickup_core.c -lm
"$T/test_tlm"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_plink" fc/test_plink.c fc/plink.c fc/radio_link.c fc/crsf.c fc/tlm_crsf.c fc/tlm_core.c fc/rc_core.c fc/pickup_core.c -lm
"$T/test_plink"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_pserial" fc/test_pserial.c fc/pframe.c fc/plink.c fc/radio_link.c fc/crsf.c fc/tlm_crsf.c fc/tlm_core.c fc/rc_core.c fc/pickup_core.c -lm
"$T/test_pserial"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_clink" fc/test_clink.c fc/clink.c fc/plink.c fc/radio_link.c fc/crsf.c fc/tlm_crsf.c fc/tlm_core.c fc/rc_core.c fc/pickup_core.c -lm
"$T/test_clink"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_nrf24" fc/test_nrf24.c fc/nrf24.c fc/clink.c fc/plink.c fc/radio_link.c fc/crsf.c fc/tlm_crsf.c fc/tlm_core.c fc/rc_core.c fc/pickup_core.c -lm
"$T/test_nrf24"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_lmux" fc/test_lmux.c fc/lmux.c fc/plink.c fc/radio_link.c fc/crsf.c fc/tlm_crsf.c fc/tlm_core.c fc/rc_core.c fc/pickup_core.c -lm
"$T/test_lmux"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_peer" fc/test_peer.c fc/peer.c fc/plink.c fc/radio_link.c fc/crsf.c fc/tlm_crsf.c fc/tlm_core.c fc/rc_core.c fc/pickup_core.c -lm
"$T/test_peer"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_fleet" fc/test_fleet.c fc/fleet_core.c fc/fleet_link.c fc/peer.c fc/plink.c fc/rc_core.c fc/pickup_core.c fc/nav_core.c fc/map_core.c fc/radio_link.c fc/crsf.c fc/tlm_crsf.c fc/tlm_core.c fc/fc_core.c rn_host.c rn.c rn_builtin.c -lm
"$T/test_fleet"
cc -O2 -Wall -Wextra -I. -Ifc -o "$T/test_esp_radio" esp_radio/test_esp_radio.c esp_radio/usb_split.c fc/crsf.c -lm
"$T/test_esp_radio"
(cd pi && sh build.sh && cc -O2 -I.. -I../fc -o "$T/test_dfb_pi" test_dfb_pi.c ../fc/nav_core.c ../fc/map_core.c ../fc/fc_core.c ../rn_host.c ../rn.c ../rn_link.c ../fc/tlm_core.c ../fc/rc_core.c ../fc/pickup_core.c ../rn_builtin.c -lm -lutil && "$T/test_dfb_pi")
(cd pi && cc -O2 -I.. -I../fc -o "$T/test_rt_lab" test_rt_lab.c ../fc/rt_core.c ../rn.c ../rn_link.c -lm -lutil && "$T/test_rt_lab" "$T/rt_test.rnp")
(cd pi && node ../../tools/fc_lab_image.js --out "$T/lab.rnp" --att '{"kR":[90,90,40]}' && cc -O2 -I.. -I../fc -o "$T/test_lab" test_lab.c ../fc/nav_core.c ../fc/map_core.c ../fc/fc_core.c ../rn_host.c ../rn.c ../rn_link.c ../rn_builtin.c -lm -lutil && "$T/test_lab" "$T/lab.rnp")
cc -O2 -Wall -Wextra -Wno-unused-parameter -I. -Ifc -o "$T/test_ground" ground/test_ground.c ground/ground_core.c ground/rn_builtin_ground.c fc/tlm_core.c fc/tlm_crsf.c fc/radio_link.c fc/crsf.c fc/rc_core.c fc/pickup_core.c rn_host.c rn.c -lm
"$T/test_ground"
(cd ground && sh build.sh && cc -O2 -I.. -I../fc -o "$T/test_ground_e2e" test_ground_e2e.c ../fc/nav_core.c ../fc/map_core.c ../fc/fc_core.c ../fc/tlm_core.c ../fc/tlm_sources.c ../fc/learn_core.c ../fc/super_core.c ../fc/rc_core.c ../fc/pickup_core.c ../fc/crsf.c ../rn_host.c ../rn.c ../rn_link.c ../rn_builtin.c -lm -lutil && "$T/test_ground_e2e")
(cd ground && cc -O2 -I.. -I../fc -o "$T/test_ground_wifi_e2e" test_ground_wifi_e2e.c ../fc/nav_core.c ../fc/map_core.c ../fc/fc_core.c ../fc/tlm_core.c ../fc/tlm_sources.c ../fc/learn_core.c ../fc/super_core.c ../fc/rc_core.c ../fc/pickup_core.c ../fc/crsf.c ../rn_host.c ../rn.c ../rn_link.c ../rn_builtin.c -lm -lutil && "$T/test_ground_wifi_e2e")
(cd ground && cc -O2 -I.. -I../fc -o "$T/test_ground_serial_e2e" test_ground_serial_e2e.c ../fc/nav_core.c ../fc/map_core.c ../fc/fc_core.c ../fc/tlm_core.c ../fc/tlm_sources.c ../fc/learn_core.c ../fc/super_core.c ../fc/rc_core.c ../fc/pickup_core.c ../fc/crsf.c ../rn_host.c ../rn.c ../rn_link.c ../rn_builtin.c -lm -lutil && "$T/test_ground_serial_e2e")
(cd ground && cc -O2 -I.. -I../fc -o "$T/test_ground_twolink_e2e" test_ground_twolink_e2e.c ../fc/nav_core.c ../fc/map_core.c ../fc/fc_core.c ../fc/tlm_core.c ../fc/tlm_sources.c ../fc/learn_core.c ../fc/super_core.c ../fc/rc_core.c ../fc/pickup_core.c ../fc/crsf.c ../rn_host.c ../rn.c ../rn_link.c ../rn_builtin.c -lm -lutil && "$T/test_ground_twolink_e2e")
