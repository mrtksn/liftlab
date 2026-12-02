# The radio and telemetry code as an ESP-IDF component, for the command module's firmware (ground/esp32). The flight
# controller's firmware (fc/esp32, the runtime) builds what it needs itself: rt_core.c.
# board_wasm.c, nav_core.c, learn_core.c, super_core.c and the tests are for the simulator and a PC.
idf_component_register(SRCS "fc_core.c" "tlm_core.c" "tlm_crsf.c" "radio_link.c" "plink.c" "pframe.c" "clink.c" "nrf24.c" "tlm_sources.c" "crsf.c" "rc_core.c" "pickup_core.c" "lmux.c" "radio_mux.c" "peer.c" "fleet_link.c" INCLUDE_DIRS "." REQUIRES runner)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wno-unused-parameter)
