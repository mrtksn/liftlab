# The runtime firmware (flight.c): the sensors, the program's tick, the outputs and the motors' buses. Its runtime is the
# same C the simulator and the Pi run (fc/rt_core.c on the step runner, rn.c), and the link's framing (rn_link.c), built here.
# (driver: the CAN controller's, driver/twai.h, still lives there in ESP-IDF 5.3)
idf_component_register(SRCS "flight.c" "hw.c" "config.c" "outputs.c" "drives.c" "../../rt_core.c" "../../drv_core.c" "../../mot_core.c" "../../../rn.c" "../../../rn_link.c"
                       INCLUDE_DIRS "." "../.." "../../.."
                       REQUIRES nvs_flash esp_partition esp_driver_uart esp_driver_usb_serial_jtag esp_driver_i2c esp_driver_ledc esp_driver_gpio esp_driver_pcnt driver esp_adc esp_timer esp_system esp_app_format heap vfs)
# The step loop is a switch over the opcodes: let it be a jump table (ESP-IDF turns them off by default).
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wno-unused-parameter -fjump-tables -ftree-switch-conversion)
