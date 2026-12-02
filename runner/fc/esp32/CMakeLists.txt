# LiftLab's flight controller firmware for the ESP32: the runtime (docs/fc-runtime.md), main/ alone.
#   . $IDF_PATH/export.sh && idf.py set-target esp32 && idf.py build
cmake_minimum_required(VERSION 3.16)
set(COMPONENTS main)
# The build's name, as the board reports it ("version", and at power-on): tools/build_firmware.sh sets the commit it
# was built from, the same one firmware/manifest.json records; a build by hand gets ESP-IDF's git describe.
if(DFB_FW_COMMIT)
  set(PROJECT_VER "${DFB_FW_COMMIT}")
elseif(DEFINED ENV{DFB_FW_COMMIT})
  set(PROJECT_VER "$ENV{DFB_FW_COMMIT}")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(dfb_flight)
