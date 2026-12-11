# LiftLab's radio firmware for the ESP32: an ESP-NOW, Bluetooth LE or nRF24L01 radio on a USB port, for the link
# program (../dfb_link.c) at either end. main/ and the link's own pframe.c and nrf24.c.
#   . $IDF_PATH/export.sh && idf.py set-target esp32s3 && idf.py build
cmake_minimum_required(VERSION 3.16)
set(COMPONENTS main)
# The build's name, as the board reports it ("version"): tools/build_firmware.sh sets the commit it was built from.
if(DFB_FW_COMMIT)
  set(PROJECT_VER "${DFB_FW_COMMIT}")
elseif(DEFINED ENV{DFB_FW_COMMIT})
  set(PROJECT_VER "$ENV{DFB_FW_COMMIT}")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(dfb_radio)
