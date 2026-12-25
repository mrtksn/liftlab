#!/bin/sh
# Build the Pi's programs on this computer for a Raspberry Pi (32-bit Raspberry Pi OS: armhf, glibc 2.36, Bookworm),
# with zig as the cross-compiler (brew install zig): seconds instead of minutes on a Pi Zero.
#   sh tools/build_pi_cross.sh                 dfb_pi, dfb_flow, dfb_link and dfb_jobs for a Pi Zero / Zero W / Pi 1 (ARMv6)
#   PI_CPU=cortex_a7 sh tools/build_pi_cross.sh    for a Pi 2, 3, 4 or Zero 2 W running the 32-bit OS
# tools/deploy_pi.sh copies them across.
set -e
cd "$(dirname "$0")/../runner"
command -v zig >/dev/null || { echo "zig not found: brew install zig (or build on the Pi: sh runner/pi/build.sh)"; exit 1; }
CC="zig cc -target arm-linux-gnueabihf.${PI_GLIBC:-2.36} -mcpu=${PI_CPU:-arm1176jzf_s}"
export CC
sh pi/build.sh
sh link/build.sh
sh jobs/build.sh
file pi/dfb_pi pi/dfb_flow link/dfb_link jobs/dfb_jobs 2>/dev/null | sed 's/, with debug_info.*//'
