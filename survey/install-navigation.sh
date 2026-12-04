#!/bin/sh
# Run on the Mac from a LiftLab checkout.
set -eu
host=${1:?Supply the Pi SSH destination, e.g. pi@raspberrypi.local}
cd "$(dirname "$0")"
ssh "$host" 'mkdir -p ~/liftlab-navigation'
scp pi_navigation.py floor_map.py node_params.py companion.py pi_drone_camera.py "$host:liftlab-navigation/"
echo 'Files installed. Follow Navigation > Setup for dependencies and startup.'
