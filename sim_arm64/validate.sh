#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source setup.bash
mkdir -p "$SCOUT_SIM_ROOT/logs/gazebo" "$SCOUT_SIM_ROOT/tmp" "$SCOUT_SIM_ROOT/home"
export HOME="$SCOUT_SIM_ROOT/home" GAZEBO_LOG_PATH="$SCOUT_SIM_ROOT/logs/gazebo"
unset DISPLAY WAYLAND_DISPLAY
nice -n 10 /usr/bin/g++ -g0 -O0 probe_sdf.cc $(pkg-config --cflags --libs sdformat9) -o build/probe_sdf
python3 -IBS acceptance.py
