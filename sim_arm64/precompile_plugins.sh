#!/bin/bash
# Only compile source files. No temporary CMake config may be used when linking or installing.
set -eo pipefail
cd "$(dirname "$0")"
source setup.bash
test -s ros_overlay/build/headers-only/gazebo-config.cmake
cmake -G Ninja -S plugin_build -B build/sensor_plugins -Dgazebo_DIR="$PWD/ros_overlay/build/headers-only" -DCMAKE_INSTALL_PREFIX="$SCOUT_GZ" -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O1 -g0 -DNDEBUG'
mapfile -t objs < <(ninja -C build/sensor_plugins -t targets all | awk -F: '/\.cc\.o: CXX_COMPILER/ {print $1}')
test "${#objs[@]}" == 9
nice -n 15 ninja -C build/sensor_plugins -j "${SCOUT_BUILD_JOBS:-1}" "${objs[@]}"
