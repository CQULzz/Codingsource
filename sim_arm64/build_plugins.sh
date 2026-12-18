#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source setup.bash
cmake -G Ninja -S plugin_build -B build/sensor_plugins -Dgazebo_DIR="$SCOUT_GZ/lib/cmake/gazebo" -DCMAKE_INSTALL_PREFIX="$SCOUT_GZ" -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O1 -g0 -DNDEBUG'
nice -n 10 ninja -C build/sensor_plugins -j "${SCOUT_BUILD_JOBS:-3}" install
