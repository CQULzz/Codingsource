#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source setup.bash
python3 -IBS deps_relocate.py
python3 -IBS adapt.py
cmake -G Ninja -S src/gazebo -B build/classic -DCMAKE_INSTALL_PREFIX="$SCOUT_GZ" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_LIBDIR=lib -DUSE_UPSTREAM_CFLAGS=OFF -DUSE_HOST_CFLAGS=OFF -DBUILD_TESTING=OFF -DENABLE_PROFILER=OFF -DCMAKE_CXX_FLAGS_RELEASE='-O0 -g0 -DNDEBUG -w' -DCMAKE_C_FLAGS_RELEASE='-O1 -g0 -DNDEBUG -w' -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
