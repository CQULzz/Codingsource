#!/bin/bash
set -eu
cd "$(dirname "$0")"
o=/mnt/data/lzz/Orin/workspace/sim_arm64
prefix="$o/prefix/lib"
sys="$o/sysroot/usr/lib/aarch64-linux-gnu"
mkdir -p ../.build/ode
exec nice -n 15 /usr/bin/g++ -std=c++17 -O1 -Wall -Wextra -fPIC -shared -ffp-contract=off -fno-fast-math \
  -isystem /usr/include/eigen3 -isystem "$o/prefix/include/gazebo-11" dynamics.cpp \
  -L"$prefix" -Wl,-z,defs,--disable-new-dtags,-rpath,"$prefix:$sys" -lgazebo_ode \
  -o ../.build/ode/libgarage_contact.so
