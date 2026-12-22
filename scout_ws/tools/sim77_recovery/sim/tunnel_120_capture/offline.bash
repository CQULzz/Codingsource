#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source /opt/ros/humble/setup.bash
source ../../../build/clean_f1d110d/install/local_setup.bash
export PYTHONPATH="$PWD/../../../src/scout_navigation:$PWD/../../../src/scout_exploration:$PYTHONPATH"
nice -n 18 /usr/bin/python3 -B check_order.py
