#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp OPENBLAS_NUM_THREADS=1
source /opt/ros/humble/setup.bash
source /mnt/data/lzz/Orin/workspace/sim_arm64/ros_overlay/install/local_setup.bash
/usr/bin/python3 -B check_transport.py
