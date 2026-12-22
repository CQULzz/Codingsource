#!/usr/bin/env bash
# Short graphical smoke test. No sensor, planner, simulator or controller.
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export CCACHE_DISABLE=1 CC=/usr/bin/gcc CXX=/usr/bin/g++
out="$PWD/build/view_presets"
cmake -S tools/check_views -B "$out"
cmake --build "$out" --parallel 1
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset ROS_DISCOVERY_SERVER
export ROS_LOG_DIR="$PWD/log/rviz_presets" PYTHONDONTWRITEBYTECODE=1
export HOME="$out/home"
mkdir -p "$HOME" "$ROS_LOG_DIR"
preload="$(python3 -B -c 'from scout_bringup.launch_system import rviz_environment; print(rviz_environment().get("LD_PRELOAD",""))')"
config="$(ros2 pkg prefix --share scout_bringup)/rviz/scout.rviz"
timeout --kill-after=3s 35s env LD_PRELOAD="$preload" "$out/view_check" "$config"
