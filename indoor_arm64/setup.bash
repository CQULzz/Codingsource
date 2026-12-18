# Source inside a shell entered via Orin/工作环境.sh --ros. No node is started.
if [[ "${SCOUT_WORK:-}" != /mnt/data/lzz/Orin/workspace || "${ROS_DISTRO:-}" != humble ]]; then
    echo 'Use bash /mnt/data/lzz/Orin/工作环境.sh --ros first.' >&2
    return 2
fi
export INDOOR_ARM64="$SCOUT_WORK/indoor_arm64"
export INDOOR_PREFIX="$INDOOR_ARM64/install/native"
export AMENT_PREFIX_PATH="$INDOOR_PREFIX:$AMENT_PREFIX_PATH"
export CMAKE_PREFIX_PATH="$INDOOR_PREFIX:${CMAKE_PREFIX_PATH:-/opt/ros/humble}"
export LD_LIBRARY_PATH="$INDOOR_PREFIX/lib:${LD_LIBRARY_PATH:-/opt/ros/humble/lib}"
export GAZEBO_MODEL_PATH="$INDOOR_PREFIX/share/vehicle_simulator/mesh:$INDOOR_ARM64/models:$INDOOR_PREFIX/share${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
if [[ -d "$SCOUT_WORK/sim_arm64/ros_overlay/install/gazebo_plugins/lib" ]]; then
    export GAZEBO_PLUGIN_PATH="$SCOUT_WORK/sim_arm64/ros_overlay/install/gazebo_plugins/lib${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
fi
export GAZEBO_PLUGIN_PATH="$INDOOR_PREFIX/lib:$SCOUT_WORK/sim_arm64/ros_overlay/install/gazebo_ros/lib${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export GAZEBO_MODEL_DATABASE_URI="file://$SCOUT_WORK/sim_arm64/offline_models/" GAZEBO_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GAZEBO_LOG_PATH="$INDOOR_ARM64/logs/gazebo"
