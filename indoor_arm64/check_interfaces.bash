#!/usr/bin/env bash
# Local type support only. No launch, ROS initialization, graph or I/O to peers.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
[[ "$here" == /mnt/data/lzz/Orin/workspace/indoor_arm64 ]] || exit 2
if [[ "${SCOUT_WORK:-}" != "${here%/*}" || "${ROS_DISTRO:-}" != humble ]]; then
    exec bash /mnt/data/lzz/Orin/工作环境.sh --ros bash "$here/check_interfaces.bash"
fi
source "$SCOUT_WORK/sim_arm64/ros_overlay/install/local_setup.bash"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
cd "$here"
exec python3 -Bs "$here/inspect_interfaces.py"
