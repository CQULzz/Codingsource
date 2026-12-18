#!/usr/bin/env bash
# Offline CMake build. This script never launches a ROS node or a server.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
[[ "$here" == "/mnt/data/lzz/Orin/workspace/indoor_arm64" ]] || exit 2
if [[ "${SCOUT_WORK:-}" != "${here%/*}" || "${ROS_DISTRO:-}" != humble ]]; then
    exec bash /mnt/data/lzz/Orin/工作环境.sh --ros bash "$here/build.bash" "$@"
fi
[[ "$(uname -m)" == aarch64 ]] || { echo "ARM64 host required" >&2; exit 2; }
cd "$here"
mode="${1:-base}"
case "$mode" in
    base) packages=(local_planner sensor_scan_generation terrain_analysis terrain_analysis_ext velodyne_description) ;;
    gazebo) packages=(velodyne_gazebo_plugins vehicle_simulator) ;;
    *) echo 'usage: bash build.bash [base|gazebo]' >&2; exit 2 ;;
esac
python3 -IBS "$here/stage.py"
if [[ "$mode" == gazebo ]]; then
    for f in "$SCOUT_WORK/sim_arm64/setup.bash" "$SCOUT_WORK/sim_arm64/ros_overlay/install/setup.bash"; do
        [[ -f "$f" ]] || { echo "Missing Gazebo dependency environment: $f" >&2; exit 3; }
        source "$f"
    done
    cd "$here"
    python3 -B - <<'PY'
from ament_index_python.packages import get_package_prefix
for package in ('gazebo_dev', 'gazebo_msgs', 'gazebo_ros'):
    print(package, get_package_prefix(package))
PY
fi
export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export CC=/usr/bin/gcc CXX=/usr/bin/g++ CCACHE_DIR="$here/cache" CCACHE_TEMPDIR="$here/tmp"
export XDG_RUNTIME_DIR="$here/tmp" TMPDIR="$here/tmp" TMP="$here/tmp" TEMP="$here/tmp"
mkdir -p "$here"/{tmp,cache,logs,build/native,install/native}
export CMAKE_PREFIX_PATH="$here/install/native:$AMENT_PREFIX_PATH:${CMAKE_PREFIX_PATH:-}"
log="$here/logs/$mode-$(date +%Y%m%dT%H%M%S).log"
indoor_logged_build() {
    "$@" 2>&1 | tee -a "$log"
}
for package in "${packages[@]}"; do
    indoor_logged_build echo "Building $package"
    indoor_logged_build cmake -S "$here/src/$package" -B "$here/build/native/$package" -G Ninja \
        -DCMAKE_INSTALL_PREFIX="$here/install/native" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    indoor_logged_build cmake --build "$here/build/native/$package" --parallel 1
    indoor_logged_build cmake --install "$here/build/native/$package"
done
