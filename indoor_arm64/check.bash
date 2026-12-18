#!/usr/bin/env bash
# Static inspection, xacro expansion and loader --list only.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ "${SCOUT_WORK:-}" != "${here%/*}" || "${ROS_DISTRO:-}" != humble ]]; then
    exec bash /mnt/data/lzz/Orin/工作环境.sh --ros bash "$here/check.bash" "$@"
fi
mode="${1:-base}"
case "$mode" in
    base) ;;
    gazebo)
        source "$SCOUT_WORK/sim_arm64/setup.bash"
        source "$SCOUT_WORK/sim_arm64/ros_overlay/install/setup.bash" ;;
    *) echo 'usage: bash check.bash [base|gazebo]' >&2; exit 2 ;;
esac
cd "$SCOUT_WORK/indoor_arm64"
source ./setup.bash
sha256sum --quiet --check checks/inputs.sha256
python3 -B inspect_build.py "$mode"
