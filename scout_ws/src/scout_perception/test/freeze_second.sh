#!/usr/bin/env bash
# Restore the exact historical source set in an independent, non-symlink install.
set -eo pipefail
cd "$(dirname "$(realpath "$0")")/../../.."
folder=evidence/perception/frozen_86_03e7c3b
mkdir "$folder"
touch "$folder/COLCON_IGNORE"
git archive 03e7c3b5ccc7b09fa898b2bf75c70bbe15215bfd src/scout_perception src/scout_navigation src/scout_exploration tools/check_replay.py | tar -xf - -C "$folder"
git archive b29fb546f1ff289c9562d6fc24ab80f0026f63a6 src/scout_bringup | tar -xf - -C "$folder"
git archive 0159d3fc84a4d744508586d1fed3e179ba1db2ce src/scout_perception/test/stream_second.py src/scout_perception/test/full_second_replay.sh | tar -xf - -C "$folder"
source /opt/ros/humble/setup.bash
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
(
    cd "$folder"
    colcon build --base-paths src --parallel-workers 2 >colcon.log 2>&1
)
source "$folder/install/setup.bash"
python3 -B src/scout_perception/test/archive_second.py preflight >"$folder/preflight.json"
