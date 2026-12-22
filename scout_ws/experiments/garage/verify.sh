#!/bin/bash
# Purely offline. The native DAE and CPU BVH are never passed to a live consumer.
set -eo pipefail
dir="$(realpath "${1:?path to a closed Garage recording}")"
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 CCACHE_DISABLE=1 CXX=/usr/bin/g++ PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
python3 -B audit_pose.py "$dir/trajectory.jsonl" | tee "$dir/sweep.json"
python3 -B audit_beams.py "$dir/trajectory.jsonl" | tee "$dir/beams.json"
if [[ -f "$dir/sample/sample_0.db3" ]]; then
    python3 -B audit_sample.py "$dir" | tee "$dir/all_beams.json"
fi
if [[ -f "$dir/navigation.jsonl" ]]; then
    python3 -B audit_navigation.py "$dir" | tee "$dir/result.json"
fi
