#!/usr/bin/env bash
# Only post-run record processing. Called after the simulator has released its launch.
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../../.." && pwd)"
cd "$root"
source /opt/ros/humble/setup.bash
source "$here/frozen/install/local_setup.bash"
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
folder="$(cd "${1:?Specify a completed probe trial directory}" && pwd)"
test -s "$folder/result.json" && test -s "$folder/passage.json"
tools="$here/../door_launch"
geo="$here/../door_preflight"
mesh="${2:-/tmp/scout77dev/trials/${folder##*/}/feedback/gazebo_mesh.f64}"
# A failed report cannot erase earlier output. Persist only complete, parseable JSON.
report() {
  local destination="$1" temp
  shift
  temp="$(mktemp "$folder/.check.XXXXXX")"
  python3 -B "$@" >"$temp"
  python3 -B - "$temp" "$folder/$destination.json" <<'PY'
import json,os,sys
from pathlib import Path
tmp,dst=map(Path,sys.argv[1:])
json.loads(tmp.read_bytes())
if dst.exists():
    if dst.read_bytes()!=tmp.read_bytes():
        raise ValueError(f'Changed result for {dst}. New data retained in {tmp}')
    tmp.unlink()
else:
    os.rename(tmp,dst)
PY
}
report controller "$tools/check_receipts.py" "$folder"
report execution_cost "$tools/execution_cost.py" "$folder"
report decisions "$tools/trajectory_summary.py" "$folder"
report comparison "$here/compare.py" "$folder"
report finite_overlap "$geo/overlap.py" "$folder/trajectory.jsonl"
report continuous_overlap "$geo/continuous_overlap.py" "$folder" "$mesh"
report integrity "$tools/check_history.py" "$folder"
report verdict "$tools/verdict.py" "$folder"
report gate_review "$here/gate_review.py" "$folder"
cat "$folder/gate_review.json"
