#!/usr/bin/env bash
# Offline evidence only. Do not accept arrival alone as proof that the gate was used.
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/../../.."
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source install/setup.bash
folder="${1:-evidence/sim/indoor_door_detour01}"
test -f "$folder/passage.json"
if test -s "$folder/receipts.jsonl"; then
    python3 -B "$here/check_receipts.py" "$folder" > "$folder/controller.json"
    python3 -B "$here/reproduction.py" "$folder" > "$folder/reproduction.json"
fi
python3 -B "$here/execution_cost.py" "$folder" > "$folder/execution_cost.json"
python3 -B "$here/check_history.py" "$folder" > "$folder/integrity.json"
python3 -B "$here/compare_prefix.py" "$folder" > "$folder/comparison.json"
python3 -B "$here/verdict.py" "$folder" > "$folder/verdict.json"
python3 -B - "$folder" <<'PY'
from pathlib import Path
import json,datetime,sys
folder=Path(sys.argv[1])
lines=(folder/'launch.log').read_text().splitlines()
ends=[s for s in lines if 'process has finished cleanly' in s or 'process has died' in s]
assert len(ends)==5 and any('gzserver' in s for s in ends) and any('perception' in s for s in ends)
release=dict(checked_at=datetime.datetime.now().astimezone().isoformat(),domain=77,
    owned_simulations_running=0,GPU_use_released=True,process_exits=ends)
if not (folder/'released.json').exists():
    (folder/'released.json').write_text(json.dumps(release,indent=2)+'\n')
q=json.loads((folder/'comparison.json').read_text())
print(dict(first=q['first_differences'],reports=q['reports'],last=q['last_audited_pose'],minimum=q['minimum_remaining_m']))
print((folder/'verdict.json').read_text())
PY
