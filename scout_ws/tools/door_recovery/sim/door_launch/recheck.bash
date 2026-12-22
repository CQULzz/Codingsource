#!/usr/bin/env bash
# Read only from the recorded run and Git. Test under the original navigation sources.
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/../../.."
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source install/setup.bash
folder="${1:-evidence/sim/indoor_door_baseline01}"
copy="$(mktemp -d /tmp/scout77dev/door_recheck_XXXXXX)"
export PYTHONPATH="$copy:$PYTHONPATH"
python3 -B - "$folder" "$copy" <<'PY'
import hashlib,json,subprocess,sys
from pathlib import Path
dst=Path(sys.argv[2])
detour='prefix_profile:=detour' in json.loads((Path(sys.argv[1])/'cmd.json').read_text())
tools='16145b6' if detour else '2695046'
source='16145b6' if detour else 'b6f0dcd'
for tool in ('diagnose_prefix.py','audit_gazebo.py'):
    (dst/tool).write_bytes(subprocess.check_output(['git','show',tools+':src/scout_navigation/test/'+tool]))
s=json.loads((Path(sys.argv[1])/'sources.json').read_text())
for name,expected in s.items():
    if not name.startswith('src/scout_navigation/scout_navigation/') or not name.endswith('.py'):
        continue
    b=subprocess.check_output(['git','show',source+':'+name])
    if hashlib.sha256(b).hexdigest()!=expected:
        raise ValueError('recorded navigation source mismatch: '+name)
    p=dst/Path(name).relative_to('src/scout_navigation')
    p.parent.mkdir(parents=True,exist_ok=True)
    p.write_bytes(b)
import scout_navigation.engine as e
assert Path(e.__file__).resolve().is_relative_to(dst)
PY
python3 -B "$here/check_history.py" "$folder" > "$copy/integrity.json"
python3 -B "$copy/diagnose_prefix.py" "$folder" > "$copy/diagnose.json"
python3 -B "$here/inspect_edges.py" "$folder" > "$copy/edges.json"
python3 -B - "$folder" "$copy" <<'PY'
from pathlib import Path
import json,sys
src,copy=map(Path,sys.argv[1:])
info=json.loads((copy/'edges.json').read_text())
d=json.loads((copy/'diagnose.json').read_text())
f=json.loads((src/'first_rejection.json').read_text())
assert not info['changed_navigation_sources'] and not info['decision_field_mismatches']
assert d['continuous_from_start'] and d['available_input_pages']==f['version']==info['pages']
a=d['raw_diagnostic']
assert a['map_stamp_ns']==f['stamp_ns']==info['replayed_through']
assert a['reconstructed_attempts']==f['prefix_trials'] and a['reconstructed_status']==f['status']
print('Verified original navigation SHA, all archived pairs, actions through first failure and prefix diagnostics',copy)
PY
