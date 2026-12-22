#!/usr/bin/env bash
# Re-run the preselected independent recording. Never launch any controller.
set -eo pipefail
cd "$(dirname "$(realpath "$0")")/../../.."
source /opt/ros/humble/setup.bash
source install/setup.bash
unset ROS_DISCOVERY_SERVER
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=86 OPENBLAS_NUM_THREADS=1
folder="$(mktemp -d "$PWD/evidence/perception/real_second.XXXXXXXX")"
echo "$folder"
export ROS_LOG_DIR="$folder/roslog"
mkdir "$ROS_LOG_DIR"
run="$folder/replay"
bag=/mnt/data/lzz/Scout_project/home/lzz/rosbag2_2026_09_01-16_38_58
cp evidence/perception/second_bag_preflight.json "$folder/preflight.json"
python3 -B - "$folder" "$bag" <<'PY'
import json,sys
from pathlib import Path
from hashlib import sha256
folder,bag=map(Path,sys.argv[1:])
preflight=json.loads((folder/'preflight.json').read_text())
entry=next(r for r in preflight['candidates'] if r['folder']==str(bag))
if (preflight['selected']!=str(bag) or preflight['prefix']!=64 or
        sha256((bag/'metadata.yaml').read_bytes()).hexdigest()!=entry['metadata_sha256']):
    raise RuntimeError('Candidate or timing preflight has changed')
files=[p for pkg in ('scout_perception','scout_navigation','scout_bringup')
       for p in (Path('src')/pkg/pkg).glob('*.py')]
files.extend([Path('src/scout_perception/test')/name for name in
              ('capture_replay.py','second_replay.sh','audit_sensor_sector.py',
               'check_second_recording.py','audit_two_listeners.py','audit_real_ingress.py')])
files.append(Path('tools/check_replay.py'))
(folder/'sources.json').write_text(json.dumps({str(p):sha256(p.read_bytes()).hexdigest()
                                              for p in sorted(files)},indent=2)+'\n')
PY
python3 -B src/scout_perception/test/capture_replay.py "$folder/registered" --frames 64 > "$folder/capture.jsonl" 2>"$folder/capture.err" &
observer=$!
cleanup_listener() {
    if kill -0 "$observer" 2>/dev/null; then
        kill -INT "$observer" || true
        wait "$observer" || true
    fi
}
trap cleanup_listener EXIT
for n in $(seq 1 300)
do
    if grep -q '"ready": true' "$folder/capture.jsonl"; then break; fi
    if ! kill -0 "$observer" 2>/dev/null; then cat "$folder/capture.err"; exit 1; fi
    sleep .1
done
grep -q '"ready": true' "$folder/capture.jsonl"
ros2 launch scout_bringup replay.launch.py bag:="$bag" domain_id:=86 rviz:=false hold:=false sync_nav:=true goal:=auto search_profile:=baseline max_frames:=64 record:="$run.jsonl" > "$run.log" 2>&1
wait "$observer"
trap - EXIT
result=0
python3 -B tools/check_replay.py "$run.jsonl" "$run.log" --frames 64 > "$folder/summary.json" 2>"$folder/summary.err" || result=$?
cat "$folder/summary.err" >&2
python3 -B src/scout_perception/test/check_second_recording.py "$folder" > "$folder/independent.json" || result=$?
python3 -B src/scout_perception/test/audit_two_listeners.py "$folder" > "$folder/dual_audit.json" || result=$?
cat "$folder/summary.json"
exit "$result"
