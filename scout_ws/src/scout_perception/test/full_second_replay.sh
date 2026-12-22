#!/usr/bin/env bash
# Read-only full second bag. Keep EVERY decision and use bounded map snapshots.
set -eo pipefail
cd "$(dirname "$(realpath "$0")")/../../.."
source /opt/ros/humble/setup.bash
source install/setup.bash
unset ROS_DISCOVERY_SERVER
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=86 OPENBLAS_NUM_THREADS=1
folder="$(mktemp -d "$PWD/evidence/perception/real_second_full.XXXXXXXX")"
echo "$folder"
export ROS_LOG_DIR="$folder/roslog"
mkdir "$ROS_LOG_DIR"
run="$folder/replay"
bag=/mnt/data/lzz/Scout_project/home/lzz/rosbag2_2026_09_01-16_38_58
cp evidence/perception/second_bag_preflight.json "$folder/preflight.json"
python3 -B - "$folder" "$bag" <<'PY'
from pathlib import Path
import sys,json
from hashlib import sha256
folder,bag=map(Path,sys.argv[1:])
p=json.loads((folder/'preflight.json').read_text())
if p['selected']!=str(bag) or next(q['clouds_bracketed_by_stamp'] for q in p['candidates'] if q['folder']==str(bag))!=667:
    raise ValueError('wrong preflight')
files=[p for pkg in ('scout_perception','scout_navigation','scout_bringup') for p in (Path('src')/pkg/pkg).glob('*.py')]
files.extend([Path('src/scout_perception/test/stream_second.py'),Path('src/scout_perception/test/full_second_replay.sh'),
              Path('tools/check_replay.py'),Path('src/scout_bringup/launch/replay.launch.py')])
(folder/'sources.json').write_text(json.dumps({str(p):sha256(p.read_bytes()).hexdigest() for p in sorted(files)},indent=2))
PY
python3 -B src/scout_perception/test/stream_second.py listen "$folder" >"$folder/capture.jsonl" 2>"$folder/capture.err" &
observer=$!
cleanup_listener() {
    if kill -0 "$observer" 2>/dev/null; then
        kill -TERM "$observer" || true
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
ros2 launch scout_bringup replay.launch.py bag:="$bag" domain_id:=86 rviz:=false hold:=false sync_nav:=true goal:=auto search_profile:=baseline max_frames:=0 record:="$run.jsonl" > "$run.log" 2>&1
result=0
wait "$observer" || result=$?
trap - EXIT
python3 -B tools/check_replay.py "$run.jsonl" "$run.log" --frames 667 > "$folder/summary.json" 2>"$folder/summary.err" || result=$?
cat "$folder/summary.err" >&2
python3 -B src/scout_perception/test/stream_second.py verify "$folder" >"$folder/independent.json" || result=$?
cat "$folder/summary.json"
exit "$result"
