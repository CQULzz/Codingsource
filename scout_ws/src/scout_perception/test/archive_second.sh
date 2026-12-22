#!/usr/bin/env bash
# Isolated, authorised replay window only. Never start any controller or simulator.
set -eo pipefail
cd "$(dirname "$(realpath "$0")")/../../.."
source /opt/ros/humble/setup.bash
frozen=evidence/perception/frozen_86_03e7c3b
source "$frozen/install/setup.bash"
unset ROS_DISCOVERY_SERVER
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=86 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
tools=src/scout_perception/test
folder="$(python3 -B "$tools/archive_second.py" prepare)"
echo "$folder"
export SCOUT_REAL86_OUTPUT="$folder" ROS_LOG_DIR="$folder/roslog"
python3 -B "$tools/archive_second.py" listen "$folder" >"$folder/listener.log" 2>"$folder/listener.err" &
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
    if grep -q '"ready": true' "$folder/listener.log"; then break; fi
    if ! kill -0 "$observer" 2>/dev/null; then cat "$folder/listener.err"; exit 1; fi
    sleep .1
done
grep -q '"ready": true' "$folder/listener.log"
args=(ros2 launch "$tools/archive_second.launch.py" domain_id:=86 rviz:=false goal:=auto
      search_profile:=baseline update_profile:=full record:="$folder/replay.jsonl")
printf '%q ' "${args[@]}" > "$folder/command.txt"
printf '\n' >>"$folder/command.txt"
"${args[@]}" > "$folder/replay.log" 2>&1
result=0
wait "$observer" || result=$?
trap - EXIT
python3 -B "$tools/archive_second.py" seal "$folder" >"$folder/sealed.json" || result=$?
python3 -B "$frozen/tools/check_replay.py" "$folder/replay.jsonl" "$folder/replay.log" --frames 667 > "$folder/summary.json" 2>"$folder/summary.err" || result=$?
cat "$folder/summary.err" >&2
cat "$folder/summary.json"
exit "$result"
