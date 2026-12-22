#!/usr/bin/env bash
# Run only in an allocated local domain 86 GPU window. No controller or simulator.
set -eo pipefail
set -C
cd "$(dirname "$(realpath "$0")")/../../.."
source /opt/ros/humble/setup.bash
frozen=evidence/perception/frozen_86_03e7c3b
source "$frozen/install/setup.bash"
unset ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
tools=src/scout_perception/test
if [[ "$1" == preflight && "$#" == 1 ]]; then
    export ROS_LOG_DIR="$PWD/evidence/perception/october_input/description_logs"
    exec taskset -c 11 nice -n 19 python3 -B "$tools/october_protocol_check.py"
fi
[[ "$1" == run && "$#" == 1 ]] || { echo "usage: bash $0 preflight|run" >&2; exit 2; }
folder="$(python3 -B "$tools/october_replay.py" prepare)"
echo "$folder"
export SCOUT_OCTOBER_OUTPUT="$folder" ROS_LOG_DIR="$folder/roslog"
python3 -B "$tools/october_replay.py" listen "$folder" >"$folder/listener.log" 2>"$folder/listener.err" &
observer=$!
cleanup_listener() {
    if kill -0 "$observer" 2>/dev/null; then
        kill -TERM "$observer" || true
        wait "$observer" || true
    fi
}
trap cleanup_listener EXIT
for n in $(seq 1 600)
do
    if grep -q '"ready": true' "$folder/listener.log"; then break; fi
    if ! kill -0 "$observer" 2>/dev/null; then cat "$folder/listener.err" >&2; exit 1; fi
    sleep .1
done
grep -q '"ready": true' "$folder/listener.log"
args=(ros2 launch "$tools/october_replay.launch.py")
printf '%q ' "${args[@]}" >"$folder/command.txt"
printf '\n' >>"$folder/command.txt"
result=0
"${args[@]}" >"$folder/replay.log" 2>&1 || result=$?
wait "$observer" || result=$?
trap - EXIT
cat "$folder/listener.err" >&2
if [[ "$result" != 0 ]]; then
    tail -n 20 "$folder/replay.log" >&2
    exit "$result"
fi
python3 -B "$frozen/tools/check_replay.py" "$folder/replay.jsonl" "$folder/replay.log" --frames 358 >"$folder/summary.json"
python3 -B "$tools/october_replay.py" verify "$folder"
