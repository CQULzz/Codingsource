#!/usr/bin/env bash
set -eo pipefail
module="scout_perception.compare"
if [ "$1" = "--local-plane" ]; then
  module="scout_perception.check_plane"
  shift
fi
db="$(realpath "$1")"
shift
cd "$(dirname "$(realpath "$0")")"
source /opt/ros/humble/setup.bash
out="$(realpath -m ../../evidence/perception)"
mkdir -p "$out"
export CUPY_CACHE_DIR="$out/cupy_cache" CUDA_CACHE_PATH="$out/cuda_cache"
python3 -B - "$module" "$db" "$@" <<'PY'
from scout_perception.runtime import gpu_env
import os,sys
os.execve(sys.executable,[sys.executable,'-B','-u','-m',*sys.argv[1:]],dict(os.environ,**gpu_env()))
PY
