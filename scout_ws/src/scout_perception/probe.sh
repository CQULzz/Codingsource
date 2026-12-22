#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
source /opt/ros/humble/setup.bash
out="$(realpath -m ../../evidence/perception)"
mkdir -p "$out"
export CUPY_CACHE_DIR="$out/cupy_cache" CUDA_CACHE_PATH="$out/cuda_cache"
python3 -B - "$out" "$@" <<'PY'
from scout_perception.runtime import gpu_env
import os,sys
os.execve(sys.executable,[sys.executable,'-B','-u','-m','scout_perception.probe',*sys.argv[1:]],dict(os.environ,**gpu_env()))
PY
