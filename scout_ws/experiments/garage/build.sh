#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export CCACHE_DISABLE=1 CXX=/usr/bin/g++ PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
sdk=()
if [[ -n ${SCOUT_WORK:-} ]]; then sdk+=("-DSCOUT_WORK=$SCOUT_WORK"); fi
if [[ -n ${CUDA_ROOT:-} ]]; then sdk+=("-DCUDA_ROOT=$CUDA_ROOT"); fi
cmake -S . -B .build -DGARAGE_PLUGIN=ON "${sdk[@]}"
cmake --build .build --target contact_test --parallel 1
python3 -B -c 'from audit_pose import load_mesh, GARAGE; import sys; sys.stdout.buffer.write(load_mesh(GARAGE).astype("<f8").tobytes())' | .build/contact_test
if [[ "${1:-}" != contact ]]; then
    cmake --build .build --target garage_aede --parallel 1
fi
