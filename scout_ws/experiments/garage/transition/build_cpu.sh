#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 CCACHE_DISABLE=1
/usr/bin/python3 -B instrument.py
source /opt/ros/humble/setup.bash
cmake -S .build/source -B .build/isolated -DGARAGE_PLUGIN=ON -DCMAKE_CXX_COMPILER=/usr/bin/g++
cmake --build .build/isolated --target contact_test --parallel 1
if [[ "${1:-unit}" == plugin ]]; then
  cmake --build .build/isolated --target garage_aede --parallel 1
fi
