#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source setup.bash
python3 -IBS - <<'PY'
from pathlib import Path
src=Path('src/gazebo/gazebo/msgs')
headers=set(p.stem for p in Path('build/classic/gazebo/msgs').glob('*.pb.h'))
expected=set(p.stem+'.pb' for p in src.glob('*.proto'))
assert not expected-headers, sorted(expected-headers)[:8]
PY
cmake --install build/classic --component headers > logs/headers.log
install -d "$SCOUT_GZ/include/gazebo-11/gazebo/plugins"
for name in RayPlugin GpuRayPlugin CameraPlugin DepthCameraPlugin ImuSensorPlugin ContactPlugin HarnessPlugin ElevatorPlugin WheelSlipPlugin ElevatorPluginPrivate; do
    install -m 600 "src/gazebo/plugins/$name.hh" "$SCOUT_GZ/include/gazebo-11/gazebo/plugins/$name.hh"
done
