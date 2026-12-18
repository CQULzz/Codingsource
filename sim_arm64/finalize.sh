#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source setup.bash
# Gazebo's upstream template links a GUI library that this headless target omits.
sed -i 's/ -lgazebo_gui / /' "$SCOUT_GZ/lib/pkgconfig/gazebo.pc"
bash build_plugins.sh > logs/plugins.log 2>&1 || { tail -30 logs/plugins.log; exit 1; }
bash validate.sh > logs/validate.log 2>&1 || { tail -30 logs/validate.log; exit 1; }
cat logs/validate.log
