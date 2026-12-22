#!/usr/bin/env bash
# Two short, single-threaded repeats with continuous original TARE input.
set -eo pipefail
cd "$(dirname "$0")/../.."
label="${1:?new label prefix required}"
for arm in a b; do
  bash experiments/tare/sim_cpu.bash "${label}_${arm}" --frames 10
done
