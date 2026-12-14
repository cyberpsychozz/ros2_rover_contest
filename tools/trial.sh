#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source tools/sim-env.bash
mkdir -p runs
tag="$(date +%Y%m%d-%H%M%S)-$$"
ros2 launch rover_contest simulation.launch.py rviz:=false \
    gz_args:='-r -s --headless-rendering autorace_2026.sdf' > "runs/$tag.log" 2>&1 &
simulation=$!
trap 'kill -TERM "$simulation" 2>/dev/null || true; wait "$simulation" || true' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
printf 'Gazebo and controller log: runs/%s.log\n' "$tag"
python3 tools/trial.py --output "runs/$tag.jsonl" "$@"
