#!/usr/bin/env bash
# Used by the services in hud/deploy: loads the ROS settings of the robot, then starts one program of this folder.
HUD="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HUD/../tools/robot-env.bash" || exit 1
exec python3 -u "$HUD/$1" "${@:2}"
