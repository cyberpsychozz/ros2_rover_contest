#!/usr/bin/env bash
# On the Mac: runs the real robot programs in the ros2 container with pretend hardware and a recorded lap.
#   run.sh setup RUN_FOLDER   copy everything into the container (again after every change)
#   run.sh boot               "power on". Start the relay on the Mac first: python relay.py
#   run.sh remote | sound     restart only this program, for example after adding sound files
#   run.sh code | log | stop
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; REPO="$(cd "$HERE/../../.." && pwd)"
RELAY="${RELAY:-ws://host.docker.internal:8088/robot}"
CONFIG="${CONFIG:-$REPO/hud/config.local.json}"
IN="/root/hudtest"
script() { docker exec ros2 bash "$IN/ros2_rover_contest/hud/tests/fake_robot/in_container.sh" "$@"; }
case "$1" in
  setup)
    docker exec ros2 mkdir -p "$IN/ros2_rover_contest" "$IN/recording" "$IN/dynamic_rev" "$IN/hud/sounds"
    COPYFILE_DISABLE=1 tar -C "$REPO" --exclude .git --exclude datasets --exclude __pycache__ --exclude 'config*.json' --no-xattrs -cf - . \
      | docker exec -i ros2 tar -C "$IN/ros2_rover_contest" -xf - --no-same-owner
    COPYFILE_DISABLE=1 tar -C "$REPO/../dynamic_rev" --no-xattrs -cf - engine.py signals.py audio.py \
      | docker exec -i ros2 tar -C "$IN/dynamic_rev" -xf - --no-same-owner
    docker exec -i ros2 sh -c "cat > $IN/hud/config.robot.json" <"$CONFIG"
    if [[ -n "$2" ]]; then
      (cd "$2" && ls raw/*.jpg | sed -n '150,400p'; echo scans.jsonl) \
        | COPYFILE_DISABLE=1 tar -C "$2" --no-xattrs -cf - -T - | docker exec -i ros2 tar -C "$IN/recording" -xf - --no-same-owner
    fi
    script setup ;;
  boot|remote|sound) script "$1" "$RELAY" ;;
  code) docker exec ros2 cat "$IN/hud/owner_code.txt" ;;
  log) docker exec ros2 tail -n "${2:-40}" /tmp/remote.log /tmp/sound.log ;;
  stop) script stop ;;
  *) sed -n 2,6p "${BASH_SOURCE[0]}" ;;
esac
