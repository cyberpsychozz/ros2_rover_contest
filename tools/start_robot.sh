#!/usr/bin/env bash
# Start the rover software on the robot (Orange Pi). Run it on the robot, or from the Mac via ssh.
#
#   base          lidar, camera, MAVLink bridge: started once, then left running
#   driving code  lane_follower, live view, recorder, HUD: restarted every time
#
# Starting never switches the motors on. Only `--go` does.
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LAUNCH_DIR="$REPO_DIR/src/rover_contest/launch"
SETTINGS="$REPO_DIR/src/rover_contest/config/settings.yaml"
LOG_DIR="${ROVER_LOG_DIR:-/tmp}"      # tests replace this
BASE_ID_FILE="$LOG_DIR/rover_base.id" # what the running base was started from

# Patterns for pgrep -f. They match running programs, not an editor with the file open.
DRIVER_PROCESSES='ros2 launch .*(checkpoints|lane)\.launch\.py|lib/rover_contest/lane_follower|python3 .*tools/(live_view|record_run|run_archive)\.py|python3 .*hud/robot_node\.py'
BASE_PROCESSES='ros2 launch .*(base|sllidar_c1_launch)(\.launch)?\.py|lib/rover_contest/mavlink_bridge|v4l2_camera_node|sllidar_node'

usage() {
  cat <<'USAGE'
Usage: tools/start_robot.sh --practice | --race [options] [name:=value ...]
       tools/start_robot.sh --go practice | race
       tools/start_robot.sh --stop

  --practice         Get ready to drive WITHOUT waiting for the traffic light
  --race             Get ready for a race attempt: wait for green, checkpoints, recording
  --go MODE          Switch the motors on. MODE must match how the rover was started
  --stop             Switch control off and stop everything

Options:
  --restart-base     Also restart lidar, camera and bridge
  --no-checkpoints   Lane following only (practice only)
  --no-record        Do not start the recorder (practice only)
  name:=value        Any name from settings.yaml, for this start only, e.g. max_linear:=0.15
  settings:=FILE     Use another settings file

All tuning values: src/rover_contest/config/settings.yaml
USAGE
}

fail() { echo "ERROR: $*" >&2; exit 1; }

# Value of a true/false setting: name:=value on the command line wins over the settings file.
switched_on() {
  local value arg
  value="$(awk -v name="$1:" '$1 == name {print $2}' "$SETTINGS")"
  for arg in "${LAUNCH_ARGS[@]}"; do
    [[ "$arg" != "$1:="* ]] || value="${arg#*:=}"
  done
  case "${value:-true}" in
    true|True)   echo true ;;
    false|False) echo false ;;
    *) fail "$1 must be true or false, not '$value'" ;;
  esac
}

MODE=""
ACTION=start
RESTART_BASE=false
CHECKPOINTS=true
RECORD=true
LAUNCH_ARGS=()

set_mode() {
  [[ -z "$MODE" || "$MODE" == "$1" ]] || fail "choose --practice or --race, not both"
  MODE="$1"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --practice)       set_mode practice ;;
    --race)           set_mode race ;;
    --go)             ACTION=go; shift; MODE="${1:-}" ;;
    --stop)           ACTION=stop ;;
    --restart-base)   RESTART_BASE=true ;;
    --no-checkpoints) CHECKPOINTS=false ;;
    --no-record)      RECORD=false ;;
    -h|--help)        usage; exit 0 ;;
    wait_for_green:=*|launch_mavlink:=*|launch_camera:=*|checkpoints:=*)
      fail "${1%%:=*} is set by the script, use --practice or --race" ;;
    settings:=*)      SETTINGS="$(realpath "${1#*:=}")" || fail "no settings file ${1#*:=}" ;;
    *:=*)             LAUNCH_ARGS+=("$1") ;;
    *) usage >&2; fail "unknown option $1" ;;
  esac
  shift || true
done

if [[ "$ACTION" != stop && "$MODE" != practice && "$MODE" != race ]]; then
  usage >&2
  fail "choose practice or race. There is no default on purpose"
fi
if [[ "$MODE" == race ]] && ! { $CHECKPOINTS && $RECORD; }; then
  fail "--race always uses checkpoints and recording"
fi

if [[ "$ACTION" == start ]]; then
  [[ -f "$SETTINGS" ]] || fail "no settings file $SETTINGS"
  for arg in "${LAUNCH_ARGS[@]}"; do
    # ros2 launch silently ignores an unknown name, so catch typing mistakes here.
    grep -Eq "^ +${arg%%:=*}:" "$SETTINGS" || grep -q "'${arg%%:=*}'" "$LAUNCH_DIR/lane.launch.py" \
      || fail "there is no setting '${arg%%:=*}' in $SETTINGS"
  done
  HUD="$(switched_on hud_enabled)"
fi

# shellcheck source=tools/robot-env.bash
source "$REPO_DIR/tools/robot-env.bash"

ready() { python3 "$REPO_DIR/tools/robot_ready.py" "$@"; }

running() { pgrep -f "$1" >/dev/null; }

# Ask politely first (Ctrl-C signal), so files are closed and the bridge requests Hold.
stop_processes() {
  local i
  pkill -INT -f "$1" || return 0
  for i in {1..50}; do
    running "$1" || return 0
    [[ $i -ne 30 ]] || pkill -TERM -f "$1" || true
    sleep 0.1
  done
  pkill -KILL -f "$1" || true
}

# Start in the background so that it survives closing ssh: start LOGFILE COMMAND...
start() {
  local log="$1"; shift
  setsid -f "$@" >"$log" 2>&1 </dev/null
}

step() { echo "[${SECONDS}s] $*"; }

if [[ "$ACTION" == go ]]; then
  exec python3 "$REPO_DIR/tools/robot_ready.py" go "$MODE"
fi

if [[ "$ACTION" == stop ]]; then
  if running 'lib/rover_contest/mavlink_bridge'; then
    ready stop || true
  fi
  stop_processes "$DRIVER_PROCESSES"
  stop_processes "$BASE_PROCESSES"
  rm -f "$BASE_ID_FILE"
  echo "Everything is stopped."
  exit 0
fi

# --- 1. never restart anything under a driving rover ---
BASE_RUNNING=false
if running 'lib/rover_contest/mavlink_bridge'; then
  step "Checking that control is off"
  ready disabled || fail "not touching anything. To stop the rover: tools/start_robot.sh --stop"
  BASE_RUNNING=true
fi

step "Stopping the old driving code"
stop_processes "$DRIVER_PROCESSES"
# Control could have been switched on a moment ago. Without lane_follower nothing drives now,
# but the new one would drive at once, so switch control off explicitly.
if $BASE_RUNNING && running 'lib/rover_contest/mavlink_bridge'; then
  ready stop || fail "cannot confirm that control is off"
fi

# --- 2. base: start it if it is not running or was started from different code ---
# Of the settings only the blocks that the bridge reads count, without comments.
BASE_ID="$( { cat "$REPO_DIR/src/rover_contest/rover_contest/mavlink_bridge.py" \
    "$LAUNCH_DIR/base.launch.py" "$LAUNCH_DIR/lane.launch.py"
  awk '/^[^ #]/ {on = ($1 == "/**:" || $1 == "mavlink_bridge:")} on {sub(/ *#.*/, ""); print}' "$SETTINGS"
  } | sha256sum | cut -c1-16) ${LAUNCH_ARGS[*]}"
WHY=""
if $RESTART_BASE; then
  WHY="you asked for it"
elif ! running 'lib/rover_contest/mavlink_bridge' || ! running v4l2_camera_node || ! running sllidar_node; then
  WHY="lidar, camera or bridge is not running"
elif [[ "$(head -n1 "$BASE_ID_FILE" 2>/dev/null)" != "$BASE_ID" ]]; then
  WHY="the bridge code, its settings, lane.launch.py or the name:=value arguments changed"
fi
if [[ -n "$WHY" ]]; then
  step "RESTARTING BASE (lidar, camera, bridge): $WHY"
  rm -f "$BASE_ID_FILE"
  stop_processes "$BASE_PROCESSES"
  start "$LOG_DIR/sllidar.log" ros2 launch sllidar_ros2 sllidar_c1_launch.py \
    serial_port:=/dev/ttyS0 serial_baudrate:=460800 frame_id:=lidar_link
  start "$LOG_DIR/base.log" ros2 launch "$LAUNCH_DIR/base.launch.py" settings:="$SETTINGS" "${LAUNCH_ARGS[@]}"
  { echo "$BASE_ID"; git -C "$REPO_DIR" rev-parse HEAD; } >"$BASE_ID_FILE"
else
  step "Base keeps running"
fi

# --- 3. driving code: start it now, it loads while the sensors wake up ---
OPTIONS="--$MODE"
$CHECKPOINTS || OPTIONS+=" --no-checkpoints"
OPTIONS+=" ${LAUNCH_ARGS[*]}"
[[ "$SETTINGS" == "$REPO_DIR"/src/* ]] || OPTIONS+=" settings:=$SETTINGS"
DRIVE_ARGS=(launch_mavlink:=false launch_camera:=false settings:="$SETTINGS"
  detector_config:="$REPO_DIR/lane_thresholds.yaml" "${LAUNCH_ARGS[@]}")
step "Starting the driving code"
if $CHECKPOINTS; then
  WAIT_GREEN=false
  [[ "$MODE" != race ]] || WAIT_GREEN=true
  start "$LOG_DIR/lane.log" ros2 launch rover_contest checkpoints.launch.py \
    "${DRIVE_ARGS[@]}" wait_for_green:="$WAIT_GREEN"
else
  start "$LOG_DIR/lane.log" ros2 launch rover_contest lane.launch.py "${DRIVE_ARGS[@]}"
fi
start "$LOG_DIR/live_view.log" nice -n 10 python3 "$REPO_DIR/tools/live_view.py" --port 8080 --runs "$HOME/runs" \
  --settings "$SETTINGS" "${LAUNCH_ARGS[@]}"
if $RECORD; then
  # nice: when the processor is busy, driving goes first.
  start "$LOG_DIR/record_run.log" nice -n 10 python3 "$REPO_DIR/tools/record_run.py" "$HOME/runs" \
    --options="${OPTIONS% }" --base-commit="$(tail -n1 "$BASE_ID_FILE")" \
    --settings="$SETTINGS" --logs="$LOG_DIR" "${LAUNCH_ARGS[@]}"
fi
# The HUD only listens. Whatever goes wrong with it is a warning and never stops the start.
HUD_NOTE="off (hud_enabled)"
if $HUD; then
  HUD_KEY="$HOME/hud/config.robot.json"     # secret, so it is not in the repository
  if [[ -f "$HUD_KEY" ]]; then
    HUD_NOTE="sending to the server, log: $LOG_DIR/hud.log"
    start "$LOG_DIR/hud.log" python3 -u "$REPO_DIR/hud/robot_node.py" --config "$HUD_KEY" \
      --track "$REPO_DIR/src/rover_contest/config/track.yaml"
  else
    HUD_NOTE="NOT RUNNING: no key file $HUD_KEY, see hud/README.md"
  fi
fi

step "Waiting for lidar, camera and Pixhawk"
ready base || fail "the base is not ready, see MISSING above. Fix it and run again with --restart-base"
step "Waiting for lane_follower"
ready driver || { tail -n 15 "$LOG_DIR/lane.log"; fail "the driving code did not start"; }
if $RECORD && ! running 'python3 .*tools/record_run\.py'; then
  tail -n 5 "$LOG_DIR/record_run.log"
  echo "WARNING: THE RECORDER IS NOT RUNNING"
fi
if [[ "$HUD_NOTE" == sending* ]] && ! running 'python3 .*hud/robot_node\.py'; then
  tail -n 5 "$LOG_DIR/hud.log" || true
  HUD_NOTE="NOT RUNNING, see $LOG_DIR/hud.log. Driving is not affected"
fi

step "Ready"
echo
echo "############################################"
if [[ "$MODE" == race ]]; then
  echo "##   RACE: waits for the GREEN light      ##"
else
  echo "##   PRACTICE: does NOT wait for green    ##"
fi
echo "############################################"
echo "Commit    : $(git -C "$REPO_DIR" log -1 --format='%h %s')"
echo "Motors    : OFF. To drive: tools/start_robot.sh --go $MODE"
if $RECORD; then
  echo "Recording : every attempt goes to its own folder in ~/runs"
  echo "Download  : http://$(hostname -I | awk '{print $1}'):8080/runs   (one zip per attempt)"
fi
echo "Disk free : $(df -h "$HOME" | awk 'NR==2 {print $4}')"
echo "Live view : http://$(hostname -I | awk '{print $1}'):8080"
echo "HUD       : $HUD_NOTE"
echo "Logs      : $LOG_DIR/{sllidar,base,lane,live_view,record_run}.log"
