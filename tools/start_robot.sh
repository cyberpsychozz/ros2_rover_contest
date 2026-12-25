#!/usr/bin/env bash
# Launch the full real-robot ROS 2 stack (LiDAR, lane/checkpoints, live_view, and run recorder)
# from scratch on Orange Pi 5.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-69}"
USE_CHECKPOINTS=true
WAIT_GREEN=false
RECORD=true
AUTO_GO=false
STOP_ONLY=false

usage() {
  cat <<'EOF'
Usage: ./tools/start_robot.sh [options]

Options:
  --no-checkpoints   Launch lane.launch.py without checkpoint course
  --wait-green       Wait for green traffic light before driving (checkpoints only)
  --no-wait-green    Start immediately after enable_control (default)
  --no-record        Skip tools/record_run.py
  --auto-go          Automatically call /robocar/enable_control {data: true} at the end
  --stop             Disable control and stop all background robot/recorder processes
  -h, --help         Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-checkpoints) USE_CHECKPOINTS=false ;;
    --wait-green)     WAIT_GREEN=true ;;
    --no-wait-green)  WAIT_GREEN=false ;;
    --no-record)      RECORD=false ;;
    --auto-go)        AUTO_GO=true ;;
    --stop)           STOP_ONLY=true ;;
    -h|--help)        usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage; exit 1 ;;
  esac
  shift
done

export ROS_DOMAIN_ID
source /opt/ros/lyrical/setup.bash
if [[ -f "$HOME/ardu_ws/install/setup.bash" ]]; then
  source "$HOME/ardu_ws/install/setup.bash"
fi
source "$REPO_DIR/install/setup.bash"

stop_all() {
  echo "Stopping robot control and background processes (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)..."
  timeout 4 ros2 service call /robocar/enable_control std_srvs/srv/SetBool "{data: false}" >/dev/null 2>&1 || true
  # Gracefully interrupt recorder first so JSONL files flush cleanly.
  ps aux | awk '/record_run\.py/ && !/awk/ {print $2}' | xargs -r kill -INT 2>/dev/null || true
  sleep 0.5
  killall -q sllidar_node v4l2_camera_node 2>/dev/null || true
  ps aux | awk '/(mavlink_bridge|lane_follower|live_view\.py|record_run\.py|ros2 launch)/ && !/awk/ {print $2}' | xargs -r kill 2>/dev/null || true
  sleep 1
}

stop_all
if $STOP_ONLY; then
  echo "Stopped."
  exit 0
fi

echo "Starting sllidar_c1_launch.py..."
setsid -f ros2 launch sllidar_ros2 sllidar_c1_launch.py \
  serial_port:=/dev/ttyS0 serial_baudrate:=460800 frame_id:=lidar_link \
  >/tmp/sllidar.log 2>&1 </dev/null

if $USE_CHECKPOINTS; then
  echo "Starting checkpoints.launch.py (wait_for_green=$WAIT_GREEN)..."
  setsid -f ros2 launch rover_contest checkpoints.launch.py \
    detector_config:="$REPO_DIR/lane_thresholds.yaml" \
    wait_for_green:="$WAIT_GREEN" \
    >/tmp/lane.log 2>&1 </dev/null
else
  echo "Starting lane.launch.py (no checkpoints)..."
  setsid -f ros2 launch rover_contest lane.launch.py \
    detector_config:="$REPO_DIR/lane_thresholds.yaml" \
    >/tmp/lane.log 2>&1 </dev/null
fi

echo "Starting live_view.py on port 8080..."
setsid -f python3 "$REPO_DIR/tools/live_view.py" --port 8080 \
  >/tmp/live_view.log 2>&1 </dev/null

sleep 5

RUN_DIR=""
if $RECORD; then
  RUN_DIR="$HOME/runs/run_$(date +%Y%m%d_%H%M%S)"
  echo "Starting record_run.py -> $RUN_DIR"
  setsid -f python3 "$REPO_DIR/tools/record_run.py" "$RUN_DIR" \
    >/tmp/record_run.log 2>&1 </dev/null
fi

echo "Requesting Guided=15..."
timeout 6 ros2 service call /robocar/set_guided std_srvs/srv/Trigger "{}" || true
sleep 2

echo "=== MAVLINK STATUS ==="
timeout 5 ros2 topic echo --once --full-length /mavlink/status || true
echo "=== LANE STATUS ==="
timeout 5 ros2 topic echo --once --full-length /lane/status || true

IP="$(hostname -I | awk '{print $1}')"
echo ""
echo "Live view : http://${IP:-10.2.9.64}:8080"
if [[ -n "$RUN_DIR" ]]; then
  echo "Recording : $RUN_DIR"
fi
echo "Logs      : /tmp/sllidar.log /tmp/lane.log /tmp/live_view.log /tmp/record_run.log"

if $AUTO_GO; then
  echo "Auto-enabling control..."
  timeout 6 ros2 service call /robocar/enable_control std_srvs/srv/SetBool "{data: true}"
else
  echo ""
  echo "Start driving:"
  echo "  ROS_DOMAIN_ID=$ROS_DOMAIN_ID ros2 service call /robocar/enable_control std_srvs/srv/SetBool \"{data: true}\""
fi
echo "Stop everything:"
echo "  $REPO_DIR/tools/start_robot.sh --stop"
