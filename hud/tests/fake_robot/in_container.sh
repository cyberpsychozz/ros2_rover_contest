#!/usr/bin/env bash
# Runs INSIDE the ros2 container, started by run.sh. Everything stays in ~/hudtest and /tmp.
#   setup | boot RELAY_URL | remote RELAY_URL | sound | stop
export HOME=/root/hudtest
REPO="$HOME/ros2_rover_contest"
FAKE="$REPO/hud/tests/fake_robot/hardware.py"
export XDG_RUNTIME_DIR=/tmp

stop_all() {
  pkill -f 'hud/(remote|sound)\.py' ; "$REPO/tools/start_robot.sh" --stop
  pkill -f 'fake_robot/hardware\.py' ; pkill -f 'sllidar_node|v4l2_camera_node'
  true
}

start_remote() {
  setsid -f "$REPO/hud/run_on_robot.sh" remote.py --config "$HOME/hud/config.robot.json" --relay "$1" --allow-plain-ws \
    --start-command "$REPO/tools/start_robot.sh" >>/tmp/remote.log 2>&1 </dev/null
}

start_sound() {
  setsid -f "$REPO/hud/run_on_robot.sh" sound.py --to-file /tmp/speaker.raw >/tmp/sound.log 2>&1 </dev/null
}

case "$1" in
  setup)
    # Two pretend packages with the names that start_robot.sh starts.
    FAKES="$HOME/ardu_ws/install"
    mkdir -p "$FAKES/share/ament_index/resource_index/packages" "$FAKES/share/sllidar_ros2/launch" \
      "$FAKES/lib/sllidar_ros2" "$FAKES/lib/v4l2_camera" "$FAKES/share/v4l2_camera" "$HOME/hud" "$HOME/runs"
    touch "$FAKES/share/ament_index/resource_index/packages/"{sllidar_ros2,v4l2_camera}
    echo "export AMENT_PREFIX_PATH=\"$FAKES:\$AMENT_PREFIX_PATH\"" >"$FAKES/setup.bash"
    printf '#!/usr/bin/env bash\nexec -a v4l2_camera_node python3 %s camera\n' "$FAKE" >"$FAKES/lib/v4l2_camera/v4l2_camera_node"
    printf '#!/usr/bin/env bash\nexec -a sllidar_node python3 %s lidar\n' "$FAKE" >"$FAKES/lib/sllidar_ros2/sllidar_node"
    chmod +x "$FAKES"/lib/*/*
    cat >"$FAKES/share/sllidar_ros2/launch/sllidar_c1_launch.py" <<'LAUNCH'
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package='sllidar_ros2', executable='sllidar_node')])
LAUNCH
    cd "$REPO" && git init -q 2>/dev/null; git -c user.name=t -c user.email=t@t commit -q --allow-empty -m test
    source /opt/ros/lyrical/setup.bash
    colcon build --symlink-install --packages-select rover_contest --cmake-args -DBUILD_TESTING=OFF 2>&1 | tail -3 ;;
  boot)
    stop_all >/dev/null 2>&1
    rm -f /tmp/remote.log /tmp/sound.log /tmp/dynamic_rev.lock "$HOME/hud/owner_code.txt"
    source "$REPO/tools/robot-env.bash"
    setsid -f python3 "$FAKE" pixhawk >/tmp/pixhawk.log 2>&1 </dev/null
    start_remote "$2"
    start_sound ;;
  sound) pkill -f 'hud/sound\.py'; sleep 1; start_sound ;;
  remote) start_remote "$2" ;;
  stop) stop_all ;;
esac
