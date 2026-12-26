# Source this in every terminal on the robot:  source tools/robot-env.bash
# The ROS domain of the robot is defined here and nowhere else.
ROBOT_DOMAIN=69
export ROS_DOMAIN_ID="${ROVER_DOMAIN:-$ROBOT_DOMAIN}"
# Keep raw camera/LiDAR DDS traffic off Wi-Fi so remote nodes (e.g. hud_sender) cannot choke v4l2_camera.
# Set ROVER_DISCOVERY=SUBNET to allow cross-host ROS discovery when needed.
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROVER_DISCOVERY:-LOCALHOST}"

source /opt/ros/lyrical/setup.bash
if [[ -f "$HOME/ardu_ws/install/setup.bash" ]]; then
  source "$HOME/ardu_ws/install/setup.bash"
fi
_robot_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$_robot_repo/install/setup.bash" ]]; then
  source "$_robot_repo/install/setup.bash"
fi
unset _robot_repo
