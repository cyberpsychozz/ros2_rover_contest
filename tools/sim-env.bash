# Source from each terminal used for the simulation.
rover_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/lyrical/setup.bash
source "$rover_root/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROVER_SIM_DOMAIN:-72}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="rover-contest-$ROS_DOMAIN_ID"
export GZ_IP=127.0.0.1
unset rover_root
