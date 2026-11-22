# Source from a terminal before running this workspace's simulation commands.
fr3_workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$fr3_workspace_root/install/setup.bash"
export ROS_DOMAIN_ID=83
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=fr3_ws_baseline
export ROS_LOG_DIR="$fr3_workspace_root/evidence/ros-logs"
mkdir -p "$ROS_LOG_DIR"
unset fr3_workspace_root
