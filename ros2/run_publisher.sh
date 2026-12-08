#!/usr/bin/env bash
set -eo pipefail
if [ "$#" -ne 1 ]; then
    echo "用法: $0 内含LeftOffset.xml和RightOffset.xml的目录" >&2
    exit 2
fi
offset="$(realpath -e -- "$1")"
for side in Left Right; do test -s "$offset/${side}Offset.xml"; done
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "${MANUS_ROS_SETUP:-${MANUS_ROOT:-$HOME/manus}/manus_ros_ws/install/setup.bash}"
exec ros2 run manus_ros2 manus_data_publisher --ros-args -p "tracker_offset_dir:=$offset"
