#!/usr/bin/env bash
set -eo pipefail
scripts=$(cd -- "$(dirname -- "$0")" && pwd)
workspace=$(cd "$scripts/../colcon_ws" && pwd)
pkg="$workspace/src/final_project"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo 'ROS 2 Jazzy 환경이 필요합니다.' >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
cd "$workspace"
export ROS_DOMAIN_ID="${ITEM2_DOMAIN:-82}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="item2-$ROS_DOMAIN_ID"
export GZ_IP=127.0.0.1
export TURTLEBOT3_MODEL=burger
case "${1:-prepare}" in
    run|prepare)
        auto=false
        if [[ "${1:-prepare}" == run ]]; then auto=true; fi
        if (( $# )); then shift; fi
        colcon build --packages-select final_project --symlink-install
        source install/setup.bash
        exec ros2 launch final_project mapping.launch.py \
            world:="$pkg/worlds/item2/custom_world.world" \
            rviz_config:="$workspace/rviz/item2_mapping.rviz" \
            drive_on_start:="$auto" "$@"
        ;;
    start|stop)
        value=false
        if [[ "$1" == start ]]; then value=true; fi
        exec ros2 service call /set_driving std_srvs/srv/SetBool "{data: $value}"
        ;;
    inspect)
        ros2 node list
        for topic in /cmd_vel /scan /odom /clock /map; do
            ros2 topic info "$topic" --verbose
        done
        ;;
    save)
        mkdir -p map
        exec ros2 run nav2_map_server map_saver_cli -t /map -f "map/${2:-item2_mapping_result}" \
            --fmt pgm --ros-args -p save_map_timeout:=10.0
        ;;
    *) echo 'Usage: mapping.sh [prepare|run|start|stop|inspect|save]' >&2; exit 2 ;;
esac
