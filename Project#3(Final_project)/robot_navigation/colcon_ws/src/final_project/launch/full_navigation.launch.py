"""Bring up odometry TF, robot TFs, Nav2 and RViz for hardware navigation."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from final_project.hardware_launch import (
    ASSETS, include_launch, launch_value, navigation_inputs, odometry_action, rviz_action,
)


def start_navigation(context, share):
    odom = odometry_action()
    # 모터를 움직이기 전에 실측 footprint, 저장 지도와 이미지, 선택한 BT를 한 번에 검사한다.
    navigation_inputs(context)
    rviz = rviz_action(context)
    nav_arguments = {
        name: launch_value(context, name)
        for name in ('map', 'params_file', 'bt_xml', 'use_custom_bt')
    }
    return [
        include_launch(share / 'launch' / 'pcb_robot_state_publisher.launch.py'),
        odom,
        include_launch(share / 'launch' / 'nav_bringup_final.launch.py', **nav_arguments),
        rviz,
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('final_project'))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(ASSETS / 'map/final_map.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(ASSETS / 'nav2_params.yaml')),
        DeclareLaunchArgument('bt_xml', default_value=str(ASSETS / 'behavior_trees/nav_to.xml')),
        DeclareLaunchArgument('use_custom_bt', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'rviz_config', default_value=str(ASSETS / 'rviz/hardware_config.rviz'),
        ),
        OpaqueFunction(function=start_navigation, args=[share]),
    ])
