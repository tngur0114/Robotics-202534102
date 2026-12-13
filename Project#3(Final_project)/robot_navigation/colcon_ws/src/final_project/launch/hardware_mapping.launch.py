"""Start odometry TF, fixed TFs and SLAM Toolbox on the robot."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from final_project.hardware_launch import (
    ASSETS, checked_file, include_launch, launch_value, odometry_action, rviz_action,
)


def start_mapping(context, share):
    odom = odometry_action()
    params = checked_file(launch_value(context, 'slam_params'), 'SLAM parameters')
    slam = Path(get_package_share_directory('slam_toolbox'))
    # 실기에서는 PC의 ROS 시각을 사용한다. 고정 센서 TF와 MCU의 /odom 기반 동적 TF를 이어 SLAM에 전달한다.
    actions = [
        include_launch(share / 'launch' / 'pcb_robot_state_publisher.launch.py'),
        odom,
        include_launch(
            slam / 'launch' / 'online_async_launch.py',
            slam_params_file=str(params), use_sim_time='false',
        ),
    ]
    if launch_value(context, 'rviz') == 'true':
        actions.append(rviz_action(context))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('final_project'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'slam_params', default_value=str(share / 'config/mapper_params_hardware.yaml'),
        ),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'rviz_config', default_value=str(ASSETS / 'rviz/hardware_config.rviz'),
        ),
        OpaqueFunction(function=start_mapping, args=[share]),
    ])
