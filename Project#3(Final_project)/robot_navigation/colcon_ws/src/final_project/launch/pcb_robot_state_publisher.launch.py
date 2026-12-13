"""Publish fixed TFs from the PCB robot URDF."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('final_project'))
    # URDF에는 차체 기준 센서의 장착 위치가 들어 있다. odom에서 차체까지의 변환은 엔코더 노드가 담당한다.
    description = (share / 'urdf' / 'pcb_robot.urdf').read_text(encoding='utf-8')
    return LaunchDescription([
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': description, 'use_sim_time': False}],
            output='screen',
        )
    ])
