#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

try:
    # Jazzy naming used by the successful Project #2 launch file.
    from launch_ros.actions import PushROSNamespace as PushNamespace
except ImportError:
    # Humble uses this spelling.
    from launch_ros.actions import PushRosNamespace as PushNamespace


def generate_launch_description():
    nav2_launch_dir = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch'
    )

    namespace = LaunchConfiguration('namespace')
    use_namespace = LaunchConfiguration('use_namespace')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    nav_to_bt_xml = LaunchConfiguration('nav_to_bt_xml')
    nav_thru_bt_xml = LaunchConfiguration('nav_thru_bt_xml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')

    bt_params_file = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml':
                nav_to_bt_xml,
            'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml':
                nav_thru_bt_xml,
        },
        convert_types=True,
    )
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=bt_params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    bringup_group = GroupAction([
        PushNamespace(
            condition=IfCondition(use_namespace), namespace=namespace
        ),
        Node(
            condition=IfCondition(use_composition),
            name='nav2_container',
            package='rclcpp_components',
            executable='component_container_isolated',
            parameters=[configured_params, {'autostart': autostart}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_launch_dir, 'localization_launch.py')
            ),
            launch_arguments={
                'namespace': namespace,
                'map': map_yaml,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': bt_params_file,
                'use_composition': use_composition,
                'container_name': 'nav2_container',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_launch_dir, 'navigation_launch.py')
            ),
            launch_arguments={
                'namespace': namespace,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': bt_params_file,
                'use_composition': use_composition,
                'container_name': 'nav2_container',
            }.items(),
        ),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument('map', description='Absolute narrow_map.yaml path'),
        DeclareLaunchArgument('params_file', description='Absolute Nav2 YAML path'),
        DeclareLaunchArgument('nav_to_bt_xml', description='Absolute nav_to.xml path'),
        DeclareLaunchArgument('nav_thru_bt_xml', description='Absolute nav_thru.xml path'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        # Nav2's child launches use PythonExpression(['not ', use_composition]).
        DeclareLaunchArgument('use_composition', default_value='True',
                              choices=['True', 'False']),
        bringup_group,
    ])
