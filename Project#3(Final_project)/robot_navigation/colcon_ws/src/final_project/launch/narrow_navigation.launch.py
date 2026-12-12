#!/usr/bin/env python3

import os
from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('final_project')
    turtlebot3_share = get_package_share_directory('turtlebot3_gazebo')

    world = LaunchConfiguration('world')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    rviz_config = LaunchConfiguration('rviz_config')
    nav_to_bt_xml = LaunchConfiguration('nav_to_bt_xml')
    nav_thru_bt_xml = LaunchConfiguration('nav_thru_bt_xml')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw = LaunchConfiguration('yaw')
    use_gui = LaunchConfiguration('use_gui')
    auto_route = LaunchConfiguration('auto_route')
    start_navigation = LaunchConfiguration('start_navigation')

    model_sdf = os.path.join(
        package_share, 'models', 'turtlebot3_burger', 'model.sdf'
    )
    bridge_yaml = os.path.join(
        package_share, 'config', 'turtlebot3_burger_bridge.yaml'
    )

    def start_gazebo_server(context):
        # Make Burger part of the initial state so a Gazebo reset restores it.
        scene = ElementTree.parse(world.perform(context))
        world_element = scene.getroot().find('world')
        if world_element is None:
            raise ValueError('The world SDF must contain a <world> element.')
        burger = ElementTree.parse(model_sdf).getroot().find('model')
        if burger is None:
            raise ValueError('Burger model.sdf must contain a <model> element.')
        burger.set('name', 'burger')
        pose = burger.find('pose')
        if pose is None:
            pose = ElementTree.SubElement(burger, 'pose')
        x, y, heading = (float(arg.perform(context)) for arg in (x_pose, y_pose, yaw))
        pose.text = f'{x} {y} 0.01 0 0 {heading}'
        world_element.append(burger)

        temporary_world = TemporaryDirectory(prefix='final_project_narrow_')
        world_path = Path(temporary_world.name) / 'narrow_world.world'
        scene.write(world_path, encoding='utf-8', xml_declaration=True)

        def remove_temporary_world(context):
            temporary_world.cleanup()

        return [
            RegisterEventHandler(
                OnShutdown(on_shutdown=[OpaqueFunction(function=remove_temporary_world)])
            ),
            ExecuteProcess(
                cmd=['gz', 'sim', '-r', '-s', '-v2', str(world_path), '--force-version', '8'],
                name='gazebo_server',
                output='screen',
                on_exit=Shutdown(),
            ),
        ]

    gazebo_client = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '-v2', '--force-version', '8'],
        name='gazebo_client',
        output='screen',
        condition=IfCondition(use_gui),
    )
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                turtlebot3_share, 'launch', 'robot_state_publisher.launch.py'
            )
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={bridge_yaml}'],
        output='screen',
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_share, 'launch', 'nav_bringup_narrow.launch.py')
        ),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'nav_to_bt_xml': nav_to_bt_xml,
            'nav_thru_bt_xml': nav_thru_bt_xml,
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'True',
        }.items(),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        condition=IfCondition(use_gui),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    initial_pose = Node(
        package='final_project',
        executable='initial_pose_publisher',
        parameters=[{'x': x_pose, 'y': y_pose, 'yaw': yaw}],
        output='screen',
    )
    room_tour = Node(
        package='final_project',
        executable='narrow_room_tour',
        condition=IfCondition(auto_route),
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', description='Absolute narrow_world.world path'),
        DeclareLaunchArgument('map', description='Absolute narrow_map.yaml path'),
        DeclareLaunchArgument('params_file', description='Absolute Nav2 YAML path'),
        DeclareLaunchArgument('rviz_config', description='Absolute RViz config path'),
        DeclareLaunchArgument('nav_to_bt_xml', description='Absolute nav_to.xml path'),
        DeclareLaunchArgument('nav_thru_bt_xml', description='Absolute nav_thru.xml path'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('use_gui', default_value='true'),
        DeclareLaunchArgument('auto_route', default_value='false'),
        DeclareLaunchArgument('start_navigation', default_value='true'),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),
        # Keep the client, spawner and bridge on the server for this launch.
        SetEnvironmentVariable('GZ_PARTITION', f'narrow_{uuid4().hex}'),
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.join(turtlebot3_share, 'models'),
        ),
        OpaqueFunction(function=start_gazebo_server),
        gazebo_client,
        robot_state_publisher,
        TimerAction(period=2.0, actions=[bridge]),
        GroupAction(
            condition=IfCondition(start_navigation),
            actions=[
                TimerAction(period=5.0, actions=[nav2]),
                TimerAction(period=7.0, actions=[rviz]),
                TimerAction(period=9.0, actions=[initial_pose]),
                TimerAction(period=18.0, actions=[room_tour]),
            ],
        ),
    ])
