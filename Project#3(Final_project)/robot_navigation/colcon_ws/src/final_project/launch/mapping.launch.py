"""Start the custom Gazebo world, Burger, online SLAM and the escape controller."""

from pathlib import Path
from shlex import quote
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items(),
    )


def start(context):
    config = Path(get_package_share_directory('final_project')) / 'config'
    burger = Path(get_package_share_directory('turtlebot3_gazebo'))
    world = Path(LaunchConfiguration('world').perform(context)).resolve()
    rviz = Path(LaunchConfiguration('rviz_config').perform(context)).resolve()
    # 시뮬레이션 시계의 경로에는 파일명이 아니라 SDF의 world 이름이 들어간다.
    world_name = ElementTree.parse(world).find('world').attrib['name']
    clock = f'/world/{world_name}/clock'
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    sim = {'use_sim_time': True}
    controller = LaunchConfiguration('controller').perform(context)
    # 비교 실험에서 두 제어기가 동시에 /cmd_vel을 발행하지 않도록 하나만 선택한다.
    executable = {'baseline': 'simple_escape_baseline', 'fixed': 'simple_escape_fixed'}[controller]
    server_args = '-r -s -v2 ' if gui else '-r -s -v2 --headless-rendering '
    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(burger / 'models')),
        include('ros_gz_sim', 'gz_sim.launch.py', gz_args=server_args + quote(str(world)),
                on_exit_shutdown='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[sim, {'robot_description': (
                 burger / 'urdf/turtlebot3_burger.urdf').read_text()}]),
        Node(package='ros_gz_sim', executable='create', arguments=[
            '-world', world_name, '-name', 'burger',
            '-file', str(burger / 'models/turtlebot3_burger/model.sdf'),
            '-x', LaunchConfiguration('x_pose'), '-y', LaunchConfiguration('y_pose'),
            '-z', '0.01', '-Y', LaunchConfiguration('yaw')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sim_bridge',
             parameters=[{'config_file': str(config / 'item2_burger_bridge.yaml')}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             arguments=[clock + '@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
             remappings=[(clock, '/clock')]),
        include('slam_toolbox', 'online_async_launch.py', use_sim_time='true', autostart='true',
                slam_params_file=str(config / 'mapper_params_online_async.yaml')),
        Node(package='final_project', executable=executable, output='screen',
             parameters=[sim, {'autostart': ParameterValue(LaunchConfiguration('drive_on_start'), value_type=bool)}]),
    ]
    if gui:
        if not rviz.is_file():
            raise FileNotFoundError(rviz)
        actions.extend([
            include('ros_gz_sim', 'gz_sim.launch.py',
                    gz_args='-g -v2 --gui-config ' + quote(str(config / 'mapping_gui.config'))),
            Node(package='rviz2', executable='rviz2', arguments=['-d', str(rviz)],
                 parameters=[sim]),
        ])
    return actions


def generate_launch_description():
    defaults = {
        'gui': 'true', 'drive_on_start': 'false',
        'x_pose': '2.17', 'y_pose': '0.65', 'yaw': '0.0',
    }
    arguments = [DeclareLaunchArgument('world', description='Absolute custom_world.world path'),
                 DeclareLaunchArgument('rviz_config', description='Absolute item2_mapping.rviz path')]
    arguments.extend(DeclareLaunchArgument(key, default_value=value)
                     for key, value in defaults.items())
    arguments.append(DeclareLaunchArgument(
        'controller', default_value='fixed', choices=['fixed', 'baseline'],
        description='Select one obstacle avoidance controller.',
    ))
    return LaunchDescription([*arguments, OpaqueFunction(function=start)])
