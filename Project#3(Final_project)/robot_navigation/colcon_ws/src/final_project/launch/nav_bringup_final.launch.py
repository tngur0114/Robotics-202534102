"""Start Jazzy Nav2 using a saved map and one selected navigation tree."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction
from launch_ros.actions import SetRemap

from final_project.hardware_launch import ASSETS, include_launch, navigation_inputs


def start_nav2(context):
    from nav2_common.launch import RewrittenYaml

    map_file, params_file, bt = navigation_inputs(context)
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    # 기본 트리와 수정 트리를 비교할 때 원본 YAML은 보존하고 단일 목표용 XML 경로만 지정한다.
    rewritten = RewrittenYaml(
        source_file=str(params_file),
        param_rewrites={'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml': bt},
    )
    return [
        LogInfo(msg=f'NavigateToPose BT: {bt or "Nav2 default"}'),
        GroupAction([
            # The stock Jazzy launch remaps controller and recovery commands.
            # Route the separately launched docking server through the smoother too.
            SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav'),
            include_launch(
                nav2 / 'launch' / 'bringup_launch.py',
                map=str(map_file), params_file=rewritten,
                slam='False', use_sim_time='false', autostart='true', use_composition='False',
            ),
        ]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(ASSETS / 'map/final_map.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(ASSETS / 'nav2_params.yaml')),
        DeclareLaunchArgument('bt_xml', default_value=str(ASSETS / 'behavior_trees/nav_to.xml')),
        DeclareLaunchArgument('use_custom_bt', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=start_nav2),
    ])
