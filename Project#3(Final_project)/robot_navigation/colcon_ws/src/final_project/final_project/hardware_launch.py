"""Preflight checks shared by the hardware launch entry points."""

import json
from math import isfinite
from pathlib import Path
from xml.etree import ElementTree

from launch.actions import EmitEvent, IncludeLaunchDescription
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


ASSETS = Path.home() / '.ros' / 'final_project'


def checked_file(value, label):
    path = Path(value).expanduser().resolve()
    if not path.is_file():
        raise RuntimeError(f'{label}: file not found at {path}')
    return path


def yaml_mapping(path):
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, ValueError, yaml.YAMLError) as exc:
        raise RuntimeError(f'{path}: {exc}') from exc
    if not isinstance(data, dict):
        raise RuntimeError(f'{path}: expected a YAML mapping')
    return data


def launch_value(context, name):
    return LaunchConfiguration(name).perform(context)


def include_launch(path, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)),
        launch_arguments=arguments.items(),
    )


def stop_on_odom_exit(event, context):
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason=f'Odometry TF node exited ({event.returncode})'))]


def odometry_action():
    return Node(
        package='final_project', executable='odom_dynamic_tf', output='screen',
        parameters=[{'use_sim_time': False}], on_exit=stop_on_odom_exit,
    )


def validate_polygon(value):
    points = json.loads(value)
    if not isinstance(points, list) or len(points) < 3:
        raise ValueError('enter at least three measured [x,y] vertices')
    for point in points:
        if (not isinstance(point, list) or len(point) != 2 or
                any(type(axis) not in (float, int) or not isfinite(axis) for axis in point)):
            raise ValueError('use finite [x,y] pairs in metres')
    if len(set(map(tuple, points))) != len(points):
        raise ValueError('each footprint vertex must appear once')
    # 신발끈 공식으로 면적의 두 배를 구한다. 일직선에 놓인 점은 로봇의 외곽 다각형이 될 수 없다.
    twice_area = sum(
        x * next_y - y * next_x
        for (x, y), (next_x, next_y) in zip(points, points[1:] + points[:1])
    )
    if not isfinite(twice_area) or twice_area == 0.0:
        raise ValueError('list the boundary vertices in perimeter order with a nonzero area')
    return points


def navigation_inputs(context):
    map_file = checked_file(launch_value(context, 'map'), 'Saved hardware map YAML')
    image = yaml_mapping(map_file).get('image')
    if not isinstance(image, str) or not image.strip():
        raise RuntimeError(f'{map_file}: set image to the saved map image path')
    checked_file(map_file.parent / image, 'Saved hardware map image')

    params_file = checked_file(launch_value(context, 'params_file'), 'Nav2 parameters')
    params = yaml_mapping(params_file)
    try:
        # 전역 계획과 지역 제어가 같은 차체 외곽을 사용해야 좁은 통로에 대한 판단이 일치한다.
        footprints = [
            validate_polygon(params[node][node]['ros__parameters']['footprint'])
            for node in ('local_costmap', 'global_costmap')
        ]
        if footprints[0] != footprints[1]:
            raise ValueError('use the same footprint for both costmaps')
    except (KeyError, TypeError, ValueError) as exc:
        raise RuntimeError(f'{params_file}: enter a measured footprint in both costmaps ({exc})') from exc

    use_custom_bt = launch_value(context, 'use_custom_bt')
    # 기본 트리로 비교 실험할 때는 사용자 XML 파일을 요구하지 않는다.
    if use_custom_bt == 'false':
        return map_file, params_file, ''
    bt = checked_file(launch_value(context, 'bt_xml'), 'Custom navigation BT')
    try:
        root = ElementTree.parse(bt).getroot()
    except (ElementTree.ParseError, OSError) as exc:
        raise RuntimeError(f'{bt}: invalid BT XML ({exc})') from exc
    if root.tag != 'root' or root.find('BehaviorTree') is None:
        raise RuntimeError(f'{bt}: expected <root> containing a <BehaviorTree>')
    return map_file, params_file, str(bt)


def rviz_action(context):
    path = checked_file(launch_value(context, 'rviz_config'), 'Hardware RViz configuration')
    yaml_mapping(path)
    return Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', str(path)], parameters=[{'use_sim_time': False}],
    )
