"""로봇 2대 + Nav2 2벌 + 배터리 + Fleet Manager 통합 실행. 12회차.

ros2 launch amr_bringup fleet_sim.launch.py                       # 화면 없이, 카메라 없이 (권장)
ros2 launch amr_bringup fleet_sim.launch.py gui:=true rviz:=true
ros2 launch amr_bringup fleet_sim.launch.py fleet:=false          # 로봇·Nav2 만 (Fleet Manager 는 따로 실행)

구성
  warehouse_sim.launch.py robots:=robot1,robot2      도크 1, 도크 2 에 배치. 토픽 /robot1/..., TF /robot1/tf
  nav2_bringup (namespace robot1, robot2)            로봇마다 지도·AMCL·계획·제어. 초기 위치를 각 도크로 바꾼 설정을 만든다
  battery.launch.py (namespace robot1, robot2)       로봇마다 배터리 시뮬레이터
  fleet_manager robots:=robot1:nav2:dock_1,robot2:nav2:dock_2

Nav2 를 두 벌 띄우므로 CPU 부담이 크다. 노트북에서는 gui:=false 로 실행하고 RViz 는 하나만 띄운다.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

ROBOTS = [('robot1', 'dock_1', (0.0, 0.0, 0.0)), ('robot2', 'dock_2', (0.0, 1.2, 0.0))]


def robot_params(base_file, ns, pose):
    """로봇별 Nav2 설정: AMCL 초기 위치를 그 로봇의 도크로, 절대 이름 토픽을 상대 이름으로."""
    with open(base_file) as f:
        text = f.read().replace('/local_costmap/published_footprint', 'local_costmap/published_footprint')
    data = yaml.safe_load(text)
    amcl = data['amcl']['ros__parameters']
    amcl['initial_pose'] = {'x': pose[0], 'y': pose[1], 'z': 0.0, 'yaw': pose[2]}
    path = os.path.join(tempfile.gettempdir(), f'nav2_params_{ns}.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(data, f)
    return path


def robots(context):
    nav2 = get_package_share_directory('nav2_bringup')
    mission = get_package_share_directory('amr_mission')
    base = os.path.expanduser(LaunchConfiguration('params').perform(context))
    the_map = os.path.expanduser(LaunchConfiguration('map').perform(context))
    out = []
    for i, (ns, dock, pose) in enumerate(ROBOTS):
        params = robot_params(base, ns, pose)
        group = GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
                launch_arguments={'namespace': ns, 'use_namespace': 'True', 'map': the_map,
                                  'params_file': params, 'use_sim_time': 'true', 'slam': 'False',
                                  'autostart': 'true', 'use_composition': 'False'}.items()),
            GroupAction([PushRosNamespace(ns), IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(mission, 'launch', 'battery.launch.py')),
                launch_arguments={'use_sim_time': 'true'}.items())]),
        ])
        out.append(TimerAction(period=5.0 + 10.0 * i, actions=[group]))    # 두 로봇을 시간차로 띄워 CPU 부담을 나눈다
    return out


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('camera', default_value='none'),
        DeclareLaunchArgument('map', default_value=os.path.expanduser('~/maps/warehouse.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(bringup, 'config', 'nav2_params_tuned.yaml')),
        DeclareLaunchArgument('fleet', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'warehouse_sim.launch.py')),
            launch_arguments={'gui': lc('gui'), 'camera': lc('camera'), 'robots': 'robot1,robot2'}.items()),
        OpaqueFunction(function=robots),
        TimerAction(period=30.0, actions=[Node(
            package='amr_fleet', executable='fleet_manager', name='fleet_manager', output='screen',
            parameters=[{'use_sim_time': True, 'robots': 'robot1:nav2:dock_1,robot2:nav2:dock_2'}],
            condition=IfCondition(lc('fleet')))]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(bringup, 'rviz', 'fleet.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(lc('rviz'))),
    ])
