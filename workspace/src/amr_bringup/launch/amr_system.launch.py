"""AMR 시스템 통합 실행. 회차가 진행되며 실행 옵션이 늘어난다.

7회차: 시뮬레이션 + Nav2 (+ 배터리) + RViz
9회차: monitors (센서 상태·위치 추정 감시)
10회차: filters (출입 금지·감속 구역), mission (임무 실행기)
ros2 launch amr_bringup amr_system.launch.py
ros2 launch amr_bringup amr_system.launch.py camera:=none gui:=false rviz:=true

인자
  sim      true|false     창고 시뮬레이션 실행 (false 면 이미 실행 중인 시뮬레이션 사용)
  gui      true|false     Gazebo 화면
  camera   rgb|rgbd|none
  nav      true|false     Nav2 (지도 + AMCL + 계획·제어)
  slam     True|False     True 면 지도·AMCL 대신 slam_toolbox 로 지도를 만들며 주행
  map      지도 yaml       기본 ~/maps/warehouse.yaml
  params   Nav2 파라미터    기본 amr_bringup/config/nav2_params.yaml
  battery  true|false     배터리 시뮬레이터·감시
  rviz     true|false
  monitors true|false     센서 상태 감시(sensor_health) + 위치 추정 감시(loc_monitor) (9회차)
  filters  true|false     금지·감속 마스크 서버 (10회차. params 를 nav2_params_filters.yaml 로 함께 바꾼다)
  mask_dir 마스크 폴더       기본 ~/maps
  mission  true|false     임무 실행기 mission_executor (10회차)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    nav2 = get_package_share_directory('nav2_bringup')
    mission = get_package_share_directory('amr_mission')
    lc = LaunchConfiguration

    def include(path, args, cond):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items(),
                                        condition=IfCondition(cond))

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('camera', default_value='rgb'),
        DeclareLaunchArgument('nav', default_value='true'),
        DeclareLaunchArgument('slam', default_value='False'),
        DeclareLaunchArgument('map', default_value=os.path.expanduser('~/maps/warehouse.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(bringup, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('battery', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('monitors', default_value='false'),
        DeclareLaunchArgument('filters', default_value='false'),
        DeclareLaunchArgument('mask_dir', default_value=os.path.expanduser('~/maps')),
        DeclareLaunchArgument('mission', default_value='false'),

        include(os.path.join(bringup, 'launch', 'warehouse_sim.launch.py'),
                {'gui': lc('gui'), 'camera': lc('camera')}, lc('sim')),
        include(os.path.join(nav2, 'launch', 'bringup_launch.py'),
                {'map': lc('map'), 'params_file': lc('params'), 'use_sim_time': 'true', 'slam': lc('slam'),
                 'autostart': 'true', 'use_composition': 'False'}, lc('nav')),
        include(os.path.join(mission, 'launch', 'battery.launch.py'), {'use_sim_time': 'true'}, lc('battery')),
        include(os.path.join(bringup, 'launch', 'costmap_filters.launch.py'), {'mask_dir': lc('mask_dir')},
                lc('filters')),
        Node(package='amr_mission', executable='mission_executor', name='mission_executor', output='screen',
             parameters=[{'use_sim_time': True}], condition=IfCondition(lc('mission'))),
        Node(package='amr_safety', executable='sensor_health', name='sensor_health', output='log',
             parameters=[{'use_sim_time': True,
                          'config_file': os.path.join(bringup, 'config', 'sensor_health.yaml')}],
             condition=IfCondition(lc('monitors'))),
        Node(package='amr_nav', executable='loc_monitor', name='loc_monitor', output='screen',
             parameters=[{'use_sim_time': True}], condition=IfCondition(lc('monitors'))),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(nav2, 'rviz', 'nav2_default_view.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(lc('rviz'))),
    ])
