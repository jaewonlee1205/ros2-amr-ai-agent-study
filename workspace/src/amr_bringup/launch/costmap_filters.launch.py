"""Costmap Filter 마스크 서버 (출입 금지 + 감속 구역). 10회차.

ros2 launch amr_bringup costmap_filters.launch.py                    # 마스크 폴더 기본 ~/maps
ros2 launch amr_bringup costmap_filters.launch.py mask_dir:=~/maps
마스크는 먼저 ros2 run amr_nav zone_mask --map ~/maps/warehouse.yaml --out ~/maps 로 만든다.
Nav2 는 nav2_params_filters.yaml 로 실행해야 필터가 이 토픽들을 구독한다.

발행 (모두 TRANSIENT_LOCAL)
  keepout_filter_mask, keepout_filter_info   출입 금지 (type 0)
  speed_filter_mask,   speed_filter_info     감속 (type 1: 제한 % = base + multiplier x 마스크값 = 100 - 마스크값)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    d = os.path.expanduser(LaunchConfiguration('mask_dir').perform(context))
    common = {'use_sim_time': True}
    return [
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server', output='screen',
             parameters=[common, {'yaml_filename': os.path.join(d, 'keepout_mask.yaml'),
                                  'topic_name': 'keepout_filter_mask', 'frame_id': 'map'}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server', name='keepout_filter_info_server',
             output='screen', parameters=[common, {'type': 0, 'filter_info_topic': 'keepout_filter_info',
                                                   'mask_topic': 'keepout_filter_mask', 'base': 0.0,
                                                   'multiplier': 1.0}]),
        Node(package='nav2_map_server', executable='map_server', name='speed_mask_server', output='screen',
             parameters=[common, {'yaml_filename': os.path.join(d, 'speed_mask.yaml'),
                                  'topic_name': 'speed_filter_mask', 'frame_id': 'map'}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server', name='speed_filter_info_server',
             output='screen', parameters=[common, {'type': 1, 'filter_info_topic': 'speed_filter_info',
                                                   'mask_topic': 'speed_filter_mask', 'base': 100.0,
                                                   'multiplier': -1.0}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_filters',
             output='screen', parameters=[common, {'autostart': True, 'node_names': [
                 'keepout_mask_server', 'keepout_filter_info_server', 'speed_mask_server',
                 'speed_filter_info_server']}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mask_dir', default_value=os.path.expanduser('~/maps')),
        OpaqueFunction(function=nodes),
    ])
