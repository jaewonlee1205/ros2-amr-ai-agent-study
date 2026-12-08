"""시맨틱 매핑 구성: 색상별 검출 노드 + 시맨틱 매퍼.

SLAM(또는 AMCL)이 map 좌표계를 내보내고 있어야 한다.
ros2 launch amr_bringup semantic_mapping.launch.py colors:=red,blue
ros2 launch amr_bringup semantic_mapping.launch.py save_path:=~/maps/warehouse_semantic.yaml
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    colors = [c for c in LaunchConfiguration('colors').perform(context).split(',') if c]
    save = os.path.expanduser(LaunchConfiguration('save_path').perform(context))
    out = [Node(package='amr_perception', executable='color_detector', name=f'detector_{c}', output='screen',
                parameters=[{'use_sim_time': True, 'color': c}]) for c in colors]
    out.append(Node(package='amr_perception', executable='semantic_mapper', name='semantic_mapper',
                    output='screen', parameters=[{'use_sim_time': True, 'save_path': save}]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('colors', default_value='red,blue', description='쉼표로 구분한 색상 목록'),
        DeclareLaunchArgument('save_path', default_value='~/maps/semantic_map.yaml'),
        OpaqueFunction(function=nodes),
    ])
