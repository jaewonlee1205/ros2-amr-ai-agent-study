"""배터리 시뮬레이터와 감시 노드를 함께 실행한다.

ros2 launch amr_mission battery.launch.py                      # 시뮬레이터 없이
ros2 launch amr_mission battery.launch.py use_sim_time:=true   # Gazebo 와 함께
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('amr_mission'), 'config', 'battery.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Gazebo 시뮬레이션 시간 사용'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='파라미터 YAML 파일'),
        Node(package='amr_mission', executable='battery_sim', name='battery_sim',
             parameters=[params_file, {'use_sim_time': use_sim_time}], output='screen'),
        Node(package='amr_mission', executable='battery_monitor', name='battery_monitor',
             parameters=[params_file, {'use_sim_time': use_sim_time}], output='screen'),
    ])
