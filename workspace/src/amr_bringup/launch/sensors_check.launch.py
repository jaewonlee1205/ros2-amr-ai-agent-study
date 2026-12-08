"""3회차 센서 확인 구성: 스캔 모니터(C++), 색상 검출, RViz.

시뮬레이터(tb3_sim.launch.py)를 먼저 실행한 뒤 실행한다.
ros2 launch amr_bringup sensors_check.launch.py
ros2 launch amr_bringup sensors_check.launch.py rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(get_package_share_directory('amr_bringup'), 'rviz', 'sensors.rviz')
    use_sim_time = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='RViz 실행'),
        DeclareLaunchArgument('color', default_value='red', description='검출 색상'),
        Node(package='amr_sensors_cpp', executable='scan_monitor', name='scan_monitor',
             parameters=[use_sim_time, {'stop_distance': 0.35}], output='screen'),
        Node(package='amr_perception', executable='color_detector', name='color_detector',
             parameters=[use_sim_time, {'color': LaunchConfiguration('color')}], output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rviz_config],
             parameters=[use_sim_time], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
