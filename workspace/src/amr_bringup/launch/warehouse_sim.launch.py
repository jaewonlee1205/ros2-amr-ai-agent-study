"""물류창고 시뮬레이션 (Gazebo Harmonic + TurtleBot3 Waffle 1~2대).

ros2 launch amr_bringup warehouse_sim.launch.py                         # 로봇 1대, 도크 1
ros2 launch amr_bringup warehouse_sim.launch.py camera:=none gui:=false # 가장 가벼운 실행
ros2 launch amr_bringup warehouse_sim.launch.py robots:=robot1,robot2   # 2대 (네임스페이스 사용)

인자
  gui      true|false        Gazebo 화면
  camera   rgb|rgbd|none     카메라 종류 (robot_sdf.py 참고)
  robots   ''|이름,이름      '' 이면 1대를 네임스페이스 없이 (토픽 /scan, /odom ...)
                             이름을 주면 도크 1, 2 에 차례로 배치하고 토픽은 /robot1/scan ...
  world    월드 파일 경로
발행  /clock, 로봇마다 ground_truth (nav_msgs/Odometry: 월드 좌표의 실제 위치, 위치 추정 오차 측정용)
"""
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_sdf import bridge_entries, make_robot_sdf  # noqa: E402

DOCKS = [(0.0, 0.0, 0.0), (0.0, 1.2, 0.0)]      # 도크 1, 도크 2 (월드 좌표 x, y, yaw)


def spawn_robots(context):
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    base_sdf = os.path.join(tb3, 'models', 'turtlebot3_waffle', 'model.sdf')
    with open(os.path.join(tb3, 'urdf', 'turtlebot3_waffle.urdf')) as f:
        urdf = f.read()
    camera = LaunchConfiguration('camera').perform(context)
    names = [n for n in LaunchConfiguration('robots').perform(context).split(',') if n]
    robots = names if names else ['']
    actions = []
    for i, ns in enumerate(robots):
        x, y, yaw = DOCKS[i]
        sdf = make_robot_sdf(base_sdf, ns, camera)
        cfg = os.path.join(os.path.dirname(sdf), f'bridge_{ns or "robot"}.yaml')
        with open(cfg, 'w') as f:
            yaml.safe_dump(bridge_entries(ns, camera), f)
        remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')] if ns else []
        actions += [
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', ns or 'waffle', '-file', sdf,
                            '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw)]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', namespace=ns,
                 name='ros_gz_bridge', output='screen',
                 parameters=[{'config_file': cfg, 'use_sim_time': True}]),
            Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns,
                 output='screen', remappings=remap,
                 parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        ]
    return actions


def generate_launch_description():
    bringup = get_package_share_directory('amr_bringup')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world = LaunchConfiguration('world')
    world_bridge = os.path.join(bringup, 'config', 'world_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(bringup, 'worlds', 'warehouse.sdf')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('camera', default_value='rgb', description='rgb | rgbd | none'),
        DeclareLaunchArgument('robots', default_value='', description="'' 또는 robot1,robot2"),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(bringup, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r -s -v2 ', world], 'on_exit_shutdown': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': '-g -v2 ', 'on_exit_shutdown': 'true'}.items(),
            condition=IfCondition(LaunchConfiguration('gui'))),
        # 시뮬레이션 시계는 월드에 하나
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='world_bridge', output='screen',
             parameters=[{'config_file': world_bridge, 'use_sim_time': True}]),
        OpaqueFunction(function=spawn_robots),
    ])
