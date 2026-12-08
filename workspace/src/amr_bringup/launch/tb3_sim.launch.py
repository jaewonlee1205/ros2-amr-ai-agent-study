"""TurtleBot3 시뮬레이션 실행 (Gazebo Harmonic).

turtlebot3_gazebo 의 turtlebot3_world.launch.py 와 같은 구성에 두 가지 옵션을 더했다.
  gui:=false    Gazebo 화면 없이 실행 (PC 가 느리거나 WSL2 화면 문제가 있을 때)
  world:=<경로>  다른 월드 파일 사용 (6회차 창고 월드)

ros2 launch amr_bringup tb3_sim.launch.py
ros2 launch amr_bringup tb3_sim.launch.py gui:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    tb3_launch = os.path.join(tb3_gazebo, 'launch')
    default_world = os.path.join(tb3_gazebo, 'worlds', 'turtlebot3_world.world')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world, description='월드 파일'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo 화면 표시'),
        DeclareLaunchArgument('x_pose', default_value='-2.0', description='로봇 시작 x (m)'),
        DeclareLaunchArgument('y_pose', default_value='-0.5', description='로봇 시작 y (m)'),

        # 모델 검색 경로: TurtleBot3 모델 + 이 패키지의 모델
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3_gazebo, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  os.path.join(get_package_share_directory('amr_bringup'), 'models')),

        # Gazebo 서버 (물리·센서 계산). -r: 바로 시작, -s: 서버만
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r -s -v2 ', world], 'on_exit_shutdown': 'true'}.items()),
        # Gazebo 화면 (gui:=true 일 때만)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': '-g -v2 ', 'on_exit_shutdown': 'true'}.items(),
            condition=IfCondition(gui)),
        # 로봇 모델 배치 + ROS-Gazebo 브리지 + 카메라 브리지
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tb3_launch, 'spawn_turtlebot3.launch.py')),
            launch_arguments={'x_pose': x_pose, 'y_pose': y_pose}.items()),
        # 로봇 관절·링크 TF 발행
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tb3_launch, 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
    ])
