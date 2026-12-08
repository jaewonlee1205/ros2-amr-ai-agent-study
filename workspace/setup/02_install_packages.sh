#!/usr/bin/env bash
# 과정에서 쓰는 ROS 2 Jazzy 패키지 일괄 설치. 1회차에 한 번 실행하면 끝까지 사용한다.
set -euo pipefail

PKGS=(
  # 시뮬레이터 (Gazebo Harmonic) 와 ROS 연동
  ros-jazzy-ros-gz
  # TurtleBot3 (모델, 시뮬레이션, 조종)
  ros-jazzy-turtlebot3
  ros-jazzy-turtlebot3-simulations
  ros-jazzy-turtlebot3-teleop
  # SLAM, 내비게이션
  ros-jazzy-slam-toolbox
  ros-jazzy-navigation2
  ros-jazzy-nav2-bringup
  ros-jazzy-nav2-minimal-tb3-sim
  # Vision SLAM (5회차)
  ros-jazzy-rtabmap-ros
  # 영상, 좌표 변환, 기록
  ros-jazzy-cv-bridge
  ros-jazzy-vision-opencv
  ros-jazzy-tf2-tools
  ros-jazzy-rosbag2-storage-mcap
  ros-jazzy-rqt-tf-tree
  ros-jazzy-rqt-image-view
  ros-jazzy-rqt-robot-monitor       # 센서 상태(/diagnostics) 보기 (3회차)
  # 관제 REST API (12, 13회차)
  python3-fastapi
  python3-uvicorn
  python3-httpx
  # 빌드·시험 도구
  python3-colcon-common-extensions
  python3-pytest
  python3-opencv
  python3-numpy
  python3-pandas
  python3-matplotlib
  python3-yaml
  python3-venv
  mesa-utils
  build-essential
  cmake
)

sudo apt update
sudo apt install -y "${PKGS[@]}"
echo "완료: 패키지 ${#PKGS[@]}개 설치"
