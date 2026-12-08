#!/usr/bin/env bash
# ROS 2 Jazzy 설치 (Ubuntu 24.04). 공식 설치 절차(docs.ros.org, Ubuntu Install Debs)를 스크립트로 묶은 것.
set -euo pipefail

if [ "$(. /etc/os-release && echo "$VERSION_CODENAME")" != "noble" ]; then
  echo "[오류] Ubuntu 24.04(noble)가 아닙니다. 현재: $(. /etc/os-release && echo "$PRETTY_NAME")"
  exit 1
fi

echo "[1/5] 로케일(UTF-8) 설정"
sudo apt update
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

echo "[2/5] universe 저장소와 기본 도구"
sudo apt install -y software-properties-common curl git
sudo add-apt-repository -y universe

echo "[3/5] ROS 2 apt 저장소 등록 (ros2-apt-source)"
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
if [ -z "${ROS_APT_SOURCE_VERSION}" ]; then
  echo "[오류] GitHub에서 ros-apt-source 버전을 가져오지 못했습니다. 네트워크를 확인하세요."
  exit 1
fi
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

echo "[4/5] ROS 2 Jazzy desktop + 개발 도구"
sudo apt update
sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools

echo "[5/5] rosdep 초기화"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update

echo "완료: source /opt/ros/jazzy/setup.bash 후 ros2 명령을 쓸 수 있습니다."
