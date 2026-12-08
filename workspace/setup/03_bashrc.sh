#!/usr/bin/env bash
# ~/.bashrc 끝에 과정용 환경 설정 블록을 추가한다. 여러 번 실행해도 한 번만 추가된다.
set -euo pipefail
MARK="# >>> amr_ws >>>"
if grep -qF "$MARK" ~/.bashrc; then
  echo "이미 추가되어 있습니다. (~/.bashrc 의 '$MARK' 블록)"
  exit 0
fi
cat >> ~/.bashrc <<'BLOCK'
# >>> amr_ws >>>
source /opt/ros/jazzy/setup.bash
[ -f ~/amr_ws/install/setup.bash ] && source ~/amr_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}       # 같은 네트워크의 다른 수강생과 겹치지 않게 바꾼다 (0~101)
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST  # 내 PC 안의 노드끼리만 통신 (강의장에서 다른 PC 와 섞이지 않음)
export RCUTILS_COLORIZED_OUTPUT=1
# WSL2 에서 Gazebo 화면이 검게 나오면 다음 줄의 주석을 푼다 (소프트웨어 렌더링)
# export LIBGL_ALWAYS_SOFTWARE=1
# 터미널 창 제목 붙이기:  T 1 SIM
T() { echo -ne "\033]0;T$1 ${2:-}\007"; }
# 남은 Gazebo 프로세스 정리
alias killgz='pkill -f "gz sim" ; pkill -f parameter_bridge ; pkill -f ros_gz ; sleep 1 ; echo "Gazebo 정리 완료"'
# 작업 공간 빌드 (어느 폴더에서든)
alias cb='cd ~/amr_ws && colcon build --symlink-install && source install/setup.bash'
# 시스템 점검:  sc s03
alias sc='bash ~/amr_ws/tools/system_check.sh'
# <<< amr_ws <<<
BLOCK
echo "추가 완료. 새 터미널을 열거나 'source ~/.bashrc' 를 실행하세요."
