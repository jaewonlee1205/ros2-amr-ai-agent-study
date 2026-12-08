#!/usr/bin/env bash
# 실행 중인 Gazebo 시뮬레이션에 상황을 주입한다 (시나리오 시험용).
# 실제 현장에서 일어나는 일을 시뮬레이션에서 같은 방법으로 반복해 만든다.
#
#   bash ~/amr_ws/tools/sim_ctl.sh pause                       # 시뮬레이션 일시 정지 (센서 끊김 재현)
#   bash ~/amr_ws/tools/sim_ctl.sh resume
#   bash ~/amr_ws/tools/sim_ctl.sh spawn box1 4.0 1.1          # 통로 B 가운데에 상자(0.4 m) 놓기 (통로 막힘)
#   bash ~/amr_ws/tools/sim_ctl.sh spawn box2 4.0 2.9 0.6 red  # 크기 0.6 m, 빨간 상자 (카메라 검출 대상)
#   bash ~/amr_ws/tools/sim_ctl.sh remove box1                 # 치우기
#   bash ~/amr_ws/tools/sim_ctl.sh move red_pallet 6.4 0.0     # 물체 옮기기 (시맨틱 변화 감지 시험)
#   bash ~/amr_ws/tools/sim_ctl.sh move waffle 4.0 2.9 0       # 로봇 순간 이동 (납치 로봇 시험. 로봇 1대 이름 waffle)
#   bash ~/amr_ws/tools/sim_ctl.sh list                         # 모델 이름 목록
set -euo pipefail
CMD=${1:?사용법: sim_ctl.sh pause|resume|spawn|remove|move|list ...}
WORLD=$(gz service -l 2>/dev/null | sed -n 's#^/world/\([^/]*\)/control$#\1#p' | head -1)
[ -n "$WORLD" ] || { echo "실행 중인 Gazebo 월드를 찾지 못했습니다 (gz service -l)."; exit 1; }
svc() {  # $1 서비스, $2 요청 타입, $3 요청
  gz service -s "/world/$WORLD/$1" --reqtype "$2" --reptype gz.msgs.Boolean --timeout 3000 --req "$3"
}
case "$CMD" in
  pause)  svc control gz.msgs.WorldControl 'pause: true' ;;
  resume) svc control gz.msgs.WorldControl 'pause: false' ;;
  list)   gz model --list 2>/dev/null || gz topic -e -n 1 -t "/world/$WORLD/pose/info" | grep -o 'name: "[^"]*"' | sort -u ;;
  spawn)
    NAME=${2:?이름}; X=${3:?x}; Y=${4:?y}; S=${5:-0.4}; COLOR=${6:-gray}
    case "$COLOR" in red) RGB="1 0 0 1";; blue) RGB="0 0 1 1";; green) RGB="0 1 0 1";; *) RGB="0.5 0.5 0.5 1";; esac
    H=$(python3 -c "print(round($S*1.0,3))")
    SDF="<sdf version='1.9'><model name='$NAME'><static>true</static><link name='link'>
<collision name='c'><geometry><box><size>$S $S $H</size></box></geometry></collision>
<visual name='v'><geometry><box><size>$S $S $H</size></box></geometry>
<material><ambient>$RGB</ambient><diffuse>$RGB</diffuse></material></visual></link></model></sdf>"
    svc create gz.msgs.EntityFactory "sdf: \"$(echo "$SDF" | tr '\n' ' ' | sed 's/"/\\"/g')\", pose: {position: {x: $X, y: $Y, z: $(python3 -c "print($H/2)")}}"
    ;;
  remove)
    NAME=${2:?이름}
    svc remove gz.msgs.Entity "name: \"$NAME\", type: MODEL" ;;
  move)
    NAME=${2:?이름}; X=${3:?x}; Y=${4:?y}; YAW=${5:-0}
    read -r QZ QW < <(python3 -c "import math; y=math.radians($YAW); print(math.sin(y/2), math.cos(y/2))")
    svc set_pose gz.msgs.Pose "name: \"$NAME\", position: {x: $X, y: $Y, z: 0.01}, orientation: {z: $QZ, w: $QW}" ;;
  *) echo "알 수 없는 명령: $CMD"; exit 2 ;;
esac
