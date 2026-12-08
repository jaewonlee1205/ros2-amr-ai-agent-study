#!/usr/bin/env bash
# Nav2 실행 상태 점검. Nav2 를 띄운 뒤 목표를 보내기 전에 실행한다.
#
#   bash ~/amr_ws/tools/nav2_check.sh              # 로봇 1대 (네임스페이스 없음)
#   bash ~/amr_ws/tools/nav2_check.sh /robot1      # 네임스페이스가 있는 로봇
#
# 7회차 "자주 발생하는 문제" 의 증상을 순서대로 확인한다:
#   1) 시뮬레이션 시각  2) 라이프사이클 활성화  3) use_sim_time  4) 지도  5) 초기 위치·TF  6) 센서
NS=${1:-}
PASS=0; FAIL=0
ok()   { echo "  [OK]   $1"; PASS=$((PASS+1)); }
ng()   { echo "  [FAIL] $1"; echo "         조치: $2"; FAIL=$((FAIL+1)); }
info() { echo "  [INFO] $1"; }
nodes=$(ros2 node list 2>/dev/null)

echo "[1] 시뮬레이션 시각"
if timeout 5 ros2 topic echo --once /clock >/dev/null 2>&1; then ok "/clock 수신"
else ng "/clock 없음" "시뮬레이터 실행 확인 (T1). bag 재생이면 --clock 옵션"; fi

echo "[2] 라이프사이클 상태 (active 여야 함)"
for n in map_server amcl planner_server controller_server behavior_server bt_navigator velocity_smoother collision_monitor; do
  full="$NS/$n"
  if ! grep -qx "$full" <<<"$nodes"; then
    ng "$full 노드 없음" "Nav2 launch 로그(T2)에서 이 노드의 오류 확인"
    continue
  fi
  st=$(timeout 8 ros2 lifecycle get "$full" 2>/dev/null | awk '{print $1}')
  if [ "$st" = "active" ]; then ok "$full: active"
  else ng "$full: ${st:-응답 없음}" "lifecycle_manager 로그 확인. 앞 노드가 실패하면 뒤 노드가 활성화되지 않는다"; fi
done

echo "[3] use_sim_time"
for n in amcl controller_server bt_navigator; do
  v=$(timeout 8 ros2 param get "$NS/$n" use_sim_time 2>/dev/null | awk '{print $NF}')
  [ "$v" = "True" ] && ok "$NS/$n use_sim_time=True" || ng "$NS/$n use_sim_time=${v:-?}" "launch 인자 use_sim_time:=true"
done

echo "[4] 지도"
if timeout 8 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable "$NS/map" --field info.resolution >/dev/null 2>&1; then
  ok "$NS/map 수신 (TRANSIENT_LOCAL)"
else
  ng "$NS/map 수신 안 됨" "map 인자의 yaml 경로, yaml 의 image 파일 이름 확인"
fi

echo "[5] 초기 위치와 TF"
if timeout 8 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable "$NS/amcl_pose" >/dev/null 2>&1; then
  ok "$NS/amcl_pose 수신 (초기 위치 설정됨)"
else
  ng "$NS/amcl_pose 없음" "RViz 의 2D Pose Estimate 로 초기 위치 지정, 또는 nav2_params.yaml 의 set_initial_pose 확인"
fi
tfargs=""; [ -n "$NS" ] && tfargs="--ros-args -r /tf:=$NS/tf -r /tf_static:=$NS/tf_static"
if timeout 10 ros2 run tf2_ros tf2_echo map base_footprint $tfargs 2>/dev/null | grep -q Translation; then
  ok "TF map -> base_footprint"
else
  ng "TF map -> base_footprint 없음" "AMCL 활성화와 초기 위치, odom -> base_footprint (시뮬레이터 브리지) 확인"
fi

echo "[6] 센서"
if timeout 8 ros2 topic echo --once "$NS/scan" --field header.frame_id >/dev/null 2>&1; then ok "$NS/scan 수신"
else ng "$NS/scan 수신 안 됨" "브리지 확인. AMCL 과 코스트맵은 scan 이 없으면 동작하지 않는다"; fi

echo "--------------------------------"
echo "통과 ${PASS}개, 실패 ${FAIL}개"
[ "$FAIL" -eq 0 ] && echo "Nav2 준비 완료" || echo "위에서부터 차례로 조치한다. 앞 단계 실패가 뒤 단계 실패의 원인인 경우가 많다."
exit "$FAIL"
