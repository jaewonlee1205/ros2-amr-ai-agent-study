#!/usr/bin/env bash
# 장애 재현용 "블랙박스" 기록 (rosbag2 스냅샷 모드).
# 평소에는 최근 데이터를 메모리에만 담아 두고, 문제가 생긴 순간 그 이전 구간을 파일로 저장한다.
#
#   bash ~/amr_ws/tools/incident_snapshot.sh start     # 녹화 대기 시작 (터미널 하나 점유)
#   bash ~/amr_ws/tools/incident_snapshot.sh trigger   # 지금까지의 버퍼를 파일로 저장 (다른 터미널)
#   bash ~/amr_ws/tools/incident_snapshot.sh info      # 마지막 스냅샷 내용 요약
#   bash ~/amr_ws/tools/incident_snapshot.sh state     # 노드·파라미터·TF 상태를 텍스트로 저장
#
# 카메라 영상은 넣지 않는다 (용량이 커서 버퍼가 몇 초 분량으로 줄어든다).
OUT=${AMR_BAGS:-$HOME/bags}
TOPICS="/scan /odom /imu /tf /tf_static /amcl_pose /cmd_vel /cmd_vel_nav /plan /local_plan /diagnostics
/localization/status /collision_monitor_state /battery_state /mission/events /fleet/events /ground_truth"
mkdir -p "$OUT"
case "${1:-}" in
  start)
    # 캐시 200 MB: 시뮬레이션 기준 1~2분 분량
    ros2 bag record -s mcap --snapshot-mode --max-cache-size 200000000 \
      -o "$OUT/snapshot_$(date +%Y%m%d_%H%M%S)" $TOPICS ;;
  trigger)
    ros2 service call /rosbag2_recorder/snapshot rosbag2_interfaces/srv/Snapshot "{}" ;;
  info)
    LAST=$(ls -dt "$OUT"/snapshot_* 2>/dev/null | head -1)
    [ -n "$LAST" ] && ros2 bag info "$LAST" || echo "스냅샷 없음: $OUT" ;;
  state)
    D="$OUT/state_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$D"
    ros2 node list > "$D/nodes.txt" 2>&1
    ros2 topic list -t > "$D/topics.txt" 2>&1
    for n in /controller_server /planner_server /amcl /collision_monitor /bt_navigator; do
      ros2 param dump "$n" > "$D/params_$(basename $n).yaml" 2>/dev/null
    done
    timeout 6 ros2 run tf2_tools view_frames -o "$D/frames" >/dev/null 2>&1
    echo "상태 저장: $D" ;;
  *) echo "사용법: $0 start|trigger|info|state"; exit 2 ;;
esac
