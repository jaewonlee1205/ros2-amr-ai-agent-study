#!/usr/bin/env bash
# 실무 예제 1 고장 시나리오 (11회차). 순찰 임무가 도는 동안 다른 터미널에서 하나씩 주입한다.
#
#   bash ~/amr_ws/tools/fault_scenarios.sh block_B      # 통로 B 동쪽 입구 쪽을 상자로 막는다 -> 재계획(서쪽으로 진입)
#   bash ~/amr_ws/tools/fault_scenarios.sh narrow_A     # 통로 A 랙 앞에 팔레트가 튀어나옴 -> 점검 발견 NARROW
#   bash ~/amr_ws/tools/fault_scenarios.sh block_both_B # 통로 B 양쪽 입구를 막는다 -> 건너뛰고 보고
#   bash ~/amr_ws/tools/fault_scenarios.sh low_battery  # 잔량 28% -> 충전 후 재개
#   bash ~/amr_ws/tools/fault_scenarios.sh kidnap       # 로봇을 다른 통로로 순간 이동 -> 위치 추정 LOST -> 정지
#   bash ~/amr_ws/tools/fault_scenarios.sh move_pallet  # 빨간 팔레트를 옮긴다 -> 시맨틱 지도 변화 감지
#   bash ~/amr_ws/tools/fault_scenarios.sh clear        # 주입한 물체를 모두 치우고 팔레트를 제자리로
#
# 로봇 1대(네임스페이스 없음) 기준. 로봇 이름이 다르면 ROBOT=robot1 NS=/robot1 처럼 준다.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
SIM="bash $HERE/sim_ctl.sh"
ROBOT=${ROBOT:-waffle}
NS=${NS:-}
case "${1:-}" in
  block_B)      $SIM spawn fault_box_B 5.0 1.1 0.5 ;;      # 점검 지점과 동쪽 입구 사이 (야간 순찰은 동쪽에서 들어온다)
  narrow_A)     $SIM spawn fault_pallet_A 4.8 2.45 0.6 ;;    # 점검 지점 0.8 m 동쪽, 랙 B 앞(y 2.3)에서 0.45 m 튀어나옴 -> 폭 0.75 m
  block_both_B) $SIM spawn fault_box_B1 2.6 1.1 0.5; $SIM spawn fault_box_B2 5.4 1.1 0.5 ;;
  low_battery)
    ros2 param set "$NS/battery_sim" initial_percent 28.0
    ros2 service call "$NS/battery/reset" std_srvs/srv/Trigger "{}" ;;
  kidnap)       $SIM move "$ROBOT" 4.0 2.9 180 ;;
  move_pallet)  $SIM move red_pallet 6.4 -0.55 0 ;;
  clear)
    for m in fault_box_B fault_pallet_A fault_box_B1 fault_box_B2; do $SIM remove "$m" >/dev/null 2>&1; done
    $SIM move red_pallet 7.2 0.0 0 >/dev/null 2>&1
    echo "정리 완료" ;;
  *) sed -n 2,13p "$0"; exit 2 ;;
esac
