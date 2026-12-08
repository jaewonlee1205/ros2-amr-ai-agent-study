#!/usr/bin/env bash
# ROS 2 통신 환경 진단. "토픽이 안 보인다", "다른 사람 로봇이 내 화면에 보인다" 를 먼저 이것으로 확인한다.
#
#   bash ~/amr_ws/tools/ros_env_check.sh          # 현재 터미널의 설정 진단
#   bash ~/amr_ws/tools/ros_env_check.sh --live   # 추가: 노드 목록, 데몬, 멀티캐스트 시험
#
# 현장에서 가장 흔한 통신 장애 원인 순서대로 점검한다.
#   1. 터미널마다 다른 ROS_DOMAIN_ID           -> 서로 안 보임
#   2. 탐색 범위(ROS_AUTOMATIC_DISCOVERY_RANGE) 불일치 -> 한쪽만 보이거나 안 보임
#   3. RMW 구현(RMW_IMPLEMENTATION) 불일치      -> 서로 안 보임
#   4. 오래된 ros2 데몬 캐시                    -> ros2 topic list 에 지난 토픽이 남음
#   5. 멀티캐스트 차단(방화벽, VPN, WSL 네트워크 모드) -> 다른 PC 와 통신 안 됨
#   6. 시각 불일치(여러 PC)                      -> TF 외삽 오류, 메시지 폐기
LIVE=${1:-}
PASS=0; WARN=0
ok()   { echo "  [OK]   $1"; PASS=$((PASS+1)); }
warn() { echo "  [WARN] $1"; echo "         조치: $2"; WARN=$((WARN+1)); }
info() { echo "  [INFO] $1"; }

echo "[1] ROS 배포판과 설정 변수"
[ "${ROS_DISTRO:-}" = "jazzy" ] && ok "ROS_DISTRO=jazzy" || warn "ROS_DISTRO=${ROS_DISTRO:-없음}" "source /opt/ros/jazzy/setup.bash"
if [ -n "${ROS_DOMAIN_ID:-}" ]; then
  if [ "$ROS_DOMAIN_ID" -ge 0 ] 2>/dev/null && [ "$ROS_DOMAIN_ID" -le 101 ]; then
    ok "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
  else
    warn "ROS_DOMAIN_ID=$ROS_DOMAIN_ID (권장 범위 0~101 밖)" "0~101 사이 값으로 바꾼다 (포트 계산 범위 초과 방지)"
  fi
else
  warn "ROS_DOMAIN_ID 없음 (기본 0: 같은 네트워크의 모든 기본 설정 장비와 섞인다)" "~/.bashrc 의 amr_ws 블록 확인"
fi
case "${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}" in
  LOCALHOST) ok "탐색 범위 LOCALHOST (이 PC 안에서만 통신)";;
  SUBNET)    info "탐색 범위 SUBNET (같은 네트워크의 같은 도메인 장비와 통신. 실제 로봇과 연결할 때 사용)";;
  OFF)       warn "탐색 범위 OFF (다른 프로세스를 찾지 않음)" "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST";;
  *)         warn "탐색 범위 값 이상: $ROS_AUTOMATIC_DISCOVERY_RANGE" "LOCALHOST, SUBNET, OFF 중 하나";;
esac
[ -n "${ROS_STATIC_PEERS:-}" ] && info "고정 상대 주소 ROS_STATIC_PEERS=$ROS_STATIC_PEERS"
[ -n "${ROS_LOCALHOST_ONLY:-}" ] && warn "ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY (Jazzy 에서는 더 이상 쓰지 않는 변수)" \
  "unset ROS_LOCALHOST_ONLY 후 ROS_AUTOMATIC_DISCOVERY_RANGE 사용"
RMW=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
info "RMW 구현 $RMW (모든 터미널·PC 가 같아야 한다)"
[ "${ROS_DISABLE_LOANED_MESSAGES:-}" = "" ] || info "ROS_DISABLE_LOANED_MESSAGES=$ROS_DISABLE_LOANED_MESSAGES"

echo "[2] 다른 터미널과 설정 비교"
F=/tmp/ros_env_$(id -u).txt
CUR="${ROS_DOMAIN_ID:-0}|${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}|$RMW"
if [ -f "$F" ]; then
  PREV=$(cat "$F")
  if [ "$PREV" = "$CUR" ]; then
    ok "마지막으로 점검한 다른 터미널과 설정 같음 ($CUR)"
  else
    warn "다른 터미널 설정($PREV)과 이 터미널($CUR)이 다르다" "모든 터미널에서 같은 값을 쓰도록 ~/.bashrc 로 통일하고 새 터미널을 연다"
  fi
fi
echo "$CUR" > "$F"

echo "[3] 시각"
if command -v timedatectl >/dev/null; then
  timedatectl show -p NTPSynchronized --value 2>/dev/null | grep -q yes \
    && ok "시스템 시각 NTP 동기화" \
    || info "NTP 동기화 확인 안 됨 (PC 1대에서만 실습하면 문제없음. 로봇·관제 PC 를 연결할 때는 chrony 로 맞춘다)"
fi

if [ "$LIVE" = "--live" ]; then
  echo "[4] 실행 중 상태"
  if ros2 daemon status >/dev/null 2>&1; then
    info "ros2 데몬 실행 중 (목록이 이상하면: ros2 daemon stop && ros2 daemon start)"
  else
    info "ros2 데몬 꺼짐 (첫 ros2 명령에서 자동 시작)"
  fi
  NODES=$(ros2 node list --no-daemon 2>/dev/null)
  N=$(echo "$NODES" | grep -c . || true)
  info "보이는 노드 ${N}개 (데몬 없이 직접 탐색한 결과)"
  echo "$NODES" | head -20 | sed 's/^/         /'
  DUP=$(echo "$NODES" | sort | uniq -d)
  [ -n "$DUP" ] && warn "이름이 같은 노드가 여러 개: $(echo $DUP)" "같은 노드를 두 번 실행했거나 같은 도메인에 다른 사람의 노드가 있다"
  if command -v ros2 >/dev/null && ros2 multicast --help >/dev/null 2>&1; then
    (timeout 4 ros2 multicast receive >/tmp/mc_recv.txt 2>&1 &) ; sleep 1
    ros2 multicast send >/dev/null 2>&1
    sleep 3
    grep -q "Received" /tmp/mc_recv.txt && ok "멀티캐스트 송수신 (같은 PC)" \
      || warn "멀티캐스트 수신 안 됨" "방화벽·VPN 확인. 다른 PC 와 통신할 때는 ROS_STATIC_PEERS 로 상대 주소 지정"
  fi
fi
echo "--------------------------------"
echo "정상 ${PASS}개, 경고 ${WARN}개"
