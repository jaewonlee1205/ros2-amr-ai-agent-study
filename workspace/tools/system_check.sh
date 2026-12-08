#!/usr/bin/env bash
# AMR AI Agent 시스템 통합 점검.
#
#   bash tools/system_check.sh s01      1회차 점검 (환경)
#   bash tools/system_check.sh s02      1~2회차 점검 (환경 + 인터페이스·배터리 노드)
#   bash tools/system_check.sh s03      1~3회차 점검 (시뮬레이터가 실행 중이어야 함)
#   bash tools/system_check.sh s04      ~4회차 (KPI 도구, SLAM 지도, 지도 IoU 기록)
#   bash tools/system_check.sh s05      ~5회차 (시맨틱 지도)
#   bash tools/system_check.sh s06      ~6회차 (창고 월드, 창고 지도)
#   bash tools/system_check.sh s07      ~7회차 (Nav2 설정, 장소, 위치 추정 오차. Nav2 실행 중이면 상태도 점검)
#   bash tools/system_check.sh s08      ~8회차 (C++ A* 라이브러리·플러그인, 오프라인 계획 시험)
#   bash tools/system_check.sh s09      ~9회차 (벤치마크 기록, 튜닝 설정, 장애 기록 도구)
#   bash tools/system_check.sh s10      ~10회차 (레이아웃, 금지·감속 마스크, 임무 실행기)
#   bash tools/system_check.sh s11      ~11회차 (실무 예제 1 리포트, 태그 M1)
#   bash tools/system_check.sh s12      ~12회차 (Fleet Manager, 관제 API)
#   bash tools/system_check.sh s13      ~13회차 (AI Agent, 평가 세트)
#   bash tools/system_check.sh s14      ~14회차 (KPI 리포트, E2E 지연, 태그 M2)
#
# 시뮬레이터가 꺼져 있어도 되는 단계(s04~)에서는 s03 의 실행 중 점검을 건너뛴다.
#
# 회차가 진행될 때마다 이 파일에 check_sXX 함수가 추가된다.
# 지정한 회차까지의 점검을 모두 실행하고, 실패 항목과 조치를 알려 준다.

WS=${AMR_WS:-$HOME/amr_ws}
PASS=0; FAIL=0
ok()   { echo "  [OK]   $1"; PASS=$((PASS+1)); }
ng()   { echo "  [FAIL] $1"; echo "         조치: $2"; FAIL=$((FAIL+1)); }
info() { echo "  [INFO] $1"; }
has_pkg() { ros2 pkg prefix "$1" >/dev/null 2>&1; }
has_topic() { ros2 topic list 2>/dev/null | grep -qx "$1"; }
has_node() { ros2 node list 2>/dev/null | grep -qx "$1"; }
# 토픽에서 메시지 하나를 받을 수 있는지 (최대 $2 초)
recv_once() { timeout "${2:-10}" ros2 topic echo --once "$1" >/dev/null 2>&1; }
has_exe() { ros2 pkg executables "$1" 2>/dev/null | grep -q " $2$"; }
share() { echo "$(ros2 pkg prefix "$1" 2>/dev/null)/share/$1"; }
# 패키지 단위 테스트 (pytest). $1 = 패키지 폴더 이름
run_pytest() {
  if (cd "$WS/src/$1" && python3 -m pytest -q test >"/tmp/sc_$1.log" 2>&1); then
    ok "$1 단위 테스트 ($(grep -Eo '[0-9]+ passed' "/tmp/sc_$1.log"))"
  else
    ng "$1 단위 테스트 실패" "cat /tmp/sc_$1.log"
  fi
}
# CSV 마지막 줄의 열 값 출력. $1 = 파일, $2 = 열 이름
csv_last() { python3 -c "import csv,sys; r=list(csv.DictReader(open(sys.argv[1]))); print(r[-1].get(sys.argv[2],'') if r else '')" "$1" "$2" 2>/dev/null; }

# ---------------------------------------------------------------- 1회차
check_s01() {
  echo "[s01] 실습 환경"
  . /etc/os-release
  [ "$VERSION_CODENAME" = "noble" ] && ok "Ubuntu 24.04 ($PRETTY_NAME)" \
    || ng "Ubuntu 버전: $PRETTY_NAME" "Ubuntu 24.04 를 설치한다 (부록 A-1)"
  if grep -qi microsoft /proc/version 2>/dev/null; then
    ok "WSL2 커널"
    [ -n "${WAYLAND_DISPLAY:-}${DISPLAY:-}" ] && ok "WSLg 화면 변수" \
      || ng "WSLg 화면 변수 없음" "Windows PowerShell 에서 wsl --update, wsl --shutdown 후 다시 실행"
  fi
  local mem cpus disk
  mem=$(awk '/MemTotal/ {printf "%d", $2/1024/1024}' /proc/meminfo)
  cpus=$(nproc)
  disk=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc 0-9)
  [ "$mem" -ge 7 ] && ok "메모리 ${mem} GB" || ng "메모리 ${mem} GB" ".wslconfig 에서 memory=8GB 이상 (부록 A-2)"
  [ "$cpus" -ge 4 ] && ok "CPU ${cpus}개" || ng "CPU ${cpus}개" ".wslconfig 에서 processors=4 이상 (부록 A-2)"
  [ "$disk" -ge 20 ] && ok "여유 공간 ${disk} GB" || ng "여유 공간 ${disk} GB" "20 GB 이상 확보"

  [ "${ROS_DISTRO:-}" = "jazzy" ] && ok "ROS_DISTRO=jazzy" \
    || ng "ROS_DISTRO=${ROS_DISTRO:-없음}" "setup/03_bashrc.sh 실행 후 새 터미널"
  command -v ros2 >/dev/null && ok "ros2 명령" || ng "ros2 명령 없음" "setup/01_install_ros_jazzy.sh"
  command -v gz >/dev/null && ok "gz 명령 (Gazebo $(gz sim --versions 2>/dev/null | head -1))" \
    || ng "gz 명령 없음" "setup/02_install_packages.sh"
  command -v colcon >/dev/null && ok "colcon" || ng "colcon 없음" "setup/02_install_packages.sh"
  [ "${TURTLEBOT3_MODEL:-}" = "waffle" ] && ok "TURTLEBOT3_MODEL=waffle" \
    || ng "TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL:-없음}" "setup/03_bashrc.sh"
  [ -n "${ROS_DOMAIN_ID:-}" ] && ok "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}" || ng "ROS_DOMAIN_ID 없음" "setup/03_bashrc.sh"
  local p
  for p in turtlebot3_gazebo ros_gz_sim ros_gz_bridge slam_toolbox nav2_bringup nav2_minimal_tb3_sim rtabmap_slam cv_bridge tf2_tools rqt_image_view; do
    has_pkg "$p" && ok "패키지 $p" || ng "패키지 $p 없음" "setup/02_install_packages.sh"
  done
  python3 -c "import cv2, numpy, pandas, matplotlib, yaml" 2>/dev/null && ok "Python 라이브러리 (OpenCV, NumPy, pandas, matplotlib, PyYAML)" \
    || ng "Python 라이브러리 일부 없음" "setup/02_install_packages.sh"
  if [ -d "$WS/.git" ]; then ok "작업 공간 저장소 $WS"; else info "작업 공간 저장소 $WS 없음 (1회차 실습 1-6 에서 만든다)"; fi
  if [ -f "$WS/tools/ros_env_check.sh" ]; then
    bash "$WS/tools/ros_env_check.sh" >/tmp/sc_env.log 2>&1
    grep -q "경고 0개" /tmp/sc_env.log && ok "통신 환경 진단 (tools/ros_env_check.sh) 경고 없음" \
      || ng "통신 환경 진단 경고" "cat /tmp/sc_env.log (1회차 통신 장애 실습)"
  else
    info "tools/ros_env_check.sh 없음 (1회차 통신 장애 실습에서 복사한다)"
  fi
}

# ---------------------------------------------------------------- 2회차
check_s02() {
  echo "[s02] 인터페이스 계약과 배터리 노드"
  has_pkg amr_interfaces && ok "패키지 amr_interfaces" || { ng "amr_interfaces 없음" "cb (빌드) 후 source"; return; }
  ros2 interface show amr_interfaces/action/Charge >/dev/null 2>&1 && ok "액션 amr_interfaces/action/Charge" \
    || ng "Charge 액션 없음" "amr_interfaces/CMakeLists.txt 의 rosidl_generate_interfaces 확인"
  has_pkg amr_mission && ok "패키지 amr_mission" || { ng "amr_mission 없음" "cb (빌드) 후 source"; return; }
  local exe
  for exe in battery_sim battery_monitor charge_client; do
    ros2 pkg executables amr_mission 2>/dev/null | grep -q " $exe$" && ok "실행 파일 $exe" \
      || ng "실행 파일 $exe 없음" "amr_mission/setup.py 의 entry_points 확인"
  done
  run_pytest amr_mission
  has_pkg amr_safety && ok "패키지 amr_safety" || { ng "amr_safety 없음" "2회차 속도 명령 가드 실습, cb 후 source"; return; }
  has_exe amr_safety cmd_vel_guard && ok "실행 파일 cmd_vel_guard" || ng "cmd_vel_guard 없음" "amr_safety/setup.py 의 entry_points 확인"
  run_pytest amr_safety
}

# ---------------------------------------------------------------- 3회차
check_s03() {
  echo "[s03] 센서 처리와 TF (시뮬레이터 실행 중이어야 함)"
  if [ "$TARGET" != "s03" ]; then
    local p
    for p in amr_sensors_cpp amr_perception amr_bringup; do
      has_pkg "$p" && ok "패키지 $p" || ng "$p 없음" "cb (빌드) 후 source"
    done
    for exe in sensor_health scan_inspect imu_check; do
      has_exe amr_safety "$exe" && ok "실행 파일 $exe" || ng "실행 파일 $exe 없음" "amr_safety/setup.py 의 entry_points 확인"
    done
    info "실행 중 점검(센서 토픽, TF)은 s03 단독 점검에서만 한다"
    return
  fi
  local exe
  for exe in sensor_health scan_inspect imu_check; do
    has_exe amr_safety "$exe" && ok "실행 파일 $exe" || ng "실행 파일 $exe 없음" "amr_safety/setup.py 의 entry_points 확인"
  done
  [ -f "$WS/tools/sim_ctl.sh" ] && ok "tools/sim_ctl.sh (시뮬레이션 상황 주입)" || ng "tools/sim_ctl.sh 없음" "참조 소스에서 복사"
  local p
  for p in amr_sensors_cpp amr_perception amr_bringup; do
    has_pkg "$p" && ok "패키지 $p" || ng "$p 없음" "cb (빌드) 후 source"
  done
  ros2 interface show amr_interfaces/msg/ColorTarget >/dev/null 2>&1 && ok "메시지 ColorTarget" \
    || ng "ColorTarget 메시지 없음" "amr_interfaces 에 msg/ColorTarget.msg 추가 후 빌드"
  if ! has_topic /clock; then
    ng "시뮬레이터가 실행 중이 아님 (/clock 없음)" "T1 에서 ros2 launch amr_bringup tb3_sim.launch.py"
    return
  fi
  local t
  for t in /scan /odom /imu /camera/image_raw /tf; do
    recv_once "$t" 15 && ok "센서 토픽 $t 수신" || ng "$t 수신 안 됨" "브리지(parameter_bridge) 실행 확인, 3회차 문제 해결 표"
  done
  timeout 15 ros2 run tf2_ros tf2_echo odom base_scan 2>/dev/null | grep -q "Translation" \
    && ok "TF odom -> base_scan" || ng "TF odom -> base_scan 없음" "robot_state_publisher 실행 확인"
  if has_node /scan_monitor; then
    recv_once /front_distance 10 && ok "scan_monitor -> /front_distance" || ng "/front_distance 없음" "scan_monitor 로그 확인"
  else
    ng "scan_monitor 노드 없음" "ros2 launch amr_bringup sensors_check.launch.py"
  fi
  has_node /color_detector && ok "color_detector 노드" || ng "color_detector 노드 없음" "ros2 launch amr_bringup sensors_check.launch.py"
  if has_node /sensor_health; then
    recv_once /diagnostics 5 && ok "sensor_health -> /diagnostics" || ng "/diagnostics 없음" "sensor_health 로그 확인"
  else
    info "sensor_health 미실행 (실습 3-13 센서 상태 감시에서 실행)"
  fi
}

# ---------------------------------------------------------------- 4회차
check_s04() {
  echo "[s04] LiDAR SLAM 과 지도 품질"
  has_pkg amr_eval && ok "패키지 amr_eval" || { ng "amr_eval 없음" "cb (빌드) 후 source"; return; }
  local exe
  for exe in map_stats map_iou map_defects; do
    has_exe amr_eval "$exe" && ok "실행 파일 $exe" || ng "실행 파일 $exe 없음" "amr_eval/setup.py 의 entry_points 확인"
  done
  run_pytest amr_eval
  [ -f "$(share amr_bringup)/config/slam_params.yaml" ] && ok "SLAM 설정 slam_params.yaml" \
    || ng "slam_params.yaml 없음" "amr_bringup/config/ 에 복사하고 CMakeLists.txt 의 install 에 config 추가"
  [ -f "$HOME/amr_data/maps/tb3_world_gt.yaml" ] && ok "Ground Truth 지도 ~/amr_data/maps/tb3_world_gt.yaml" \
    || ng "GT 지도 없음" "대체 자료(amr_data)를 홈 폴더에 푼다 (1회차 실습 1-5)"
  [ -f "$HOME/maps/tb3_world.yaml" ] && ok "SLAM 지도 ~/maps/tb3_world.yaml" \
    || ng "SLAM 지도 없음" "실습 4-4 의 map_saver_cli 실행"
  if [ -f "$HOME/results/kpi_map_iou.csv" ]; then
    ok "KPI 기록 ~/results/kpi_map_iou.csv (마지막 IoU $(csv_last "$HOME/results/kpi_map_iou.csv" iou))"
  else
    ng "지도 IoU 기록 없음" "실습 4-7 의 ros2 run amr_eval map_iou 실행"
  fi
  [ -f "$HOME/results/kpi_map_defects.csv" ] && ok "지도 결함 기록 (마지막 판정 $(csv_last "$HOME/results/kpi_map_defects.csv" result))" \
    || ng "지도 결함 기록 없음" "지도 결함 검사 실습의 ros2 run amr_eval map_defects 실행"
}

# ---------------------------------------------------------------- 5회차
check_s05() {
  echo "[s05] Vision SLAM 과 시맨틱 지도"
  local m
  for m in SemanticObject SemanticObjectArray; do
    ros2 interface show "amr_interfaces/msg/$m" >/dev/null 2>&1 && ok "메시지 $m" \
      || ng "$m 메시지 없음" "amr_interfaces 에 msg/$m.msg 추가 후 빌드"
  done
  has_exe amr_perception semantic_mapper && ok "실행 파일 semantic_mapper" \
    || ng "semantic_mapper 없음" "amr_perception/setup.py 의 entry_points 확인"
  has_exe amr_perception semantic_diff && ok "실행 파일 semantic_diff" \
    || ng "semantic_diff 없음" "amr_perception/setup.py 의 entry_points 확인"
  run_pytest amr_perception
  [ -f "$(share amr_bringup)/launch/semantic_mapping.launch.py" ] && ok "실행 구성 semantic_mapping.launch.py" \
    || ng "semantic_mapping.launch.py 없음" "amr_bringup/launch/ 에 작성 후 빌드"
  local f="$HOME/maps/semantic_map.yaml" n
  if [ -f "$f" ]; then
    n=$(python3 -c "import yaml,sys; print(len(yaml.safe_load(open(sys.argv[1]))['objects']))" "$f" 2>/dev/null)
    [ "${n:-0}" -ge 1 ] && ok "시맨틱 지도 $f (물체 ${n}개)" || ng "시맨틱 지도에 물체 없음" "실습 5-7 을 다시 실행"
  else
    ng "시맨틱 지도 없음" "실습 5-7 의 ros2 service call /semantic_map/save"
  fi
  [ -f "$HOME/maps/rtabmap_s05.db" ] && ok "RTAB-Map 데이터베이스 ~/maps/rtabmap_s05.db" \
    || info "RTAB-Map 데이터베이스 없음 (실습 5-2 를 하면 생긴다)"
  [ -f "$HOME/results/semantic_diff.csv" ] && ok "시맨틱 변화 감지 기록 ~/results/semantic_diff.csv" \
    || ng "시맨틱 변화 감지 기록 없음" "변화 감지 실습의 ros2 run amr_perception semantic_diff 실행"
}

# ---------------------------------------------------------------- 6회차
check_s06() {
  echo "[s06] 창고 월드와 로봇 구성"
  local f
  for f in worlds/warehouse.sdf launch/warehouse_sim.launch.py launch/robot_sdf.py config/world_bridge.yaml; do
    [ -f "$(share amr_bringup)/$f" ] && ok "amr_bringup/$f" || ng "amr_bringup/$f 없음" "파일 복사 후 CMakeLists.txt 의 install 확인, 빌드"
  done
  has_exe amr_eval gt_from_sdf && ok "실행 파일 gt_from_sdf" || ng "gt_from_sdf 없음" "amr_eval/setup.py 의 entry_points 확인"
  has_exe amr_eval odom_drift && ok "실행 파일 odom_drift" || ng "odom_drift 없음" "amr_eval/setup.py 의 entry_points 확인"
  [ -f "$(share amr_bringup)/config/warehouse_objects.yaml" ] && ok "amr_bringup/config/warehouse_objects.yaml" \
    || ng "warehouse_objects.yaml 없음" "파일 복사 후 빌드"
  [ -f "$HOME/results/kpi_odom_drift.csv" ] && ok "오도메트리 드리프트 기록 (마지막 $(csv_last "$HOME/results/kpi_odom_drift.csv" drift_pct) %)" \
    || ng "오도메트리 드리프트 기록 없음" "드리프트 측정 실습의 ros2 run amr_eval odom_drift 실행"
  [ -f "$HOME/maps/warehouse_gt.yaml" ] && ok "창고 GT 지도 ~/maps/warehouse_gt.yaml" \
    || ng "창고 GT 지도 없음" "실습 6-5 의 gt_from_sdf 실행"
  [ -f "$HOME/maps/warehouse.yaml" ] && ok "창고 지도 ~/maps/warehouse.yaml" \
    || ng "창고 지도 없음" "실습 6-6 (또는 기준 지도 복사: cp ~/amr_data/maps/warehouse.* ~/maps/)"
  if grep -q warehouse "$HOME/results/kpi_map_iou.csv" 2>/dev/null; then
    ok "창고 지도 IoU 기록 (label 에 warehouse 포함)"
  else
    ng "창고 지도 IoU 기록 없음" "실습 6-6 의 map_iou 를 --label warehouse... 로 실행"
  fi
  if has_topic /clock; then
    if has_topic /ground_truth; then
      recv_once /ground_truth 10 && ok "Ground Truth /ground_truth 수신" || ng "/ground_truth 수신 안 됨" "브리지 로그 확인"
    elif has_topic /robot1/ground_truth; then
      recv_once /robot1/ground_truth 10 && ok "Ground Truth /robot1/ground_truth 수신" || ng "/robot1/ground_truth 수신 안 됨" "브리지 로그 확인"
    fi
  else
    info "시뮬레이터 미실행: Ground Truth 점검 생략"
  fi
}

# ---------------------------------------------------------------- 7회차
check_s07() {
  echo "[s07] Nav2 자율주행과 위치 추정 평가"
  has_pkg amr_nav && ok "패키지 amr_nav" || { ng "amr_nav 없음" "cb (빌드) 후 source"; return; }
  local exe f
  for exe in goto patrol check_places; do
    has_exe amr_nav "$exe" && ok "실행 파일 $exe" || ng "실행 파일 $exe 없음" "amr_nav/setup.py 의 entry_points 확인"
  done
  has_exe amr_eval loc_error && ok "실행 파일 loc_error" || ng "loc_error 없음" "amr_eval/setup.py 의 entry_points 확인"
  has_exe amr_nav loc_monitor && ok "실행 파일 loc_monitor" || ng "loc_monitor 없음" "amr_nav/setup.py 의 entry_points 확인"
  run_pytest amr_nav
  for f in config/nav2_params.yaml config/places.yaml launch/amr_system.launch.py; do
    [ -f "$(share amr_bringup)/$f" ] && ok "amr_bringup/$f" || ng "amr_bringup/$f 없음" "파일 작성 후 빌드"
  done
  if [ -f "$HOME/maps/warehouse.yaml" ]; then
    ros2 run amr_nav check_places --map "$HOME/maps/warehouse.yaml" >/tmp/sc_places.log 2>&1 \
      && ok "장소 검증 통과 (지도 밖·장애물 칸·여유 0.30 m 미만 없음)" || ng "장소 검증 실패" "cat /tmp/sc_places.log 후 places.yaml 수정"
  fi
  if [ -f "$HOME/results/kpi_localization.csv" ]; then
    ok "KPI 기록 ~/results/kpi_localization.csv (마지막 평균 오차 $(csv_last "$HOME/results/kpi_localization.csv" mean_err_m) m)"
  else
    ng "위치 추정 오차 기록 없음" "실습 7-8 의 loc_error 실행 후 Ctrl+C"
  fi
  if has_node /bt_navigator; then
    bash "$WS/tools/nav2_check.sh" >/tmp/sc_nav2.log 2>&1 && ok "Nav2 실행 상태 (tools/nav2_check.sh)" \
      || ng "Nav2 실행 상태 이상" "bash ~/amr_ws/tools/nav2_check.sh"
  else
    info "Nav2 미실행: 실행 상태 점검 생략"
  fi
}

# ---------------------------------------------------------------- 8회차
check_s08() {
  echo "[s08] 경로 계획: C++ A* 와 Nav2 플래너 플러그인"
  has_pkg amr_nav_cpp && ok "패키지 amr_nav_cpp" || { ng "amr_nav_cpp 없음" "cb (빌드) 후 source"; return; }
  [ -f "$(share amr_nav_cpp)/astar_plugin.xml" ] && ok "플러그인 설명 파일 astar_plugin.xml" \
    || ng "astar_plugin.xml 설치 안 됨" "CMakeLists.txt 의 install(FILES astar_plugin.xml ...) 확인"
  ros2 pkg prefix amr_nav_cpp >/dev/null 2>&1 && [ -f "$(ros2 pkg prefix amr_nav_cpp)/lib/libamr_astar_planner.so" ] \
    && ok "플러그인 라이브러리 libamr_astar_planner.so" || ng "플러그인 라이브러리 없음" "빌드 로그 확인 (colcon build --packages-select amr_nav_cpp)"
  if [ -x "$WS/build/amr_nav_cpp/test_astar" ]; then
    "$WS/build/amr_nav_cpp/test_astar" >/tmp/sc_astar.log 2>&1 && ok "A* 단위 테스트 (gtest)" || ng "A* 단위 테스트 실패" "cat /tmp/sc_astar.log"
  else
    ng "A* 테스트 실행 파일 없음" "cb 후 colcon test --packages-select amr_nav_cpp"
  fi
  [ -f "$(share amr_bringup)/config/nav2_params_astar.yaml" ] && ok "amr_bringup/config/nav2_params_astar.yaml" \
    || ng "nav2_params_astar.yaml 없음" "파일 복사 후 빌드"
  if [ -f "$HOME/maps/warehouse.yaml" ]; then
    ros2 run amr_nav_cpp astar_map_tool "$HOME/maps/warehouse.yaml" 0.0 0.0 6.6 2.9 >/tmp/sc_astar_map.log 2>&1 \
      && ok "오프라인 A* 계획 도크 1 -> 통로 A 동쪽 ($(grep -o '길이 [0-9.]* m' /tmp/sc_astar_map.log))" \
      || ng "오프라인 A* 계획 실패" "cat /tmp/sc_astar_map.log"
  fi
  if has_node /planner_server; then
    ros2 param get /planner_server GridBased.plugin 2>/dev/null | grep -q AStarPlanner \
      && ok "planner_server 가 AStarPlanner 사용 중" || info "planner_server 가 다른 플래너 사용 중 (params:=nav2_params_astar.yaml 로 실행)"
  fi
}

# ---------------------------------------------------------------- 9회차
check_s09() {
  echo "[s09] 주행 튜닝과 성능 평가"
  local exe f n
  for exe in benchmark bench_report; do
    has_exe amr_nav "$exe" && ok "실행 파일 $exe" || ng "실행 파일 $exe 없음" "amr_nav/setup.py 의 entry_points 확인"
  done
  run_pytest amr_nav
  for f in nav2_params_tuned.yaml nav2_params_rpp.yaml; do
    [ -f "$(share amr_bringup)/config/$f" ] && ok "amr_bringup/config/$f" || ng "$f 없음" "파일 복사 후 빌드"
  done
  [ -f "$WS/tools/incident_snapshot.sh" ] && ok "tools/incident_snapshot.sh" || ng "incident_snapshot.sh 없음" "참조 소스에서 복사"
  if [ -f "$HOME/results/kpi_nav.csv" ]; then
    n=$(python3 -c "import csv,sys; print(len({r['label'] for r in csv.DictReader(open(sys.argv[1]))}))" "$HOME/results/kpi_nav.csv")
    [ "${n:-0}" -ge 2 ] && ok "벤치마크 기록 ~/results/kpi_nav.csv (조건 ${n}개)" \
      || ng "벤치마크 조건이 ${n}개" "실습 9 의 조건 비교 (label 을 바꿔 2개 이상)"
  else
    ng "벤치마크 기록 없음" "ros2 run amr_nav benchmark --label ..."
  fi
}

# ---------------------------------------------------------------- 10회차
check_s10() {
  echo "[s10] Task Planning 과 임무 관리"
  ros2 interface show amr_interfaces/action/ExecuteMission >/dev/null 2>&1 && ok "액션 ExecuteMission" \
    || ng "ExecuteMission 액션 없음" "amr_interfaces 에 action/ExecuteMission.action 추가 후 빌드"
  has_exe amr_mission mission_executor && ok "실행 파일 mission_executor" || ng "mission_executor 없음" "amr_mission/setup.py 확인"
  has_exe amr_nav zone_mask && ok "실행 파일 zone_mask" || ng "zone_mask 없음" "amr_nav/setup.py 확인"
  run_pytest amr_mission
  local f
  for f in config/warehouse_layout.yaml config/nav2_params_filters.yaml launch/costmap_filters.launch.py; do
    [ -f "$(share amr_bringup)/$f" ] && ok "amr_bringup/$f" || ng "amr_bringup/$f 없음" "파일 복사 후 빌드"
  done
  [ -f "$(share amr_mission)/missions/aisle_patrol.yaml" ] && ok "임무 파일 설치 (share/amr_mission/missions)" \
    || ng "임무 파일 설치 안 됨" "amr_mission/setup.py 의 data_files 에 missions 추가"
  [ -f "$HOME/maps/keepout_mask.yaml" ] && ok "금지·감속 마스크 ~/maps/keepout_mask.yaml" \
    || ng "마스크 없음" "ros2 run amr_nav zone_mask --map ~/maps/warehouse.yaml --out ~/maps"
  [ -f "$HOME/results/mission_events.csv" ] && ok "임무 이벤트 기록 ~/results/mission_events.csv" \
    || ng "임무 이벤트 기록 없음" "실습 10 의 임무 실행"
}

# ---------------------------------------------------------------- 11회차
check_s11() {
  echo "[s11] 실무 예제 1: 순찰·점검 AMR"
  has_exe amr_eval mission_report && ok "실행 파일 mission_report" || ng "mission_report 없음" "amr_eval/setup.py 확인"
  [ -f "$WS/tools/fault_scenarios.sh" ] && ok "tools/fault_scenarios.sh" || ng "fault_scenarios.sh 없음" "참조 소스에서 복사"
  [ -f "$HOME/results/m1_report.md" ] && ok "운영 리포트 ~/results/m1_report.md" || ng "운영 리포트 없음" "ros2 run amr_eval mission_report --all --label m1"
  if [ -f "$HOME/results/kpi_mission.csv" ]; then
    ok "KPI 기록 ~/results/kpi_mission.csv (마지막 작업 완료율 $(csv_last "$HOME/results/kpi_mission.csv" completion_rate))"
  else
    ng "임무 KPI 기록 없음" "ros2 run amr_eval mission_report"
  fi
  git -C "$WS" rev-parse -q --verify refs/tags/M1 >/dev/null && ok "git 태그 M1" || ng "git 태그 M1 없음" "git tag M1"
}

# ---------------------------------------------------------------- 12회차
check_s12() {
  echo "[s12] 경량 Fleet Manager"
  local m exe
  for m in msg/RobotStatus msg/FleetState srv/SubmitTask srv/ReserveZone; do
    ros2 interface show "amr_interfaces/$m" >/dev/null 2>&1 && ok "인터페이스 $m" || ng "$m 없음" "amr_interfaces 에 추가 후 빌드"
  done
  has_pkg amr_fleet && ok "패키지 amr_fleet" || { ng "amr_fleet 없음" "cb (빌드) 후 source"; return; }
  for exe in fleet_manager fleet_api vda5050_demo; do
    has_exe amr_fleet "$exe" && ok "실행 파일 $exe" || ng "실행 파일 $exe 없음" "amr_fleet/setup.py 확인"
  done
  python3 -c "import fastapi, uvicorn" 2>/dev/null && ok "FastAPI, uvicorn" || ng "FastAPI 없음" "sudo apt install python3-fastapi python3-uvicorn"
  run_pytest amr_fleet
  [ -f "$(share amr_bringup)/launch/fleet_sim.launch.py" ] && ok "amr_bringup/launch/fleet_sim.launch.py" || ng "fleet_sim.launch.py 없음" "파일 복사 후 빌드"
  [ -f "$HOME/results/fleet_events.csv" ] && ok "플릿 이벤트 기록 ~/results/fleet_events.csv" || ng "플릿 이벤트 기록 없음" "fleet_manager 실행"
  if has_node /fleet_manager; then
    recv_once /fleet/state_json 5 && ok "/fleet/state_json 수신" || ng "/fleet/state_json 없음" "fleet_manager 로그 확인"
  fi
}

# ---------------------------------------------------------------- 13회차
check_s13() {
  echo "[s13] LLM AI Agent"
  ros2 interface show amr_interfaces/srv/AgentCommand >/dev/null 2>&1 && ok "서비스 AgentCommand" || ng "AgentCommand 없음" "amr_interfaces 에 추가 후 빌드"
  has_pkg amr_agent && ok "패키지 amr_agent" || { ng "amr_agent 없음" "cb (빌드) 후 source"; return; }
  local exe
  for exe in agent_cli agent_node agent_eval; do
    has_exe amr_agent "$exe" && ok "실행 파일 $exe" || ng "실행 파일 $exe 없음" "amr_agent/setup.py 확인"
  done
  [ -f "$(share amr_agent)/eval/instructions.yaml" ] && ok "평가 세트 설치 (share/amr_agent/eval)" || ng "평가 세트 설치 안 됨" "setup.py data_files 확인"
  run_pytest amr_agent
  if [ -f "$HOME/results/agent_eval_mock.csv" ]; then
    ok "평가 기록 ~/results/agent_eval_mock.csv"
  else
    ng "에이전트 평가 기록 없음" "ros2 run amr_agent agent_eval --llm mock"
  fi
}

# ---------------------------------------------------------------- 14회차
check_s14() {
  echo "[s14] 실무 예제 2: 자연어 지시 AMR 플릿"
  local exe
  for exe in event_bridge e2e_run; do
    has_exe amr_agent "$exe" && ok "실행 파일 $exe" || ng "실행 파일 $exe 없음" "amr_agent/setup.py 확인"
  done
  has_exe amr_eval kpi_report && ok "실행 파일 kpi_report" || ng "kpi_report 없음" "amr_eval/setup.py 확인"
  run_pytest amr_eval
  [ -f "$HOME/results/kpi_e2e.csv" ] && ok "E2E 지연 기록 ~/results/kpi_e2e.csv" || ng "E2E 지연 기록 없음" "ros2 run amr_agent e2e_run --label m2"
  if [ -f "$HOME/results/kpi_report.md" ]; then
    local miss
    miss=$(grep -c "측정 안 함" "$HOME/results/kpi_report.md")
    [ "$miss" -eq 0 ] && ok "KPI 리포트 ~/results/kpi_report.md (모든 KPI 측정)" \
      || ng "KPI 리포트에 측정 안 한 항목 ${miss}개" "리포트의 '근거 기록' 열을 보고 해당 회차 측정 실습을 한 뒤 kpi_report 다시 실행"
  else
    ng "KPI 리포트 없음" "ros2 run amr_eval kpi_report"
  fi
  git -C "$WS" rev-parse -q --verify refs/tags/M2 >/dev/null && ok "git 태그 M2" || ng "git 태그 M2 없음" "git tag M2"
}

# ---------------------------------------------------------------- 실행부
STAGES=(s01 s02 s03 s04 s05 s06 s07 s08 s09 s10 s11 s12 s13 s14)
TARGET=${1:-s01}
if [[ ! " ${STAGES[*]} " =~ " ${TARGET} " ]]; then
  echo "사용법: $0 {${STAGES[*]}}"; exit 2
fi
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
for s in "${STAGES[@]}"; do
  "check_$s"
  [ "$s" = "$TARGET" ] && break
done
echo "--------------------------------"
echo "통과 ${PASS}개, 실패 ${FAIL}개"
if [ "$FAIL" -eq 0 ]; then echo "점검 통과: ${TARGET}"; else echo "실패 항목의 조치를 하고 다시 실행한다."; fi
exit "$FAIL"
