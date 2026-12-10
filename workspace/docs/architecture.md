# AMR AI Agent 시스템 구조

Phase가 진행되며 이 표의 해당 행을 채워 왔다. `[x]` 는 완료된 Phase.

| 계층 | 패키지 | 역할 | 진행 |
|---|---|---|---|
| L6 AI Agent | `amr_agent` | 자연어 지시 → 도구 호출, 안전 계층, 평가 세트, 인식-플릿 연동 | [x] 13, [x] 14 |
| L5 Fleet | `amr_fleet` | 작업 할당, 공유 구역 예약, 교착 탐지, 엘리베이터, 관제 API | [x] 12, [x] 14 |
| L4 Mission | `amr_mission` | 배터리·충전, 임무 상태 기계, 통로 점검, 실패 복구 | [x] 02, [x] 10, [x] 11 |
| L3 Navigation | `amr_nav`, `amr_nav_cpp` | Nav2 목표·경유점, 위치 추정 감시, A* 플러그인, 벤치마크, 경로 그래프 | [x] 07, [x] 08, [x] 09, [x] 10 |
| L2 Map & Perception | `amr_sensors_cpp`, `amr_perception` | 스캔 처리, 색상 검출, TF, 지도, 시맨틱 지도·변화 감지 | [x] 03, [x] 04, [x] 05, [x] 06 |
| L1 Simulation | `amr_bringup` | 시뮬레이션 실행, 창고 월드, 로봇 1~2대, Nav2 설정, 레이아웃 | [x] 03, [x] 06, [x] 07, [x] 10, [x] 12 |
| 안전·감시 | `amr_safety` | 속도 명령 가드, 센서 상태 감시, 스캔 품질 | [x] 02, [x] 03 |
| 공통 계약 | `amr_interfaces` | 메시지·서비스·액션 정의 | [x] 02, [x] 03, [x] 05, [x] 10, [x] 12, [x] 13 |
| 평가 | `amr_eval` | KPI 측정 (지도, 위치 추정, 드리프트, 임무, 리포트) | [x] 04, [x] 06, [x] 07, [x] 09, [x] 11, [x] 14 |
| 통합 점검 | `tools/` | Phase별 점검 누적, 통신 진단, 상황 주입, 장애 기록 | [x] 01, [x] 02, [x] 03, [x] 04, [x] 05, [x] 06, [x] 07, [x] 08, [x] 09, [x] 10, [x] 11, [x] 12, [x] 13, [x] 14 |

## 인터페이스 계약 (누적)

| 이름 | 종류 | 정의 Phase | 생산자 → 소비자 |
|---|---|---|---|
| `battery_state` (`sensor_msgs/BatteryState`) | 토픽 (TRANSIENT_LOCAL) | 02 | battery_sim → battery_monitor, 임무 관리자(10), Fleet(12) |
| `battery_low` (`std_msgs/Bool`) | 토픽 (TRANSIENT_LOCAL) | 02 | battery_monitor → 임무 관리자(10) |
| `battery/reset` (`std_srvs/Trigger`) | 서비스 | 02 | 운영자 → battery_sim |
| `battery/charge` (`amr_interfaces/action/Charge`) | 액션 | 02 | 임무 관리자(10), Fleet(12) → battery_sim |
| `cmd_vel_in` → `cmd_vel` (`TwistStamped`), `estop` (`Bool`) | 토픽 | 02 | 조종·상위 시스템 → cmd_vel_guard → 로봇 |
| `front_distance` (`std_msgs/Float32`), `obstacle_near` (`std_msgs/Bool`) | 토픽 | 03 | scan_monitor → 임무 관리자(10) |
| `color_target` (`amr_interfaces/msg/ColorTarget`) | 토픽 | 03 | color_detector → semantic_mapper(5) |
| `/diagnostics` (`diagnostic_msgs/DiagnosticArray`), `sensors_ok` (`Bool`) | 토픽 | 03 | sensor_health, loc_monitor(7) → 관제, 진단(13) |
| 지도 파일 `.pgm` + `.yaml` (`~/maps/`) | 파일 | 04 | SLAM → Nav2(7), amr_eval, 장소 검증(7), A*(8), 마스크(10) |
| KPI 기록 `~/results/*.csv` | 파일 | 04 | amr_eval 각 도구 → KPI 리포트(14) |
| `semantic_objects` (`amr_interfaces/msg/SemanticObjectArray`) | 토픽 (TRANSIENT_LOCAL) | 05 | semantic_mapper → RViz, event_bridge(14) |
| `semantic_map/save` (`std_srvs/Trigger`), `semantic_map.yaml` | 서비스, 파일 | 05 | semantic_mapper → 변화 감지(5), 리포트(11), 에이전트(13) |
| `ground_truth` (`nav_msgs/Odometry`, frame `world`) | 토픽 | 06 | 시뮬레이터 → loc_error(7), odom_drift(6), benchmark(9) |
| `places.yaml` (장소 이름 → 지도 자세) | 파일 | 07 | amr_nav → 임무(10, 11), Fleet(12), 에이전트(13) |
| `navigate_to_pose`, `navigate_through_poses` (`nav2_msgs/action`) | 액션 | 07 | amr_nav, 임무(10), Fleet(12) → Nav2 |
| `localization/status` (`String`), `localization_ok` (`Bool`) | 토픽 | 07 | loc_monitor → 임무 관리자(10) |
| `amr_nav_cpp::AStarPlanner` (`nav2_core::GlobalPlanner`) | 플러그인 | 08 | planner_server ← nav2_params_astar.yaml |
| `warehouse_layout.yaml` (별칭, 경로 그래프, 구역) | 파일 | 10 | route_core → 임무(10), Fleet(12), 에이전트(13), 마스크(10) |
| `keepout_filter_info`, `speed_filter_info`, `speed_limit` | 토픽 | 10 | costmap_filters → Nav2 코스트맵·컨트롤러 |
| `execute_mission` (`amr_interfaces/action/ExecuteMission`) | 액션 | 10 | 사람·Fleet → mission_executor |
| `mission/events` (`String` JSON), `mission_events.csv` | 토픽, 파일 | 10 | mission_executor → 리포트(11), KPI(14) |
| `/fleet/submit_task`, `/fleet/cancel_task`, `/fleet/reserve_zone` | 서비스 | 12 | 관제 API·에이전트 → fleet_manager |
| `/fleet/state` (`FleetState`), `/fleet/state_json`, `/fleet/events`, `/fleet/inject` | 토픽 | 12 | fleet_manager ↔ 관제 API, 에이전트, event_bridge |
| 관제 REST API (`http://localhost:8080`) | HTTP | 12 | fleet_api → 대시보드, 에이전트(13), E2E(14) |
| `/agent/command` (`amr_interfaces/srv/AgentCommand`) | 서비스 | 13 | 작업자 → agent_node |
