# amr_ws — AMR AI Agent 시스템

스마트 물류창고 순찰·점검 AMR 플릿을 ROS 2 Jazzy + Gazebo Harmonic 위에 Phase 단위로 쌓아 올린 작업 공간.

## 구성

| 폴더 | 내용 |
|---|---|
| `setup/` | 설치 스크립트 (ROS 2 Jazzy, 필수 패키지, 셸 설정, Gazebo 모델 오프라인 캐시) |
| `tools/` | `system_check.sh` (Phase별 통합 점검), `nav2_check.sh` (Nav2 실행 상태 점검, Phase 07~), `catchup.sh` (참조 소스의 Phase 시점 코드 가져오기), `ros_env_check.sh` (통신 환경 진단, Phase 01), `sim_ctl.sh` (시뮬레이션 상황 주입, Phase 03~), `make_bad_map.py` (시험용 결함 지도, Phase 04), `incident_snapshot.sh` (장애 기록, Phase 09~), `fault_scenarios.sh` (적용 시나리오 ① 고장 주입, Phase 11) |
| `docs/` | 시스템 구조와 인터페이스 계약 |
| `src/` | ROS 2 패키지 |

## 빌드와 점검

```bash
cd ~/amr_ws
colcon build --symlink-install
source install/setup.bash
bash tools/system_check.sh s07      # 진행한 Phase까지
```

## 단계 기록

단계를 마칠 때 `git tag sNN`, 실무 예제를 마칠 때 `M1`, `M2` 를 붙인다.
