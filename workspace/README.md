# amr_ws — AMR AI Agent 시스템

스마트 물류창고 순찰·점검 AMR 플릿을 ROS 2 Jazzy + Gazebo Harmonic 위에서 단계적으로 완성하는 작업 공간.

## 구성

| 폴더 | 내용 |
|---|---|
| `setup/` | 설치 스크립트 (ROS 2 Jazzy, 과정 패키지, 셸 설정, Gazebo 모델 오프라인 캐시) |
| `tools/` | `system_check.sh` (회차별 통합 점검), `nav2_check.sh` (Nav2 실행 상태 점검, 7회차~), `catchup.sh` (참조 소스의 회차 시점 코드 가져오기), `ros_env_check.sh` (통신 환경 진단, 1회차), `sim_ctl.sh` (시뮬레이션 상황 주입, 3회차~), `make_bad_map.py` (학습용 결함 지도, 4회차), `incident_snapshot.sh` (장애 기록, 9회차~), `fault_scenarios.sh` (실무 예제 1 고장 시나리오, 11회차) |
| `docs/` | 시스템 구조와 인터페이스 계약 |
| `src/` | ROS 2 패키지 |

## 빌드와 점검

```bash
cd ~/amr_ws
colcon build --symlink-install
source install/setup.bash
bash tools/system_check.sh s07      # 진행한 회차까지
```

## 회차 기록

회차를 마칠 때 `git tag sNN`, 실무 예제를 마칠 때 `M1`, `M2` 를 붙인다.
