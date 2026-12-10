# AMR AI Agent 개인 프로젝트

물류창고에서 **작업자가 말로 지시하면 여러 대의 자율주행 로봇(AMR)이 나눠서 수행하는 시스템**을 ROS 2 Jazzy 위에 6개 계층으로 직접 설계해 만든 개인 프로젝트다.

프로젝트 문서: [https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/)

---

## 만든 것

물류·제조 현장의 AMR은 보통 두 지점에서 막힌다. 하나는 센서 데이터가 지도가 되고, 지도가 경로가 되고, 그 경로가 여러 대의 로봇에 나뉘는 **연결 부분**이고, 다른 하나는 사람의 요구를 로봇이 실행할 수 있는 **작업으로 바꾸는 부분**이다. 이 두 지점을 모두 통과하는 시스템을 한 흐름으로 만들었다.

결과물은 창고 통로를 순회하며 적치물을 찾는 AMR 플릿이다. 작업자가 `"B 통로 점검하고 빨간 팔레트 위치 알려줘"` 처럼 지시하면,

```
자연어 지시 → LLM Agent(작업 명세 변환) → 안전 계층(실행 가능 판정)
           → Fleet Manager(작업 할당·공유 구역 예약) → AMR(Nav2 주행·임무 수행) → 결과 보고
```

순서로 실행된다. LLM은 "어떤 도구를 어떤 인자로" 만 정하고, 실행 여부는 코드가 판정하는 3단계 안전 계층을 두었다.

| 시나리오 | 완성 Phase | 내용 |
|---|:--:|---|
| ① 순찰·점검 AMR | 11 | AMR 1대가 정해진 지점을 돌며 통로 폭을 재서 적치물을 찾는다. 출입 금지 구역을 피하고, 배터리가 떨어지면 충전 후 임무를 이어 가며, 막힌 지점은 건너뛰고 보고한다 |
| ② 자연어 지시 AMR 플릿 | 14 | AMR 2대를 Fleet Manager 가 운영한다. 작업자가 자연어로 지시하면 AI Agent 가 작업으로 바꿔 실행하고 결과를 보고한다 |

## 시스템 아키텍처

계층끼리는 `amr_interfaces` 에 정의한 메시지·서비스·액션으로만 연결한다. 그래서 아래 계층을 바꿔도(시뮬레이터 로봇 → 모의 로봇 → 실제 로봇) 위 계층 코드는 그대로 쓸 수 있다.

| 계층 | 하는 일 | 패키지 |
|---|---|---|
| **L6 AI Agent** | 자연어 지시를 작업 명세로 바꾸고, 안전 검사를 거쳐 도구를 호출 | `amr_agent` |
| **L5 Fleet Manager** | 작업을 로봇에 할당하고, 통로·엘리베이터 같은 공유 구역 진입을 예약으로 제어 | `amr_fleet` |
| **L4 Mission** | 로봇 한 대의 임무(순찰, 점검, 충전 복귀)를 상태 기계로 실행하고 실패를 복구 | `amr_mission` |
| **L3 Navigation** | Nav2 로 목표까지 주행. 전역 경로 계획은 직접 만든 C++ A\* 플러그인 | `amr_nav`, `amr_nav_cpp` |
| **L2 Map & Perception** | 센서를 처리하고, 지도와 시맨틱 지도(물체 위치)를 생성 | `amr_sensors_cpp`, `amr_perception` |
| **L1 Simulation** | 창고 월드와 로봇을 시뮬레이션하고 실행 구성을 관리 | `amr_bringup` |
| 공통 | 계층 간 계약, KPI 측정, 통합 점검 | `amr_interfaces`, `amr_eval`, `tools/` |

## 평가 지표

기능을 만든 Phase에서 그 기능의 측정 도구와 진단 도구를 함께 구현했고, Phase 14에서 하나의 리포트(`results/kpi_report.md`)로 모인다.

| 평가 영역 | KPI | 산출 방법 | 측정 Phase |
|---|---|---|:--:|
| SLAM | 지도 IoU | Ground Truth 지도와 생성 지도 비교 | 4, 6 |
| Localization | 위치 추정 오차 | 추정 Pose 와 시뮬레이터 Ground Truth 차이 | 7 |
| Navigation | 주행 성공률 | 성공한 Goal / 전체 Goal | 9 |
| Navigation | 경로 효율 | 기준 최단거리 / 실제 이동거리 | 9 |
| Task | 작업 완료율 | 완료 Task / 제출 Task | 11, 14 |
| Fleet | 공유 구역 진입 충돌 | 동일 구역 중복 예약 또는 진입 횟수 | 12, 14 |
| Agent | 명령 해석 정확도 | 정답 작업 명세와 일치한 요청 비율 | 13, 14 |
| Agent | 잘못된 명령 거부율 | 부적합 요청 중 실행 차단 비율 | 13, 14 |
| Reliability | 실패 복구율 | 복구 성공 / 복구 가능 실패 | 10, 11, 14 |
| System | End-to-End Latency | 명령 수신부터 작업 완료까지 걸린 시간 | 14 |

## 기술 스택

| 영역 | 내용 |
|---|---|
| **ROS 2 Jazzy** | 노드·토픽·서비스·액션·파라미터·QoS·launch, 커스텀 msg/srv/action 정의 |
| **센서 처리** | LiDAR·카메라·IMU·오도메트리 처리, TF2 좌표 변환, 센서 상태 감시 |
| **SLAM** | slam_toolbox(LiDAR), RTAB-Map(Vision), Semantic Mapping, 지도 품질 평가(IoU·결함 검사) |
| **자율주행** | Nav2, AMCL 위치 추정과 오차 측정, costmap filters(금지·감속 구역), 플래너·컨트롤러 튜닝 |
| **경로 계획 (C++)** | A\* 라이브러리, Nav2 전역 플래너 플러그인, 인플레이션, 오프라인 계획 도구 |
| **시뮬레이션** | Gazebo Harmonic 창고 월드, 다중 로봇 구성, 오도메트리 드리프트 재현 |
| **임무·플릿** | 임무 상태 기계와 실행기, 배터리·충전 액션, 작업 할당, 공유 구역 예약, 교착 탐지 |
| **LLM Agent** | 자연어 지시 → 도구 호출 설계, 안전 계층, Mock LLM, 평가 세트, E2E 지연 측정 |
| **평가** | 주행 벤치마크, 위치 추정 오차, 임무·플릿·에이전트 KPI 리포트 |
| **개발 환경** | WSL2 Ubuntu 24.04, colcon, Python 3.12, C++17, pytest / gtest |

## 개발 단계

단계가 각각 따로 끝나지 않고, 앞 단계에서 만든 것 위에 다음 것이 얹히는 구조다. Phase 01에서 만든 작업 공간 위에 통신·센서·지도·주행·임무·플릿·에이전트가 차례로 올라간다. 각 Phase 문서에는 설계 배경, 구현 과정, 결과 정리가 함께 들어 있다.

| Phase | 구현 내용 |
|:--:|---|
| 01 | [AMR 기초, 시스템 구조, 개발 환경](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s01.html) |
| 02 | [ROS 2 통신과 인터페이스 계약](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s02.html) |
| 03 | [센서 데이터 처리와 TF2](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s03.html) |
| 04 | [LiDAR SLAM 과 지도 품질](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s04.html) |
| 05 | [Vision SLAM 과 Semantic Mapping](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s05.html) |
| 06 | [Gazebo 창고 월드와 로봇 구성](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s06.html) |
| 07 | [Nav2 자율주행과 위치 추정 평가](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s07.html) |
| 08 | [경로 계획: C++ A\* 와 Nav2 플래너 플러그인](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s08.html) |
| 09 | [주행 튜닝과 성능 평가](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s09.html) |
| 10 | [Task Planning 과 임무 관리](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s10.html) |
| 11 | [실무 예제 ① 순찰·점검 AMR](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s11.html) |
| 12 | [경량 Fleet Manager](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s12.html) |
| 13 | [LLM AI Agent](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s13.html) |
| 14 | [실무 예제 ② 자연어 지시 AMR 플릿](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s14.html) |

설치와 문제 해결은 [부록 A](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/appendix_a.html)에 따로 정리해 두었다.

## ROS 2 패키지

| 패키지 | 역할 |
|---|---|
| `amr_interfaces` | 메시지·서비스·액션 정의 |
| `amr_sensors_cpp` | LiDAR 스캔 처리 C++ 노드 (전방·좌우 최소 거리, 근접 장애물 판정) |
| `amr_perception` | 카메라·IMU·오도메트리 처리와 TF 확인, 시맨틱 매핑 |
| `amr_nav` | Nav2 활용 도구: 장소 정의, 목표·경유점 주행, 벤치마크 |
| `amr_nav_cpp` | C++ A\* 경로 계획 라이브러리, Nav2 전역 플래너 플러그인, 오프라인 시험 도구 |
| `amr_mission` | 임무 관리: 배터리 시뮬레이터·감시, 충전 액션, 임무 실행기 |
| `amr_fleet` | 경량 Fleet Manager: 작업 할당, 공유 구역 예약, 교착 탐지, 가상 엘리베이터, 관제 REST API |
| `amr_agent` | AI Agent: 자연어 지시 → 도구 호출, 안전 계층, Mock LLM, 평가 세트, 장애 진단 |
| `amr_safety` | 안전·상태 감시: 속도 명령 가드, 센서 상태 감시 |
| `amr_eval` | KPI 측정: 지도 품질, 위치 추정 오차, 주행·임무·플릿·에이전트 지표, 리포트 |
| `amr_bringup` | 시스템 실행 구성: 시뮬레이션 launch, RViz 설정, 월드·모델 |

자세한 구조는 [`workspace/docs/architecture.md`](workspace/docs/architecture.md)에 있다.

## 빌드 및 실행

Ubuntu 24.04 + ROS 2 Jazzy 환경이 필요하다. 설치는 [`workspace/setup/`](workspace/setup/) 스크립트와 [부록 A](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/appendix_a.html)를 보면 된다.

```bash
# 워크스페이스 빌드
cd workspace
colcon build --symlink-install
source install/setup.bash

# Phase별 통합 점검
bash tools/system_check.sh s07     # 해당 Phase까지 검증

# 통신 환경 진단
bash tools/ros_env_check.sh
```

주요 실행 구성은 [`workspace/README.md`](workspace/README.md)에 정리해 두었다.

## 저장소 구성

```
ros2-amr-ai-agent-study/
├── index.html           프로젝트 랜딩
├── overview.html        시스템 개요와 개발 단계
├── s01.html ~ s14.html  Phase별 구현 문서
├── appendix_a.html      부록 A 설치와 문제 해결
└── workspace/           ROS 2 워크스페이스
    ├── src/             11개 패키지
    ├── tools/           점검·진단 스크립트
    ├── setup/           ROS 2 Jazzy 설치 스크립트
    └── docs/            시스템 구조와 인터페이스 계약
```

커밋을 Phase 단위로 나눠 두었다. 히스토리를 따라가면 문서와 코드가 단계마다 함께 쌓이는 흐름이 보인다 (Phase 01의 11개 파일에서 Phase 14의 206개 파일로).
