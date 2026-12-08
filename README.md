# AMR AI Agent 학습 기록

ROS 2 기반 자율주행 이동로봇(AMR)과 LLM 에이전트에 관심이 생겨, 14개 주제를 직접 따라가며 공부한 내용을 정리한 저장소다.

학습 기록 보기: [https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/)

---

## 왜 공부했나

물류·제조 현장에서 쓰이는 자율주행 로봇이 실제로 어떻게 돌아가는지 알고 싶었다. Nav2를 띄워서 로봇을 움직이는 것까지는 예제를 따라가면 되지만, 그 아래에서 센서 데이터가 어떻게 지도가 되고, 지도가 어떻게 경로가 되고, 그 경로가 여러 대의 로봇에 어떻게 나뉘는지가 궁금한 부분이었다.

로보틱스와 AI 에이전트가 만나는 지점도 궁금했다. 사람이 자연어로 지시하면 LLM이 그걸 안전한 로봇 작업으로 번역해 실행하는 구조를 한 번 끝까지 따라가 보고 싶었다. 그래서 기초 통신부터 플릿 관리와 LLM 에이전트까지 한 흐름으로 이어지는 14개 주제를 골라 공부했다.

## 공부한 범위

회차가 각각 따로 끝나지 않고, 앞 회차에서 만든 것 위에 다음 것이 얹히는 구조다. 1회차에서 만든 작업 공간 위에 통신·센서·지도·주행·임무·플릿·에이전트가 차례로 올라가, 자연어 지시로 여러 대의 AMR을 움직이는 시스템이 된다.

| 회차 | 주제 |
|:--:|---|
| 1 | [AMR 기초, 시스템 구조, 실습 환경](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s01.html) |
| 2 | [ROS 2 통신과 인터페이스 계약](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s02.html) |
| 3 | [센서 데이터 처리와 TF2](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s03.html) |
| 4 | [LiDAR SLAM 과 지도 품질](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s04.html) |
| 5 | [Vision SLAM 과 Semantic Mapping](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s05.html) |
| 6 | [Gazebo 창고 월드와 로봇 구성](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s06.html) |
| 7 | [Nav2 자율주행과 위치 추정 평가](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s07.html) |
| 8 | [경로 계획: C++ A\* 와 Nav2 플래너 플러그인](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s08.html) |
| 9 | [주행 튜닝과 성능 평가](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s09.html) |
| 10 | [Task Planning 과 임무 관리](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s10.html) |
| 11 | [실무 예제 ① 순찰·점검 AMR](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s11.html) |
| 12 | [경량 Fleet Manager](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s12.html) |
| 13 | [LLM AI Agent](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s13.html) |
| 14 | [실무 예제 ② 자연어 지시 AMR 플릿](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/s14.html) |

설치와 문제 해결은 [부록 A](https://jaewonlee1205.github.io/ros2-amr-ai-agent-study/appendix_a.html)에 따로 정리해 두었다.

## 다룬 기술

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

## 저장소 구성

```
ros2-amr-ai-agent-study/
├── index.html           학습 기록 랜딩
├── overview.html        전체 구성과 목차
├── s01.html ~ s14.html  회차별 교재
├── appendix_a.html      부록 A 설치와 문제 해결
└── workspace/           ROS 2 워크스페이스
    ├── src/             11개 패키지
    ├── tools/           점검·진단 스크립트
    ├── setup/           ROS 2 Jazzy 설치 스크립트
    └── docs/            시스템 구조와 인터페이스 계약
```

커밋을 회차 단위로 나눠 두었다. 히스토리를 따라가면 교재와 코드가 회차마다 함께 쌓이는 흐름이 보인다 (1회차 11개 파일에서 14회차 206개 파일로).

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

# 회차별 통합 점검
bash tools/system_check.sh s07     # 진행한 회차까지 검증

# 통신 환경 진단
bash tools/ros_env_check.sh
```

주요 실행 구성은 [`workspace/README.md`](workspace/README.md)에 정리해 두었다.

---

## 이 저장소에 대하여

여기 올린 교재와 참조 코드는 강사님이 제공해 주신 자료다. 내가 설계하거나 작성한 결과물이 아니라, 공부한 내용을 정리하고 보관하려고 동의를 받아 함께 올려 두었다.
