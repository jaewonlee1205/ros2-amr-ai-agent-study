# 로봇 1대의 운영 상태 (관제 화면 한 줄). 12회차
string robot_id
builtin_interfaces/Time stamp
geometry_msgs/Pose2D pose        # map 좌표 (x, y, theta)
string floor                     # "1F", "2F"
string node                      # 경로 그래프에서 가장 가까운 노드
float32 battery                  # 0.0 ~ 1.0
string state                     # IDLE, BUSY, CHARGING, WAITING, ERROR, OFFLINE
string task_id                   # 수행 중인 작업 (없으면 빈 문자열)
string detail                    # 사람이 읽는 상태 설명 (예: "aisle_B 진입 대기")
string[] errors                  # 활성 오류 코드
