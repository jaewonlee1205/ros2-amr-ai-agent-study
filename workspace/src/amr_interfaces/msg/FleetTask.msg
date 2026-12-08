# 플릿 작업 1건. 12회차
string task_id
string type                      # goto, inspect, patrol, charge
string[] targets                 # 장소 이름 (places.yaml 키)
int32 priority                   # 0(낮음) ~ 9(긴급)
string status                    # QUEUED, ASSIGNED, RUNNING, DONE, FAILED, CANCELLED
string robot_id                  # 할당된 로봇 (없으면 빈 문자열)
string requested_by              # operator, agent, wms 등
builtin_interfaces/Time created
string result                    # 완료·실패 사유
