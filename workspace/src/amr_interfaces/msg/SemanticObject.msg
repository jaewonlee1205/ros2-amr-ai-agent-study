# 시맨틱 지도에 등록된 물체 하나
string id                       # 예: red_1
string label                    # 색상 또는 클래스 이름 (예: red)
geometry_msgs/Point position    # 지도 좌표계 위치 (m)
int32 observations              # 누적 관측 횟수
float32 spread_m                # 관측 위치의 흩어짐 (표준편차, m)
