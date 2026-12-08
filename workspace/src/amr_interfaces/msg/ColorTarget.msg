# 카메라 영상에서 찾은 색상 물체
std_msgs/Header header
string color          # 색상 이름 (예: red)
float32 bearing_rad   # 카메라 정면 기준 방위각. 왼쪽이 + (REP-103)
float32 area_px       # 물체 영역 넓이 (처리 해상도 기준 픽셀 수)
int32 cx              # 영역 중심 픽셀 x (원본 영상 기준)
int32 cy              # 영역 중심 픽셀 y (원본 영상 기준)
