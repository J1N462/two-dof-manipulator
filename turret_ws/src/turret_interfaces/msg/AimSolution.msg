# aim_solver 결과: 화면의 불 → 레이저가 그 점을 지나게 하는 관절 각도 (각도 약속은 TurretCommand와 같음, rad)
std_msgs/Header header          # 영상 시각 (검출한 프레임)
bool valid
string reason                   # valid=false 이유
float64 pan                     # 레이저가 목표점을 지나는 관절 각
float64 tilt
float64 cur_pan                 # 영상 시각의 관절 각 (피드백)
float64 cur_tilt
float64 error_deg               # 지금 레이저 방향과 목표 방향 사이 각도
float64 dist_plane_m            # 거리 추정 1: 판 중심 높이의 수평면과 광선 교차 (카메라→목표, 광선 길이). 실패 -1
float64 dist_box_m              # 거리 추정 2: 그림의 알려진 높이와 상자 높이 (광축 방향 깊이). 실패 -1
string method                   # 목표점에 쓴 방법: plane | box
geometry_msgs/Point target      # 목표점 (base_footprint 기준)
float64 u                       # 조준한 화소 (원본 영상)
float64 v
