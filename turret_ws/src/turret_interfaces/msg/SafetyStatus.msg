# turret_safety 상태: 레이저를 켜도 되는지와, 안 되면 어떤 조건이 깨졌는지
std_msgs/Header header
bool fire_requested         # 미션의 조사 요청
bool laser_request          # 안전 노드가 드라이버에 낸 요청 (= 모든 조건 만족)
string[] failed             # 깨진 조건 이름들 (비어 있으면 전부 만족)
float64 on_time_s           # 이번 조사에서 켜진 시간
