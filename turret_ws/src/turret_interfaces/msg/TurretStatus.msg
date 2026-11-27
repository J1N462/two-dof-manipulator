# turret_driver 상태 (각도 단위 rad, 약속은 TurretCommand와 같음)
std_msgs/Header header
string backend              # mock | sim | team
bool connected              # 관절 피드백이 feedback_timeout_s 안에 들어오고 있는지
float64 pan                 # 실제 각도 (피드백)
float64 tilt
float64 target_pan          # 한계·금지 구역을 적용한 뒤의 목표
float64 target_tilt
bool limited                # 마지막 요청이 한계·금지 구역 때문에 잘렸는지
bool in_motion              # 목표에서 tol 밖 (아직 도착 안 함)
bool laser_on               # 드라이버가 실제로 켠 상태
bool laser_requested        # 안전 노드의 요청 (최근 요청 값)
string laser_off_reason     # 꺼져 있으면 이유. 켜져 있으면 빈 문자열
float64 cmd_age_s           # 마지막 각도 명령 후 지난 시간 [s]. 명령을 받은 적이 없으면 -1
