# 터렛 각도 명령. 각도 약속: pan + = 위에서 볼 때 반시계(왼쪽), tilt + = 아래로 숙임. 단위 rad.
# pan 0° = 로봇 후방 (turret_description mount_yaw = pi). 받는 쪽(turret_driver)이 관절 한계·금지 구역을 다시 적용한다.
std_msgs/Header header
float64 pan
float64 tilt
