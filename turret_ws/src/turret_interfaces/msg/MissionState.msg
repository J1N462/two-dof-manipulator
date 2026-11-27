# 터렛 미션 상태머신의 현재 상태
std_msgs/Header header
string state                # 예: SCAN, CONFIRM, STOP_REQUESTED, SETTLE, REACQUIRE, AIM, SAFETY_CHECK, FIRE, VERIFY, RESUME, ABORT
string reason               # 들어온 이유·마지막 실패 이유
