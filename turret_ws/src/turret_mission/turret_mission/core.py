"""터렛 미션 상태머신과 정지 요청 타이밍 (ROS 무관, 단위 테스트 대상)

상태 (MissionState.state)
  IDLE           스캔 꺼짐 (미션이 scan_enable=false)
  SCAN           이동 중 좌우 훑기. 레이저 OFF
  TRACK          확인된 불을 따라보며 정지 요청 시점을 계산
  STOP_REQUESTED 정지 요청을 냄. 로봇이 멈추길 기다림
  SETTLE         정지 직후 흔들림이 가라앉길 기다림 (목표 화소가 안정될 때까지)
  REACQUIRE      화면에서 불을 놓침 → 기억한 위치 쪽으로 터렛을 돌려 다시 찾음
  AIM            조준 (one-shot 또는 비주얼 서보잉)
  SAFETY_CHECK   안전 노드에 조사 허가 요청
  FIRE           레이저 조사 (안전 노드가 켜고 끔)
  VERIFY         진압 확인
  RESUME         재출발 허용
  ABORT          포기·보고 (이유를 남기고 RESUME으로)
★ FIRE로 가는 길은 SAFETY_CHECK에서 나오는 것 하나뿐 (TRANSITIONS로 강제, 시험으로 확인)
"""
import math

IDLE, SCAN, TRACK, STOP_REQUESTED, SETTLE, REACQUIRE, AIM, SAFETY_CHECK, FIRE, VERIFY, RESUME, ABORT = (
    "IDLE", "SCAN", "TRACK", "STOP_REQUESTED", "SETTLE", "REACQUIRE", "AIM", "SAFETY_CHECK", "FIRE", "VERIFY",
    "RESUME", "ABORT")
STATES = (IDLE, SCAN, TRACK, STOP_REQUESTED, SETTLE, REACQUIRE, AIM, SAFETY_CHECK, FIRE, VERIFY, RESUME, ABORT)

TRANSITIONS = {
    IDLE: {SCAN, STOP_REQUESTED},           # STOP_REQUESTED: 미션이 먼저 멈추고 액션을 부른 경우
    SCAN: {IDLE, TRACK},
    TRACK: {SCAN, STOP_REQUESTED, IDLE},
    STOP_REQUESTED: {SETTLE, ABORT},
    SETTLE: {AIM, REACQUIRE, ABORT},
    REACQUIRE: {AIM, ABORT},
    AIM: {SAFETY_CHECK, REACQUIRE, ABORT},
    SAFETY_CHECK: {FIRE, RESUME, ABORT},    # RESUME: 조사하지 않는 시험 모드(fire_enabled=false)
    FIRE: {VERIFY, ABORT},
    VERIFY: {RESUME, ABORT},
    RESUME: {SCAN, IDLE},
    ABORT: {RESUME},
}


class BadTransition(Exception):
    pass


class Machine:
    def __init__(self, state=IDLE):
        self.state = state
        self.reason = ""
        self.history = [(state, "")]

    def can(self, new):
        return new in TRANSITIONS[self.state]

    def go(self, new, reason=""):
        if new == self.state:
            return
        if not self.can(new):
            raise BadTransition(f"{self.state} → {new} 은 허용 안 됨")
        self.state, self.reason = new, reason
        self.history.append((new, reason))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def predicted_stop(pose, v, latency_s, decel):
    """지금 정지 요청을 내면 로봇이 멈출 자세 (직진 가정). pose = (x, y, yaw), v = 앞 방향 속도 [m/s](후진 −)
    이동 거리 = v × (검출·통신 지연) + v² / (2 × 감속도)"""
    s = v * latency_s + math.copysign(v * v / (2.0 * decel), v)
    return pose[0] + s * math.cos(pose[2]), pose[1] + s * math.sin(pose[2]), pose[2]


def aim_window(pose, target_xy, pan_axis=(0.24, 0.08), mount_yaw=math.pi):
    """로봇 자세 pose에서 목표가 터렛 기준 어디에 있는지 → (pan 방향 [deg], 수평 거리 [m]).
    pan 방향 0 = 터렛 pan 0° 방향(장착 방향), + = 왼쪽"""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    px, py = pose[0] + c * pan_axis[0] - s * pan_axis[1], pose[1] + s * pan_axis[0] + c * pan_axis[1]
    dx, dy = target_xy[0] - px, target_xy[1] - py
    return math.degrees(wrap(math.atan2(dy, dx) - pose[2] - mount_yaw)), math.hypot(dx, dy)


def stop_decision(pose, v, target_xy, latency_s, decel, max_pan_deg, min_dist, max_dist, **kw):
    """정지 요청을 지금 낼지. 멈출 자세에서 목표가 조준 가능 범위(|pan| ≤ max_pan_deg, min_dist ≤ 거리 ≤ max_dist)에
    들어오면 True. → (낼지, 멈출 자세에서의 (pan, 거리))"""
    stop = predicted_stop(pose, v, latency_s, decel)
    pan, dist = aim_window(stop, target_xy, **kw)
    return abs(pan) <= max_pan_deg and min_dist <= dist <= max_dist, (pan, dist)


class TargetMemory:
    """처리한(또는 포기한) 불의 위치 기억 → 같은 불에 다시 멈추지 않게"""

    def __init__(self, radius_m=0.6):
        self.radius = radius_m
        self.done = []

    def add(self, xy, result):
        self.done.append((tuple(xy), result))

    def known(self, xy):
        return any(math.dist(xy, p) <= self.radius for p, _ in self.done)
