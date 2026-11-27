"""레이저 인터록 핵심 (ROS 무관, 조건마다 단위 테스트)

레이저는 아래를 **모두** 만족할 때만 켠다. 하나라도 깨지면 바로 끈다.
  armed         아밍: 파라미터 armed=true **그리고** 실물 아밍 스위치 입력(arm_switch)이 true (신선해야 함)
  fire_request  미션(SAFETY_CHECK·FIRE 상태)이 조사를 요청 중
  target        목표가 N프레임 연속 확인됨 (/turret/fire/confirmed가 신선하고 비어 있지 않음)
  aim_error     조준 오차 ≤ max_aim_error_deg (/turret/aim 이 신선하고 valid)
  tilt_down     레이저가 수평보다 아래 (tilt > max_tilt_for_laser_deg, turret_tools turret.yaml laser_safety)
  no_person     화면에 사람 없음: 터렛이 멈춘 뒤에 찍은 영상의 사람 검출이 min_person_frames 번 이상이고 전부 0명
                (사람 검출이 없거나 오래됐으면 = 막음). ★ '최근 결과가 0명'만 보면 터렛이 돌아가기 전 자세의 영상으로
                통과해 버림 — 시뮬에서 사람이 시야에 있는데 0.055 s 켜졌던 문제
  on_time       1회 조사 시간 ≤ max_on_s (넘으면 요청이 한 번 꺼질 때까지 다시 안 켬)
  no_estop      비상정지 없음 (/turret/estop false. ★ 실물 비상정지는 레이저 전원을 직접 끊어야 함 — 소프트웨어는 보조)
  keepout       금지 구역 위반 아님 (지금 자세가 금지 구역의 tilt 상한 안)
  driver        드라이버 연결됨 (/turret/status 신선, connected)
신선함: 각 입력의 마지막 수신이 max_age_s 안. 오래된 입력 = 조건 불만족 (막는 쪽으로)
"""
from dataclasses import dataclass, field

CONDITIONS = ("armed", "fire_request", "target", "aim_error", "tilt_down", "no_person", "on_time", "no_estop",
              "keepout", "driver")


@dataclass
class Inputs:
    now: float
    armed_param: bool = False
    arm_switch: bool = False
    arm_switch_t: float = None
    fire_request: bool = False
    fire_request_t: float = None
    target_t: float = None                 # 마지막으로 '비어 있지 않은 확인 목표'를 받은 시각
    aim_error_deg: float = None
    aim_valid: bool = False
    aim_t: float = None
    tilt_deg: float = None
    pan_deg: float = None
    joints_t: float = None
    persons: int = None                    # 마지막 사람 검출 수
    persons_t: float = None                # 마지막 사람 검출 결과를 받은 시각
    person_hist: list = field(default_factory=list)   # [(영상 시각, 사람 수)] 최근 것들
    still_since: float = None              # 터렛이 마지막으로 움직인 시각 (이후 멈춰 있음)
    estop: bool = False
    estop_t: float = None
    driver_connected: bool = False
    driver_t: float = None
    extra: dict = field(default_factory=dict)


class LaserSafety:
    def __init__(self, max_aim_error_deg=1.0, max_tilt_for_laser_deg=0.0, max_on_s=1.0, require_no_person=True,
                 max_age_s=0.5, keepout=None, in_keepout=None, require_estop_topic=False, min_person_frames=2):
        self.max_err = float(max_aim_error_deg)
        self.min_tilt = float(max_tilt_for_laser_deg)
        self.max_on = float(max_on_s)
        self.require_no_person = bool(require_no_person)
        self.max_age = float(max_age_s)
        self.keepout = keepout or []
        self.in_keepout = in_keepout
        self.require_estop_topic = require_estop_topic
        self.min_person_frames = int(min_person_frames)
        self.on_since = None
        self.spent = False                  # 이번 요청에서 최대 시간을 다 씀 → 요청이 꺼질 때까지 막음

    def fresh(self, t, now):
        return t is not None and now - t <= self.max_age

    def check(self, i: Inputs):
        """→ 깨진 조건 목록 (on_time 제외)"""
        bad = []
        if not (i.armed_param and i.arm_switch and self.fresh(i.arm_switch_t, i.now)):
            bad.append("armed")
        if not (i.fire_request and self.fresh(i.fire_request_t, i.now)):
            bad.append("fire_request")
        if not self.fresh(i.target_t, i.now):
            bad.append("target")
        if not (i.aim_valid and self.fresh(i.aim_t, i.now) and i.aim_error_deg is not None and 0 <= i.aim_error_deg <= self.max_err):
            bad.append("aim_error")
        if not (self.fresh(i.joints_t, i.now) and i.tilt_deg is not None and i.tilt_deg > self.min_tilt):
            bad.append("tilt_down")
        if self.require_no_person:
            after = [c for t, c in i.person_hist if i.still_since is not None and t >= i.still_since]
            if not (self.fresh(i.persons_t, i.now) and i.persons == 0 and len(after) >= self.min_person_frames
                    and all(c == 0 for c in after)):
                bad.append("no_person")
        if i.estop or (self.require_estop_topic and not self.fresh(i.estop_t, i.now)):
            bad.append("no_estop")
        if i.pan_deg is None or i.tilt_deg is None:
            bad.append("keepout")
        elif self.in_keepout is not None:
            z = self.in_keepout(i.pan_deg, self.keepout)
            if z is not None and i.tilt_deg > z["max_tilt_deg"]:
                bad.append("keepout")
        if not (i.driver_connected and self.fresh(i.driver_t, i.now)):
            bad.append("driver")
        return bad

    def update(self, i: Inputs):
        """→ (레이저 요청 on/off, 깨진 조건 목록, 이번 조사 켜진 시간)"""
        bad = self.check(i)
        if not (i.fire_request and self.fresh(i.fire_request_t, i.now)):
            self.spent = False                  # 요청이 꺼지면 다음 조사를 다시 허용
        if self.on_since is not None and i.now - self.on_since >= self.max_on:
            self.spent = True
        if self.spent:
            bad.append("on_time")
        on = not bad
        if on and self.on_since is None:
            self.on_since = i.now
        if not on:
            on_time = 0.0 if self.on_since is None else i.now - self.on_since
            self.on_since = None
            return False, bad, on_time
        return True, bad, i.now - self.on_since
