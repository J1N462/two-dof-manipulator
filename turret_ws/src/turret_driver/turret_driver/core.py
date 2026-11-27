"""turret_driver의 ROS와 무관한 부분 (단위 테스트 대상)

각도는 전부 '우리 약속'의 도(deg): pan + = 위에서 볼 때 반시계(왼쪽), tilt + = 아래로 숙임. pan 0° = 로봇 후방.
- Limits      : 명령 한계 + 금지 구역(keepout). turret_tools/config/turret.yaml 의 limits·keepout을 그대로 씀
- MotionModel : 명령 → 관절이 실제로 가는 모양 흉내 (지연 + 최대 속도). mock의 '가짜 모터', sim에 보내는 목표값 다듬기
- LaserGate   : 레이저를 켜도 되는지 (드라이버 쪽 마지막 관문: 요청·명령 끊김·피드백·발행자 확인)
금지 구역 판정은 turret_tools turret_backend.in_keepout 을 그대로 쓴다 (같은 결과 보장).
"""
from collections import deque


def _clip(v, lo, hi):
    return min(max(v, lo), hi)


class Limits:
    def __init__(self, pan_lim_deg, tilt_lim_deg, keepout, in_keepout):
        """pan_lim_deg/tilt_lim_deg: [하한, 상한], keepout: [{pan_deg: [a, b], max_tilt_deg: m}, ...],
        in_keepout: turret_backend.in_keepout (pan, zones) → zone | None"""
        self.pan = tuple(float(x) for x in pan_lim_deg)
        self.tilt = tuple(float(x) for x in tilt_lim_deg)
        self.keepout = list(keepout or [])
        self._in_keepout = in_keepout

    def clamp(self, pan, tilt):
        """→ (pan, tilt, 잘렸는지, 걸린 금지 구역 또는 None)"""
        p = _clip(pan, *self.pan)
        t = _clip(tilt, *self.tilt)
        zone = self._in_keepout(p, self.keepout)
        if zone is not None and t > zone["max_tilt_deg"]:
            t = float(zone["max_tilt_deg"])
        limited = abs(p - pan) > 1e-9 or abs(t - tilt) > 1e-9
        return p, t, limited, zone


class MotionModel:
    """명령이 delay_s 뒤에 효력을 갖고, 각 축이 max_vel_deg_s 이하로 목표를 따라감.
    limits가 있으면 지나가는 중간 자세에도 금지 구역을 적용 (금지 구역을 가로질러 숙인 채 지나가지 않게)."""

    def __init__(self, delay_s, max_vel_deg_s, start=(0.0, 0.0), limits=None):
        self.delay_s = float(delay_s)
        self.max_vel = float(max_vel_deg_s)
        self.pos = [float(start[0]), float(start[1])]
        self.target = list(self.pos)
        self.queue = deque()
        self.limits = limits

    def reset(self, pos):
        self.pos = [float(pos[0]), float(pos[1])]
        self.target = list(self.pos)
        self.queue.clear()

    def command(self, now, pan, tilt):
        self.queue.append((now + self.delay_s, (float(pan), float(tilt))))

    def step(self, now, dt):
        while self.queue and self.queue[0][0] <= now:
            self.target = list(self.queue.popleft()[1])
        dmax = self.max_vel * dt
        for i in (0, 1):
            self.pos[i] += _clip(self.target[i] - self.pos[i], -dmax, dmax)
        if self.limits is not None:
            self.pos[0], self.pos[1], _, _ = self.limits.clamp(*self.pos)
        return tuple(self.pos)

    def settled(self, tol_deg):
        return not self.queue and all(abs(self.target[i] - self.pos[i]) <= tol_deg for i in (0, 1))


def publishers_allowed(publisher_node_names, allowed_names):
    """레이저 요청 토픽의 발행자가 전부 허용된 노드인지 (레이저 명령은 안전 노드만).
    → (허용 여부, 허용 안 된 이름 목록)"""
    bad = sorted({n for n in publisher_node_names if n not in set(allowed_names)})
    return not bad, bad


class LaserGate:
    """드라이버 쪽 레이저 관문. 조건을 하나라도 못 지키면 OFF와 그 이유.
    (조준 오차·사람·tilt 같은 판단은 turret_safety가 하고, 여기서는 '연결이 살아 있는지'만 본다)"""

    def __init__(self, cmd_timeout_s, request_timeout_s, feedback_timeout_s):
        self.cmd_timeout_s = float(cmd_timeout_s)
        self.request_timeout_s = float(request_timeout_s)
        self.feedback_timeout_s = float(feedback_timeout_s)

    def decide(self, now, request, last_request_t, last_cmd_t, last_feedback_t, publishers_ok):
        """request: 최근 요청 값(bool), *_t: 마지막 수신 시각(없으면 None) → (on, 이유)"""
        if not request:
            return False, "요청 없음"
        if last_request_t is None or now - last_request_t > self.request_timeout_s:
            return False, "레이저 요청 끊김"
        if not publishers_ok:
            return False, "허용 안 된 노드가 레이저 요청을 발행"
        if last_cmd_t is None or now - last_cmd_t > self.cmd_timeout_s:
            return False, "각도 명령 끊김"
        if last_feedback_t is None or now - last_feedback_t > self.feedback_timeout_s:
            return False, "관절 피드백 끊김"
        return True, ""
