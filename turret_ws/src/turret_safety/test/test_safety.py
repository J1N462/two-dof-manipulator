"""레이저 인터록 조건별 시험:  python3 -m pytest src/turret_safety/test -q"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from turret_safety.core import CONDITIONS, Inputs, LaserSafety  # noqa: E402


def in_keepout(p, zones):
    hit = [z for z in zones if z["pan_deg"][0] <= p <= z["pan_deg"][1]]
    return min(hit, key=lambda z: z["max_tilt_deg"]) if hit else None


def safety(**kw):
    return LaserSafety(max_aim_error_deg=1.0, max_tilt_for_laser_deg=0.0, max_on_s=1.0, require_no_person=True,
                       max_age_s=0.5, keepout=[{"pan_deg": [30, 40], "max_tilt_deg": 10}], in_keepout=in_keepout, **kw)


def ok(now=10.0, **change):
    """모든 조건을 만족하는 입력 (change로 하나씩 깸)"""
    t = now - 0.05
    i = Inputs(now=now, armed_param=True, arm_switch=True, arm_switch_t=t, fire_request=True, fire_request_t=t,
               target_t=t, aim_error_deg=0.3, aim_valid=True, aim_t=t, tilt_deg=12.0, pan_deg=-20.0, joints_t=t,
               persons=0, persons_t=t, person_hist=[(now - 0.4, 0), (now - 0.2, 0)], still_since=now - 0.6,
               estop=False, driver_connected=True, driver_t=t)
    for k, v in change.items():
        setattr(i, k, v)
    return i


def test_all_conditions_named():
    assert set(CONDITIONS) == {"armed", "fire_request", "target", "aim_error", "tilt_down", "no_person", "on_time",
                               "no_estop", "keepout", "driver"}


def test_on_when_everything_ok():
    on, bad, _ = safety().update(ok())
    assert on and bad == []


@pytest.mark.parametrize("change, cond", [
    ({"armed_param": False}, "armed"),
    ({"arm_switch": False}, "armed"),
    ({"arm_switch_t": 9.0}, "armed"),                     # 스위치 신호가 오래됨
    ({"fire_request": False}, "fire_request"),
    ({"target_t": 9.0}, "target"),                         # 확인된 목표가 0.5 s 넘게 없음
    ({"target_t": None}, "target"),
    ({"aim_error_deg": 1.5}, "aim_error"),
    ({"aim_valid": False}, "aim_error"),
    ({"aim_t": 9.0}, "aim_error"),
    ({"tilt_deg": -2.0}, "tilt_down"),                     # 수평보다 위
    ({"tilt_deg": 0.0}, "tilt_down"),                      # 수평
    ({"joints_t": 9.0}, "tilt_down"),
    ({"persons": 1}, "no_person"),
    ({"persons_t": None}, "no_person"),                    # 사람 검출이 없음 = 막음
    ({"persons_t": 9.0}, "no_person"),
    ({"estop": True}, "no_estop"),
    ({"pan_deg": 35.0, "tilt_deg": 15.0}, "keepout"),      # 금지 구역 tilt 상한 10° 위
    ({"driver_connected": False}, "driver"),
    ({"driver_t": 9.0}, "driver"),
])
def test_each_condition_blocks(change, cond):
    on, bad, _ = safety().update(ok(**change))
    assert not on and cond in bad


def test_keepout_ok_below_cap():
    on, bad, _ = safety().update(ok(pan_deg=35.0, tilt_deg=8.0))
    assert on


def test_person_not_required_when_disabled():
    s = LaserSafety(require_no_person=False)
    assert s.update(ok(persons=3, persons_t=None))[0]


def test_max_on_time_then_needs_new_request():
    s = safety()
    t = 10.0
    assert s.update(ok(now=t))[0]
    on, bad, on_time = s.update(ok(now=t + 0.99))
    assert on and on_time == pytest.approx(0.99)
    on, bad, _ = s.update(ok(now=t + 1.0))                 # 1 s 됨 → 끔
    assert not on and "on_time" in bad
    assert not s.update(ok(now=t + 2.0))[0]                 # 요청이 계속 켜져 있어도 다시 안 켬
    s.update(ok(now=t + 2.1, fire_request=False))           # 요청이 한 번 꺼지면
    assert s.update(ok(now=t + 2.2))[0]                     # 다음 조사 허용


def test_any_break_turns_off_immediately():
    s = safety()
    assert s.update(ok(now=10.0))[0]
    assert not s.update(ok(now=10.05, persons=1))[0]        # 켜진 중에 사람이 보이면 그 즉시 OFF
    assert s.update(ok(now=10.1))[0]


def test_estop_topic_required_option():
    s = safety(require_estop_topic=True)
    assert "no_estop" in s.update(ok())[1]                  # 비상정지 신호가 안 오면 막음
    assert s.update(ok(estop_t=9.95))[0]


def test_person_check_needs_frames_taken_after_turret_stopped():
    """터렛이 돌기 전 자세의 '0명' 결과로는 통과하지 않음 (시뮬에서 실제로 생긴 문제)"""
    s = safety()
    now = 10.0
    # 사람 검출 결과는 0명이고 신선하지만, 전부 터렛이 멈추기(9.9) 전에 찍은 영상
    i = ok(now=now, person_hist=[(9.5, 0), (9.7, 0), (9.85, 0)], still_since=9.9)
    assert not s.update(i)[0] and "no_person" in s.update(i)[1]
    i = ok(now=now, person_hist=[(9.5, 0), (9.95, 0)], still_since=9.9)          # 멈춘 뒤 1번뿐
    assert not s.update(i)[0]
    i = ok(now=now, person_hist=[(9.92, 0), (9.97, 0)], still_since=9.9)          # 멈춘 뒤 2번, 0명
    assert s.update(i)[0]
    i = ok(now=now, person_hist=[(9.92, 0), (9.97, 1)], still_since=9.9)          # 그중 한 번이라도 사람
    assert not s.update(i)[0]
