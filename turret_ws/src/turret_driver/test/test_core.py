"""turret_driver 핵심 로직 시험 (ROS 없이):  python3 -m pytest src/turret_driver/test -q"""
import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from turret_driver.core import LaserGate, Limits, MotionModel, publishers_allowed  # noqa: E402
from turret_driver.tools_path import find_turret_tools, import_tools_module, load_tools_yaml  # noqa: E402

TOOLS = find_turret_tools()
tb = import_tools_module(TOOLS, "turret_backend")
TCFG = load_tools_yaml(TOOLS, "turret.yaml")
ZONES = [{"pan_deg": [10, 30], "max_tilt_deg": 12}, {"pan_deg": [20, 30], "max_tilt_deg": 8},
         {"pan_deg": [-40, -35], "max_tilt_deg": 5}]


def lim(zones=None):
    return Limits(TCFG["limits"]["pan"], TCFG["limits"]["tilt"], TCFG["keepout"] if zones is None else zones, tb.in_keepout)


# ───────── 한계·금지 구역
def test_limits_from_turret_yaml():
    L = lim()
    assert L.pan == (-44.0, 44.0) and L.tilt == (-30.0, 19.0)
    assert L.clamp(60, 0)[:3] == (44.0, 0.0, True)
    assert L.clamp(-60, 40)[:3] == (-44.0, 19.0, True)
    assert L.clamp(10, -50)[:3] == (10.0, -30.0, True)
    assert L.clamp(5, 5)[:3] == (5.0, 5.0, False)


def test_keepout_lower_cap_wins_and_outside_unchanged():
    L = lim(ZONES)
    assert L.clamp(25, 18)[1] == 8            # 겹치면 더 낮은 상한
    assert L.clamp(15, 18)[1] == 12
    assert L.clamp(-37, 18)[1] == 5
    assert L.clamp(0, 18)[:3] == (0.0, 18.0, False)
    p, t, limited, zone = L.clamp(25, 3)       # 상한 아래면 그대로
    assert (t, limited) == (3.0, False) and zone["max_tilt_deg"] == 8


def test_clamp_matches_turret_tools():
    """turret_tools common.Turret.clamp 와 같은 결과 (보정 없음 = 명령 각도 = 실제 각도)"""
    common = import_tools_module(TOOLS, "common")
    t = common.Turret(verbose=False)
    t.calib = None
    t.cfg = dict(t.cfg, keepout=ZONES)
    L = lim(ZONES)
    rng = random.Random(0)
    for _ in range(500):
        p, q = rng.uniform(-70, 70), rng.uniform(-60, 40)
        assert L.clamp(p, q)[:2] == pytest.approx(t.clamp(p, q))


# ───────── 응답 흉내
def test_motion_delay_then_speed_limit():
    m = MotionModel(delay_s=0.1, max_vel_deg_s=100.0)
    m.command(0.0, 40.0, -10.0)
    for k in range(1, 6):                       # 0.05 s까지는 지연 중
        m.step(k * 0.01, 0.01)
    assert m.pos == [0.0, 0.0]
    t = 0.05
    while t < 0.6 - 1e-9:
        t += 0.01
        m.step(t, 0.01)
    # 0.1 s부터 움직임 → 0.6 s에 50°/100°/s 이동분: pan은 40°에 도착, tilt는 −10°에 도착
    assert m.pos == pytest.approx([40.0, -10.0])
    assert m.settled(0.3)


def test_motion_speed_is_bounded():
    m = MotionModel(delay_s=0.0, max_vel_deg_s=120.0)
    m.command(0.0, 44.0, 0.0)
    prev = 0.0
    for k in range(1, 50):
        p, _ = m.step(k * 0.02, 0.02)
        assert p - prev <= 120.0 * 0.02 + 1e-9
        prev = p


def test_motion_respects_keepout_while_passing():
    """금지 구역을 지나가는 중간 자세에서도 tilt 상한을 넘지 않음"""
    L = lim(ZONES)
    m = MotionModel(delay_s=0.0, max_vel_deg_s=60.0, start=(0.0, 18.0), limits=L)
    m.command(0.0, 40.0, 18.0)
    for k in range(1, 200):
        p, q = m.step(k * 0.01, 0.01)
        z = tb.in_keepout(p, ZONES)
        if z is not None:
            assert q <= z["max_tilt_deg"] + 1e-9


# ───────── 레이저 관문
GATE = LaserGate(cmd_timeout_s=0.5, request_timeout_s=0.2, feedback_timeout_s=0.5)


def ok_args(now=10.0):
    return dict(now=now, request=True, last_request_t=now - 0.05, last_cmd_t=now - 0.1,
                last_feedback_t=now - 0.02, publishers_ok=True)


def test_laser_on_when_everything_alive():
    assert GATE.decide(**ok_args()) == (True, "")


@pytest.mark.parametrize("change, reason", [
    ({"request": False}, "요청 없음"),
    ({"last_request_t": 9.7}, "레이저 요청 끊김"),
    ({"last_request_t": None}, "레이저 요청 끊김"),
    ({"publishers_ok": False}, "허용 안 된 노드"),
    ({"last_cmd_t": 9.4}, "각도 명령 끊김"),
    ({"last_cmd_t": None}, "각도 명령 끊김"),
    ({"last_feedback_t": 9.4}, "관절 피드백 끊김"),
])
def test_laser_off_each_condition(change, reason):
    a = ok_args()
    a.update(change)
    on, why = GATE.decide(**a)
    assert not on and why.startswith(reason)


def test_only_safety_node_may_request_laser():
    assert publishers_allowed(["turret_safety"], ["turret_safety"]) == (True, [])
    assert publishers_allowed([], ["turret_safety"]) == (True, [])
    assert publishers_allowed(["turret_safety", "_ros2cli_123"], ["turret_safety"]) == (False, ["_ros2cli_123"])


# ───────── 팀 인터페이스 단위·부호 변환 (turret_tools turret.yaml ros2: 와 같은 방식, team backend가 씀)
@pytest.mark.parametrize("rc", [
    TCFG["ros2"],
    {"unit": "deg", "sign": {"pan": -1, "tilt": 1}, "zero_deg": {"pan": 180.0, "tilt": -5.0}},
])
def test_team_unit_sign_zero_roundtrip(rc):
    for p, t in ((0.0, 0.0), (30.0, -12.5), (-44.0, 19.0)):
        back = tb.from_interface_values(tb.to_interface_values(p, t, rc), rc)
        assert back == pytest.approx((p, t))


def test_team_mapping_example_values():
    rc = {"unit": "deg", "sign": {"pan": -1, "tilt": 1}, "zero_deg": {"pan": 180.0, "tilt": -5.0}}
    assert tb.to_interface_values(30.0, 10.0, rc) == pytest.approx([150.0, 5.0])
    rc = {"unit": "rad", "sign": {"pan": 1, "tilt": 1}, "zero_deg": {"pan": 0.0, "tilt": 0.0}}
    assert tb.to_interface_values(90.0, 0.0, rc)[0] == pytest.approx(math.pi / 2)
