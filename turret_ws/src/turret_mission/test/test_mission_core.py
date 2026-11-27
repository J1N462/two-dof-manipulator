"""미션 상태머신·정지 타이밍 시험:  python3 -m pytest src/turret_mission/test -q"""
import itertools
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from turret_mission import core as C  # noqa: E402


def test_only_safety_check_leads_to_fire():
    """조사(FIRE)로 가는 전이는 SAFETY_CHECK에서 나오는 것 하나뿐"""
    assert [s for s in C.STATES if C.FIRE in C.TRANSITIONS[s]] == [C.SAFETY_CHECK]


def test_fire_unreachable_without_safety_check():
    """SAFETY_CHECK를 지우면 어느 상태에서 시작해도 FIRE에 못 감 (그래프 탐색)"""
    for start in C.STATES:
        if start in (C.FIRE, C.SAFETY_CHECK):
            continue
        seen, todo = {start}, [start]
        while todo:
            for n in C.TRANSITIONS[todo.pop()]:
                if n != C.SAFETY_CHECK and n not in seen:
                    seen.add(n)
                    todo.append(n)
        assert C.FIRE not in seen


def test_machine_rejects_bad_transitions():
    m = C.Machine()
    for s in (C.SCAN, C.TRACK, C.STOP_REQUESTED, C.SETTLE, C.AIM, C.SAFETY_CHECK, C.FIRE, C.VERIFY, C.RESUME, C.SCAN):
        m.go(s)
    for a, b in itertools.product(C.STATES, C.STATES):
        m = C.Machine(a)
        if a != b and b not in C.TRANSITIONS[a]:
            with pytest.raises(C.BadTransition):
                m.go(b)


def test_every_state_can_end_or_resume():
    """어느 상태에서든 RESUME(재출발 허용)에 갈 수 있음 — 실패해도 미션을 붙잡지 않음"""
    for start in C.STATES:
        seen, todo = {start}, [start]
        while todo:
            for n in C.TRANSITIONS[todo.pop()]:
                if n not in seen:
                    seen.add(n)
                    todo.append(n)
        assert C.RESUME in seen or start == C.IDLE and C.SCAN in seen


def test_predicted_stop_distance():
    x, y, yaw = C.predicted_stop((5.0, 0.0, math.pi), 0.3, 0.3, 0.5)
    assert x == pytest.approx(5.0 - (0.09 + 0.09)) and y == pytest.approx(0.0, abs=1e-12)
    assert C.predicted_stop((0, 0, 0), 0.0, 0.3, 0.5)[0] == 0.0


def test_aim_window_rear_mount():
    """pan 0° = 후방: 로봇이 원점·yaw 0이면 −x 쪽 목표가 pan 0"""
    pan, dist = C.aim_window((0, 0, 0), (0.24 - 2.0, 0.08))
    assert pan == pytest.approx(0, abs=1e-9) and dist == pytest.approx(2.0)
    pan, _ = C.aim_window((0, 0, 0), (0.24 - 2.0, 0.08 + 2.0))     # 로봇 왼쪽 뒤 = 터렛 기준 오른쪽(−)
    assert pan == pytest.approx(-45.0)


def test_stop_decision_waits_until_window_then_fires():
    """복귀(yaw π, −x로 0.3 m/s) 중 왼쪽 벽의 판: 멈출 자리가 조준 범위에 들어오는 순간 정지 요청"""
    target = (2.0, 1.25)
    first = None
    for i in range(500):
        x = 5.0 - i * 0.01
        ok, (pan, dist) = C.stop_decision((x, 0.0, math.pi), 0.3, target, 0.3, 0.5, 38.0, 1.5, 3.5)
        if ok:
            first = x
            break
    assert first is not None
    stop = C.predicted_stop((first, 0.0, math.pi), 0.3, 0.3, 0.5)
    pan, dist = C.aim_window(stop, target)
    assert abs(pan) <= 38.0 + 0.6 and 1.5 <= dist <= 3.5


def test_target_memory():
    m = C.TargetMemory(0.6)
    m.add((2.0, 1.2), "성공")
    assert m.known((2.3, 1.0)) and not m.known((3.0, 1.2))
