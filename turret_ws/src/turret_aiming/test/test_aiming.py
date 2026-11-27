"""조준 계산 시험 (ROS 없이):  python3 -m pytest src/turret_aiming/test -q

가짜 장면은 aim_solver와 '독립된' 코드로 만든다: 카메라·레이저 자세는 scipy Rotation으로 직접 조립,
화소는 cv2.projectPoints / cv2.fisheye.projectPoints 로 투영. 같은 코드로 만들고 같은 코드로 검사하지 않게.
"""
import math
import os
import sys

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from turret_aiming.geometry import aim_pixel, pixel_ray_optical, target_by_box, target_by_plane  # noqa: E402
from turret_aiming.kinematics import UrdfChain, laser_q, ray_angle_deg, solve_laser  # noqa: E402
from turret_aiming.laser_truth_node import truth  # noqa: E402
from turret_driver.tools_path import find_turret_tools, import_tools_module  # noqa: E402

common = import_tools_module(find_turret_tools(), "common")

# ── 시험용 로봇 (실제 터렛과 비슷한 구조: 뒤를 보게 장착, pan z축, tilt y축, 카메라 앞·위, 레이저는 카메라보다 15 cm 위)
MOUNT = (0.24, 0.08, 0.32)
PAN_H, TILT_H = 0.055, 0.0345
CAM = (0.143, -0.0007, 0.060)
LAS = (0.080, -0.0007, 0.2085)
URDF = f"""<robot name="t">
  <link name="base_footprint"/><link name="mount"/><link name="pan"/><link name="tilt"/>
  <link name="turret_camera_link"/><link name="turret_camera_optical_frame"/><link name="turret_laser_link"/>
  <joint name="m" type="fixed"><parent link="base_footprint"/><child link="mount"/>
    <origin xyz="{MOUNT[0]} {MOUNT[1]} {MOUNT[2]}" rpy="0 0 {math.pi}"/></joint>
  <joint name="turret_pan_joint" type="revolute"><parent link="mount"/><child link="pan"/>
    <origin xyz="0 0 {PAN_H}"/><axis xyz="0 0 1"/><limit lower="-0.78" upper="0.78" effort="1" velocity="1"/></joint>
  <joint name="turret_tilt_joint" type="revolute"><parent link="pan"/><child link="tilt"/>
    <origin xyz="0 0 {TILT_H}"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="0.35" effort="1" velocity="1"/></joint>
  <joint name="c" type="fixed"><parent link="tilt"/><child link="turret_camera_link"/><origin xyz="{CAM[0]} {CAM[1]} {CAM[2]}"/></joint>
  <joint name="o" type="fixed"><parent link="turret_camera_link"/><child link="turret_camera_optical_frame"/>
    <origin rpy="{-math.pi / 2} 0 {-math.pi / 2}"/></joint>
  <joint name="l" type="fixed"><parent link="tilt"/><child link="turret_laser_link"/><origin xyz="{LAS[0]} {LAS[1]} {LAS[2]}"/></joint>
</robot>"""
CHAIN = UrdfChain(URDF)
K = np.array([[448.1, 0, 640], [0, 448.1, 360], [0, 0, 1.0]])
KF = np.array([[666.7, 0, 640], [0, 666.7, 360], [0, 0, 1.0]])
DF = np.array([0.02, -0.01, 0.0, 0.0])


def indep_pose(pan, tilt, frame):
    """scipy Rotation으로 직접 조립한 자세 (kinematics.py를 안 씀) → (R, t) base 기준"""
    R = Rotation.from_euler("z", math.pi)
    t = np.array(MOUNT) + R.apply([0, 0, PAN_H])
    R = R * Rotation.from_euler("z", pan)
    t = t + R.apply([0, 0, TILT_H])
    R = R * Rotation.from_euler("y", tilt)
    if frame == "laser":
        return R.as_matrix(), t + R.apply(LAS)
    t = t + R.apply(CAM)
    R = R * Rotation.from_euler("xyz", [-math.pi / 2, 0, -math.pi / 2])   # optical
    return R.as_matrix(), t


def project(point, pan, tilt, model):
    R, t = indep_pose(pan, tilt, "cam")
    p_cam = R.T @ (np.asarray(point) - t)
    if model == "fisheye":
        uv, _ = cv2.fisheye.projectPoints(p_cam.reshape(1, 1, 3), np.zeros(3), np.zeros(3), KF, DF)
    else:
        uv, _ = cv2.projectPoints(p_cam.reshape(1, 3), np.zeros(3), np.zeros(3), K, np.zeros(5))
    return uv.reshape(-1)


INTR = {"pinhole": {"K": K, "dist": np.zeros(5), "model": "pinhole"}, "fisheye": {"K": KF, "dist": DF, "model": "fisheye"}}
TARGETS = [(-1.26, 0.08, 0.20), (-1.75, 1.0, 0.20), (-2.5, -1.2, 0.20)]


def test_fk_matches_independent_pose():
    for pan, tilt in ((0, 0), (0.4, 0.2), (-0.6, -0.3)):
        T = CHAIN.fk("turret_camera_optical_frame", laser_q(pan, tilt))
        R, t = indep_pose(pan, tilt, "cam")
        assert np.allclose(T[:3, :3], R, atol=1e-9) and np.allclose(T[:3, 3], t, atol=1e-9)


@pytest.mark.parametrize("model", ["pinhole", "fisheye"])
def test_pixel_ray_same_as_turret_tools(model):
    """화소 → 광선이 turret_tools common.pixel_to_angles 와 같은 각도, 그리고 화소로 되돌아감"""
    intr = INTR[model]
    for u, v in ((640, 360), (100, 80), (1180, 650), (900, 200)):
        x, y, _ = pixel_ray_optical(common, u, v, intr)
        pan, tilt = common.normalized_to_angles(x, y)
        assert (pan, tilt) == pytest.approx(common.pixel_to_angles(u, v, intr["K"], intr["dist"], model), abs=1e-9)
        assert common.angles_to_pixel(pan, tilt, intr["K"], intr["dist"], model) == pytest.approx((u, v), abs=0.05)


@pytest.mark.parametrize("model", ["pinhole", "fisheye"])
def test_target_by_plane_recovers_point(model):
    for p in TARGETS:
        for pan, tilt in ((0.0, 0.1), (-0.3, 0.2), (0.25, 0.0)):
            u, v = project(p, pan, tilt, model)
            if not (0 <= u < 1280 and 0 <= v < 720):
                continue
            T = CHAIN.fk("turret_camera_optical_frame", laser_q(pan, tilt))
            q, dist = target_by_plane(T, pixel_ray_optical(common, u, v, INTR[model]), 0.20)
            assert np.allclose(q, p, atol=1e-6)
            assert dist == pytest.approx(np.linalg.norm(np.array(p) - indep_pose(pan, tilt, "cam")[1]), abs=1e-6)


@pytest.mark.parametrize("model", ["pinhole", "fisheye"])
def test_target_by_box_recovers_depth(model):
    """높이 0.15 m 그림의 위·아래 끝을 투영해 상자를 만들고 → 깊이·목표점 복원 (어안 가장자리 포함)"""
    H = 0.15
    for p in TARGETS:
        pan, tilt = 0.0, 0.15
        R, t = indep_pose(pan, tilt, "cam")
        depth = (R.T @ (np.array(p) - t))[2]
        top = project(np.array(p) + [0, 0, H / 2], pan, tilt, model)
        bot = project(np.array(p) - [0, 0, H / 2], pan, tilt, model)
        u, v = project(p, pan, tilt, model)
        box = (u - 10, top[1], u + 10, bot[1])
        T = CHAIN.fk("turret_camera_optical_frame", laser_q(pan, tilt))
        q, z = target_by_box(common, T, pixel_ray_optical(common, u, v, INTR[model]), box, INTR[model], H)
        # 판이 카메라를 정면으로 보지 않으면(광선과 수직 아님) 위·아래 끝의 깊이가 달라 몇 % 오차가 생김 → 3 % 허용
        assert z == pytest.approx(depth, rel=0.03)
        assert np.linalg.norm(q - np.array(p)) < 0.03 * depth


def test_ik_laser_passes_through_target_independently_checked():
    for p in TARGETS:
        pan, tilt, miss = solve_laser(CHAIN, p, (0.0, 0.0))
        assert miss < 1e-6
        R, o = indep_pose(pan, tilt, "laser")
        d = R[:, 0]
        v = np.array(p) - o
        assert np.linalg.norm(v - d * (v @ d)) < 1e-6 and v @ d > 0        # 레이저 광선 위, 앞쪽
        assert ray_angle_deg(CHAIN, laser_q(pan, tilt), p) < 1e-4


def test_ik_from_tiny_start_values():
    """시뮬 피드백이 1e-19 같은 값일 때도 수렴 (scipy least_squares 초기 반경 문제 회귀 시험)"""
    for q0 in ((4.3e-19, 3.8e-13), (1e-12, 0.0), (0.0, 0.0), (0.3, 0.1)):
        assert solve_laser(CHAIN, TARGETS[1], q0)[2] < 1e-6


def test_parallax_laser_above_camera():
    """레이저가 카메라보다 위에 있으면 같은 점을 보려고 더 숙여야 함. 차이 = 두 시선의 각도 차 (독립 계산)"""
    p = np.array(TARGETS[0])
    pan, tilt, _ = solve_laser(CHAIN, p, (0, 0))
    # 카메라 광축이 p를 지나는 tilt (pan 0 근처, 수직면 안에서 독립 계산)
    def cam_err(t):
        R, o = indep_pose(pan, t, "cam")
        return (R.T @ (p - o))[1]
    from scipy.optimize import brentq
    tc = brentq(cam_err, -0.5, 0.6)
    _, oc = indep_pose(pan, tc, "cam")
    _, ol = indep_pose(pan, tilt, "laser")
    el = lambda o: math.atan2(o[2] - p[2], np.hypot(*(p[:2] - o[:2])))   # noqa: E731
    assert tilt > tc
    assert (tilt - tc) == pytest.approx(el(ol) - el(oc), abs=2e-3)       # 회전축 위치 차이만큼 근사


def test_aim_pixel_ratio():
    assert aim_pixel((100, 200, 140, 260), 0.5) == (120.0, 230.0)
    assert aim_pixel((100, 200, 140, 260), 0.6) == (120.0, 236.0)


def test_laser_truth_geometry():
    board = {"name": "b", "fire": True, "center": np.array([-1.0, 0.0, 0.2]), "n": np.array([1.0, 0, 0]),
             "eh": np.array([0, 1.0, 0])}
    o = np.array([0.0, 0.0, 0.6])
    d = board["center"] - o
    r = truth(o, d / np.linalg.norm(d), [board], 0.125, 0.15)
    assert r["hit"] == "b" and r["err_mm"] == pytest.approx(0, abs=1e-6)
    d2 = np.array([-1.0, 0.05, 0.2 - 0.6 + 0.03])                           # 판 위 왼쪽 50 mm, 위 30 mm
    r = truth(o, d2 / np.linalg.norm(d2), [board], 0.125, 0.15)
    assert r["dh_mm"] == pytest.approx(50, abs=1e-6) and r["dv_mm"] == pytest.approx(30, abs=1e-6)
    r = truth(o, np.array([1.0, 0, 0]), [board], 0.125, 0.15)               # 반대 방향
    assert r["hit"] is None
