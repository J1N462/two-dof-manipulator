"""URDF(robot_description)로 순기구학·역기구학 (ROS·urdf_parser_py 없이)

- UrdfChain(xml).fk(link, q) → 뿌리 링크(base_footprint) 기준 4x4 변환
- solve_laser(chain, target, q0) → 레이저 광선(laser 링크의 x축)이 target을 지나는 (pan, tilt) [rad]
  카메라와 레이저 사이의 간격(시차)은 레이저 프레임에서 직접 풀기 때문에 저절로 들어감
"""
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, a):
    k = np.asarray(axis, float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def _vec(s, default=0.0):
    return [float(x) for x in s.split()] if s else [default] * 3


class UrdfChain:
    def __init__(self, xml):
        root = ET.fromstring(xml)
        self.joints = {}
        self.parent_of = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            T = np.eye(4)
            if o is not None:
                T[:3, :3] = rpy_matrix(*_vec(o.get("rpy")))
                T[:3, 3] = _vec(o.get("xyz"))
            a = j.find("axis")
            lim = j.find("limit")
            child = j.find("child").get("link")
            self.joints[j.get("name")] = {
                "type": j.get("type"), "parent": j.find("parent").get("link"), "child": child, "T": T,
                "axis": _vec(a.get("xyz")) if a is not None else [1.0, 0, 0],
                "limit": (float(lim.get("lower", -math.inf)), float(lim.get("upper", math.inf))) if lim is not None else None}
            self.parent_of[child] = j.get("name")
        links = {lk.get("name") for lk in root.findall("link")}
        self.root = next(lk for lk in links if lk not in self.parent_of)

    def fk(self, link, q=None):
        q = q or {}
        T = np.eye(4)
        while link in self.parent_of:
            jn = self.parent_of[link]
            j = self.joints[jn]
            Tj = j["T"].copy()
            if j["type"] in ("revolute", "continuous") and q.get(jn, 0.0) != 0.0:
                R = np.eye(4)
                R[:3, :3] = axis_angle(j["axis"], q[jn])
                Tj = Tj @ R
            T = Tj @ T
            link = j["parent"]
        return T


def laser_q(pan, tilt):
    return {"turret_pan_joint": pan, "turret_tilt_joint": tilt}


def solve_laser(chain, target, q0=(0.0, 0.0), laser_link="turret_laser_link"):
    """레이저 x축 광선이 target(뿌리 기준)을 지나는 (pan, tilt), 남은 거리 [m]"""
    target = np.asarray(target, float)

    def resid(q):
        T = chain.fk(laser_link, laser_q(q[0], q[1]))
        o, d = T[:3, 3], T[:3, 0]
        v = target - o
        perp = v - d * (v @ d)
        return [perp @ T[:3, 1], perp @ T[:3, 2], 0.0 if v @ d > 0 else 10.0]

    # ★ least_squares(trf)는 처음 탐색 반경을 |q0|로 잡음 → q0가 1e-19 같은 아주 작은 값이면 한 걸음도 못 감
    #   (시뮬 관절 피드백이 딱 0이 아니라 1e-13 정도로 들어와서 실제로 생김). 작은 값은 0으로 다듬고, 안 되면 0에서 다시
    starts = [tuple(0.0 if abs(v) < 1e-6 else float(v) for v in q0)]
    if starts[0] != (0.0, 0.0):
        starts.append((0.0, 0.0))
    best = None
    for s in starts:
        r = least_squares(resid, np.asarray(s, float), xtol=1e-12, ftol=1e-12)
        miss = float(np.linalg.norm(r.fun[:2]))
        if best is None or miss < best[2]:
            best = (float(r.x[0]), float(r.x[1]), miss)
        if miss < 1e-6:
            break
    return best


def ray_angle_deg(chain, q, target, laser_link="turret_laser_link"):
    """지금 레이저 방향과 (레이저 원점 → target) 사이 각도 [deg]"""
    T = chain.fk(laser_link, q)
    v = np.asarray(target, float) - T[:3, 3]
    c = float(np.clip(T[:3, 0] @ v / np.linalg.norm(v), -1.0, 1.0))
    return math.degrees(math.acos(c))
