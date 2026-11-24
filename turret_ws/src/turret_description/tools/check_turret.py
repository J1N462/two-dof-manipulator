"""
check_turret.py — ROS 없이 터렛 URDF 점검 + 설계 확인 (pip install xacro numpy scipy)

  python tools/check_turret.py                       # urdf/robot.urdf.xacro 펼쳐서 점검
  python tools/check_turret.py --fire-height 0.30 --aim-ratio 0.6

점검 내용
  1. 좌표계 트리와 관절 목록
  2. 방향 약속: pan + = 왼쪽, tilt + = 아래, camera_optical_frame = z 앞·x 오른쪽·y 아래
  3. 카메라·레이저 높이
  4. 겨눔 가능 범위: 바닥에 놓인 불 모형을 거리별로 레이저가 맞히려면 tilt가 몇 ° 필요한지 (관절 한계 안인지)
  5. 간섭: tilt를 숙였을 때 원통이 상판에 닿는지, pan을 돌릴 때 원통이 라이다에 닿는지
  6. 라이다 가림: 터렛 기둥이 라이다 스캔 평면을 몇 ° 가리는지
※ 치수가 추정값이면 결과도 추정값. 실측 후 다시 돌릴 것.
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_XACRO = os.path.join(HERE, "..", "urdf", "robot.urdf.xacro")


# ───────── URDF 읽기 / 정기구학 ─────────
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, q):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def tf(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def vec(s, n=3, default=0.0):
    return [float(x) for x in s.split()] if s else [default] * n


class Robot:
    def __init__(self, urdf_xml):
        root = ET.fromstring(urdf_xml)
        self.joints, self.child_of = {}, {}
        self.links = {l.get("name"): l for l in root.findall("link")}
        for j in root.findall("joint"):
            o = j.find("origin")
            ax = j.find("axis")
            lim = j.find("limit")
            d = {"type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
                 "xyz": vec(o.get("xyz") if o is not None else None), "rpy": vec(o.get("rpy") if o is not None else None),
                 "axis": vec(ax.get("xyz") if ax is not None else None, default=0) if ax is not None else [1, 0, 0],
                 "limit": (float(lim.get("lower", 0)), float(lim.get("upper", 0))) if lim is not None else None}
            self.joints[j.get("name")] = d
            self.child_of[d["child"]] = j.get("name")
        parents = {d["parent"] for d in self.joints.values()}
        self.root = next(p for p in parents if p not in self.child_of)

    def fk(self, link, q=None):
        q = q or {}
        chain = []
        while link in self.child_of:
            jn = self.child_of[link]
            chain.append(jn)
            link = self.joints[jn]["parent"]
        T = np.eye(4)
        for jn in reversed(chain):
            j = self.joints[jn]
            T = T @ tf(rpy_matrix(*j["rpy"]), j["xyz"])
            if j["type"] in ("revolute", "continuous"):
                T = T @ tf(axis_angle(j["axis"], q.get(jn, 0.0)))
        return T

    def tree(self, link=None, depth=0, out=None):
        out = [] if out is None else out
        link = link or self.root
        jn = self.child_of.get(link)
        tag = "" if jn is None else f"  ({self.joints[jn]['type']}: {jn})"
        out.append("  " * depth + link + tag)
        for name, j in self.joints.items():
            if j["parent"] == link:
                self.tree(j["child"], depth + 1, out)
        return out

    def visual(self, link, kind):
        """링크의 첫 visual 형상 (origin, 치수)"""
        l = self.links[link]
        for v in l.findall("visual"):
            g = v.find("geometry")
            e = g.find(kind)
            if e is not None:
                o = v.find("origin")
                T = tf(rpy_matrix(*vec(o.get("rpy") if o is not None else None)), vec(o.get("xyz") if o is not None else None))
                return T, e.attrib
        return None, None


# ───────── 조준 풀이 ─────────
def solve_aim(robot, target, q0=(0.0, 0.3)):
    """레이저 광선(laser_link x축)이 target(base_footprint 기준)을 지나는 (pan, tilt)"""
    def resid(q):
        T = robot.fk("turret_laser_link", {"turret_pan_joint": q[0], "turret_tilt_joint": q[1]})
        o, d = T[:3, 3], T[:3, 0]
        v = np.asarray(target) - o
        perp = v - d * (v @ d)
        return [perp @ T[:3, 1], perp @ T[:3, 2], 0.0 if v @ d > 0 else 10.0]
    r = least_squares(resid, q0, xtol=1e-12, ftol=1e-12)
    return r.x, float(np.linalg.norm(r.fun[:2]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--xacro", default=DEFAULT_XACRO)
    ap.add_argument("--aim-h", type=float, default=0.20,
                    help="조준점 높이 [m] = 판에 붙인 이모티콘 중심의 바닥에서 높이 (줄자로 재서 넣기)")
    ap.add_argument("--margin-cm", type=float, default=1.0, help="금지 구역 계산 때 남길 여유 [cm]")
    ap.add_argument("--write-keepout", default=None,
                    help="금지 구역을 이 yaml 파일로 저장 (turret_tools/config/turret.yaml 의 keepout에 붙여 넣기)")
    a = ap.parse_args()

    import xacro
    xml = xacro.process_file(a.xacro, mappings={"sim_mode": "mock"}).toxml()
    R = Robot(xml)
    print("① 좌표계 트리")
    print("\n".join("   " + s for s in R.tree()))
    lim = {n: R.joints[n]["limit"] for n in ("turret_pan_joint", "turret_tilt_joint")}
    print(f"   pan 한계 {math.degrees(lim['turret_pan_joint'][0]):+.0f}° ~ {math.degrees(lim['turret_pan_joint'][1]):+.0f}°, "
          f"tilt 한계 {math.degrees(lim['turret_tilt_joint'][0]):+.0f}° ~ {math.degrees(lim['turret_tilt_joint'][1]):+.0f}° (+ = 아래)")

    # ② 방향 약속
    print("\n② 방향 약속 점검")
    ok_all = True
    T0 = R.fk("turret_camera_link")
    f0 = T0[:3, 0]
    Tp = R.fk("turret_camera_link", {"turret_pan_joint": 0.3})
    cross_z = np.cross(f0, Tp[:3, 0])[2]
    ok = cross_z > 0
    ok_all &= ok
    print(f"   pan +0.3 rad → 카메라가 왼쪽(반시계)으로 돎: {'OK' if ok else '틀림'}")
    Tt = R.fk("turret_camera_link", {"turret_tilt_joint": 0.3})
    ok = Tt[:3, 0][2] < f0[2] - 1e-6
    ok_all &= ok
    print(f"   tilt +0.3 rad → 카메라가 아래를 봄: {'OK' if ok else '틀림'}")
    To = R.fk("turret_camera_optical_frame")
    z_fwd = np.allclose(To[:3, 2], T0[:3, 0], atol=1e-9)
    x_right = np.allclose(To[:3, 0], -T0[:3, 1], atol=1e-9)
    y_down = np.allclose(To[:3, 1], -T0[:3, 2], atol=1e-9)
    ok = z_fwd and x_right and y_down
    ok_all &= ok
    print(f"   camera_optical_frame: z 앞 {z_fwd}, x 오른쪽 {x_right}, y 아래 {y_down} → {'OK' if ok else '틀림'}")

    # ③ 높이
    cam_h = R.fk("turret_camera_link")[2, 3]
    las = R.fk("turret_laser_link")
    print(f"\n③ 높이 (바닥 기준, pan·tilt 0°)\n   카메라 {cam_h:.3f} m, 레이저 {las[2, 3]:.3f} m, "
          f"카메라 위치 x {T0[0, 3]:+.3f} y {T0[1, 3]:+.3f} (base_footprint 기준)")

    # 상판·라이다 형상
    Tb, box = R.visual("base_link", "box")
    Tbase = R.fk("base_link") @ Tb
    bx, by, bz = map(float, box["size"].split())
    deck_z = Tbase[2, 3] + bz / 2
    deck_x = (Tbase[0, 3] - bx / 2, Tbase[0, 3] + bx / 2)
    deck_y = (Tbase[1, 3] - by / 2, Tbase[1, 3] + by / 2)
    Tl, lcyl = R.visual("lidar_link", "cylinder")
    Tlid = R.fk("lidar_link") @ Tl
    lid_r, lid_h = float(lcyl["radius"]), float(lcyl["length"])
    Tc, bcyl = R.visual("turret_tilt_link", "cylinder")
    br, bl = float(bcyl["radius"]), float(bcyl["length"])

    def barrel_points(q, n=41):
        T = R.fk("turret_tilt_link", q) @ Tc
        c, ax = T[:3, 3], T[:3, 2]                 # 원통 축 = visual의 z축
        return [c + ax * s for s in np.linspace(-bl / 2, bl / 2, n)]

    def beam_blocked(q, target, n=60):
        """레이저 출발점→목표 사이에 로봇 몸체(상판 아래 상자)가 있는지"""
        o = R.fk("turret_laser_link", q)[:3, 3]
        for t in np.linspace(0.02, 0.98, n):
            p = o + (np.asarray(target) - o) * t
            if deck_x[0] <= p[0] <= deck_x[1] and deck_y[0] <= p[1] <= deck_y[1] and deck_z - bz <= p[2] <= deck_z:
                return True
        return False

    # ④ 겨눔 가능 범위
    pan_axis = R.fk("turret_pan_link")[:3, 3]
    aim_h = a.aim_h
    print(f"\n④ 판에 붙인 불 모형 조준 (조준점 높이 {aim_h:.2f} m). 방향 = 로봇 기준 (0° 앞, 90° 왼쪽, 180° 뒤)")
    print(f"   {'거리':>5} | " + " | ".join(f"{b:>6}° 방향 tilt" for b in (0, 90, 180)))
    need_max = 0.0
    for d in (0.5, 0.75, 1.0, 1.5, 2.0, 3.0):
        cells = []
        for b in (0, 90, 180):
            br_ = math.radians(b)
            tgt = pan_axis[:2] + d * np.array([math.cos(br_), math.sin(br_)])
            target = [tgt[0], tgt[1], aim_h]
            (pq, tq), miss = solve_aim(R, target, (br_ if b <= 180 else br_ - 2 * math.pi, 0.3))
            inlim = lim["turret_tilt_joint"][0] <= tq <= lim["turret_tilt_joint"][1]
            q = {"turret_pan_joint": pq, "turret_tilt_joint": tq}
            if deck_x[0] <= tgt[0] <= deck_x[1] and deck_y[0] <= tgt[1] <= deck_y[1]:
                cells.append("로봇 아래")
                continue
            blocked = beam_blocked(q, target)
            if not blocked and inlim:
                need_max = max(need_max, tq)
            cells.append(f"{math.degrees(tq):+5.1f}°" + (" 한계밖" if not inlim else "") +
                         (" 몸체가림" if blocked else "") + ("" if miss < 1e-4 else " 못맞춤"))
        print(f"   {d:>4.2f}m | " + " | ".join(f"{c:>15}" for c in cells))
    print(f"   → 몸체에 안 가리는 목표 중 가장 많이 숙여야 하는 각도: 약 {math.degrees(need_max):.0f}° 아래"
          "\n   → '몸체가림'은 레이저 빔이 로봇 차체를 지나가야 하는 경우: 그 방향·거리의 불은 못 맞힘")

    # ⑤ 간섭
    print("\n⑤ 간섭 (원통 반지름까지 고려)")
    worst_deck = (1e9, None)
    for tdeg in range(0, int(math.degrees(lim["turret_tilt_joint"][1])) + 1, 5):
        for pdeg in range(-170, 171, 10):
            q = {"turret_pan_joint": math.radians(pdeg), "turret_tilt_joint": math.radians(tdeg)}
            for p in barrel_points(q):
                if deck_x[0] <= p[0] <= deck_x[1] and deck_y[0] <= p[1] <= deck_y[1]:
                    clr = p[2] - br - deck_z
                    if clr < worst_deck[0]:
                        worst_deck = (clr, (pdeg, tdeg))
    first_hit = None
    for tdeg in range(0, int(math.degrees(lim["turret_tilt_joint"][1])) + 1, 1):
        hit = any(deck_x[0] <= p[0] <= deck_x[1] and deck_y[0] <= p[1] <= deck_y[1] and p[2] - br - deck_z < 0
                  for pdeg in range(-170, 171, 10)
                  for p in barrel_points({"turret_pan_joint": math.radians(pdeg), "turret_tilt_joint": math.radians(tdeg)}))
        if hit:
            first_hit = tdeg
            break
    if first_hit is None:
        print(f"   상판: tilt 한계 안에서 닿지 않음 (최소 간격 {worst_deck[0] * 100:.1f} cm)")
    else:
        print(f"   상판: 원통이 상판 위를 향할 때 tilt {first_hit}° 이상 숙이면 닿음 "
              f"(가장 깊은 경우 pan {worst_deck[1][0]}°, tilt {worst_deck[1][1]}°에서 {-worst_deck[0] * 100:.1f} cm 겹침)")
        print("         → 상판 쪽으로 숙일 때는 소프트웨어로 tilt 상한을 따로 둬야 함 (상판 밖을 볼 때는 문제 없음)")
    lid_c, lid_z0, lid_z1 = Tlid[:3, 3], Tlid[2, 3] - lid_h / 2, Tlid[2, 3] + lid_h / 2
    worst_lid, hits = 1e9, []
    for tdeg in range(int(math.degrees(lim["turret_tilt_joint"][0])), int(math.degrees(lim["turret_tilt_joint"][1])) + 1, 1):
        for pdeg in range(-170, 171, 5):
            for p in barrel_points({"turret_pan_joint": math.radians(pdeg), "turret_tilt_joint": math.radians(tdeg)}):
                if lid_z0 - br <= p[2] <= lid_z1 + br:
                    g = math.hypot(p[0] - lid_c[0], p[1] - lid_c[1]) - br - lid_r
                    worst_lid = min(worst_lid, g)
                    if g < 0:
                        hits.append((pdeg, tdeg))
    if not hits:
        print("   라이다: 관절 한계 안에서 닿지 않음")
    else:
        ts = sorted({t for _, t in hits})
        ps = sorted({p_ for p_, _ in hits})
        groups, cur = [], [ps[0], ps[0]]
        for v in ps[1:]:
            if v - cur[1] <= 5:
                cur[1] = v
            else:
                groups.append(cur)
                cur = [v, v]
        groups.append(cur)
        sect = ", ".join(f"{g0:+d}°~{g1:+d}°" for g0, g1 in groups)
        print(f"   라이다: 닿을 수 있음 — pan {sect} 방향에서 tilt {ts[0]:+d}° 이상 숙일 때 "
              f"(최대 {-worst_lid * 100:.1f} cm 겹침)")
        print(f"         → 그 방향에서는 tilt 상한을 {ts[0] - 1:+d}°로 제한 (1 m 이상 떨어진 불은 그 안에서 겨눌 수 있음)")
        if ts[-1] < 0:
            print("         → 위로 드는 자세(tilt −)에서만 생김. 불은 바닥에 있어 위로 들 일이 없으니 tilt 하한을 "
                  f"{ts[-1] + 1:+d}° 정도로 올리면 해결")

    # ⑤-2 금지 구역: pan 방향마다 원통이 상판·라이다에 닿기 직전까지의 tilt 상한
    margin = a.margin_cm / 100.0
    t_hi = int(math.floor(math.degrees(lim["turret_tilt_joint"][1])))
    p_lo = int(math.ceil(math.degrees(lim["turret_pan_joint"][0])))
    p_hi = int(math.floor(math.degrees(lim["turret_pan_joint"][1])))

    def collides(pdeg, tdeg):
        q = {"turret_pan_joint": math.radians(pdeg), "turret_tilt_joint": math.radians(tdeg)}
        for p in barrel_points(q):
            if (deck_x[0] - margin <= p[0] <= deck_x[1] + margin and deck_y[0] - margin <= p[1] <= deck_y[1] + margin
                    and p[2] - br - deck_z < margin):
                return True
            if lid_z0 - br - margin <= p[2] <= lid_z1 + br + margin and \
                    math.hypot(p[0] - lid_c[0], p[1] - lid_c[1]) - br - lid_r < margin:
                return True
        return False

    max_tilt = {}
    for pdeg in range(p_lo, p_hi + 1):
        ok_t = None
        for tdeg in range(0, t_hi + 1):
            if collides(pdeg, tdeg):
                break
            ok_t = tdeg
        max_tilt[pdeg] = ok_t if ok_t is not None else 0
    zones, cur = [], None
    for pdeg in range(p_lo, p_hi + 1):
        m = max_tilt[pdeg]
        if m >= t_hi:
            if cur:
                zones.append(cur)
                cur = None
            continue
        if cur and cur["max_tilt_deg"] == m // 5 * 5:
            cur["pan_deg"][1] = pdeg
        else:
            if cur:
                zones.append(cur)
            cur = {"pan_deg": [pdeg, pdeg], "max_tilt_deg": m // 5 * 5}
    if cur:
        zones.append(cur)
    for z in zones:   # 경계에서 1°씩 넓혀 여유
        z["pan_deg"] = [max(p_lo, z["pan_deg"][0] - 1), min(p_hi, z["pan_deg"][1] + 1)]
        z["note"] = "URDF 추정 치수 기준 (상판·라이다 간섭). 실측 후 다시 계산"
    print(f"\n⑤-2 금지 구역 (여유 {a.margin_cm:.0f} cm, pan 1°·tilt 1° 간격으로 검사, tilt 상한은 5° 단위로 내림)")
    if not zones:
        print("   없음: 관절 한계 안 어느 방향에서도 끝까지 숙일 수 있음")
    for z in zones:
        print(f"   pan {z['pan_deg'][0]:+d}° ~ {z['pan_deg'][1]:+d}°: tilt 상한 {z['max_tilt_deg']:+d}°")
    if a.write_keepout:
        import yaml
        with open(a.write_keepout, "w", encoding="utf-8") as fh:
            yaml.safe_dump({"keepout": zones}, fh, allow_unicode=True, sort_keys=False)
        print(f"   → 저장: {a.write_keepout}")

    # ⑥ 라이다 가림
    Tm, mbox = R.visual("turret_mount", "box")
    Tmount = R.fk("turret_mount") @ Tm
    mx, my, mz = map(float, mbox["size"].split())
    scan_z = lid_c[2]
    if Tmount[2, 3] - mz / 2 <= scan_z <= Tmount[2, 3] + mz / 2:
        corners = [Tmount[:3, 3] + Tmount[:3, :3] @ np.array([sx * mx / 2, sy * my / 2, 0]) for sx in (-1, 1) for sy in (-1, 1)]
        angs = [math.atan2(c[1] - lid_c[1], c[0] - lid_c[0]) for c in corners]
        span = math.degrees(max(angs) - min(angs))
        center = math.degrees(math.atan2(Tmount[1, 3] - lid_c[1], Tmount[0, 3] - lid_c[0]))
        print(f"\n⑥ 라이다 가림: 터렛 기둥이 라이다 스캔 평면 높이에 있음 → 방향 {center:+.0f}° 쪽 약 {span:.0f}° 가림"
              "\n   → Nav2 담당에게 알려서 그 각도를 라이다 필터로 빼거나 장착 높이를 조정")
    else:
        print("\n⑥ 라이다 가림: 터렛 기둥이 스캔 평면 높이에 없음 (가림 없음)")

    print("\n결과:", "방향 약속 모두 OK" if ok_all else "방향 약속에 틀린 곳 있음 ↑", "| 치수는 추정값이므로 실측 후 다시 실행")


if __name__ == "__main__":
    main()
