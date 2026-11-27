"""
check_turret.py — ROS 없이 터렛 URDF 점검 + 설계 확인 (pip install xacro numpy scipy pyyaml)

  python tools/check_turret.py                                  # urdf/robot.urdf.xacro 펼쳐서 점검
  python tools/check_turret.py --aim-h 0.20 --write-keepout config/keepout_from_urdf.yaml

점검 내용
  1. 좌표계 트리와 관절 목록
  2. 방향 약속: pan + = 왼쪽, tilt + = 아래, camera_optical_frame = z 앞·x 오른쪽·y 아래
  3. 카메라·발사점 높이
  4. 금지 구역: pan 방향마다 터렛(충돌 상자)이 상판·라이다에 닿기 전까지의 tilt 상한
     + 터렛 자기 간섭 금지 구역(config/keepout_self_cad.yaml, cad_to_urdf.py가 CAD 메시로 계산)을 합침
  5. 겨눔 가능 범위: 판에 붙인 불 모형을 거리·방향별로 맞히려면 tilt가 몇 ° 필요한지
     (관절 한계·금지 구역 안인지, 빔이 차체에 가리는지)
  6. 라이다 가림: 터렛 기둥이 라이다 스캔 평면을 몇 ° 가리는지
※ 본체(상판·라이다)는 임시 모델. 팀 URDF로 바꾸면 다시 돌릴 것.
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_XACRO = os.path.join(HERE, "..", "urdf", "robot.urdf.xacro")
DEFAULT_SELF_KEEPOUT = os.path.join(HERE, "..", "config", "keepout_self_cad.yaml")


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

    def prims(self, link, tag="collision"):
        """링크의 visual/collision 형상 목록 [(링크 기준 4x4, 종류, 속성)]"""
        out = []
        l = self.links.get(link)
        if l is None:
            return out
        for v in l.findall(tag):
            g = v.find("geometry")
            if g is None or len(g) == 0:
                continue
            o = v.find("origin")
            T = tf(rpy_matrix(*vec(o.get("rpy") if o is not None else None)), vec(o.get("xyz") if o is not None else None))
            out.append((T, g[0].tag, g[0].attrib))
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


def box_points(size, n=5):
    """상자 겉면 위 점 (모서리·변·면 격자). 상자 중심 기준"""
    sx, sy, sz = size
    g = np.linspace(-0.5, 0.5, n)
    pts = set()
    for a in g:
        for b in g:
            for f in (-0.5, 0.5):
                pts.add((f, a, b))
                pts.add((a, f, b))
                pts.add((a, b, f))
    return np.array(sorted(pts)) * np.array([sx, sy, sz])


def cyl_points(r, h, n=12):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.c_[r * np.cos(t), r * np.sin(t)]
    return np.vstack([np.c_[ring, np.full(n, z)] for z in (-h / 2, 0, h / 2)] + [[[0, 0, -h / 2], [0, 0, h / 2]]])


def load_keepout(path):
    if not path or not os.path.exists(path):
        return []
    import yaml
    with open(path, encoding="utf-8") as fh:
        return (yaml.safe_load(fh) or {}).get("keepout", []) or []


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--xacro", default=DEFAULT_XACRO)
    ap.add_argument("--aim-h", type=float, default=0.20,
                    help="조준점 높이 [m] = 판에 붙인 이모티콘 중심의 바닥에서 높이 (줄자로 재서 넣기)")
    ap.add_argument("--margin-cm", type=float, default=1.0, help="금지 구역 계산 때 상판·라이다와 남길 여유 [cm]")
    ap.add_argument("--self-keepout", default=DEFAULT_SELF_KEEPOUT,
                    help="터렛 자기 간섭 금지 구역 (cad_to_urdf.py가 만듦). 빈 문자열이면 안 씀")
    ap.add_argument("--write-keepout", default=None,
                    help="합친 금지 구역을 이 yaml 파일로 저장 (turret_tools/config/turret.yaml 의 keepout에 붙여 넣기)")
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
    ok = np.cross(f0, Tp[:3, 0])[2] > 0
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
    Tl0 = R.fk("turret_laser_link")
    ok = np.allclose(Tl0[:3, 0], f0, atol=1e-6)
    ok_all &= ok
    print(f"   발사점(turret_laser_link) x축이 카메라와 평행: {'OK' if ok else '틀림'}")

    # ③ 높이
    las = R.fk("turret_laser_link")
    tilt_o = R.fk("turret_tilt_link")[:3, 3]
    print(f"\n③ 높이 (바닥 기준, pan·tilt 0°)\n   tilt 축 {tilt_o[2]:.3f} m, 카메라 {T0[2, 3]:.3f} m, 발사점 {las[2, 3]:.3f} m"
          f" (카메라보다 {(las[2, 3] - T0[2, 3]) * 100:+.1f} cm)\n   카메라 위치 x {T0[0, 3]:+.3f} y {T0[1, 3]:+.3f} (base_footprint 기준)")

    # 상판·라이다 형상 (본체 임시 모델)
    Tb, box = R.visual("base_link", "box")
    Tbase = R.fk("base_link") @ Tb
    bx, by, bz = map(float, box["size"].split())
    deck_z = Tbase[2, 3] + bz / 2
    deck_x = (Tbase[0, 3] - bx / 2, Tbase[0, 3] + bx / 2)
    deck_y = (Tbase[1, 3] - by / 2, Tbase[1, 3] + by / 2)
    Tl, lcyl = R.visual("lidar_link", "cylinder")
    Tlid = R.fk("lidar_link") @ Tl
    lid_r, lid_h = float(lcyl["radius"]), float(lcyl["length"])
    lid_c, lid_z0, lid_z1 = Tlid[:3, 3], Tlid[2, 3] - lid_h / 2, Tlid[2, 3] + lid_h / 2

    # 움직이는 터렛 부분의 겉면 점 (충돌 상자·원통에서). 링크 좌표로 미리 만들어 둠
    local = {}
    for link in ("turret_pan_link", "turret_tilt_link"):
        P = []
        for T, kind, at in R.prims(link, "collision"):
            if kind == "box":
                p = box_points([float(x) for x in at["size"].split()])
            elif kind == "cylinder":
                p = cyl_points(float(at["radius"]), float(at["length"]))
            elif kind == "sphere":
                p = cyl_points(float(at["radius"]), 0.0)
            else:
                continue
            P.append((T[:3, :3] @ p.T).T + T[:3, 3])
        local[link] = np.vstack(P) if P else np.zeros((0, 3))

    def turret_points(q):
        out = []
        for link, P in local.items():
            T = R.fk(link, q)
            out.append((T[:3, :3] @ P.T).T + T[:3, 3])
        return np.vstack(out)

    def hits(q, margin):
        """(상판에 닿음, 라이다에 닿음)"""
        P = turret_points(q)
        on_deck = ((P[:, 0] >= deck_x[0] - margin) & (P[:, 0] <= deck_x[1] + margin) &
                   (P[:, 1] >= deck_y[0] - margin) & (P[:, 1] <= deck_y[1] + margin) & (P[:, 2] < deck_z + margin))
        near_lid = ((P[:, 2] >= lid_z0 - margin) & (P[:, 2] <= lid_z1 + margin) &
                    (np.hypot(P[:, 0] - lid_c[0], P[:, 1] - lid_c[1]) < lid_r + margin))
        return bool(on_deck.any()), bool(near_lid.any())

    def beam_blocked(q, target, n=60):
        """발사점→목표 사이에 로봇 몸체(상판 아래 상자)가 있는지"""
        o = R.fk("turret_laser_link", q)[:3, 3]
        for t in np.linspace(0.02, 0.98, n):
            p = o + (np.asarray(target) - o) * t
            if deck_x[0] <= p[0] <= deck_x[1] and deck_y[0] <= p[1] <= deck_y[1] and deck_z - bz <= p[2] <= deck_z:
                return True
        return False

    # ④ 금지 구역
    margin = a.margin_cm / 100.0
    t_hi = int(math.floor(math.degrees(lim["turret_tilt_joint"][1]) + 1e-9))
    p_lo = int(math.ceil(math.degrees(lim["turret_pan_joint"][0]) - 1e-9))
    p_hi = int(math.floor(math.degrees(lim["turret_pan_joint"][1]) + 1e-9))
    env_max, why = {}, {}
    for pdeg in range(p_lo, p_hi + 1):
        ok_t, reason = t_hi, None
        for tdeg in range(0, t_hi + 1):
            d, l = hits({"turret_pan_joint": math.radians(pdeg), "turret_tilt_joint": math.radians(tdeg)}, margin)
            if d or l:
                ok_t, reason = tdeg - 1, ("상판" if d else "라이다")
                break
        env_max[pdeg], why[pdeg] = max(ok_t, 0), reason
    self_zones = load_keepout(a.self_keepout)
    self_max = {p: t_hi for p in range(p_lo, p_hi + 1)}
    for z in self_zones:
        for p in range(int(z["pan_deg"][0]), int(z["pan_deg"][1]) + 1):
            if p in self_max:
                self_max[p] = min(self_max[p], int(z["max_tilt_deg"]))
    max_tilt, src = {}, {}
    for p in range(p_lo, p_hi + 1):
        m = min(env_max[p], self_max[p])
        max_tilt[p] = m
        src[p] = ("자기 간섭" if self_max[p] <= env_max[p] and self_max[p] < t_hi else why[p] or "")
    zones, cur = [], None
    for p in range(p_lo, p_hi + 1):
        m = max_tilt[p]
        if m >= t_hi:
            if cur:
                zones.append(cur)
                cur = None
            continue
        if cur and cur["max_tilt_deg"] == m and cur["_src"] == src[p]:
            cur["pan_deg"][1] = p
        else:
            if cur:
                zones.append(cur)
            cur = {"pan_deg": [p, p], "max_tilt_deg": m, "_src": src[p]}
    if cur:
        zones.append(cur)
    for z in zones:   # 경계에서 1°씩 넓혀 여유
        z["pan_deg"] = [max(p_lo, z["pan_deg"][0] - 1), min(p_hi, z["pan_deg"][1] + 1)]
        z["note"] = {"자기 간섭": "CAD 자기 간섭 (tilt 쪽 부품 ↔ pan 모터)",
                     "상판": "상판 간섭 (본체 임시 모델 기준)", "라이다": "라이다 간섭 (본체 임시 모델 기준)"}.get(z["_src"], "")
        del z["_src"]
    print(f"\n④ 금지 구역 = pan 방향별 tilt 상한 (관절 한계 {t_hi:+d}°보다 작은 곳만, 상판·라이다 여유 {a.margin_cm:.0f} cm)")
    print(f"   자기 간섭: {os.path.relpath(a.self_keepout) if self_zones else '없음 (파일 없음)'}")
    if not zones:
        print("   없음: 관절 한계 안 어느 방향에서도 끝까지 숙일 수 있음")
    for z in zones:
        print(f"   pan {z['pan_deg'][0]:+4d}° ~ {z['pan_deg'][1]:+4d}°: tilt 상한 {z['max_tilt_deg']:+d}°  ({z['note']})")
    if a.write_keepout:
        import yaml
        with open(a.write_keepout, "w", encoding="utf-8") as fh:
            fh.write("# check_turret.py가 만듦: 상판·라이다 간섭 + CAD 자기 간섭. turret_tools/config/turret.yaml 의 keepout에 붙여 넣기\n")
            yaml.safe_dump({"keepout": zones}, fh, allow_unicode=True, sort_keys=False)
        print(f"   → 저장: {a.write_keepout}")

    def allowed(pq, tq):
        pdeg = int(round(math.degrees(pq)))
        return p_lo <= pdeg <= p_hi and tq <= math.radians(max_tilt.get(pdeg, -999)) + 1e-9

    # ⑤ 겨눔 가능 범위
    pan_axis = R.fk("turret_pan_link")[:3, 3]
    Tm = R.fk("turret_mount")
    yaw = math.atan2(Tm[1, 0], Tm[0, 0])          # 장착 방향 (mount_yaw): pan 0°가 로봇 기준 어디를 보는지

    def wrap(x):
        return (x + math.pi) % (2 * math.pi) - math.pi
    aim_h = a.aim_h
    dirs = (90, 135, 160, 180, 200, 225)
    print(f"\n⑤ 판에 붙인 불 모형 조준 (조준점 높이 {aim_h:.2f} m). 방향 = 로봇 기준 (0° 앞, 90° 왼쪽, 180° 뒤), 숫자 = 필요한 tilt")
    print(f"   {'거리':>5} | " + " | ".join(f"{b:>4}°" + " " * 9 for b in dirs))
    nearest = {b: None for b in dirs}
    for d in (0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 3.0):
        cells = []
        for b in dirs:
            br_ = math.radians(b)
            tgt = pan_axis[:2] + d * np.array([math.cos(br_), math.sin(br_)])
            target = [tgt[0], tgt[1], aim_h]
            if deck_x[0] <= tgt[0] <= deck_x[1] and deck_y[0] <= tgt[1] <= deck_y[1]:
                cells.append("로봇 아래")
                continue
            p0 = wrap(br_ - yaw)                   # 목표 방향을 장착 방향 기준 pan으로
            (pq, tq), miss = solve_aim(R, target, (p0, 0.3))
            pq = (pq + math.pi) % (2 * math.pi) - math.pi
            q = {"turret_pan_joint": pq, "turret_tilt_joint": tq}
            flags = []
            if not (lim["turret_pan_joint"][0] <= pq <= lim["turret_pan_joint"][1]):
                flags.append("pan밖")
            elif tq > lim["turret_tilt_joint"][1]:
                flags.append("한계밖")
            elif not allowed(pq, tq):
                flags.append("금지")
            if beam_blocked(q, target):
                flags.append("가림")
            if miss > 1e-4:
                flags.append("못맞춤")
            if not flags and nearest[b] is None:
                nearest[b] = d
            cells.append(f"{math.degrees(tq):+5.1f}°" + ("" if not flags else " " + ",".join(flags)))
        print(f"   {d:>4.2f}m | " + " | ".join(f"{c:<14}" for c in cells))
    print("   → 방향별로 맞힐 수 있는 가장 가까운 거리: " +
          ", ".join(f"{b}° {'없음' if nearest[b] is None else f'{nearest[b]:.2f} m'}" for b in dirs))
    print("   (한계밖 = tilt 관절 한계 넘음, 금지 = 금지 구역, 가림 = 빔이 차체를 지나감, pan밖 = pan 관절 한계 밖)")

    # ⑥ 라이다 가림
    print()
    spans = []
    for T, kind, at in R.prims("turret_mount", "collision"):
        if kind != "box":
            continue
        Tw = R.fk("turret_mount") @ T
        sx, sy, sz = map(float, at["size"].split())
        if not (Tw[2, 3] - sz / 2 <= lid_c[2] <= Tw[2, 3] + sz / 2):
            continue
        corners = [Tw[:3, 3] + Tw[:3, :3] @ np.array([cx * sx / 2, cy * sy / 2, 0]) for cx in (-1, 1) for cy in (-1, 1)]
        angs = [math.atan2(c[1] - lid_c[1], c[0] - lid_c[0]) for c in corners]
        spans.append((math.degrees(min(angs)), math.degrees(max(angs))))
    if spans:
        lo_, hi_ = min(s[0] for s in spans), max(s[1] for s in spans)
        print(f"⑥ 라이다 가림: pan 모터가 라이다 스캔 평면 높이에 있음 → 방향 {(lo_ + hi_) / 2:+.0f}° 쪽 약 {hi_ - lo_:.0f}° 가림"
              "\n   → Nav2 담당에게 알려서 그 각도를 라이다 필터로 빼거나 장착 높이를 조정")
    else:
        print("⑥ 라이다 가림: 터렛이 스캔 평면 높이에 없음 (가림 없음)")

    print("\n결과:", "방향 약속 모두 OK" if ok_all else "방향 약속에 틀린 곳 있음 ↑",
          "| 터렛 치수는 CAD 기준, 본체(상판·라이다)는 임시 모델 → 팀 URDF가 오면 다시 실행")


if __name__ == "__main__":
    main()
