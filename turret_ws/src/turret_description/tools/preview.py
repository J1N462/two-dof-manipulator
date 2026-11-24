"""
preview.py — URDF를 위·옆·비스듬히에서 본 그림으로 저장 (CAD 사진과 비교용, ROS 없이)
  python tools/preview.py                          # pan 0°, tilt 0°
  python tools/preview.py --pan 90 --tilt 30       # 관절 각도 [deg] (pan + = 왼쪽, tilt + = 아래)
결과: turret_preview.png
"""
import argparse
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_turret import DEFAULT_XACRO, Robot, rpy_matrix, tf, vec  # noqa: E402

COLORS = {"turret": "#1D9E75", "camera": "#378ADD", "laser": "#E24B4A", "base": "#888780"}


def shapes(R, q):
    out = []
    for name, l in R.links.items():
        Tl = R.fk(name, q)
        grp = ("camera" if "camera" in name else "laser" if name == "turret_laser_link" else
               "turret" if name.startswith("turret") else "base")
        for v in l.findall("visual"):
            g = v.find("geometry")[0]
            o = v.find("origin")
            T = Tl @ tf(rpy_matrix(*vec(o.get("rpy") if o is not None else None)), vec(o.get("xyz") if o is not None else None))
            if g.tag == "box":
                sx, sy, sz = map(float, g.get("size").split())
                c = np.array([[x, y, z] for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (-sz / 2, sz / 2)])
                edges = [(i, j) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count("1") == 1]
            elif g.tag == "cylinder":
                r, h = float(g.get("radius")), float(g.get("length"))
                a = np.linspace(0, 2 * math.pi, 17)[:-1]
                c = np.array([[r * math.cos(t), r * math.sin(t), z] for z in (-h / 2, h / 2) for t in a])
                n = len(a)
                edges = [(i, (i + 1) % n) for i in range(n)] + [(n + i, n + (i + 1) % n) for i in range(n)] + \
                        [(i, n + i) for i in range(0, n, 4)]
            elif g.tag == "sphere":
                r = float(g.get("radius"))
                a = np.linspace(0, 2 * math.pi, 17)[:-1]
                c = np.array([[r * math.cos(t), r * math.sin(t), 0] for t in a] + [[r * math.cos(t), 0, r * math.sin(t)] for t in a])
                n = len(a)
                edges = [(i, (i + 1) % n) for i in range(n)] + [(n + i, n + (i + 1) % n) for i in range(n)]
            else:
                continue
            w = (T[:3, :3] @ c.T).T + T[:3, 3]
            out.append((grp, w, edges))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pan", type=float, default=0.0)
    ap.add_argument("--tilt", type=float, default=0.0)
    ap.add_argument("--out", default="turret_preview.png")
    a = ap.parse_args()
    import xacro
    R = Robot(xacro.process_file(DEFAULT_XACRO, mappings={"sim_mode": "mock"}).toxml())
    q = {"turret_pan_joint": math.radians(a.pan), "turret_tilt_joint": math.radians(a.tilt)}
    S = shapes(R, q)
    Tl = R.fk("turret_laser_link", q)
    beam = np.array([Tl[:3, 3], Tl[:3, 3] + Tl[:3, 0] * 1.2])
    iso = rpy_matrix(0, 0, 0)
    az, el = math.radians(-135), math.radians(30)          # 비스듬히 (CAD 사진과 비슷한 방향)
    Riso = np.array([[math.cos(az), math.sin(az), 0], [-math.sin(az) * math.sin(el), math.cos(az) * math.sin(el), math.cos(el)]])
    views = [("위에서 (x 앞 →, y 왼쪽 ↑)", lambda p: p[:, [0, 1]]),
             ("옆에서 (x 앞 →, z 위 ↑)", lambda p: p[:, [0, 2]]),
             ("비스듬히", lambda p: (Riso @ p.T).T)]
    plt.rcParams["font.family"] = ["DejaVu Sans"]
    fig, axs = plt.subplots(1, 3, figsize=(16, 5.5))
    for ax, (title, proj) in zip(axs, views):
        for grp, w, edges in S:
            p = proj(w)
            for i, j in edges:
                ax.plot(p[[i, j], 0], p[[i, j], 1], color=COLORS[grp], lw=0.9)
        b = proj(beam)
        ax.plot(b[:, 0], b[:, 1], color=COLORS["laser"], lw=1.5, ls="--")
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.set_title(["top", "side", "iso"][axs.tolist().index(ax)] + f"  pan {a.pan:+.0f}  tilt {a.tilt:+.0f} deg")
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print("저장:", os.path.abspath(a.out), "(초록 = 터렛, 파랑 = 카메라, 빨강 점선 = 레이저 빔, 회색 = 본체 임시 모델)")


if __name__ == "__main__":
    main()
