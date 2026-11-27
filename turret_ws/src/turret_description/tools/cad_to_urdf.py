"""
cad_to_urdf.py — 하드웨어 담당의 터렛 STEP에서 URDF 값을 뽑는다 (ROS 불필요)

  별도 가상환경에: pip install -r tools/requirements-cad.txt   # cadquery-ocp 7.8.1.1.post1 고정 (8.0은 TDF_LabelSequence가 없어 안 됨)
  python tools/cad_to_urdf.py /경로/spray_turret.step
  python tools/cad_to_urdf.py spray_turret.step --can-mass 0.42      # 캔을 저울에 단 값으로

만드는 것 (CAD가 바뀌면 이 스크립트만 다시 돌리면 됨)
  meshes/*.stl              링크별 모양 (링크 좌표계, m 단위)
  urdf/turret_cad.xacro     관절 위치, 카메라·노즐 위치, 링크별 visual·collision·inertial (자동 생성, 손으로 고치지 말 것)
                            visual은 use_meshes(turret.xacro의 인자)가 false면 메시 대신 부품별 상자(캔은 원기둥)
  config/keepout_self_cad.yaml  터렛 자기 간섭 금지 구역 (pan 방향별 tilt 상한) → check_turret.py가 상판·라이다와 합침
  cad_report.txt            찾은 축·위치, 자기 간섭으로 정한 tilt 범위, 질량 가정

CAD에서 자동으로 찾는 것
  pan 축   : pan 모터(MX-106) 혼의 원통축. 방향 = 모터 몸통 → 혼 (= 위)
  tilt 축  : tilt 모터(MX-106) 혼의 원통축
  앞 방향  : 카메라 렌즈 원통축 (tilt 축 → 카메라 쪽)
  turret_mount 원점 : pan 축 위, pan 모터 바닥면 (상판 윗면에 닿는 면이라고 가정)
  카메라   : 렌즈 원통축 위, 렌즈 앞면 중심
  노즐     : CAD에 분사 구멍이 없음 → 가정: 캔 윗면 높이, nozzle_press 앞면 (덮개가 앞쪽만 열려 있어 앞으로 분사)
Fusion은 Y가 위라서 CAD (x, y, z) → URDF (x 앞, y 왼쪽, z 위) 변환을 축 방향으로 계산한다.
"""
import argparse
import math
import os
import struct
from collections import defaultdict

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, ".."))

# ───────── 부품 → 링크 배정 (CAD 부품 이름이 바뀌면 여기만 고침) ─────────
# 이름은 STEP의 occurrence 이름 앞부분과 비교 (예: "MX-106T v1:1")
PAN_MOTOR = "MX-106T v1:1"      # 상판에 고정, 혼이 위를 봄
TILT_MOTOR = "MX-106T v1:2"     # 몸통이 캔과 같이 숙여짐, 혼은 neck_mount에 고정
CAMERA = "cam v1"
NOZZLE = "nozzle_press"
CAN = "dummy_spray"
PARTS = {
    # 이름 앞부분: (링크, 메시 그룹, 질량 종류)
    "MX-106T v1:1": ("turret_mount", "mount", "mx106"),
    "neck_mount": ("turret_pan_link", "pan_frame", "print"),
    "MX-106T v1:2": ("turret_tilt_link", "tilt_dxl", "mx106"),
    "AX-12": ("turret_tilt_link", "tilt_dxl", "ax12"),
    "106_mount": ("turret_tilt_link", "tilt_frame", "print"),
    "spray_mount": ("turret_tilt_link", "tilt_frame", "print"),
    "spray_cap": ("turret_tilt_link", "tilt_frame", "print"),
    "nozzle_press": ("turret_tilt_link", "tilt_frame", "print"),
    "gr": ("turret_tilt_link", "tilt_frame", "print"),
    "dummy_spray": ("turret_tilt_link", "tilt_can", "can"),
    "cam v1": ("turret_tilt_link", "tilt_camera", "camera"),
}
MATERIAL = {"mount": "dxl", "pan_frame": "gray", "tilt_dxl": "dxl", "tilt_frame": "gray",
            "tilt_can": "red", "tilt_camera": "lens"}


# ───────── STEP 읽기 ─────────
def load_step(path):
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    if r.ReadFile(path) != 1:
        raise SystemExit(f"STEP 읽기 실패: {path}")
    r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(lab):
        a = TDataStd_Name()
        return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"

    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    comps = TDF_LabelSequence()
    st.GetComponents_s(roots.Value(1), comps)
    out = {}
    for i in range(1, comps.Length() + 1):
        lab = comps.Value(i)
        out[name(lab)] = st.GetShape_s(lab)      # 어셈블리 위치가 적용된 모양
    return out


def find_part(parts, prefix):
    hits = [n for n in parts if n.startswith(prefix)]
    if len(hits) != 1:
        raise SystemExit(f"부품 '{prefix}'를 찾을 수 없음 (또는 여러 개). STEP 부품: {sorted(parts)}")
    return hits[0]


def bbox(shape):
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, b, False, False)
    return np.array(b.Get()).reshape(2, 3)


def cylinders(shape):
    """원통면 목록: (축 방향, 축 위 한 점, 반지름, 면적, 면 중심)"""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.GeomAbs import GeomAbs_Cylinder
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    agg = defaultdict(float)
    cen = defaultdict(lambda: np.zeros(3))
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face_s(e.Current())
        s = BRepAdaptor_Surface(f)
        if s.GetType() == GeomAbs_Cylinder:
            c = s.Cylinder()
            d = np.array([c.Axis().Direction().X(), c.Axis().Direction().Y(), c.Axis().Direction().Z()])
            d = d * (1 if d[np.argmax(np.abs(d))] > 0 else -1)
            p = np.array([c.Axis().Location().X(), c.Axis().Location().Y(), c.Axis().Location().Z()])
            p = p - d * (p @ d)
            g = GProp_GProps()
            BRepGProp.SurfaceProperties_s(f, g)
            k = (tuple(np.round(d, 4)), tuple(np.round(p, 2)), round(c.Radius(), 3))
            agg[k] += g.Mass()
            q = g.CentreOfMass()
            cen[k] = cen[k] + g.Mass() * np.array([q.X(), q.Y(), q.Z()])
        e.Next()
    return sorted(((np.array(k[0]), np.array(k[1]), k[2], v, cen[k] / v) for k, v in agg.items()), key=lambda t: -t[3])


def horn_axis(shape):
    """다이나믹셀 혼 = 같은 축을 공유하는 동심 원통이 가장 많은 축. (방향, 축 위 점, 혼 원통면 중심)"""
    groups = defaultdict(list)
    for d, p, r, a, c in cylinders(shape):
        groups[(tuple(np.round(d, 3)), tuple(np.round(p, 1)))].append((r, a, c))
    (d, p), lst = max(groups.items(), key=lambda kv: (len(kv[1]), sum(x[1] for x in kv[1])))
    r, a, c = max(lst, key=lambda x: x[0])       # 가장 큰 동심 원통 = 혼 바깥면
    return np.array(d), np.array(p), c


def mass_props(shape):
    """(부피 mm³, 무게중심 mm, 무게중심 기준 관성(밀도 1) mm⁵)"""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    c = g.CentreOfMass()
    m = g.MatrixOfInertia()
    I = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    return g.Mass(), np.array([c.X(), c.Y(), c.Z()]), I


def triangles(shape, lin=0.25, ang=0.35):
    """CAD 좌표(mm) 삼각형 (N,3,3), 바깥 법선 방향으로 감음"""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    BRepMesh_IncrementalMesh(shape, lin, False, ang, True)
    out = []
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face_s(e.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is not None:
            tr = loc.Transformation()
            P = np.array([[q.X(), q.Y(), q.Z()] for q in (tri.Node(i).Transformed(tr) for i in range(1, tri.NbNodes() + 1))])
            rev = f.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                out.append(P[[a - 1, c - 1, b - 1]] if rev else P[[a - 1, b - 1, c - 1]])
        e.Next()
    return np.array(out)


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float64)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-15
    with open(path, "wb") as fh:
        fh.write(b"turret_description cad_to_urdf.py".ljust(80, b" "))
        fh.write(struct.pack("<I", len(tris)))
        rec = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
        rec["n"], rec["v"] = n, tris
        fh.write(rec.tobytes())


# ───────── 회전 도우미 ─────────
def rot(axis, q):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def fmt(v, nd=5):
    return " ".join(f"{x:.{nd}f}".rstrip("0").rstrip(".") if abs(x) > 10 ** -nd else "0" for x in np.atleast_1d(v))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("step")
    ap.add_argument("--out", default=PKG, help="turret_description 폴더")
    ap.add_argument("--mx106-mass", type=float, default=0.153, help="MX-106T 1개 [kg] (데이터시트)")
    ap.add_argument("--ax12-mass", type=float, default=0.0546, help="AX-12A [kg] (데이터시트)")
    ap.add_argument("--can-mass", type=float, default=0.35, help="스프레이 캔 [kg] — 가정값, 저울로 재서 넣기")
    ap.add_argument("--camera-mass", type=float, default=0.03, help="카메라 [kg] — 가정값")
    ap.add_argument("--print-density", type=float, default=600.0,
                    help="출력 부품의 유효 밀도 [kg/m³]. PLA 1240 × 채움 약 50%% 가정")
    ap.add_argument("--clear-mm", type=float, default=0.5,
                    help="이보다 가까우면 '닿음'으로 봄 [mm]. tilt 모터 몸통↔neck_mount 축 방향 간격이 설계상 1 mm라 그보다 작게")
    ap.add_argument("--limit-margin-deg", type=float, default=5.0, help="닿는 각도에서 이만큼 안쪽을 관절 한계로")
    a = ap.parse_args()

    parts = load_step(a.step)
    report = [f"원본: {os.path.basename(a.step)}  (부품 {len(parts)}개)"]

    # 링크 배정 확인
    assign = {}
    for n in parts:
        key = next((k for k in PARTS if n.startswith(k)), None)
        if key is None:
            raise SystemExit(f"배정 안 된 부품: {n} → PARTS에 추가할 것")
        assign[n] = (key,) + PARTS[key]

    # ── 축 찾기 (CAD 좌표, mm)
    pm_name, tm_name = find_part(parts, PAN_MOTOR), find_part(parts, TILT_MOTOR)
    pan_d, pan_p, pan_horn_c = horn_axis(parts[pm_name])
    tilt_d, tilt_p, _ = horn_axis(parts[tm_name])
    pm_box = bbox(parts[pm_name])
    # 위 = 모터 몸통 중심 → 혼 (혼은 몸통 한쪽 끝에 붙어 있음)
    up = pan_d if (pan_horn_c - pm_box.mean(0)) @ pan_d > 0 else -pan_d
    cam_name = find_part(parts, CAMERA)
    cam_d, cam_p = cylinders(parts[cam_name])[0][:2]
    cam_box = bbox(parts[cam_name])
    cam_c = cam_box.mean(0)
    # 앞 = tilt 축에서 카메라 쪽 (위·tilt 축에 수직으로 맞춤)
    fwd = cam_d * (1 if (cam_c - tilt_p) @ cam_d > 0 else -1)
    fwd = fwd - up * (fwd @ up)
    fwd /= np.linalg.norm(fwd)
    left = np.cross(up, fwd)
    M = np.vstack([fwd, left, up])                          # CAD → URDF 회전 (행 = URDF 축의 CAD 방향)
    if abs(abs(tilt_d @ left) - 1) > 1e-3:
        raise SystemExit(f"tilt 축이 좌우 방향이 아님: {tilt_d} (left={left})")
    if abs(abs(cam_d @ fwd) - 1) > 1e-2:
        print(f"주의: 카메라 렌즈축이 수평이 아님 (tilt 0°에서 {math.degrees(math.asin(cam_d @ up)):+.1f}°)")

    def to_u(p_cad, origin):
        return M @ (np.asarray(p_cad) - origin) / 1000.0

    # 원점들 (CAD mm)
    def corners(b):
        return np.array([[x, y, z] for x in b[:, 0] for y in b[:, 1] for z in b[:, 2]])
    h = corners(pm_box) @ up
    o_mount = pan_p + up * (h.min() - pan_p @ up)           # pan 축 위, pan 모터 바닥면
    o_pan = pan_p + up * (h.max() - pan_p @ up)             # pan 축 위, 혼 윗면
    o_tilt = tilt_p + tilt_d * ((o_pan - tilt_p) @ tilt_d)  # tilt 축 위, pan 축과 가장 가까운 점
    pan_axis_h = (o_pan - o_mount) @ up / 1000
    tilt_rel = to_u(o_tilt, o_pan)                          # pan 관절 → tilt 관절 (URDF, m)

    # 카메라: 렌즈축 위, 앞쪽 끝 (렌즈 앞면 중심)
    cam_front = (corners(cam_box) @ fwd).max()
    cam_axis_pt = cam_p + cam_d * ((cam_c - cam_p) @ cam_d)
    cam_pt = cam_axis_pt + fwd * (cam_front - cam_axis_pt @ fwd)
    cam_u = to_u(cam_pt, o_tilt)

    # 노즐(가정): nozzle_press 축 위, 캔 윗면 높이, nozzle_press 앞면
    noz_name, can_name = find_part(parts, NOZZLE), find_part(parts, CAN)
    noz_cyl = next(c for c in cylinders(parts[noz_name]) if abs(abs(c[0] @ up) - 1) < 1e-3)
    can_box = bbox(parts[can_name])
    can_top = (corners(can_box) @ up).max()
    noz_axis = noz_cyl[1]
    noz_pt = noz_axis - up * (noz_axis @ up) + up * can_top + fwd * noz_cyl[2]
    noz_u = to_u(noz_pt, o_tilt)

    report += ["", "[CAD에서 찾은 축과 위치] (CAD 좌표 mm → URDF m)",
               f"  CAD→URDF: x(앞)=CAD({fmt(fwd, 3)}), y(왼쪽)=CAD({fmt(left, 3)}), z(위)=CAD({fmt(up, 3)})",
               f"  pan 축: CAD 점 ({fmt(pan_p, 1)}) 방향 ({fmt(pan_d, 3)}) (MX-106 혼 원통축)",
               f"  tilt 축: CAD 점 ({fmt(tilt_p, 1)}) 방향 ({fmt(tilt_d, 3)})",
               f"  turret_mount 원점(pan 모터 바닥면): CAD ({fmt(o_mount, 1)})",
               f"  pan 관절 높이(혼 윗면): turret_mount 위 {pan_axis_h * 1000:.1f} mm",
               f"  tilt 관절: pan 관절에서 (앞 {tilt_rel[0] * 1000:+.1f}, 왼 {tilt_rel[1] * 1000:+.1f}, 위 {tilt_rel[2] * 1000:+.1f}) mm",
               f"  카메라 렌즈 앞면 중심: tilt 관절에서 (앞 {cam_u[0] * 1000:+.1f}, 왼 {cam_u[1] * 1000:+.1f}, 위 {cam_u[2] * 1000:+.1f}) mm",
               f"  노즐(가정): tilt 관절에서 (앞 {noz_u[0] * 1000:+.1f}, 왼 {noz_u[1] * 1000:+.1f}, 위 {noz_u[2] * 1000:+.1f}) mm",
               "    ※ CAD에 분사 구멍이 없음. 캔 윗면 높이 + nozzle_press 앞면으로 가정 (덮개가 앞쪽만 열려 있음)"]

    origins = {"turret_mount": o_mount, "turret_pan_link": o_pan, "turret_tilt_link": o_tilt}

    # ── 질량·관성
    fixed_mass = {"mx106": a.mx106_mass, "ax12": a.ax12_mass, "can": a.can_mass, "camera": a.camera_mass}
    link_parts = defaultdict(list)
    report += ["", "[질량] (★ = 가정값. 실물을 달아보면 --옵션으로 바꿔 다시 실행)"]
    for n, (key, link, group, kind) in sorted(assign.items(), key=lambda kv: kv[1][1]):
        V, c, I1 = mass_props(parts[n])
        m = fixed_mass[kind] if kind in fixed_mass else a.print_density * V * 1e-9
        Im = I1 * (m / V) * 1e-6 if V > 0 else np.zeros((3, 3))      # kg·m²
        cu = to_u(c, origins[link])
        Iu = M @ Im @ M.T
        link_parts[link].append((m, cu, Iu))
        star = "" if kind in ("mx106", "ax12") else " ★"
        src = {"mx106": "데이터시트", "ax12": "데이터시트", "can": "가정", "camera": "가정",
               "print": f"부피 {V / 1000:.1f} cm³ × {a.print_density:.0f} kg/m³"}[kind]
        report.append(f"  {n:<16} → {link:<17} {m * 1000:6.1f} g  ({src}){star}")
    inertials = {}
    for link, lst in link_parts.items():
        mt = sum(m for m, _, _ in lst)
        com = sum(m * c for m, c, _ in lst) / mt
        I = np.zeros((3, 3))
        for m, c, Ii in lst:
            r = c - com
            I += Ii + m * ((r @ r) * np.eye(3) - np.outer(r, r))
        inertials[link] = (mt, com, I)
    mt, com, _ = inertials["turret_tilt_link"]
    torque = mt * 9.81 * math.hypot(com[0], com[2])
    report.append(f"  tilt 쪽 합계 {mt * 1000:.0f} g, 무게중심 tilt 축에서 앞 {com[0] * 1000:+.0f} mm 위 {com[2] * 1000:+.0f} mm"
                  f" → 최악 정지 토크 약 {torque:.2f} N·m (MX-106 정지 토크 8.4 N·m)")

    # ── 메시와 충돌 상자
    os.makedirs(os.path.join(a.out, "meshes"), exist_ok=True)
    group_tris = defaultdict(list)
    part_tris = {}
    collisions = defaultdict(list)
    for n, (key, link, group, kind) in assign.items():
        T = triangles(parts[n])
        Tu = np.einsum("ij,nkj->nki", M, T - origins[link]) / 1000.0
        group_tris[(link, group)].append(Tu)
        part_tris[n] = Tu
        lo, hi = Tu.reshape(-1, 3).min(0), Tu.reshape(-1, 3).max(0)
        collisions[link].append((n, (lo + hi) / 2, hi - lo))
    meshes = defaultdict(list)
    for (link, group), lst in sorted(group_tris.items()):
        fn = f"turret_{group}.stl" if not group.startswith("turret") else f"{group}.stl"
        T = np.concatenate(lst)
        write_stl(os.path.join(a.out, "meshes", fn), T)
        meshes[link].append((fn, MATERIAL[group]))

    # ── tilt 범위: 숙이거나 들 때 tilt 쪽 부품이 neck_mount·pan 모터에 닿기 전까지
    import trimesh
    import fcl  # noqa: F401 (trimesh 충돌 검사에 필요)
    import yaml

    def mesh_of(tris_m):
        t = tris_m.reshape(-1, 3)
        return trimesh.Trimesh(vertices=t, faces=np.arange(len(t)).reshape(-1, 3), process=True)

    def link_of(n):
        return assign[n][1]
    tilt_names = [n for n in assign if link_of(n) == "turret_tilt_link"]
    # tilt 모터 혼은 neck_mount에 볼트로 붙어 늘 닿아 있음 → 혼(축에서 18 mm 안) 삼각형은 빼고 몸통만 검사
    def tilt_part_mesh(n):
        T = part_tris[n]
        if n == tm_name:
            r = np.hypot(T[:, :, 0], T[:, :, 2]).max(1)
            T = T[r > 0.018]
        return mesh_of(T)
    mgr_tilt = trimesh.collision.CollisionManager()
    for n in tilt_names:
        mgr_tilt.add_object(n, tilt_part_mesh(n))
    neck_mgr = trimesh.collision.CollisionManager()
    for n in assign:
        if link_of(n) == "turret_pan_link":
            neck_mgr.add_object(n, mesh_of(part_tris[n]))
    base_mgr = trimesh.collision.CollisionManager()
    for n in assign:
        if link_of(n) == "turret_mount":
            base_mgr.add_object(n, mesh_of(part_tris[n]))

    def set_tilt(tdeg):
        Tt = np.eye(4)
        Tt[:3, :3] = rot([0, 1, 0], math.radians(tdeg))
        Tt[:3, 3] = tilt_rel
        for n in tilt_names:
            mgr_tilt.set_transform(n, Tt)

    def set_pan(pdeg):                                   # turret_mount(고정) → pan 링크 좌표
        Tb = np.eye(4)
        Tb[:3, :3] = rot([0, 0, 1], -math.radians(pdeg))
        Tb[:3, 3] = np.array([0, 0, -pan_axis_h])
        for n in base_mgr._objs:
            base_mgr.set_transform(n, Tb)

    def touches(other, tdeg):
        set_tilt(tdeg)
        return mgr_tilt.min_distance_other(other) * 1000 < a.clear_mm

    def contact_angle(other, sgn, stop=120):
        """tilt를 0°에서 sgn 쪽으로 1°씩 돌려 처음 닿는 각도 (안 닿으면 None)"""
        t = 0
        while abs(t) < stop:
            if touches(other, t + sgn):
                return t + sgn
            t += sgn
        return None

    set_tilt(0)
    c0 = mgr_tilt.min_distance_other(neck_mgr) * 1000
    # (1) neck_mount: pan과 무관 → URDF 관절 한계
    neck_hi = contact_angle(neck_mgr, +1) or 120
    neck_lo = contact_angle(neck_mgr, -1) or -120
    lim_hi, lim_lo = neck_hi - a.limit_margin_deg, neck_lo + a.limit_margin_deg
    # (2) pan 모터(상판에 고정): pan 방향마다 다름 → 금지 구역 (5° 간격 계산, 구간 안에서는 양 끝 중 작은 값)
    step = 5
    base_hit = {}
    for pdeg in range(-180, 181, step):
        set_pan(pdeg)
        base_hit[pdeg] = contact_angle(base_mgr, +1, stop=int(neck_hi) + 1) or 999
    zones = []
    for p0 in range(-180, 180, step):
        hit = min(base_hit[p0], base_hit[p0 + step])
        mt_ = int(math.floor(hit - a.limit_margin_deg))
        if hit >= neck_hi or mt_ >= lim_hi:
            continue
        if zones and zones[-1]["max_tilt_deg"] == mt_ and zones[-1]["pan_deg"][1] == p0:
            zones[-1]["pan_deg"][1] = p0 + step
        else:
            zones.append({"pan_deg": [p0, p0 + step], "max_tilt_deg": mt_})
    for z in zones:
        z["note"] = "CAD 자기 간섭 (tilt 쪽 부품 ↔ pan 모터)"
    report += ["", f"[tilt 범위 — 터렛 자기 간섭] ({a.clear_mm:.1f} mm보다 가까우면 닿음으로 봄)",
               f"  tilt 0°에서 neck_mount와 최소 간격 {c0:.1f} mm (tilt 모터 혼은 neck_mount에 고정이라 검사에서 뺌)",
               f"  neck_mount와 닿는 각도 (pan과 무관): 아래로 {neck_hi:+d}°, 위로 {neck_lo:+d}°",
               f"  → URDF tilt 관절 한계 (여유 {a.limit_margin_deg:.0f}°): {lim_lo:+.0f}° ~ {lim_hi:+.0f}°",
               "  pan 모터(상판 고정)와 닿는 각도 — pan 방향마다 다름 (아래로 숙일 때):",
               "    " + "  ".join(f"{p:+d}°→{'없음' if h == 999 else f'{h:+d}°'}" for p, h in base_hit.items() if p % 30 == 0),
               "  → 금지 구역 (여유 포함, 1° 단위로 내림) → config/keepout_self_cad.yaml"]
    report += [f"    pan {z['pan_deg'][0]:+d}° ~ {z['pan_deg'][1]:+d}°: tilt 상한 {z['max_tilt_deg']:+d}°" for z in zones] or ["    없음"]
    report += ["  ※ pan 모터 몸통이 pan 축보다 앞으로 치우쳐 있어 앞쪽을 볼 때 걸림. CAD 속 자세가 pan 0°라고 가정",
               "  ※ 상판·라이다 간섭은 check_turret.py가 계산해서 이 금지 구역과 합침"]
    with open(os.path.join(a.out, "config", "keepout_self_cad.yaml"), "w", encoding="utf-8") as fh:
        fh.write("# 자동 생성: tools/cad_to_urdf.py — 터렛 자기 간섭(tilt 쪽 부품 ↔ pan 모터) 금지 구역\n"
                 "# check_turret.py가 상판·라이다 금지 구역과 합쳐서 keepout_from_urdf.yaml을 만든다\n")
        yaml.safe_dump({"keepout": zones}, fh, allow_unicode=True, sort_keys=False)

    # ── xacro 쓰기
    def box_xml(c, s):
        return (f'<collision><origin xyz="{fmt(c)}"/><geometry><box size="{fmt(s)}"/></geometry></collision>')

    def simple_visual_xml(n, c, s):
        """메시 없이 그릴 때(use_meshes:=false)의 단순 모양: 부품 충돌 상자와 같은 크기의 상자. 캔은 원기둥(긴 축 방향)"""
        mat = MATERIAL[assign[n][2]]
        if assign[n][0] == CAN:
            ax = int(np.argmax(s))
            r = min(v for i, v in enumerate(s) if i != ax) / 2
            rpy = ["0 1.5708 0", "1.5708 0 0", "0 0 0"][ax]               # 원기둥 기본 축 z → 긴 축
            return (f'<visual><origin xyz="{fmt(c)}" rpy="{rpy}"/><geometry><cylinder radius="{r:.5f}" '
                    f'length="{s[ax]:.5f}"/></geometry><material name="{mat}"/></visual>')
        return (f'<visual><origin xyz="{fmt(c)}"/><geometry><box size="{fmt(s)}"/></geometry>'
                f'<material name="{mat}"/></visual>')

    L = ['<?xml version="1.0"?>',
         "<!-- ★ 자동 생성 파일: tools/cad_to_urdf.py 가 STEP에서 만듦. 손으로 고치지 말고 스크립트를 다시 돌릴 것.",
         f"     원본: {os.path.basename(a.step)} -->",
         '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
         "  <!-- 관절·센서 위치 [m] (URDF 좌표: x 앞, y 왼쪽, z 위) -->",
         f'  <xacro:property name="cad_pan_axis_h" value="{pan_axis_h:.5f}"/>   <!-- turret_mount(상판 윗면) → pan 관절 (혼 윗면) -->',
         f'  <xacro:property name="cad_tilt_xyz" value="{fmt(tilt_rel)}"/>   <!-- pan 관절 → tilt 관절 -->',
         f'  <xacro:property name="cad_cam_xyz" value="{fmt(cam_u)}"/>   <!-- tilt 관절 → 카메라 렌즈 앞면 중심 -->',
         f'  <xacro:property name="cad_nozzle_xyz" value="{fmt(noz_u)}"/>   <!-- tilt 관절 → 노즐 (가정: CAD에 분사 구멍 없음) -->',
         f'  <xacro:property name="cad_tilt_lower" value="{math.radians(lim_lo):.5f}"/>   <!-- {lim_lo:+.0f}°: neck_mount에 {neck_lo:+d}°에서 닿음, 여유 {a.limit_margin_deg:.0f}° (위로) -->',
         f'  <xacro:property name="cad_tilt_upper" value="{math.radians(lim_hi):.5f}"/>   <!-- {lim_hi:+.0f}°: neck_mount에 {neck_hi:+d}°에서 닿음, 여유 {a.limit_margin_deg:.0f}° (아래로). pan별 추가 제한은 config/keepout_self_cad.yaml -->',
         ""]
    for link in ("turret_mount", "turret_pan_link", "turret_tilt_link"):
        m, c, I = inertials[link]
        L.append(f'  <xacro:macro name="cad_body_{link}">')
        L.append('    <xacro:if value="${use_meshes}">')
        for fn, mat in meshes[link]:
            L.append(f'      <visual><geometry><mesh filename="${{turret_mesh_dir}}/{fn}"/></geometry><material name="{mat}"/></visual>')
        L.append("    </xacro:if>")
        L.append('    <xacro:unless value="${use_meshes}">   <!-- 메시 없이: 부품별 단순 모양 -->')
        for n, cc, ss in collisions[link]:
            L.append("      " + simple_visual_xml(n, cc, ss))
        L.append("    </xacro:unless>")
        for n, cc, ss in collisions[link]:
            L.append(f"    <!-- {n} -->")
            L.append("    " + box_xml(cc, ss))
        L.append(f'    <inertial><origin xyz="{fmt(c)}"/><mass value="{m:.4f}"/>'
                 f'<inertia ixx="{I[0, 0]:.4e}" ixy="{I[0, 1]:.4e}" ixz="{I[0, 2]:.4e}" '
                 f'iyy="{I[1, 1]:.4e}" iyz="{I[1, 2]:.4e}" izz="{I[2, 2]:.4e}"/></inertial>')
        L.append("  </xacro:macro>")
    L.append("</robot>")
    with open(os.path.join(a.out, "urdf", "turret_cad.xacro"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(L) + "\n")
    with open(os.path.join(a.out, "cad_report.txt"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(report) + "\n")
    print("\n".join(report))
    print(f"\n→ {os.path.join(a.out, 'urdf', 'turret_cad.xacro')}, meshes/, cad_report.txt")


if __name__ == "__main__":
    main()
