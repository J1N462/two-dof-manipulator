"""
turret_tools 자동 시험 (카메라·하드웨어 없이)
  python -m pytest tests -q
"""
import importlib.util
import math
import os
import sys

import cv2
import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import common  # noqa: E402


def load(name):
    spec = importlib.util.spec_from_file_location(name.replace(".py", ""), os.path.join(ROOT, name))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


K = np.array([[900.0, 0, 640], [0, 905.0, 360], [0, 0, 1]])
DIST = np.array([-0.1, 0.03, 0, 0, 0])


def test_pixel_angle_roundtrip():
    for u, v in [(640, 360), (100, 50), (1200, 700), (900, 200)]:
        p, t = common.pixel_to_angles(u, v, K, DIST)
        u2, v2 = common.angles_to_pixel(p, t, K, DIST)
        assert abs(u2 - u) < 0.05 and abs(v2 - v) < 0.05


def test_pixel_angle_signs():
    # URDF와 같은 약속: pan 왼쪽(반시계)+, tilt 아래+
    p, t = common.pixel_to_angles(1000, 600, K)
    assert p < 0 and t > 0          # 화면 오른쪽 아래 → 오른쪽으로 돌아야 함(pan −), 아래로 숙임(tilt +)
    p, t = common.pixel_to_angles(200, 100, K)
    assert p > 0 and t < 0          # 화면 왼쪽 위 → pan +, tilt −
    p, t = common.pixel_to_angles(640 - 900 * math.tan(math.radians(10)), 360, K)
    assert abs(p - 10) < 1e-6 and abs(t) < 1e-6


def test_laser_parallax_fit_recovers_truth():
    m = load("10_calib_laser.py")
    true = {"u_inf": 652.0, "a": 31.5, "v_inf": 371.0, "b": 18.0}
    ds = [0.5, 1.0, 1.5, 2.0, 3.0]
    us, vs = zip(*[common.laser_ref_pixel(d, true) for d in ds])
    cal, rms = m.fit_parallax(ds, us, vs)
    for k in true:
        assert abs(cal[k] - true[k]) < 1e-6
    assert rms < 1e-6


def test_turret_fit_and_backlash():
    m = load("09_calib_turret.py")
    w = m.FakeTurretWorld(scale=0.97, offset=2.0, bl=0.8, noise=0.0)
    cmds, acts, dirs = [], [], []
    w.move("pan", -30)
    for c, d, measure in m.sweep_values(-25, 25, 5):
        w.move("pan", c)
        if not measure:
            continue
        cmds.append(c)
        acts.append(0.0 - w.apparent("pan", 0.0))
        dirs.append(d)
    s, o, rms = m.fit_axis(np.array(cmds), np.array(acts))
    assert abs(s - 0.97) < 1e-6 and abs(o - 2.0) < 1e-6
    assert abs(m.backlash(cmds, acts, dirs) - 0.8) < 1e-6


def test_turret_actual_cmd_conversion():
    t = common.Turret(verbose=False)
    t.calib = {"pan": {"scale": 0.97, "offset_deg": 2.0}, "tilt": {"scale": -1.02, "offset_deg": -1.0}}
    for ax, val in (("pan", 12.0), ("tilt", -7.5)):
        assert abs(t.cmd_to_actual(ax, t.actual_to_cmd(ax, val)) - val) < 1e-9


def test_laser_interlock():
    t = common.Turret(verbose=False)
    t.calib = None
    t.tilt = -10.0                                  # 실제 tilt 아래+ 약속 → -10 = 위로 10°
    ok, why = t.laser_allowed(False)
    assert not ok and "tilt" in why
    assert t.laser_pulse(0.1) is None and not t.laser_on_state
    t.tilt = 5.0                                    # 아래로 5°
    assert t.laser_allowed(False)[0]
    assert not t.laser_allowed(True)[0]             # 사람이 보이면 금지
    t0 = __import__("time").time()
    assert t.laser_pulse(10.0) is True              # 10초 요청해도 max_on_s로 잘림
    assert __import__("time").time() - t0 < t.cfg["laser_safety"]["max_on_s"] + 0.3
    assert not t.laser_on_state


def test_find_laser_spot():
    off = np.full((480, 640, 3), 60, np.uint8)
    on = off.copy()
    cv2.circle(on, (400, 300), 4, (60, 60, 255), -1)
    s = common.find_laser_spot(off, on)
    assert s and abs(s[0] - 400) < 1.0 and abs(s[1] - 300) < 1.0
    assert common.find_laser_spot(off, off.copy()) is None


def test_confirm_filter():
    f = common.ConfirmFilter(n=3, max_jump_px=20)
    assert not f.update((100, 100)) and not f.update((105, 100))
    assert f.update((108, 102))
    assert not f.update((300, 300))                 # 멀리 튀면 처음부터
    f.update(None)
    assert f.count == 0


def test_distance_from_box():
    box = (0, 100, 50, 100 + 905 * 0.3 / 2.0)       # 높이 0.3 m 물체가 2 m에 있을 때 상자 높이
    assert abs(common.distance_from_box(box, K, 0.3) - 2.0) < 1e-6


def test_yolo_label_roundtrip(tmp_path):
    m = load("04_label_tool.py")
    img = tmp_path / "s1" / "images" / "a.jpg"
    img.parent.mkdir(parents=True)
    txt = m.label_path(str(img))
    boxes = [[10, 20, 110, 220, 0], [300, 40, 350, 90, 0]]
    m.write_yolo(txt, boxes, 640, 480)
    back = m.read_yolo(txt, 640, 480)
    assert np.allclose(np.array(back)[:, :4], np.array(boxes)[:, :4], atol=0.01)
    m.write_yolo(txt, [], 640, 480)                 # 불 없음 = 빈 파일
    assert m.read_yolo(txt, 640, 480) == []


def test_split_by_session_no_leak():
    m = load("05_build_dataset.py")
    sessions = {("siteA", f"s{i}"): [(f"A{i}_{k}.jpg", "", 1, {}) for k in range(10 + i)] for i in range(5)}
    out, warn = m.split_sessions(sessions, [0.7, 0.2, 0.1], 0)
    where = {}
    for split, items in out.items():
        for it in items:
            sess = it[0].split("_")[0]
            where.setdefault(sess, set()).add(split)
    assert all(len(v) == 1 for v in where.values())      # 한 세션은 한 곳에만
    assert out["train"] and out["val"] and out["test"]


def test_split_eval_site():
    m = load("05_build_dataset.py")
    sessions = {("old", "s0"): [("o.jpg", "", 1, {})] * 20, ("new", "s1"): [("n.jpg", "", 1, {})] * 10}
    out, warn = m.split_sessions(sessions, [0.7, 0.2, 0.1], 0, eval_site="new")
    assert all(it[0] == "n.jpg" for it in out["val"] + out["test"])
    assert sum(it[0] == "o.jpg" for it in out["train"]) == 20
    assert warn                                          # 세션 1개라 경고


def test_eval_matching():
    m = load("07_eval_detector.py")
    gts = [(10, 10, 50, 50), (100, 100, 150, 150)]
    preds = [(12, 12, 52, 52, 0.9, 0), (300, 300, 320, 320, 0.8, 0)]
    tp, fp, fn, _, _ = m.match(preds, gts)
    assert (tp, fp, fn) == (1, 1, 1)


def test_hsv_detector_finds_orange_blob():
    img = np.full((240, 320, 3), 90, np.uint8)
    cv2.circle(img, (160, 120), 25, (0, 110, 255), -1)
    det = common.HSVDetector([[[0, 120, 150], [20, 255, 255]]], 100)
    b = det.detect(img)
    assert len(b) == 1 and abs((b[0][0] + b[0][2]) / 2 - 160) < 2


@pytest.mark.skipif(not os.path.exists(os.path.join(ROOT, "models", "yolo11n.onnx")),
                    reason="models/yolo11n.onnx 없음 (사람 검출 모델은 처음 실행 때 자동 다운로드)")
def test_onnx_detector_runs():
    det = common.OnnxYolo(os.path.join(ROOT, "models", "yolo11n.onnx"), conf=0.3)
    assert isinstance(det.detect(np.zeros((480, 640, 3), np.uint8)), list)


# ───────────────────────── 어안 렌즈 ─────────────────────────
KF = np.array([[420.0, 0, 640], [0, 422.0, 360], [0, 0, 1]])
DF = np.array([0.05, -0.02, 0.004, -0.001])


def test_fisheye_pixel_angle_roundtrip():
    # KF는 화면 끝이 광축에서 약 87°인 아주 넓은 어안. 90°에 가까운 맨 끝은 수치적으로 불안정해서 제외
    for u, v in [(640, 360), (120, 90), (1160, 630), (900, 200), (150, 600)]:
        p, t = common.pixel_to_angles(u, v, KF, DF, "fisheye")
        u2, v2 = common.angles_to_pixel(p, t, KF, DF, "fisheye")
        assert abs(u2 - u) < 0.05 and abs(v2 - v) < 0.05


def test_fisheye_wide_angle_at_edge():
    # 같은 픽셀 거리라도 어안이 일반 렌즈 가정보다 훨씬 넓은 각도 → 핀홀로 계산하면 크게 틀림
    p_f, _ = common.pixel_to_angles(40, 360, KF, DF, "fisheye")
    p_p, _ = common.pixel_to_angles(40, 360, KF, None, "pinhole")
    assert p_f > p_p + 5


@pytest.mark.skipif(int(cv2.__version__.split(".")[0]) >= 5,
                    reason="OpenCV 5.0의 cv2.fisheye.calibrate는 수렴이 불안정 → 어안 보정은 OpenCV 4.x에서 (requirements.txt)")
def test_fisheye_calibration_recovers_truth():
    """정답을 아는 어안 카메라로 체커보드 장면을 만들어 보정 → K·D를 되찾는지"""
    m = load("02_calib_camera.py")
    objp = m.board_points(9, 6, 0.03).reshape(-1, 3)
    rng = np.random.default_rng(1)
    obj_list, img_list = [], []
    for _ in range(25):
        rv = rng.uniform(-0.6, 0.6, 3)
        tv = np.array([rng.uniform(-0.25, 0.1), rng.uniform(-0.15, 0.05), rng.uniform(0.25, 0.5)])
        pts, _ = cv2.fisheye.projectPoints(objp.reshape(-1, 1, 3).astype(np.float64), rv, tv, KF, DF)
        pts = pts.reshape(-1, 2)
        if (pts[:, 0] < 0).any() or (pts[:, 0] > 1280).any() or (pts[:, 1] < 0).any() or (pts[:, 1] > 720).any():
            continue
        obj_list.append(objp.reshape(-1, 1, 3).astype(np.float32))
        img_list.append((pts + rng.normal(0, 0.05, pts.shape)).reshape(-1, 1, 2).astype(np.float32))
    assert len(img_list) >= 12
    rms, Kc, Dc, per = m.calibrate(obj_list, img_list, (1280, 720), fisheye=True)
    assert rms < 0.2
    assert abs(Kc[0, 0] - 420) / 420 < 0.01 and abs(Kc[1, 1] - 422) / 422 < 0.01
    # 계수 하나하나보다 '각도 변환'이 정답과 같은지가 중요. 체커보드가 덮은 범위(광축에서 ~60°) 안에서 비교
    # (덮지 않은 맨 가장자리는 외삽이라 1° 이상 틀릴 수 있음 → 실제 보정 때 가장자리까지 비춰야 하는 이유)
    for u, v in [(300, 200), (980, 520), (640, 360), (400, 560)]:
        a = common.pixel_to_angles(u, v, KF, DF, "fisheye")
        b = common.pixel_to_angles(u, v, Kc, Dc, "fisheye")
        assert abs(a[0] - b[0]) < 0.3 and abs(a[1] - b[1]) < 0.3


def test_undistorted_px_roundtrip_and_parallax_model():
    intr = {"K": KF, "dist": DF, "model": "fisheye"}
    for u, v in [(100, 80), (700, 400), (1200, 650)]:
        uu, vv = common.to_undist_px(u, v, intr)
        u2, v2 = common.undist_px_to_raw(uu, vv, intr)
        assert abs(u2 - u) < 0.05 and abs(v2 - v) < 0.05
    # 레이저가 카메라 오른쪽 35 mm·아래 20 mm, 광축과 평행 → 왜곡을 편 화면에서 u = cx + fx*0.035/d
    cal = {"u_inf": 640.0, "a": 420 * 0.035, "v_inf": 360.0, "b": 422 * 0.020}
    for d in (0.5, 1.0, 3.0):
        u, v = common.laser_ref_pixel(d, cal)
        pan, tilt = common.undist_px_to_angles(u, v, KF)
        assert abs(pan - (-math.degrees(math.atan(0.035 / d)))) < 1e-6   # 오른쪽에 있으니 pan −
        assert tilt > 0


def test_distance_from_box_fisheye():
    """어안 화면 가장자리에서도 상자 높이로 거리를 맞게 추정 (intr를 넘기면 왜곡을 편 뒤 계산)"""
    intr = {"K": KF, "dist": DF, "model": "fisheye"}
    H, d = 0.15, 1.5
    for x in (0.0, 1.2):                                  # 가운데, 옆으로 많이 치우친 곳
        top = common.distort_normalized(x / d, -H / 2 / d, KF, DF, "fisheye")
        bot = common.distort_normalized(x / d, H / 2 / d, KF, DF, "fisheye")
        box = (top[0] - 5, top[1], top[0] + 5, bot[1])
        assert abs(common.distance_from_box(box, KF, H, intr) - d) < 0.03


# ───────────────────────── 하드웨어 연결(backend) ─────────────────────────
def test_ros2_value_mapping_roundtrip():
    tb = load("turret_backend.py")
    for rc in ({"unit": "rad", "sign": {"pan": 1, "tilt": 1}, "zero_deg": {"pan": 0, "tilt": 0}},
               {"unit": "deg", "sign": {"pan": -1, "tilt": 1}, "zero_deg": {"pan": 180, "tilt": -5}}):
        vals = tb.to_interface_values(12.5, -7.0, rc)
        back = tb.from_interface_values(vals, rc)
        assert abs(back[0] - 12.5) < 1e-9 and abs(back[1] + 7.0) < 1e-9
    rc = {"unit": "rad", "sign": {"pan": 1, "tilt": 1}, "zero_deg": {"pan": 0, "tilt": 0}}
    assert abs(tb.to_interface_values(90, 0, rc)[0] - math.pi / 2) < 1e-12


def test_keepout_clamps_tilt():
    t = common.Turret(verbose=False)
    t.calib = None
    # 시험용 구역: 명령 한계(pan ±44, tilt 상한 19) 안쪽에 둬야 금지 구역 효과가 보임
    t.cfg = dict(t.cfg, keepout=[{"pan_deg": [20, 40], "max_tilt_deg": 15},
                                 {"pan_deg": [30, 40], "max_tilt_deg": 10}])
    assert t.clamp(35, 40) == (35, 10)          # 겹치면 더 낮은 상한
    assert t.clamp(25, 40) == (25, 15)
    v = t.cfg["limits"]["tilt"][1] - 1           # 관절 명령 한계 안쪽 값
    assert t.clamp(0, v)[1] == v                 # 금지 구역 밖은 그대로
    assert t.clamp(0, 999)[1] == t.cfg["limits"]["tilt"][1]


def test_keepout_config_matches_urdf_check():
    """turret.yaml의 keepout 형식이 맞는지 (URDF 점검 스크립트가 만든 값). 비어 있으면 통과
    (2026-11-27: 하드웨어 tilt 한계 +20°가 CAD 간섭 각도보다 안쪽이라 지금은 빈 리스트)"""
    ko = common.load_yaml("turret.yaml")["keepout"] or []
    assert all(len(z["pan_deg"]) == 2 and z["pan_deg"][0] <= z["pan_deg"][1] for z in ko)
    lim = common.load_yaml("turret.yaml")["limits"]["tilt"]
    assert all(z["max_tilt_deg"] <= lim[1] + 5 for z in ko)     # CAD 기준 금지 구역이 명령 한계와 어긋나지 않음


def test_dryrun_backend_wait_uses_fallback():
    tb = load("turret_backend.py")
    b = tb.DryRunBackend({"settle_s": 0.0}, verbose=False)
    t0 = __import__("time").time()
    assert b.wait_settled(0, 0, {"fallback_s": 0.05})
    assert __import__("time").time() - t0 >= 0.05


# ───────────────────────── 불 모형(이모티콘) ─────────────────────────
def fire_png():
    """불 그림 경로. fire.png(AI 생성 그림)는 저장소에 없으므로, 없으면 Noto 그림(fire_noto.png)으로 대신 시험"""
    p = os.path.join(ROOT, "assets", "emoji", "fire.png")
    return p if os.path.exists(p) else os.path.join(ROOT, "assets", "emoji", "fire_noto.png")


def test_print_target_exact_size(tmp_path):
    m = load("12_make_fire_target.py")
    page, (wmm, hmm) = m.make_page(fire_png(), 150.0)
    assert abs(hmm - 150.0) < 0.2                    # 그림 높이가 정확히 150 mm
    out = m.save_pdf([page], str(tmp_path / "t.pdf"))
    from PIL import Image
    im = Image.open(out) if out.endswith(".png") else None
    assert os.path.getsize(out) > 10000 and im is None


def test_synth_labels_match_emoji(tmp_path):
    """합성한 사진의 라벨 상자가 실제로 붙인 이모티콘 위치와 일치하는지 (핀홀·어안 둘 다)"""
    m = load("13_synth_dataset.py")
    fire = m.load_rgba(fire_png())
    rng = np.random.default_rng(0)

    class A:
        dist, yaw_max, empty_frac = (0.8, 2.0), 50.0, 0.0
    for model in ("pinhole", "fisheye"):
        cam = m.Cam.__new__(m.Cam)
        cam.w, cam.h = 1280, 720
        if model == "fisheye":
            cam.K, cam.dist, cam.model = KF, DF, "fisheye"
        else:
            cam.K, cam.dist, cam.model = np.array([[540.0, 0, 640], [0, 540, 360], [0, 0, 1]]), np.zeros(5), "pinhole"
        n_ok = 0
        for _ in range(15):
            layer, mask = m.make_board(fire, rng)
            r = m.place(cam, layer, mask, 0.15, rng, A.dist, A.yaw_max)
            if r is None:
                continue
            out, mout, info = r
            ys, xs = np.nonzero(mout > 128)
            assert len(xs) > 20
            # 이모티콘 픽셀(불 색)이 상자 안에 있고, 상자 크기가 거리와 맞는 정도인지
            em = out[mout > 128][:, :3].astype(float)
            assert (em[:, 2] > em[:, 0]).mean() > 0.7         # 빨강 > 파랑 (불 색)
            h_px = ys.max() - ys.min() + 1
            assert 0.3 * cam.K[1, 1] * 0.15 / info["dist_m"] < h_px < 2.0 * cam.K[1, 1] * 0.15 / info["dist_m"]
            n_ok += 1
        assert n_ok >= 8
