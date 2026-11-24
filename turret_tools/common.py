"""
common.py — 터렛 도구들이 같이 쓰는 기능

- 설정 읽기/쓰기 (config/*.yaml)
- 카메라 열기
- 불 검출기: 학습된 YOLO(ONNX)가 있으면 그것, 없으면 HSV 색 검출 (같은 사용법)
- 픽셀 ↔ 각도 (카메라 보정 결과 사용, 일반 렌즈·어안 렌즈 둘 다)
- 레이저 점 찾기 (레이저 껐을 때/켰을 때 영상 차이)
- 터렛 구동 (turret_backend.py: dryrun / serial / ros2) + 레이저 안전 규칙 + 금지 구역

좌표·부호 약속 (★ URDF·ROS와 같음. 모든 도구·노드가 이 약속 하나만 씀)
- 화면: u 오른쪽 +, v 아래쪽 +
- pan  + = 위에서 볼 때 반시계 = 왼쪽으로 돎   (ROS 관절 turret_pan_joint, 오른손 법칙 z축)
- tilt + = 아래로 숙임                        (ROS 관절 turret_tilt_joint, 오른손 법칙 y축)
  → 화면 왼쪽에 있는 목표는 pan +, 화면 아래에 있는 목표는 tilt +
- 레이저 보정(laser_calib.yaml)의 u, v는 "왜곡을 편 픽셀"(같은 K의 핀홀 화면) 기준
- 터렛 명령 각도와 실제 각도의 관계는 09_calib_turret.py가 잰 scale/offset으로 변환
"""
import atexit
import csv
import math
import os
import time
import urllib.request

import cv2
import numpy as np
import yaml

ROOT = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(ROOT, "config")
COCO_URL = "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.onnx"


# ───────────────────────── 설정 ─────────────────────────
def path(*p):
    """도구 폴더 기준 경로"""
    return p[0] if os.path.isabs(p[0]) else os.path.join(ROOT, *p)


def load_yaml(name, default=None):
    f = path("config", name) if not os.path.isabs(name) and "/" not in name else path(name)
    if not os.path.exists(f):
        return default
    with open(f, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def save_yaml(name, data):
    f = path("config", name) if not os.path.isabs(name) and "/" not in name else path(name)
    os.makedirs(os.path.dirname(f), exist_ok=True)
    with open(f, "w", encoding="utf-8") as fh:
        yaml.safe_dump(data, fh, allow_unicode=True, sort_keys=False)
    return f


def site():
    return load_yaml("site.yaml")


def append_csv(file, row: dict):
    os.makedirs(os.path.dirname(file), exist_ok=True)
    new = not os.path.exists(file)
    with open(file, "a", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)


# ───────────────────────── 카메라 ─────────────────────────
def open_camera(source=None):
    s = site()["camera"]
    src = s["source"] if source is None else source
    if isinstance(src, str) and src.isdigit():
        src = int(src)
    cap = cv2.VideoCapture(src)
    if isinstance(src, int):
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, s["width"])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, s["height"])
        cap.set(cv2.CAP_PROP_FPS, s["fps"])
    if not cap.isOpened():
        raise RuntimeError(f"카메라/영상을 열 수 없음: {src}")
    return cap


def put_lines(img, lines, org=(8, 22), scale=0.55, color=(0, 255, 255)):
    """여러 줄 글자를 검은 배경 위에 표시 (OpenCV는 한글을 못 그려서 화면 글자는 영어)"""
    h = int(28 * scale / 0.55)
    w = max([cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0][0] for t in lines] + [10]) + 12
    cv2.rectangle(img, (org[0] - 6, org[1] - h + 6), (org[0] + w, org[1] + h * (len(lines) - 1) + 8), (0, 0, 0), -1)
    for i, t in enumerate(lines):
        cv2.putText(img, t, (org[0], org[1] + i * h), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


# ───────────────────────── 검출기 ─────────────────────────
class HSVDetector:
    """색으로 찾는 대체 검출기. 반환 형식은 YOLO와 같음: [(x1,y1,x2,y2,conf,cls)]"""
    name = "hsv"

    def __init__(self, ranges, min_area=150):
        self.ranges = [(np.array(lo), np.array(hi)) for lo, hi in ranges]
        self.min_area = min_area
        self.k = np.ones((5, 5), np.uint8)
        self.last_mask = None

    def detect(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        m = np.zeros(frame.shape[:2], np.uint8)
        for lo, hi in self.ranges:
            m |= cv2.inRange(hsv, lo, hi)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, self.k)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, self.k)
        self.last_mask = m
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for c in cnts:
            a = cv2.contourArea(c)
            if a >= self.min_area:
                x, y, w, h = cv2.boundingRect(c)
                out.append((x, y, x + w, y + h, 1.0, 0))
        return sorted(out, key=lambda b: -(b[2] - b[0]) * (b[3] - b[1]))


class OnnxYolo:
    """ultralytics YOLO를 ONNX로 내보낸 모델 (클래스 수 자동). torch 필요 없음"""
    name = "onnx"

    def __init__(self, model_path, conf=0.5, iou=0.5, imgsz=640, classes=None):
        import onnxruntime as ort
        self.sess = ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
        self.inp = self.sess.get_inputs()[0].name
        self.conf, self.iou, self.sz = conf, iou, imgsz
        self.classes = None if classes is None else set(classes)

    def detect(self, frame, conf=None):
        conf = self.conf if conf is None else conf
        h, w = frame.shape[:2]
        s = self.sz / max(h, w)
        nh, nw = int(round(h * s)), int(round(w * s))
        canvas = np.full((self.sz, self.sz, 3), 114, np.uint8)
        top, left = (self.sz - nh) // 2, (self.sz - nw) // 2
        canvas[top:top + nh, left:left + nw] = cv2.resize(frame, (nw, nh))
        x = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        out = self.sess.run(None, {self.inp: x})[0][0].T            # (N, 4 + 클래스 수)
        scores = out[:, 4:]
        cls = scores.argmax(1)
        cf = scores[np.arange(len(cls)), cls]
        keep = cf >= conf
        if self.classes is not None:
            keep &= np.isin(cls, list(self.classes))
        out, cls, cf = out[keep], cls[keep], cf[keep]
        if len(out) == 0:
            return []
        bx = np.stack([(out[:, 0] - out[:, 2] / 2 - left) / s, (out[:, 1] - out[:, 3] / 2 - top) / s,
                       out[:, 2] / s, out[:, 3] / s], 1)
        idx = np.array(cv2.dnn.NMSBoxes(bx.tolist(), cf.tolist(), conf, self.iou)).flatten()
        res = [(float(bx[i, 0]), float(bx[i, 1]), float(bx[i, 0] + bx[i, 2]), float(bx[i, 1] + bx[i, 3]),
                float(cf[i]), int(cls[i])) for i in idx]
        return sorted(res, key=lambda b: -b[4])


def make_fire_detector(cfg=None, force_hsv=False, model_path=None):
    cfg = cfg or load_yaml("fire_model.yaml")
    mp = path(model_path or cfg["model_path"])
    if not force_hsv and os.path.exists(mp):
        return OnnxYolo(mp, cfg["conf_threshold"], cfg["iou_threshold"], cfg["imgsz"])
    return HSVDetector(cfg["hsv"]["ranges"], cfg["hsv"]["min_area"])


def make_person_detector(cfg=None, download=True):
    """사람 검출(COCO yolo11n). 파일이 없고 인터넷이 되면 받아옴. 실패하면 None"""
    cfg = cfg or load_yaml("fire_model.yaml")
    mp = path(cfg.get("person_model_path", "models/yolo11n.onnx"))
    if not os.path.exists(mp) and download:
        try:
            os.makedirs(os.path.dirname(mp), exist_ok=True)
            urllib.request.urlretrieve(COCO_URL, mp)
        except Exception:
            return None
    return OnnxYolo(mp, conf=0.4, classes=[0]) if os.path.exists(mp) else None


class ConfirmFilter:
    """같은 자리 근처에서 N프레임 연속 보여야 '확인'"""

    def __init__(self, n=5, max_jump_px=60):
        self.n, self.jump, self.count, self.last = n, max_jump_px, 0, None

    def update(self, center):
        if center is None:
            self.count, self.last = 0, None
        elif self.last is not None and math.dist(center, self.last) <= self.jump:
            self.count += 1
            self.last = center
        else:
            self.count, self.last = 1, center
        return self.count >= self.n


# ───────────────────────── 카메라 보정값 / 픽셀 ↔ 각도 ─────────────────────────
def load_intrinsics():
    """camera_intrinsics.yaml → {K, dist, size, model}. model: pinhole(일반 렌즈) | fisheye(어안)"""
    d = load_yaml("camera_intrinsics.yaml")
    if d is None:
        return None
    return {"K": np.array(d["K"], float), "dist": np.array(d["dist"], float), "size": tuple(d["image_size"]),
            "model": d.get("model", "pinhole")}


def undistort_normalized(u, v, K, dist=None, model="pinhole"):
    """픽셀 → 왜곡을 편 정규 좌표 (x, y) = (X/Z, Y/Z). 어안이면 cv2.fisheye 모델 사용"""
    pt = np.array([[[u, v]]], np.float64)
    if model == "fisheye":
        D = np.zeros(4) if dist is None else np.asarray(dist, np.float64).reshape(-1)[:4]
        try:      # 가장자리에서도 정확하게 수렴하도록 반복 횟수를 늘림 (OpenCV 4.6+ / 5.x)
            p = cv2.fisheye.undistortPoints(pt, K, D, criteria=(cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 100, 1e-12))
        except TypeError:
            p = cv2.fisheye.undistortPoints(pt, K, D)
    else:
        p = cv2.undistortPoints(pt, K, np.zeros(5) if dist is None else dist)
    return float(p[0, 0, 0]), float(p[0, 0, 1])


def normalized_to_angles(x, y):
    """정규 좌표 → (pan, tilt) [deg]. pan 왼쪽+, tilt 아래+ (URDF와 같은 약속)"""
    return math.degrees(math.atan2(-x, 1.0)), math.degrees(math.atan2(y, math.hypot(1.0, x)))


def angles_to_normalized(pan_deg, tilt_deg):
    x = -math.tan(math.radians(pan_deg))
    return x, math.tan(math.radians(tilt_deg)) * math.hypot(1.0, x)


def pixel_to_angles(u, v, K, dist=None, model="pinhole"):
    """픽셀 → (pan, tilt) [deg]. 카메라 광축을 그 방향으로 돌리려면 필요한 각. pan 왼쪽+, tilt 아래+"""
    return normalized_to_angles(*undistort_normalized(u, v, K, dist, model))


def angles_to_pixel(pan_deg, tilt_deg, K, dist=None, model="pinhole"):
    """pixel_to_angles의 역변환 (왜곡이 있는 실제 화면 픽셀)"""
    x, y = angles_to_normalized(pan_deg, tilt_deg)
    return distort_normalized(x, y, K, dist, model)


def distort_normalized(x, y, K, dist=None, model="pinhole"):
    """정규 좌표 → 실제(왜곡된) 화면 픽셀"""
    if model == "fisheye":
        D = np.zeros(4) if dist is None else np.asarray(dist, np.float64).reshape(-1)[:4]
        pts, _ = cv2.fisheye.projectPoints(np.array([[[x, y, 1.0]]], np.float64), np.zeros(3), np.zeros(3), K, D)
    else:
        pts, _ = cv2.projectPoints(np.array([[x, y, 1.0]]), np.zeros(3), np.zeros(3), K,
                                   np.zeros(5) if dist is None else dist)
    return float(pts.reshape(-1)[0]), float(pts.reshape(-1)[1])


def to_undist_px(u, v, intr):
    """실제 화면 픽셀 → 왜곡을 편 픽셀 (같은 K의 핀홀 화면). 레이저 시차 모델은 이 좌표에서만 정확함"""
    x, y = undistort_normalized(u, v, intr["K"], intr["dist"], intr.get("model", "pinhole"))
    K = intr["K"]
    return K[0, 0] * x + K[0, 2], K[1, 1] * y + K[1, 2]


def undist_px_to_raw(u, v, intr):
    """왜곡을 편 픽셀 → 실제 화면 픽셀 (화면에 그릴 때)"""
    K = intr["K"]
    return distort_normalized((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], K, intr["dist"],
                              intr.get("model", "pinhole"))


def undist_px_to_angles(u, v, K):
    """왜곡을 편 픽셀 → (pan, tilt) [deg]"""
    return normalized_to_angles((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1])


def laser_ref_pixel(dist_m, calib):
    """거리 d에서 레이저 점이 찍히는 위치 (왜곡을 편 픽셀): u = u_inf + a/d, v = v_inf + b/d (카메라와 레이저 간격 때문)"""
    return calib["u_inf"] + calib["a"] / dist_m, calib["v_inf"] + calib["b"] / dist_m


def distance_from_box(box, K, real_height_m, intr=None):
    """상자 높이와 실제 높이로 거리 추정 (d = fy * H / h_px).
    intr를 주면 상자 위·아래 끝을 왜곡을 편 좌표로 바꾼 뒤 잼 (어안 렌즈 가장자리에서 중요)"""
    if intr is not None:
        cx = (box[0] + box[2]) / 2.0
        _, y1 = undistort_normalized(cx, box[1], intr["K"], intr["dist"], intr.get("model", "pinhole"))
        _, y2 = undistort_normalized(cx, box[3], intr["K"], intr["dist"], intr.get("model", "pinhole"))
        return real_height_m / max(1e-6, y2 - y1)
    h_px = max(1.0, box[3] - box[1])
    return float(K[1, 1]) * real_height_m / h_px


def aim_point(box, y_ratio=0.6):
    return (box[0] + box[2]) / 2.0, box[1] + (box[3] - box[1]) * y_ratio


# ───────────────────────── 레이저 점 찾기 ─────────────────────────
def find_laser_spot(frame_off, frame_on, min_diff=40, max_area=400):
    """레이저 껐을 때와 켰을 때의 차이에서 가장 밝게 변한 작은 점. 반환 (u, v, 밝기차) 또는 None"""
    d = cv2.absdiff(frame_on, frame_off)
    g = cv2.GaussianBlur(d.max(axis=2), (5, 5), 0)
    _, mx, _, loc = cv2.minMaxLoc(g)
    if mx < min_diff:
        return None
    m = (g > mx * 0.5).astype(np.uint8)
    n, lab, stats, cents = cv2.connectedComponentsWithStats(m)
    k = lab[loc[1], loc[0]]
    if k == 0 or stats[k, cv2.CC_STAT_AREA] > max_area:
        return None
    ys, xs = np.nonzero(lab == k)
    w = g[ys, xs].astype(float)
    return float((xs * w).sum() / w.sum()), float((ys * w).sum() / w.sum()), float(mx)


# ───────────────────────── 터렛 ─────────────────────────
import sys  # noqa: E402
sys.path.insert(0, ROOT)
from turret_backend import make_backend, in_keepout  # noqa: E402


class Turret:
    """
    명령 각도(cmd, 도)로 움직이는 터렛. 각도 약속은 pan 왼쪽+, tilt 아래+ (URDF와 같음).
    calib(09_calib_turret.py 결과)이 있으면 '실제 각도'로도 명령 가능.
    실제 하드웨어 연결은 turret_backend.py (dryrun / serial / ros2) — 팀 인터페이스가 나오면 그쪽만 맞추면 됨.
    레이저는 반드시 laser_pulse()로만 켬 → 시간 제한·각도 제한·종료 시 자동 OFF
    """

    def __init__(self, cfg=None, verbose=True, backend=None):
        self.cfg = cfg or load_yaml("turret.yaml")
        self.calib = load_yaml("turret_calib.yaml")
        self.backend_name = self.cfg["backend"]
        self.verbose = verbose
        self.pan = self.tilt = 0.0           # 마지막 명령 각도 (cmd)
        self.laser_on_state = False
        self.hw = backend or make_backend(self.cfg, verbose=verbose)
        atexit.register(self.laser_off)

    @property
    def backend(self):                      # 예전 코드 호환 ("dryrun"이면 레이저 수동 모드)
        return self.backend_name

    # 실제 각도 ↔ 명령 각도
    def actual_to_cmd(self, axis, actual):
        c = (self.calib or {}).get(axis)
        return actual if not c else (actual - c["offset_deg"]) / c["scale"]

    def cmd_to_actual(self, axis, cmd):
        c = (self.calib or {}).get(axis)
        return cmd if not c else c["scale"] * cmd + c["offset_deg"]

    def clamp(self, pan, tilt):
        """명령 한계 + 금지 구역(상판·라이다와 부딪히는 각도) 적용"""
        lo, hi = self.cfg["limits"]["pan"]
        pan = min(max(pan, lo), hi)
        lo, hi = self.cfg["limits"]["tilt"]
        tilt = min(max(tilt, lo), hi)
        zone = in_keepout(self.cmd_to_actual("pan", pan), self.cfg.get("keepout", []))
        if zone is not None:
            max_tilt_cmd = self.actual_to_cmd("tilt", zone["max_tilt_deg"])
            if tilt > max_tilt_cmd:
                if self.verbose:
                    print(f"[금지 구역] {zone.get('note', '')}: tilt {tilt:+.1f} → {max_tilt_cmd:+.1f}")
                tilt = max_tilt_cmd
        return pan, tilt

    def move_cmd(self, pan, tilt, wait=True):
        pan, tilt = self.clamp(pan, tilt)
        self.pan, self.tilt = pan, tilt
        self.hw.move(pan, tilt)
        if wait:
            self.hw.wait_settled(pan, tilt, self.cfg.get("settle", {}))

    def move_actual(self, pan_actual, tilt_actual, wait=True):
        self.move_cmd(self.actual_to_cmd("pan", pan_actual), self.actual_to_cmd("tilt", tilt_actual), wait)

    def read_cmd_feedback(self):
        """하드웨어가 돌려주는 현재 각도(명령 각도 단위). 피드백이 없으면 마지막 명령값"""
        fb = self.hw.read_angles()
        return fb if fb is not None else (self.pan, self.tilt)

    def heartbeat(self):
        self.hw.heartbeat()

    def laser_allowed(self, person_visible=False):
        s = self.cfg["laser_safety"]
        tilt_up = -self.cmd_to_actual("tilt", self.tilt)   # 실제 tilt: 아래 + → 위로 든 각도는 부호 반대
        if tilt_up > s["max_tilt_for_laser_deg"]:
            return False, f"tilt too high ({tilt_up:+.1f} deg up)"
        if s["require_no_person"] and person_visible:
            return False, "person in view"
        return True, "ok"

    def laser_off(self):
        try:
            self.hw.laser(False)
        except Exception:
            pass
        self.laser_on_state = False

    def laser_pulse(self, seconds, person_visible=False, during=None):
        """레이저를 seconds 동안 켬 (max_on_s로 제한). during(): 켜져 있는 동안 부를 함수 (예: 프레임 캡처)"""
        ok, why = self.laser_allowed(person_visible)
        if not ok:
            print("레이저 금지:", why)
            return None
        seconds = min(seconds, self.cfg["laser_safety"]["max_on_s"])
        result = None
        try:
            self.hw.laser(True)
            self.laser_on_state = True
            t0 = time.time()
            if during:
                result = during()
            rest = seconds - (time.time() - t0)
            if rest > 0:
                time.sleep(rest)
        finally:
            self.laser_off()
        return result if during else True


def grab(cap, n_flush=2):
    """버퍼에 쌓인 옛 프레임을 버리고 최신 프레임 한 장"""
    f = None
    for _ in range(n_flush + 1):
        ok, f = cap.read()
        if not ok:
            return None
    return f
