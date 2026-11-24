"""
02_calib_camera.py — 카메라 자체 보정 (체커보드). 렌즈·해상도가 안 바뀌면 한 번만.

  python 02_calib_camera.py --cols 9 --rows 6 --square-mm 24.8 --fisheye          # 어안 렌즈 (터렛 카메라)
  python 02_calib_camera.py --images calib_imgs/ --cols 9 --rows 6 --square-mm 24.8 --fisheye   # 찍어둔 사진으로
  (일반 렌즈면 --fisheye 빼기)

어안 렌즈 (터렛 카메라는 상표 없는 카메라 + 어안 렌즈, 화각 모름)
  --fisheye 를 켜면 OpenCV 어안 모델(cv2.fisheye, equidistant)로 보정한다. 화각은 결과로 나온다.
  어안은 가장자리 왜곡이 커서 체커보드를 화면 '가장자리·모서리'에 특히 많이 비춰야 한다.
  결과 yaml에 model: fisheye 가 들어가고, 다른 도구(픽셀→각도, 레이저 보정, 조준)가 자동으로 어안 모델을 쓴다.

실시간 사용법
  체커보드를 화면 여기저기(가운데·네 귀퉁이), 여러 기울기, 가깝게·멀게 비추기.
  판이 0.5초 멈춰 있고 이전 장면과 충분히 다르면 자동 저장(초록 테두리 깜빡).
  화면 왼쪽 위 3x3 칸이 다 채워질 때까지 + 20장 이상 모으기.
  키: c 수동 저장 / k 계산 / u 왜곡 보정 미리보기 / q 종료

결과
  config/camera_intrinsics.yaml   (이 도구들이 씀)
  config/camera_info.yaml         (ROS camera_info 형식 → ROS 노드가 그대로 읽음)
  재투영 오차(RMS) 0.5 px 이하면 좋음, 1.0 px 이하면 사용 가능, 그 이상이면 다시.
"""
import argparse
import glob
import os
import time

import cv2
import numpy as np

import common


def find_corners(gray, pattern):
    if hasattr(cv2, "findChessboardCornersSB"):
        ok, c = cv2.findChessboardCornersSB(gray, pattern, cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
        if ok:
            return c.reshape(-1, 1, 2).astype(np.float32)
    ok, c = cv2.findChessboardCorners(gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    return cv2.cornerSubPix(gray, c, (11, 11), (-1, -1),
                            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))


def board_points(cols, rows, square_m):
    p = np.zeros((cols * rows, 3), np.float32)
    p[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_m
    return p


def pose_signature(c, w, h):
    """장면이 얼마나 다른지 비교용: 판 중심 위치, 크기, 기울기"""
    pts = c.reshape(-1, 2)
    cx, cy = pts.mean(0)
    span = np.ptp(pts, 0)
    v = pts[-1] - pts[0]
    return np.array([cx / w, cy / h, span[0] / w, span[1] / h, np.arctan2(v[1], v[0]) / np.pi])


FISHEYE = False   # main()에서 --fisheye로 바꿈


def _fe_flag(name):
    """어안 보정 플래그. OpenCV 4.x는 cv2.fisheye.X가 있고, 5.x에는 없어서 4.x와 같은 값을 직접 씀
    (cv2.CALIB_*는 일반 보정용이라 값이 달라 쓰면 안 됨)"""
    raw = {"CALIB_USE_INTRINSIC_GUESS": 1, "CALIB_RECOMPUTE_EXTRINSIC": 2, "CALIB_FIX_SKEW": 8}
    return int(getattr(cv2.fisheye, name, raw[name]))


def calibrate(obj_list, img_list, size, fisheye=None):
    fisheye = FISHEYE if fisheye is None else fisheye
    if fisheye and int(cv2.__version__.split(".")[0]) >= 5:
        raise SystemExit("OpenCV 5.x의 어안 보정(cv2.fisheye.calibrate)은 수렴이 불안정함 (시험에서 확인).\n"
                         "  pip install 'opencv-python>=4.8,<5'  로 4.x를 쓰거나 ROS Jazzy의 시스템 OpenCV(4.x)로 실행")
    if fisheye:
        # (1, N, 3) 모양은 OpenCV 4.x·5.x 둘 다 받음. 초기값은 '가로 = 180°' 정도의 어안으로 시작
        objs = [o.reshape(1, -1, 3).astype(np.float64) for o in obj_list]
        imgs = [i.reshape(1, -1, 2).astype(np.float64) for i in img_list]
        w, h = size
        K0 = np.array([[w / np.pi, 0, w / 2], [0, w / np.pi, h / 2], [0, 0, 1.0]])
        flags = _fe_flag("CALIB_USE_INTRINSIC_GUESS") | _fe_flag("CALIB_RECOMPUTE_EXTRINSIC") | _fe_flag("CALIB_FIX_SKEW")
        crit = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-10)
        _, K, dist, rvecs, tvecs = cv2.fisheye.calibrate(objs, imgs, size, K0, np.zeros((4, 1)), flags=flags, criteria=crit)
        per, sq = [], []
        for o, i, r, t in zip(objs, imgs, rvecs, tvecs):
            proj, _ = cv2.fisheye.projectPoints(o.reshape(-1, 1, 3), r, t, K, dist)
            e2 = np.sum((proj.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, 1)
            per.append(float(np.sqrt(np.mean(e2))))
            sq.append(e2)
        rms = float(np.sqrt(np.mean(np.concatenate(sq))))   # OpenCV 버전마다 반환 RMS 정의가 달라 직접 계산
        return rms, K, dist.ravel(), per
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj_list, img_list, size, None, None)
    per = []
    for o, i, r, t in zip(obj_list, img_list, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, dist)
        per.append(float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, 1)))))
    return rms, K, dist.ravel(), per


def fov_deg(K, dist, size, fisheye=None):
    """가로·세로 화각 [deg]: 화면 가장자리 가운데 점을 광선으로 바꿔 잼 (어안이면 180°에 가까울 수 있음)"""
    fisheye = FISHEYE if fisheye is None else fisheye
    w, h = size
    model = "fisheye" if fisheye else "pinhole"
    out = []
    for (u1, v1), (u2, v2) in (((0, h / 2), (w - 1, h / 2)), ((w / 2, 0), (w / 2, h - 1))):
        a = [np.array([*common.undistort_normalized(u, v, K, dist, model), 1.0]) for u, v in ((u1, v1), (u2, v2))]
        c = np.dot(a[0], a[1]) / np.linalg.norm(a[0]) / np.linalg.norm(a[1])
        out.append(round(float(np.degrees(np.arccos(np.clip(c, -1, 1)))), 2))
    return out


def calibrate_robust(obj_list, img_list, size, max_drop=0.2):
    """오차가 유독 큰 장면(흔들림·잘못 찾은 꼭짓점)을 최대 20%까지 빼고 다시 계산"""
    rms, K, dist, per = calibrate(obj_list, img_list, size)
    dropped = 0
    while dropped < max_drop * len(per) and len(per) > 10:
        worst = int(np.argmax(per))
        if per[worst] < max(2.0 * np.median(per), 0.5):    # 0.5 px 이하면 충분히 좋은 장면이라 안 뺌
            break
        obj_list = obj_list[:worst] + obj_list[worst + 1:]
        img_list = img_list[:worst] + img_list[worst + 1:]
        dropped += 1
        rms, K, dist, per = calibrate(obj_list, img_list, size)
    return rms, K, dist, per, dropped


def save(K, dist, size, rms, n):
    w, h = size
    common.save_yaml("camera_intrinsics.yaml", {
        "model": "fisheye" if FISHEYE else "pinhole",
        "image_size": [w, h], "K": K.tolist(), "dist": dist.tolist(), "rms_px": round(float(rms), 4),
        "n_views": n, "date": time.strftime("%Y-%m-%d %H:%M"),
        "fov_deg": fov_deg(K, dist, size)})
    P = np.hstack([K, np.zeros((3, 1))])
    if FISHEYE:   # ROS camera_info: 어안은 equidistant, 계수 4개
        dmodel, dd = "equidistant", [float(x) for x in list(dist[:4]) + [0.0] * max(0, 4 - len(dist))]
    else:
        dmodel, dd = "plumb_bob", [float(x) for x in (list(dist[:5]) + [0.0] * max(0, 5 - len(dist)))[:5]]
    common.save_yaml("camera_info.yaml", {
        "image_width": w, "image_height": h, "camera_name": "turret_camera",
        "camera_matrix": {"rows": 3, "cols": 3, "data": K.ravel().tolist()},
        "distortion_model": dmodel,
        "distortion_coefficients": {"rows": 1, "cols": len(dd), "data": dd},
        "rectification_matrix": {"rows": 3, "cols": 3, "data": np.eye(3).ravel().tolist()},
        "projection_matrix": {"rows": 3, "cols": 4, "data": P.ravel().tolist()}})


def report(rms, K, dist, per, size, dropped):
    w, h = size
    print(f"\n재투영 오차 RMS {rms:.3f} px  ({'좋음' if rms < 0.5 else '사용 가능' if rms < 1.0 else '다시 하는 게 좋음'})"
          f"  | 사용 {len(per)}장, 제외 {dropped}장")
    print(f"fx {K[0, 0]:.1f}  fy {K[1, 1]:.1f}  cx {K[0, 2]:.1f}  cy {K[1, 2]:.1f}")
    fh, fv = fov_deg(K, dist, size)
    print(f"모델 {'어안(fisheye)' if FISHEYE else '일반(pinhole)'} | 화각 가로 {fh:.1f}°  세로 {fv:.1f}°")
    print("왜곡 계수", np.round(dist, 4))
    print("저장: config/camera_intrinsics.yaml, config/camera_info.yaml")


def run_offline(a, pattern, objp):
    files = sorted(sum([glob.glob(os.path.join(a.images, e)) for e in ("*.png", "*.jpg", "*.jpeg", "*.bmp")], []))
    obj_list, img_list, size = [], [], None
    for f in files:
        g = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if g is None:
            continue
        size = (g.shape[1], g.shape[0])
        c = find_corners(g, pattern)
        if c is not None:
            obj_list.append(objp)
            img_list.append(c)
    print(f"사진 {len(files)}장 중 체커보드 찾은 것 {len(img_list)}장")
    if len(img_list) < 8:
        raise SystemExit("8장 이상 필요")
    rms, K, dist, per, dropped = calibrate_robust(obj_list, img_list, size)
    save(K, dist, size, rms, len(per))
    report(rms, K, dist, per, size, dropped)
    return K, dist


def run_live(a, pattern, objp):
    cap = common.open_camera(a.source)
    save_dir = os.path.join(common.ROOT, "calib_images", time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(save_dir, exist_ok=True)
    obj_list, img_list, sigs, cover = [], [], [], np.zeros((3, 3), int)
    still_since, last_c, flash = None, None, 0
    K = dist = None
    undist = False
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        h, w = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        small = cv2.resize(gray, None, fx=0.5, fy=0.5)
        c = find_corners(small, pattern)
        if c is not None:
            c = c * 2.0
            c = cv2.cornerSubPix(gray, c, (11, 11), (-1, -1),
                                 (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
        if undist and K is not None:
            vis = (cv2.fisheye.undistortImage(frame, K, dist[:4], Knew=K) if FISHEYE
                   else cv2.undistort(frame, K, dist))
        else:
            vis = frame.copy()
        key = cv2.waitKey(1) & 0xFF
        take = key == ord("c")
        if c is not None:
            cv2.drawChessboardCorners(vis, pattern, c, True)
            moving = last_c is not None and np.abs(c - last_c).max() > 2.0
            still_since = None if moving else (still_since or time.time())
            last_c = c
            sig = pose_signature(c, w, h)
            new_pose = not sigs or min(np.linalg.norm(sig - s) for s in sigs) > 0.08
            if still_since and time.time() - still_since > 0.5 and new_pose:
                take = True
        else:
            still_since = last_c = None
        if take and c is not None:
            obj_list.append(objp)
            img_list.append(c)
            sigs.append(pose_signature(c, w, h))
            cx, cy = c.reshape(-1, 2).mean(0)
            cover[min(2, int(cy / h * 3)), min(2, int(cx / w * 3))] += 1
            cv2.imwrite(os.path.join(save_dir, f"{len(img_list):03d}.png"), frame)
            flash, still_since = 6, None
        if flash:
            cv2.rectangle(vis, (0, 0), (w - 1, h - 1), (0, 255, 0), 12)
            flash -= 1
        # 3x3 채움 지도
        for j in range(3):
            for i in range(3):
                col = (0, 200, 0) if cover[j, i] >= 2 else (0, 200, 255) if cover[j, i] == 1 else (60, 60, 60)
                cv2.rectangle(vis, (10 + i * 22, 90 + j * 22), (30 + i * 22, 110 + j * 22), col, -1)
        common.put_lines(vis, [f"views {len(img_list)} (need 20+, fill 3x3 grid)",
                               "c: capture  k: calibrate  u: undistort  q: quit",
                               "" if K is None else f"RMS {rms:.3f}px  fx {K[0, 0]:.0f}"])
        cv2.imshow("camera calibration", vis)
        if key == ord("k"):
            if len(img_list) < 10:
                print("10장 이상 모아주세요")
            else:
                rms, K, dist, per, dropped = calibrate_robust(obj_list, img_list, (w, h))
                save(K, dist, (w, h), rms, len(per))
                report(rms, K, dist, per, (w, h), dropped)
        elif key == ord("u"):
            undist = not undist
        elif key in (27, ord("q")):
            break
    print("보정용 사진:", save_dir, "(나중에 --images로 다시 계산 가능)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cols", type=int, default=9, help="가로 내부 꼭짓점 수")
    ap.add_argument("--rows", type=int, default=6, help="세로 내부 꼭짓점 수")
    ap.add_argument("--square-mm", type=float, required=True, help="자로 잰 칸 한 변 길이 [mm]")
    ap.add_argument("--images", default=None, help="찍어둔 사진 폴더 (없으면 카메라 실시간)")
    ap.add_argument("--source", default=None)
    ap.add_argument("--fisheye", action="store_true", help="어안 렌즈 모델로 보정 (터렛 카메라)")
    a = ap.parse_args()
    global FISHEYE
    FISHEYE = a.fisheye
    pattern = (a.cols, a.rows)
    objp = board_points(a.cols, a.rows, a.square_mm / 1000.0)
    if a.images:
        run_offline(a, pattern, objp)
    else:
        run_live(a, pattern, objp)


if __name__ == "__main__":
    main()
