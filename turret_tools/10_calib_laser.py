"""
10_calib_laser.py — 카메라 ↔ 레이저 보정: 거리마다 레이저 점이 화면 어디에 찍히는지

왜 필요한가
  카메라와 레이저가 몇 cm 떨어져 있으면, 거리에 따라 레이저 점이 화면의 다른 곳에 찍힘(시차).
  평평한 목표판에서는 정확히  u = u_inf + a / d,  v = v_inf + b / d  관계가 됨 (d = 카메라에서 판까지 거리).
  여러 거리에서 재서 u_inf, a, v_inf, b를 맞추면, 어떤 거리에서든 '레이저 기준점'을 계산할 수 있음.
  ★ 이 관계는 '왜곡을 편 화면'에서만 정확함. 그래서 찾은 레이저 점을 먼저 왜곡을 편 픽셀로 바꾼 뒤 맞춤
    (어안 렌즈에서는 특히 중요). 결과 yaml의 space: undistorted_px 가 그 표시.

준비 (02, 09 먼저)
  - 무광 흰 판(종이 붙인 상자)을 카메라 정면에, 판이 카메라 광축과 수직이 되게
  - 판은 카메라 높이 이하에 (레이저는 수평보다 위로 못 쏘게 막혀 있음)
  - 거리는 카메라 렌즈에서 판까지 줄자로

실행
  python 10_calib_laser.py                           # 0.5, 1.0, 1.5, 2.0, 3.0 m
  python 10_calib_laser.py --distances 0.6 1.2 2.4 3.6
  python 10_calib_laser.py --simulate                # 하드웨어 없이 흐름·계산 시험

키: SPACE 현재 거리에서 측정(3번 평균) / n 다음 거리 / r 이 거리 다시 / f 계산·저장 / q 종료
레이저를 소프트웨어로 못 켜면(backend: dryrun) 두 단계: '레이저 끄고 SPACE' → '레이저 켜고 SPACE'

결과: config/laser_calib.yaml
"""
import argparse
import time

import cv2
import numpy as np

import common


def fit_parallax(ds, us, vs):
    """u = u_inf + a/d 를 1/d에 대한 직선으로 맞춤. 반환 dict + RMS[px]"""
    x = 1.0 / np.asarray(ds, float)
    A = np.vstack([np.ones_like(x), x]).T
    (u_inf, a), *_ = np.linalg.lstsq(A, np.asarray(us, float), rcond=None)
    (v_inf, b), *_ = np.linalg.lstsq(A, np.asarray(vs, float), rcond=None)
    res = np.hypot(A @ [u_inf, a] - us, A @ [v_inf, b] - vs)
    return {"u_inf": float(u_inf), "a": float(a), "v_inf": float(v_inf), "b": float(b)}, float(np.sqrt(np.mean(res ** 2)))


def summarize(cal, rms, K):
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    print(f"\n맞춤 결과: u = {cal['u_inf']:.1f} + {cal['a']:.1f}/d,  v = {cal['v_inf']:.1f} + {cal['b']:.1f}/d   (RMS {rms:.2f} px)")
    print(f"→ 레이저가 카메라에서 떨어진 거리 추정: 가로 {cal['a'] / fx * 1000:+.1f} mm, 세로 {cal['b'] / fy * 1000:+.1f} mm"
          "  (자로 잰 값과 비슷하면 정상)")
    ang_u = np.degrees(np.arctan((cal["u_inf"] - cx) / fx))
    ang_v = np.degrees(np.arctan((cal["v_inf"] - cy) / fy))
    print(f"→ 레이저와 카메라 광축의 각도 차: 가로 {ang_u:+.2f}°, 세로 {ang_v:+.2f}°  (0에 가까울수록 평행)")
    for d in (0.5, 1.0, 2.0, 3.0, 5.0):
        u, v = common.laser_ref_pixel(d, cal)
        print(f"   {d:.1f} m → 레이저 점 ({u:.1f}, {v:.1f})")
    if rms > 3:
        print("※ RMS가 3 px 넘음: 판이 기울었거나 거리 측정이 틀렸을 수 있음 → 다시 측정")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--distances", nargs="+", type=float, default=[0.5, 1.0, 1.5, 2.0, 3.0])
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--pulse-s", type=float, default=0.3)
    ap.add_argument("--simulate", action="store_true")
    a = ap.parse_args()

    if a.simulate:
        K = np.array([[900.0, 0, 640], [0, 900.0, 360], [0, 0, 1]])
        true = {"u_inf": 652.0, "a": 900 * 0.035, "v_inf": 371.0, "b": 900 * 0.020}   # 레이저가 오른쪽 35 mm, 아래 20 mm
        rng = np.random.default_rng(0)
        pts = []
        for d in a.distances:
            u, v = common.laser_ref_pixel(d, true)
            pts.append((d, u + rng.normal(0, 0.5), v + rng.normal(0, 0.5)))
        cal, rms = fit_parallax(*zip(*pts))
        print("가짜 측정으로 시험 (정답: 오른쪽 35 mm, 아래 20 mm, u_inf 652, v_inf 371)")
        summarize(cal, rms, K)
        return

    intr = common.load_intrinsics()
    if intr is None:
        raise SystemExit("config/camera_intrinsics.yaml 없음 → 02_calib_camera.py 먼저")
    K = intr["K"]
    cap = common.open_camera()
    turret = common.Turret()
    turret.move_actual(0.0, 0.0)
    manual = turret.backend == "dryrun"
    if manual:
        print("레이저 수동 모드: SPACE(레이저 끈 상태) → SPACE(레이저 켠 상태)")

    pts, di, samples, off_frame = [], 0, [], None
    msg = ""
    while True:
        frame = common.grab(cap, 0)
        if frame is None:
            break
        d = a.distances[di] if di < len(a.distances) else None
        vis = frame.copy()
        for (dd, uu, vv) in pts:
            u, v = common.undist_px_to_raw(uu, vv, intr)          # 화면에 그릴 때는 실제 픽셀로
            cv2.circle(vis, (int(u), int(v)), 5, (0, 255, 0), 2)
            cv2.putText(vis, f"{dd}m", (int(u) + 6, int(v) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        step = ("laser OFF then SPACE" if off_frame is None else "laser ON then SPACE") if manual else "SPACE measure"
        common.put_lines(vis, [f"board at {d} m  ({di + 1}/{len(a.distances)})" if d else "all distances done: f to fit",
                               f"{step} | n next | r redo | f fit+save | q quit", msg])
        cv2.imshow("laser calibration", vis)
        k = cv2.waitKey(1) & 0xFF
        if k == ord(" ") and d is not None:
            spot = None
            if manual:
                if off_frame is None:
                    off_frame = common.grab(cap)
                    continue
                spot = common.find_laser_spot(off_frame, common.grab(cap))
                off_frame = None
            else:
                spots = []
                for _ in range(a.repeats):
                    off = common.grab(cap)
                    on = turret.laser_pulse(a.pulse_s, during=lambda: (time.sleep(0.12), common.grab(cap))[1])
                    if on is None:
                        msg = "laser blocked by safety rule (tilt?)"
                        break
                    s = common.find_laser_spot(off, on)
                    if s:
                        spots.append(s)
                    time.sleep(0.2)
                if spots:
                    spot = tuple(np.median(np.array(spots)[:, :2], axis=0)) + (0,)
            if spot is None:
                msg = "laser spot NOT found (darker room / closer board / check laser)"
            else:
                uu, vv = common.to_undist_px(spot[0], spot[1], intr)   # 왜곡을 편 픽셀로
                samples.append((d, uu, vv))
                pts = [p for p in pts if p[0] != d] + [(d, uu, vv)]
                msg = f"{d} m -> raw ({spot[0]:.1f}, {spot[1]:.1f}) / undistorted ({uu:.1f}, {vv:.1f})   n: next distance"
        elif k == ord("n"):
            di = min(di + 1, len(a.distances))
            msg = ""
        elif k == ord("r"):
            pts = [p for p in pts if p[0] != d]
            msg = "cleared"
        elif k == ord("f"):
            if len(pts) < 3:
                msg = "need 3+ distances"
                continue
            cal, rms = fit_parallax(*zip(*sorted(pts)))
            summarize(cal, rms, K)
            data = dict(cal, space="undistorted_px", camera_model=intr["model"], rms_px=round(rms, 3),
                        points=[[float(x) for x in p] for p in sorted(pts)],
                        image_size=list(intr["size"]), turret_actual_deg=[0.0, 0.0],
                        date=time.strftime("%Y-%m-%d %H:%M"))
            print("저장:", common.save_yaml("laser_calib.yaml", data))
            msg = f"saved (RMS {rms:.2f}px)"
        elif k in (27, ord("q")):
            break
    turret.laser_off()


if __name__ == "__main__":
    main()
