"""
08_hsv_tuner.py — HSV 색 검출 범위 맞추기 (모델 학습 전, 또는 새 장소 조명에 맞출 때)

  python 08_hsv_tuner.py                      # 카메라
  python 08_hsv_tuner.py --images dataset/raw/lab_room1/xxx/images   # 찍어둔 사진 (n: 다음 사진)

요령: 불 모형만 하얗게 남고 빨간 콘·옷·조명은 검게 되도록. 
      H lo > H hi 로 두면 빨강처럼 0과 179를 넘나드는 범위가 됨 (예: lo 165, hi 20)
키: s 저장(config/fire_model.yaml) / n 다음 사진 / q 종료
"""
import argparse
import glob
import os

import cv2
import numpy as np

import common


def ranges_from(hlo, hhi, slo, vlo):
    if hlo <= hhi:
        return [[[hlo, slo, vlo], [hhi, 255, 255]]]
    return [[[hlo, slo, vlo], [179, 255, 255]], [[0, slo, vlo], [hhi, 255, 255]]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", default=None)
    ap.add_argument("--source", default=None)
    a = ap.parse_args()
    cfg = common.load_yaml("fire_model.yaml")
    r = cfg["hsv"]["ranges"]
    hlo = r[-1][0][0] if len(r) > 1 else r[0][0][0]
    hhi = r[0][1][0]
    slo, vlo = r[0][0][1], r[0][0][2]
    cv2.namedWindow("hsv")
    for name, val, mx in (("H lo", hlo, 179), ("H hi", hhi, 179), ("S lo", slo, 255), ("V lo", vlo, 255),
                          ("min area", cfg["hsv"]["min_area"], 5000)):
        cv2.createTrackbar(name, "hsv", int(val), mx, lambda *_: None)
    files = sorted(glob.glob(os.path.join(a.images, "*"))) if a.images else []
    cap = None if files else common.open_camera(a.source)
    k_img = 0
    while True:
        frame = cv2.imread(files[k_img]) if files else cap.read()[1]
        if frame is None:
            break
        g = lambda n: cv2.getTrackbarPos(n, "hsv")
        rg = ranges_from(g("H lo"), g("H hi"), g("S lo"), g("V lo"))
        det = common.HSVDetector(rg, max(1, g("min area")))
        boxes = det.detect(frame)
        vis = frame.copy()
        for b in boxes:
            cv2.rectangle(vis, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 255, 0), 2)
        common.put_lines(vis, [f"boxes {len(boxes)}   s: save  n: next  q: quit"])
        m = cv2.cvtColor(det.last_mask, cv2.COLOR_GRAY2BGR)
        both = np.hstack([vis, m])
        s = min(1.0, 1600 / both.shape[1])
        cv2.imshow("hsv", cv2.resize(both, None, fx=s, fy=s))
        k = cv2.waitKey(30) & 0xFF
        if k == ord("s"):
            cfg["hsv"] = {"ranges": rg, "min_area": max(1, g("min area"))}
            common.save_yaml("fire_model.yaml", cfg)
            print("저장:", rg, "min_area", g("min area"))
        elif k == ord("n") and files:
            k_img = (k_img + 1) % len(files)
        elif k in (27, ord("q")):
            break


if __name__ == "__main__":
    main()
