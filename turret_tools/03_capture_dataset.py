"""
03_capture_dataset.py — 불 검출 학습용 사진 촬영 (장소·세션별로 저장 + 촬영 정보 기록)

  python 03_capture_dataset.py                       # config/site.yaml의 장소 이름으로 새 세션
  python 03_capture_dataset.py --note "창가 역광"
  python 03_capture_dataset.py --source video.mp4 --every 15   # 찍어둔 영상에서 뽑기

키
  SPACE  한 장 저장            a  자동 저장 켜기/끄기 (--interval초마다)
  f      '불 있음' 모드        n  '불 없음(음성)' 모드: 빨간 콘·옷·조명·소화기 등 헷갈리는 것
  1~9    거리 표시 (1=0.5 m, 2=1.0 m ... 9=4.5 m)   0  거리 모름
  l      조명 바꾸기 (bright / normal / dim / backlight)
  p      검출 미리보기 켜기/끄기 (지금 모델이 뭘 잡는지 확인 → 놓치거나 잘못 잡는 장면을 골라 찍기)
  q      종료

저장 위치: dataset/raw/<장소>/<세션>/images/*.jpg  +  meta.csv
좋은 데이터 요령 (docs: README '촬영 가이드')
  - 불 모형: 거리 0.5~4 m, 정면·비스듬히, 화면 가장자리·가운데, 일부 가려짐, 레이저 점이 찍힌 것도
  - 음성(n 모드): 불 모형 없이 빨간·주황색 물건, 조명, 반사광. 전체의 20~30%
  - 한 세션 = 한 장소·한 시간대. 장소나 조명이 크게 바뀌면 새 세션(프로그램 다시 실행)
"""
import argparse
import os
import time

import cv2

import common

LIGHTS = ["normal", "bright", "dim", "backlight"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default=None, help="카메라 번호 또는 영상 파일 (기본: site.yaml)")
    ap.add_argument("--site", default=None, help="장소 이름 (기본: site.yaml의 site_name)")
    ap.add_argument("--note", default="")
    ap.add_argument("--interval", type=float, default=1.0, help="자동 저장 간격 [s]")
    ap.add_argument("--every", type=int, default=0, help="영상 파일에서 N프레임마다 자동 저장")
    a = ap.parse_args()

    st = common.site()
    site_name = a.site or st["site_name"]
    session = time.strftime("%Y%m%d_%H%M%S")
    root = common.path(st["paths"]["dataset_raw"], site_name, session)
    img_dir = os.path.join(root, "images")
    os.makedirs(img_dir, exist_ok=True)
    meta = os.path.join(root, "meta.csv")

    cap = common.open_camera(a.source)
    det = common.make_fire_detector()
    mode, dist_m, light, auto, preview = "fire", None, 0, False, True
    n_saved = {"fire": 0, "negative": 0}
    last, idx = 0.0, 0
    print(f"저장 위치: {root}  (검출 미리보기: {det.name})")

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        idx += 1
        vis = frame.copy()
        boxes = det.detect(frame) if preview else []
        for b in boxes:
            cv2.rectangle(vis, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 255, 255), 2)
        dstr = "?" if dist_m is None else f"{dist_m:.1f}m"
        warn = "  << detector sees fire in NEGATIVE scene: good sample!" if (mode == "negative" and boxes) else ""
        common.put_lines(vis, [f"site {site_name}  session {session}",
                               f"mode {mode.upper()}  dist {dstr}  light {LIGHTS[light]}  auto {'ON' if auto else 'off'}",
                               f"saved fire {n_saved['fire']}  negative {n_saved['negative']}{warn}",
                               "SPACE save | a auto | f/n mode | 1-9 dist | l light | p preview | q quit"],
                         color=(0, 255, 0) if mode == "fire" else (255, 200, 0))
        cv2.imshow("capture dataset", vis)
        k = cv2.waitKey(1) & 0xFF
        now = time.time()
        save = k == ord(" ") or (auto and now - last >= a.interval) or (a.every and idx % a.every == 0)
        if k == ord("a"):
            auto = not auto
        elif k == ord("f"):
            mode = "fire"
        elif k == ord("n"):
            mode = "negative"
        elif k == ord("0"):
            dist_m = None
        elif ord("1") <= k <= ord("9"):
            dist_m = 0.5 * (k - ord("0"))
        elif k == ord("l"):
            light = (light + 1) % len(LIGHTS)
        elif k == ord("p"):
            preview = not preview
        elif k in (27, ord("q")):
            break
        if save:
            name = f"{site_name}_{session}_{sum(n_saved.values()):05d}.jpg"
            cv2.imwrite(os.path.join(img_dir, name), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            common.append_csv(meta, {"file": name, "site": site_name, "session": session, "mode": mode,
                                     "distance_m": "" if dist_m is None else dist_m, "light": LIGHTS[light],
                                     "note": a.note, "time": time.strftime("%H:%M:%S"),
                                     "detector_boxes": len(boxes)})
            n_saved[mode] += 1
            last = now
    cap.release()
    cv2.destroyAllWindows()
    print(f"저장 끝: 불 {n_saved['fire']}장, 음성 {n_saved['negative']}장 → {root}")
    print("다음: python 04_label_tool.py", root)


if __name__ == "__main__":
    main()
