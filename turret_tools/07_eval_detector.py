"""
07_eval_detector.py — 불 검출기 평가 + 레이저용 안전한 임계값 추천

  python 07_eval_detector.py --data dataset/yolo/ds_xxx/data.yaml                  # 현재 사용 중인 모델
  python 07_eval_detector.py --data .../data.yaml --model models/fire_v2/fire.onnx --set-threshold
  python 07_eval_detector.py --data .../data.yaml --hsv                            # HSV 대체 검출기 평가

무엇을 보나
  - 정밀도(잡은 것 중 진짜 불 비율), 재현율(진짜 불 중 잡은 비율), IoU 0.5 기준
  - '불 없는 사진' 중 하나라도 잘못 잡은 사진 비율 (레이저를 엉뚱한 데 쏠 위험)
  - 임계값을 0.05~0.95로 바꿔가며 위 값들 → 추천 임계값:
      불 없는 사진 오탐 0장 + 정밀도 95% 이상 중에서 재현율이 가장 높은 값
  - 거리별·조명별 재현율, 이 컴퓨터에서 처리 속도(FPS)
  - 틀린 사진(놓친 불, 잘못 잡은 것)을 results/eval_.../errors/ 에 그림으로 저장 → 어떤 장면을 더 찍을지 판단

※ 실제 사용 시에는 confirm_frames(연속 N프레임)까지 겹쳐서 쓰므로 한 장 기준보다 오탐이 더 줄어듦
"""
import argparse
import csv
import json
import os
import time
from collections import defaultdict

import cv2
import numpy as np
import yaml

import common


def iou(a, b):
    x1, y1, x2, y2 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def match(preds, gts, thr=0.5):
    """conf 높은 예측부터 IoU가 가장 큰 정답에 1:1로 매칭. 반환 (TP, FP, FN, 매칭 안 된 예측, 놓친 정답)"""
    used, tp, fp_list = set(), 0, []
    for p in sorted(preds, key=lambda b: -b[4]):
        best, bi = 0.0, -1
        for i, g in enumerate(gts):
            if i not in used:
                v = iou(p, g)
                if v > best:
                    best, bi = v, i
        if best >= thr:
            used.add(bi)
            tp += 1
        else:
            fp_list.append(p)
    fn_list = [g for i, g in enumerate(gts) if i not in used]
    return tp, len(fp_list), len(fn_list), fp_list, fn_list


def read_gt(txt, w, h):
    out = []
    if os.path.exists(txt):
        for line in open(txt):
            p = line.split()
            if len(p) == 5:
                _, cx, cy, bw, bh = map(float, p)
                out.append(((cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True, help="05_build_dataset.py가 만든 data.yaml")
    ap.add_argument("--split", default="test", choices=["train", "val", "test"])
    ap.add_argument("--model", default=None, help="ONNX 경로 (기본: config/fire_model.yaml)")
    ap.add_argument("--hsv", action="store_true")
    ap.add_argument("--set-threshold", action="store_true", help="추천 임계값을 config/fire_model.yaml에 저장")
    ap.add_argument("--max-error-images", type=int, default=40)
    a = ap.parse_args()

    cfg = common.load_yaml("fire_model.yaml")
    det = common.make_fire_detector(cfg, force_hsv=a.hsv, model_path=a.model)
    if not a.hsv and det.name == "hsv":
        print("※ 모델 파일이 없어 HSV로 평가함")
    root = os.path.dirname(os.path.abspath(a.data))
    img_dir, lab_dir = os.path.join(root, "images", a.split), os.path.join(root, "labels", a.split)
    files = sorted(f for f in os.listdir(img_dir) if f.lower().endswith((".jpg", ".jpeg", ".png")))
    info = {}
    sp = os.path.join(root, "split_info.csv")
    if os.path.exists(sp):
        info = {r["file"]: r for r in csv.DictReader(open(sp, encoding="utf-8"))}

    recs, times = [], []
    for f in files:
        img = cv2.imread(os.path.join(img_dir, f))
        h, w = img.shape[:2]
        gts = read_gt(os.path.join(lab_dir, os.path.splitext(f)[0] + ".txt"), w, h)
        t0 = time.perf_counter()
        preds = det.detect(img, conf=0.05) if det.name == "onnx" else det.detect(img)
        times.append(time.perf_counter() - t0)
        recs.append((f, img.shape, gts, preds))

    thrs = np.round(np.arange(0.05, 0.96, 0.05), 2) if det.name == "onnx" else np.array([0.5])
    table = []
    n_neg = sum(1 for _, _, g, _ in recs if not g)
    for t in thrs:
        TP = FP = FN = neg_hit = 0
        for f, shp, gts, preds in recs:
            p = [b for b in preds if b[4] >= t]
            tp, fp, fn, _, _ = match(p, gts)
            TP, FP, FN = TP + tp, FP + fp, FN + fn
            if not gts and p:
                neg_hit += 1
        prec = TP / (TP + FP) if TP + FP else 1.0
        rec = TP / (TP + FN) if TP + FN else 0.0
        table.append({"thr": float(t), "precision": prec, "recall": rec, "TP": TP, "FP": FP, "FN": FN,
                      "neg_images_with_fp": neg_hit})

    safe = [r for r in table if r["neg_images_with_fp"] == 0 and r["precision"] >= 0.95]
    if safe:
        best = max(safe, key=lambda r: (r["recall"], -r["thr"]))
        why = "불 없는 사진 오탐 0장 + 정밀도 95% 이상 중 재현율 최대"
    else:
        best = max(table, key=lambda r: 2 * r["precision"] * r["recall"] / max(1e-9, r["precision"] + r["recall"]))
        why = ("조건(오탐 0 + 정밀도 95%)을 만족하는 값이 없어 F1 최대값 — "
               + ("08_hsv_tuner.py로 색 범위를 좁히거나 YOLO 학습 권장" if det.name == "hsv"
                  else "불 없는 사진(헷갈리는 빨간 물체)을 더 찍고 다시 학습 권장"))

    # 거리·조명별 재현율 (추천 임계값 기준)
    by = {"distance_m": defaultdict(lambda: [0, 0]), "light": defaultdict(lambda: [0, 0])}
    err_dir = common.path("results", f"eval_{os.path.basename(root)}_{a.split}_{det.name}", "errors")
    os.makedirs(err_dir, exist_ok=True)
    n_err = 0
    for f, shp, gts, preds in recs:
        p = [b for b in preds if b[4] >= best["thr"]]
        tp, fp, fn, fps, fns = match(p, gts)
        meta = info.get(f, {})
        for key in by:
            v = meta.get(key) or "?"
            by[key][v][0] += tp
            by[key][v][1] += tp + fn
        if (fps or fns) and n_err < a.max_error_images:
            img = cv2.imread(os.path.join(img_dir, f))
            for g in fns:
                cv2.rectangle(img, (int(g[0]), int(g[1])), (int(g[2]), int(g[3])), (255, 0, 255), 2)
            for b in fps:
                cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 0, 255), 2)
                cv2.putText(img, f"{b[4]:.2f}", (int(b[0]), int(b[1]) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            common.put_lines(img, ["magenta: missed fire   red: false detection"])
            cv2.imwrite(os.path.join(err_dir, f), img)
            n_err += 1

    lat = np.array(times[1:] or times) * 1000
    out_dir = os.path.dirname(err_dir)
    lines = [f"# 검출기 평가: {os.path.basename(root)} / {a.split}",
             "", f"- 검출기: {det.name} ({(a.model or cfg['model_path']) if det.name == 'onnx' else 'HSV 색 범위'})",
             f"- 사진 {len(recs)}장 (불 없는 사진 {n_neg}장), 정답 상자 {sum(len(g) for _, _, g, _ in recs)}개",
             f"- 처리 시간 중앙값 {np.median(lat):.1f} ms → 약 {1000 / np.median(lat):.1f} FPS (이 컴퓨터)",
             "", f"## 추천 임계값: {best['thr']:.2f}", f"- 이유: {why}",
             f"- 정밀도 {best['precision']:.3f}, 재현율 {best['recall']:.3f}, 불 없는 사진 오탐 {best['neg_images_with_fp']}장",
             "", "## 임계값별", "", "| 임계값 | 정밀도 | 재현율 | 오탐 상자 | 놓친 불 | 불 없는 사진 오탐 |", "|---|---|---|---|---|---|"]
    for r in table:
        lines.append(f"| {r['thr']:.2f} | {r['precision']:.3f} | {r['recall']:.3f} | {r['FP']} | {r['FN']} | {r['neg_images_with_fp']} |")
    for key, title in (("distance_m", "거리별 재현율 [m]"), ("light", "조명별 재현율")):
        lines += ["", f"## {title} (추천 임계값)", "", "| 값 | 재현율 | 불 개수 |", "|---|---|---|"]
        for v, (tp, tot) in sorted(by[key].items(), key=lambda kv: str(kv[0])):
            if tot:
                lines.append(f"| {v} | {tp / tot:.3f} | {tot} |")
    lines += ["", f"틀린 사진 {n_err}장: `{err_dir}`"]
    md = os.path.join(out_dir, "report.md")
    open(md, "w", encoding="utf-8").write("\n".join(lines))
    json.dump({"best": best, "table": table}, open(os.path.join(out_dir, "report.json"), "w"), indent=1)
    print("\n".join(lines[:12]))
    print("\n보고서:", md)

    if a.set_threshold and det.name == "onnx":
        cfg["conf_threshold"] = float(best["thr"])
        if a.model:
            cfg["model_path"] = os.path.relpath(os.path.abspath(a.model), common.ROOT)
        common.save_yaml("fire_model.yaml", cfg)
        print(f"config/fire_model.yaml 임계값 → {best['thr']:.2f}")


if __name__ == "__main__":
    main()
