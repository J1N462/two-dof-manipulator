"""
05_build_dataset.py — 라벨 끝난 사진을 YOLO 학습 형식으로 정리 (train / val / test)

  python 05_build_dataset.py                               # 모든 장소, 이름은 날짜
  python 05_build_dataset.py --name v2 --sites lab_room1 demo_hall
  python 05_build_dataset.py --name demo_hall_adapt --eval-site demo_hall
  python 05_build_dataset.py --name first_try --synth synth_v1      # 합성 데이터를 train에 섞기
        → 장소가 바뀌었을 때: 새 장소(demo_hall) 사진 일부로만 val/test를 만들고,
          나머지 새 장소 사진 + 예전 장소 사진 전부를 train에 씀. "새 장소에서 잘 되나"를 정직하게 잴 수 있음

나누는 원칙
  - 사진 단위가 아니라 '촬영 세션' 단위로 나눔. 같은 세션의 비슷한 사진이 train과 test에 섞이면 성능이 부풀려짐
  - 세션이 3개 미만이면 세션 안에서 '시간 순서로 끊어서' 나눔 (앞 70% train, 다음 20% val, 마지막 10% test) + 경고
  - 라벨 안 된 사진은 제외하고 개수를 알려줌

결과: dataset/yolo/<name>/{images,labels}/{train,val,test}, data.yaml, split_info.csv
"""
import argparse
import csv
import glob
import os
import random
import shutil
import time
from collections import defaultdict

import yaml

import common


def label_path(img_path):
    d, f = os.path.split(img_path)
    return os.path.join(os.path.dirname(d), "labels", os.path.splitext(f)[0] + ".txt")


def check_label(txt, nc):
    """라벨 파일 검사. 반환: (상자 수, 문제 문자열 또는 None)"""
    n = 0
    for k, line in enumerate(open(txt)):
        p = line.split()
        if not p:
            continue
        if len(p) != 5:
            return n, f"{k + 1}번째 줄 형식 오류"
        c, *v = p
        if not c.isdigit() or int(c) >= nc:
            return n, f"{k + 1}번째 줄 클래스 번호 {c}"
        v = list(map(float, v))
        if not all(0 <= x <= 1 for x in v) or v[2] <= 0 or v[3] <= 0:
            return n, f"{k + 1}번째 줄 값 범위"
        n += 1
    return n, None


def collect(raw, sites, nc):
    sessions = defaultdict(list)              # (site, session) -> [(img, label, n_boxes, meta)]
    skipped, bad = 0, []
    for site in sorted(os.listdir(raw)):
        if sites and site not in sites:
            continue
        sp = os.path.join(raw, site)
        if not os.path.isdir(sp):
            continue
        for sess in sorted(os.listdir(sp)):
            ip = os.path.join(sp, sess, "images")
            if not os.path.isdir(ip):
                continue
            meta = {}
            mp = os.path.join(sp, sess, "meta.csv")
            if os.path.exists(mp):
                meta = {r["file"]: r for r in csv.DictReader(open(mp, encoding="utf-8"))}
            for f in sorted(os.listdir(ip)):
                if not f.lower().endswith((".jpg", ".jpeg", ".png")):
                    continue
                img = os.path.join(ip, f)
                lab = label_path(img)
                if not os.path.exists(lab):
                    skipped += 1
                    continue
                n, err = check_label(lab, nc)
                if err:
                    bad.append(f"{lab}: {err}")
                    continue
                sessions[(site, sess)].append((img, lab, n, meta.get(f, {})))
    return sessions, skipped, bad


def split_sessions(sessions, ratios, seed, eval_site=None):
    rnd = random.Random(seed)
    out = {"train": [], "val": [], "test": []}
    keys = list(sessions)
    pool = [k for k in keys if eval_site is None or k[0] == eval_site]
    if eval_site:
        for k in keys:                             # 다른 장소는 전부 train
            if k[0] != eval_site:
                out["train"] += sessions[k]
        if not pool:
            raise SystemExit(f"--eval-site {eval_site} 사진이 없음")
    total = sum(len(sessions[k]) for k in pool)
    warn = None
    if len(pool) >= 3:
        rnd.shuffle(pool)
        pool.sort(key=lambda k: len(sessions[k]))    # 작은 세션부터 test → val 채우기
        need = {"test": ratios[2] * total, "val": ratios[1] * total}
        got = {"test": 0, "val": 0}
        for k in pool:
            for s in ("test", "val"):
                if got[s] < need[s] and (got[s] == 0 or got[s] + len(sessions[k]) <= need[s] * 1.5):
                    out[s] += sessions[k]
                    got[s] += len(sessions[k])
                    break
            else:
                out["train"] += sessions[k]
        if not out["train"]:
            big = max(pool, key=lambda k: len(sessions[k]))
            warn = "세션 수가 적어 train이 비어 큰 세션 하나를 train으로 옮김"
            for s in ("val", "test"):
                out[s] = [x for x in out[s] if x not in sessions[big]]
            out["train"] += sessions[big]
    else:
        warn = (f"세션이 {len(pool)}개뿐이라 세션 안에서 시간 순서로 끊어 나눔 "
                "(비슷한 장면이 섞일 수 있음 → 다른 날·다른 시간에 세션을 더 찍으면 좋음)")
        for k in pool:
            items = sessions[k]
            n = len(items)
            a, b = int(n * ratios[0]), int(n * (ratios[0] + ratios[1]))
            out["train"] += items[:a]
            out["val"] += items[a:b]
            out["test"] += items[b:]
    return out, warn


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default=time.strftime("ds_%Y%m%d_%H%M"))
    ap.add_argument("--sites", nargs="*", default=None, help="포함할 장소 (기본: 전부)")
    ap.add_argument("--eval-site", default=None, help="이 장소 사진으로만 val/test 구성 (장소 적응용)")
    ap.add_argument("--ratios", nargs=3, type=float, default=[0.7, 0.2, 0.1])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--synth", nargs="*", default=[], help="13_synth_dataset.py로 만든 합성 데이터 이름 (train에만 섞음)")
    ap.add_argument("--link", action="store_true", help="복사 대신 심볼릭 링크 (용량 절약, Colab용 zip에는 X)")
    a = ap.parse_args()

    st = common.site()
    cfg = common.load_yaml("fire_model.yaml")
    names = cfg["class_names"]
    raw = common.path(st["paths"]["dataset_raw"])
    out_root = common.path(st["paths"]["dataset_yolo"], a.name)
    if os.path.exists(out_root):
        raise SystemExit(f"이미 있음: {out_root} (--name을 바꾸세요)")

    sessions, skipped, bad = collect(raw, a.sites, len(names))
    if bad:
        print("라벨 오류로 제외:", *bad[:10], sep="\n  ")
    if not sessions:
        raise SystemExit("라벨된 사진이 없음 → 04_label_tool.py 먼저")
    split, warn = split_sessions(sessions, a.ratios, a.seed, a.eval_site)
    if warn:
        print("※", warn)
    for name in a.synth:                       # 합성 데이터는 train에만 (val·test는 언제나 진짜 사진)
        sd = common.path("dataset", "synth", name)
        if not os.path.isdir(sd):
            raise SystemExit(f"합성 데이터 없음: {sd} → 13_synth_dataset.py 먼저")
        n0 = len(split["train"])
        for img in sorted(glob.glob(os.path.join(sd, "images", "*.jpg"))):
            lab = label_path(img)
            n, err = check_label(lab, len(names))
            if not err:
                split["train"].append((img, lab, n, {"site": "synth:" + name, "mode": "synth"}))
        print(f"합성 데이터 {name}: train에 {len(split['train']) - n0}장 추가")

    rows = []
    for s, items in split.items():
        for img, lab, n, meta in items:
            for sub, src in (("images", img), ("labels", lab)):
                d = os.path.join(out_root, sub, s)
                os.makedirs(d, exist_ok=True)
                dst = os.path.join(d, os.path.basename(src))
                (os.symlink(os.path.abspath(src), dst) if a.link else shutil.copy2(src, dst))
            rows.append({"file": os.path.basename(img), "split": s, "site": meta.get("site", ""),
                         "session": meta.get("session", ""), "mode": meta.get("mode", ""),
                         "distance_m": meta.get("distance_m", ""), "light": meta.get("light", ""), "n_boxes": n})
    with open(os.path.join(out_root, "split_info.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    data = {"path": os.path.abspath(out_root), "train": "images/train", "val": "images/val", "test": "images/test",
            "names": {i: n for i, n in enumerate(names)}}
    with open(os.path.join(out_root, "data.yaml"), "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)

    print(f"\n데이터셋: {out_root}  (라벨 안 된 사진 {skipped}장 제외)")
    print(f"{'구분':6} {'사진':>6} {'상자':>6} {'불 없음':>8}  장소")
    for s in ("train", "val", "test"):
        r = [x for x in rows if x["split"] == s]
        neg = sum(1 for x in r if x["n_boxes"] == 0)
        sites = sorted({x["site"] for x in r if x["site"]})
        print(f"{s:6} {len(r):>6} {sum(x['n_boxes'] for x in r):>6} {neg:>8}  {', '.join(sites)}")
        if len(r) and neg / len(r) < 0.1:
            print(f"   ※ {s}에 불 없는 사진이 10% 미만: 오탐 평가가 약해짐 (03에서 n 모드로 더 찍기)")
    print("\n다음: python 06_train_yolo.py --data", os.path.join(out_root, "data.yaml"))


if __name__ == "__main__":
    main()
