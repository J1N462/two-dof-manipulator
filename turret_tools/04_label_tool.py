"""
04_label_tool.py — 불 상자 라벨링 (설치 필요 없음, 검출기가 미리 상자 제안)

  python 04_label_tool.py dataset/raw/lab_room1/20260101_120000     # 세션 하나
  python 04_label_tool.py dataset/raw/lab_room1                     # 장소 전체
  python 04_label_tool.py dataset/raw --only-unlabeled              # 아직 안 한 것만

화면
  노란 얇은 상자(?) = 검출기 제안 (학습된 모델이 있으면 그것, 없으면 HSV 색 검출)
  초록 상자     = 확정된 라벨

마우스
  왼쪽 드래그        새 상자 그리기
  오른쪽 클릭        그 자리 상자 지우기 (제안 상자도)

키
  a          제안 상자 전부 받아들이기
  SPACE / d  저장하고 다음        b  이전
  x          '불 없음'으로 저장 (빈 라벨) → 음성 샘플
  c          이 사진 상자 전부 지우기     z  마지막 상자 취소
  u          다음 '아직 라벨 안 한' 사진으로
  q          저장하고 종료

저장 형식: images/ 옆 labels/ 폴더에 YOLO 형식 txt (클래스 중심x 중심y 너비 높이, 0~1)
'불 없음' 모드로 찍은 사진(meta.csv)은 기본이 빈 라벨. 제안 상자가 보이면 그건 '헷갈리는 음성'이라 받아들이지 말 것.
"""
import argparse
import csv
import glob
import os

import cv2
import numpy as np

import common


# ───────── 파일 형식 (테스트에서도 씀) ─────────
def label_path(img_path):
    d, f = os.path.split(img_path)
    return os.path.join(os.path.dirname(d), "labels", os.path.splitext(f)[0] + ".txt")


def read_yolo(txt, w, h):
    if not os.path.exists(txt):
        return None
    boxes = []
    for line in open(txt):
        p = line.split()
        if len(p) == 5:
            c, cx, cy, bw, bh = int(p[0]), *map(float, p[1:])
            boxes.append([(cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h, c])
    return boxes


def write_yolo(txt, boxes, w, h):
    os.makedirs(os.path.dirname(txt), exist_ok=True)
    with open(txt, "w") as f:
        for x1, y1, x2, y2, c in boxes:
            x1, x2 = sorted((max(0, min(w, x1)), max(0, min(w, x2))))
            y1, y2 = sorted((max(0, min(h, y1)), max(0, min(h, y2))))
            if x2 - x1 < 3 or y2 - y1 < 3:
                continue
            f.write(f"{c} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} {(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}\n")


def find_images(root):
    files = []
    for e in ("jpg", "jpeg", "png"):
        files += glob.glob(os.path.join(root, "**", "images", f"*.{e}"), recursive=True)
    return sorted(files)


def load_modes(images):
    """meta.csv에서 사진별 모드(fire/negative)"""
    modes = {}
    for d in {os.path.dirname(os.path.dirname(p)) for p in images}:
        m = os.path.join(d, "meta.csv")
        if os.path.exists(m):
            for r in csv.DictReader(open(m, encoding="utf-8")):
                modes[r["file"]] = r.get("mode", "fire")
    return modes


def propose(det, frame):
    return [[b[0], b[1], b[2], b[3], 0] for b in det.detect(frame)]


# ───────── 화면 ─────────
class Labeler:
    def __init__(self, images, det, names, only_unlabeled=False):
        self.images, self.det, self.names = images, det, names
        self.modes = load_modes(images)
        self.i = 0
        if only_unlabeled:
            self.i = next((k for k, p in enumerate(images) if not os.path.exists(label_path(p))), len(images))
        self.cls = 0
        self.drag = None
        self.scale = 1.0

    def load(self):
        p = self.images[self.i]
        self.img = cv2.imread(p)
        h, w = self.img.shape[:2]
        self.scale = min(1.0, 1280 / w, 800 / h)
        existing = read_yolo(label_path(p), w, h)
        self.boxes = existing if existing is not None else []
        self.proposals = propose(self.det, self.img) if existing is None else []
        self.labeled = existing is not None
        self.mode = self.modes.get(os.path.basename(p), "fire")

    def save(self):
        h, w = self.img.shape[:2]
        write_yolo(label_path(self.images[self.i]), self.boxes, w, h)

    def on_mouse(self, ev, x, y, flags, _):
        x, y = x / self.scale, y / self.scale
        if ev == cv2.EVENT_LBUTTONDOWN:
            self.drag = [x, y, x, y]
        elif ev == cv2.EVENT_MOUSEMOVE and self.drag:
            self.drag[2:] = [x, y]
        elif ev == cv2.EVENT_LBUTTONUP and self.drag:
            x1, y1, x2, y2 = self.drag
            if abs(x2 - x1) > 4 and abs(y2 - y1) > 4:
                self.boxes.append([min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2), self.cls])
            self.drag = None
        elif ev == cv2.EVENT_RBUTTONDOWN:
            for lst in (self.boxes, self.proposals):
                for k in range(len(lst) - 1, -1, -1):
                    b = lst[k]
                    if b[0] <= x <= b[2] and b[1] <= y <= b[3]:
                        del lst[k]
                        return

    def draw(self):
        vis = self.img.copy()
        for b in self.proposals:                                # 제안: 노란 얇은 상자 + "?"
            cv2.rectangle(vis, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 255, 255), 1)
            cv2.putText(vis, "?", (int(b[0]) + 3, int(b[1]) + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        for b in self.boxes:
            cv2.rectangle(vis, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), (0, 220, 0), 2)
            cv2.putText(vis, self.names[b[4]] if b[4] < len(self.names) else str(b[4]), (int(b[0]), int(b[1]) - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 0), 2)
        if self.drag:
            x1, y1, x2, y2 = map(int, self.drag)
            cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 255, 0), 1)
        if self.scale != 1.0:
            vis = cv2.resize(vis, None, fx=self.scale, fy=self.scale)
        done = sum(os.path.exists(label_path(p)) for p in self.images)
        warn = "  NEGATIVE scene: do NOT accept proposals" if self.mode == "negative" and self.proposals else ""
        common.put_lines(vis, [f"{self.i + 1}/{len(self.images)}  labeled {done}  [{self.mode}]"
                               f"{'  (saved)' if self.labeled else ''}{warn}",
                               "drag: box | right-click: delete | a: accept | SPACE: save+next | x: no fire | b: back | q: quit"])
        return vis

    def run(self):
        if self.i >= len(self.images):
            print("라벨 안 한 사진이 없음")
            return
        cv2.namedWindow("label")
        cv2.setMouseCallback("label", self.on_mouse)
        self.load()
        while True:
            cv2.imshow("label", self.draw())
            k = cv2.waitKey(20) & 0xFF
            if k == ord("a"):
                self.boxes += self.proposals
                self.proposals = []
            elif k in (ord(" "), ord("d")):
                self.save()                                     # 상자가 없으면 빈 라벨(= 불 없음)로 저장
                if self.i + 1 >= len(self.images):
                    print("마지막 사진까지 끝")
                    break
                self.i += 1
                self.load()
            elif k == ord("x"):
                self.boxes, self.proposals = [], []
                self.save()
                if self.i + 1 < len(self.images):
                    self.i += 1
                    self.load()
            elif k == ord("b") and self.i > 0:
                self.i -= 1
                self.load()
            elif k == ord("c"):
                self.boxes = []
            elif k == ord("z") and self.boxes:
                self.boxes.pop()
            elif k == ord("u"):
                nxt = next((j for j in range(self.i + 1, len(self.images)) if not os.path.exists(label_path(self.images[j]))), None)
                if nxt is not None:
                    self.i = nxt
                    self.load()
            elif ord("1") <= k <= ord("9") and k - ord("1") < len(self.names):
                self.cls = k - ord("1")
            elif k in (27, ord("q")):
                if self.boxes or self.labeled:
                    self.save()
                break
        cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", help="세션 폴더, 장소 폴더, 또는 dataset/raw 전체")
    ap.add_argument("--only-unlabeled", action="store_true")
    ap.add_argument("--hsv", action="store_true", help="학습된 모델이 있어도 HSV로 제안")
    a = ap.parse_args()
    imgs = find_images(a.root)
    if not imgs:
        raise SystemExit("사진이 없음 (폴더 구조: .../images/*.jpg)")
    cfg = common.load_yaml("fire_model.yaml")
    det = common.make_fire_detector(cfg, force_hsv=a.hsv)
    print(f"사진 {len(imgs)}장, 제안 검출기: {det.name}")
    Labeler(imgs, det, cfg["class_names"], a.only_unlabeled).run()
    done = sum(os.path.exists(label_path(p)) for p in imgs)
    print(f"라벨 완료 {done}/{len(imgs)} → 다음: python 05_build_dataset.py")


if __name__ == "__main__":
    main()
