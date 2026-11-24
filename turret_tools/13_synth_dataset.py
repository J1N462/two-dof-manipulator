"""
13_synth_dataset.py — 불 이모티콘을 배경 사진에 합성해서 '라벨이 이미 붙은' 학습 데이터를 자동으로 만들기

왜: 불 모형이 우리가 인쇄한 이모티콘이라 원본 그림을 갖고 있음 → 크기·각도·밝기·흐림·어안 왜곡을 바꿔가며
    붙이면 상자 위치를 이미 알기 때문에 라벨링 없이 수천 장을 만들 수 있다.
    이걸로 먼저 학습하고, 실물 카메라 사진 100~200장(03 → 04)으로 마무리 학습하면 라벨링 시간이 크게 준다.

  python 13_synth_dataset.py --n 3000 --name synth_v1
  python 13_synth_dataset.py --n 3000 --name synth_v1 --backgrounds my_bg_photos/
  python 13_synth_dataset.py --n 20 --name preview --preview      # 몇 장 만들고 상자를 그린 미리보기 저장

배경 (중요)
  - 기본: dataset/raw/ 안에서 03의 n 모드(불 없음)로 찍은 사진 + --backgrounds 폴더의 사진
  - 터렛 카메라로 찍은 시연장 사진이 가장 좋다 (조명·색·어안 왜곡이 진짜와 같음)
  - 배경 사진이 하나도 없으면 무늬를 만들어 쓰지만 효과가 약함 → 경고를 띄움
  - 배경 사진에 진짜 불 모형이 찍혀 있으면 안 됨 (라벨이 없는 불이 생김)

카메라 모델
  config/camera_intrinsics.yaml(02 결과)이 있으면 같은 K·왜곡(어안 포함)으로 합성 → 화면 가장자리의 휘어짐까지 재현.
  없으면 --hfov(기본 100°) 핀홀로 가정.

결과: dataset/synth/<name>/images/*.jpg, labels/*.txt, meta.csv, preview/ (선택)
  → 05_build_dataset.py --synth <name> 으로 학습(train)에만 섞임. 시험(test)은 언제나 진짜 사진만.
"""
import argparse
import csv
import glob
import math
import os

import cv2
import numpy as np

import common


# ───────────────────────── 재료 읽기 ─────────────────────────
def load_rgba(path):
    img = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if img is None or img.shape[2] != 4:
        raise SystemExit(f"RGBA PNG가 아님: {path}")
    a = img[:, :, 3]
    ys, xs = np.nonzero(a > 16)
    return img[ys.min():ys.max() + 1, xs.min():xs.max() + 1]


def find_backgrounds(extra_dirs):
    files = []
    raw = common.path(common.site()["paths"]["dataset_raw"])
    for meta in glob.glob(os.path.join(raw, "*", "*", "meta.csv")):
        d = os.path.dirname(meta)
        for r in csv.DictReader(open(meta, encoding="utf-8")):
            if r.get("mode") == "n":
                files.append(os.path.join(d, "images", r["file"]))
    for d in extra_dirs or []:
        for e in ("*.jpg", "*.jpeg", "*.png", "*.bmp"):
            files += glob.glob(os.path.join(d, "**", e), recursive=True)
    return [f for f in files if os.path.exists(f)]


def procedural_background(w, h, rng):
    """배경 사진이 없을 때만 쓰는 무늬 (벽·바닥 느낌의 그라데이션 + 사각형 + 잡음)"""
    base = rng.uniform(60, 200, 3)
    grad = np.linspace(0, 1, h)[:, None, None] * rng.uniform(-60, 60, 3)
    img = np.clip(np.ones((h, w, 3)) * base + grad, 0, 255).astype(np.uint8)
    for _ in range(rng.integers(3, 12)):
        x0, y0 = rng.integers(0, w), rng.integers(0, h)
        x1, y1 = x0 + rng.integers(20, w // 2), y0 + rng.integers(20, h // 2)
        cv2.rectangle(img, (int(x0), int(y0)), (int(x1), int(y1)), tuple(int(c) for c in rng.uniform(0, 255, 3)), -1)
    img = cv2.GaussianBlur(img, (0, 0), rng.uniform(0.5, 3))
    return np.clip(img + rng.normal(0, 6, img.shape), 0, 255).astype(np.uint8)


def pick_background(files, w, h, rng):
    if files:
        img = cv2.imread(files[int(rng.integers(len(files)))])
        if img is not None:
            if img.shape[1] != w or img.shape[0] != h:
                s = max(w / img.shape[1], h / img.shape[0])
                img = cv2.resize(img, (int(math.ceil(img.shape[1] * s)), int(math.ceil(img.shape[0] * s))))
                y0 = int(rng.integers(0, img.shape[0] - h + 1))
                x0 = int(rng.integers(0, img.shape[1] - w + 1))
                img = img[y0:y0 + h, x0:x0 + w]
            if rng.random() < 0.5:
                img = img[:, ::-1]
            return np.ascontiguousarray(img)
    return procedural_background(w, h, rng)


# ───────────────────────── 판(종이) 만들기 ─────────────────────────
def make_board(emoji_rgba, rng, with_board=True):
    """이모티콘을 흰/회색 판에 붙인 RGBA + 이모티콘 부분만의 마스크. 인쇄 색 변화도 흉내"""
    em = emoji_rgba.copy()
    bgr = em[:, :, :3].astype(np.float32)
    # 인쇄·조명 색 변화: 채도·밝기·감마
    hsv = cv2.cvtColor(bgr.astype(np.uint8), cv2.COLOR_BGR2HSV).astype(np.float32)
    hsv[:, :, 1] *= rng.uniform(0.75, 1.05)
    hsv[:, :, 0] = (hsv[:, :, 0] + rng.uniform(-4, 4)) % 180
    bgr = cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR).astype(np.float32)
    bgr = 255 * (bgr / 255) ** rng.uniform(0.85, 1.2)
    em[:, :, :3] = np.clip(bgr, 0, 255).astype(np.uint8)
    eh, ew = em.shape[:2]
    if not with_board:
        mask = (em[:, :, 3] > 128).astype(np.uint8) * 255
        return em, mask
    mx = int(ew * rng.uniform(0.15, 0.6))
    my = int(eh * rng.uniform(0.15, 0.6))
    H, W = eh + 2 * my, ew + 2 * mx
    paper = np.array(rng.uniform(200, 250) + rng.uniform(-8, 8, 3), np.float32)
    board = np.zeros((H, W, 4), np.uint8)
    board[:, :, :3] = np.clip(paper, 0, 255).astype(np.uint8)
    board[:, :, 3] = 255
    a = em[:, :, 3:4].astype(np.float32) / 255
    roi = board[my:my + eh, mx:mx + ew, :3].astype(np.float32)
    board[my:my + eh, mx:mx + ew, :3] = (em[:, :, :3] * a + roi * (1 - a)).astype(np.uint8)
    mask = np.zeros((H, W), np.uint8)
    mask[my:my + eh, mx:mx + ew] = (em[:, :, 3] > 128).astype(np.uint8) * 255
    return board, mask


# ───────────────────────── 카메라 ─────────────────────────
class Cam:
    def __init__(self, w, h, hfov_deg):
        intr = common.load_intrinsics()
        if intr is not None:
            self.K, self.dist, self.model = intr["K"], intr["dist"], intr["model"]
            sx, sy = w / intr["size"][0], h / intr["size"][1]
            if abs(sx - 1) > 1e-6 or abs(sy - 1) > 1e-6:      # 해상도가 다르면 K만 비율 조정
                self.K = self.K.copy()
                self.K[0] *= sx
                self.K[1] *= sy
            self.source = f"camera_intrinsics.yaml ({self.model})"
        else:
            f = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
            self.K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
            self.dist, self.model = np.zeros(5), "pinhole"
            self.source = f"가정 핀홀 (hfov {hfov_deg}°)"
        self.w, self.h = w, h

    def undistort(self, pts):
        """(N,2) 실제 픽셀 → (N,2) 정규 좌표"""
        p = np.asarray(pts, np.float64).reshape(-1, 1, 2)
        if self.model == "fisheye":
            return cv2.fisheye.undistortPoints(p, self.K, self.dist[:4]).reshape(-1, 2)
        return cv2.undistortPoints(p, self.K, self.dist).reshape(-1, 2)

    def project(self, xyz):
        """(N,3) 카메라 좌표 → (N,2) 실제 픽셀"""
        p = np.asarray(xyz, np.float64).reshape(-1, 1, 3)
        if self.model == "fisheye":
            out, _ = cv2.fisheye.projectPoints(p, np.zeros(3), np.zeros(3), self.K, self.dist[:4])
        else:
            out, _ = cv2.projectPoints(p, np.zeros(3), np.zeros(3), self.K, self.dist)
        return out.reshape(-1, 2)


def rot(yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])          # 카메라 y(아래)축 회전 = 판이 좌우로 돌아감
    Rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
    Rz = np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]])
    return Ry @ Rx @ Rz


def place(cam, layer, mask, real_h_m, rng, dist_range, yaw_max):
    """판 하나를 3D 공간에 놓고 화면에 그림. 반환: (rgba_out, mask_out, info) 또는 None(화면 밖)"""
    lh, lw = mask.shape
    # 판에서 이모티콘 부분 높이 = real_h_m 가 되도록 판 전체의 실제 크기 계산
    ys = np.nonzero(mask.max(axis=1))[0]
    em_h_px = ys.max() - ys.min() + 1
    m_per_px = real_h_m / em_h_px
    bw, bh = lw * m_per_px, lh * m_per_px
    d = rng.uniform(*dist_range)
    # 화면 안의 임의 점을 골라 그 방향으로 d만큼 떨어진 곳에 판 중심
    u = rng.uniform(0.08, 0.92) * cam.w
    v = rng.uniform(0.15, 0.95) * cam.h
    x, y = cam.undistort([[u, v]])[0]
    ray = np.array([x, y, 1.0])
    center = ray / np.linalg.norm(ray) * d
    if center[2] < 0.2:
        return None
    # 판이 카메라를 대략 바라보되 좌우로 돌아가 있음 (벽 근처에 세운 판을 비스듬히 지나가며 봄)
    face = math.atan2(center[0], center[2])
    R = rot(face + math.radians(rng.uniform(-yaw_max, yaw_max)), math.radians(rng.uniform(-12, 12)),
            math.radians(rng.uniform(-6, 6)))
    corners = np.array([[-bw / 2, -bh / 2, 0], [bw / 2, -bh / 2, 0], [bw / 2, bh / 2, 0], [-bw / 2, bh / 2, 0]])
    world = (R @ corners.T).T + center
    if (world[:, 2] < 0.1).any():
        return None
    # 판 가장자리 점들을 투영해서 화면 상자(여유 포함) 구하기
    t = np.linspace(0, 1, 9)
    edge = np.concatenate([world[i] + (world[(i + 1) % 4] - world[i]) * t[:, None] for i in range(4)])
    pix = cam.project(edge)
    x0, y0 = np.floor(pix.min(0)).astype(int) - 2
    x1, y1 = np.ceil(pix.max(0)).astype(int) + 2
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(cam.w, x1), min(cam.h, y1)
    if x1 - x0 < 6 or y1 - y0 < 6:
        return None
    # 화면 상자 안 각 픽셀 → 정규 좌표 → 판 평면과 만나는 점 → 판 이미지 좌표 (역사상, 어안도 정확)
    gx, gy = np.meshgrid(np.arange(x0, x1) + 0.5, np.arange(y0, y1) + 0.5)
    nrm = cam.undistort(np.stack([gx.ravel(), gy.ravel()], 1))
    rays = np.concatenate([nrm, np.ones((len(nrm), 1))], 1)
    n = R[:, 2]
    s = (center @ n) / (rays @ n)
    hit = rays * s[:, None] - center
    local = hit @ R                                         # 판 좌표 (x 오른쪽, y 아래)
    mapx = ((local[:, 0] + bw / 2) / m_per_px).reshape(gy.shape).astype(np.float32)
    mapy = ((local[:, 1] + bh / 2) / m_per_px).reshape(gy.shape).astype(np.float32)
    bad = (s <= 0).reshape(gy.shape)
    mapx[bad] = -1
    out = cv2.remap(layer, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0, 0))
    mout = cv2.remap(mask, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    return out, mout, {"box": (x0, y0, x1, y1), "dist_m": d, "u": u, "v": v}


def blend(dst, rgba, box, light):
    x0, y0, x1, y1 = box
    a = rgba[:, :, 3:4].astype(np.float32) / 255
    src = np.clip(rgba[:, :, :3].astype(np.float32) * light, 0, 255)
    roi = dst[y0:y1, x0:x1].astype(np.float32)
    dst[y0:y1, x0:x1] = (src * a + roi * (1 - a)).astype(np.uint8)


def photometric(img, rng):
    if rng.random() < 0.5:
        k = int(rng.choice([3, 5, 7, 9]))
        ker = np.zeros((k, k), np.float32)
        ang = rng.uniform(0, math.pi)
        c = k // 2
        cv2.line(ker, (int(c - c * math.cos(ang)), int(c - c * math.sin(ang))),
                 (int(c + c * math.cos(ang)), int(c + c * math.sin(ang))), 1.0, 1)
        img = cv2.filter2D(img, -1, ker / max(ker.sum(), 1))   # 로봇 진동·이동 흐림
    elif rng.random() < 0.4:
        img = cv2.GaussianBlur(img, (0, 0), rng.uniform(0.4, 1.5))   # 초점 흐림
    img = img.astype(np.float32) * rng.uniform(0.7, 1.25) + rng.uniform(-25, 25)
    img = img * (1 + rng.uniform(-0.06, 0.06, 3))                  # 색온도
    img = img + rng.normal(0, rng.uniform(1, 6), img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    q = int(rng.uniform(55, 95))
    return cv2.imdecode(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])[1], cv2.IMREAD_COLOR)


def synth_one(cam, bgs, fire, negs, real_h, rng, a):
    img = pick_background(bgs, cam.w, cam.h, rng)
    labels, infos = [], []
    n_fire = 0 if rng.random() < a.empty_frac else int(rng.choice([1, 1, 1, 2]))
    n_neg = int(rng.choice([0, 0, 1, 1, 2]))
    items = [("fire", fire)] * n_fire + [("neg", negs[int(rng.integers(len(negs)))]) for _ in range(n_neg if negs else 0)]
    rng.shuffle(items)
    for kind, src in items:
        layer, mask = make_board(src, rng, with_board=rng.random() > 0.1)
        for _ in range(5):
            r = place(cam, layer, mask, real_h * rng.uniform(0.9, 1.1), rng, a.dist, a.yaw_max)
            if r is not None:
                break
        else:
            continue
        out, mout, info = r
        light = rng.uniform(0.75, 1.2)
        if rng.random() < 0.15:                                    # 판 일부를 가리는 물체
            h, w = mout.shape
            ox, oy = int(rng.integers(0, w)), int(rng.integers(0, h))
            ow, oh = int(w * rng.uniform(0.1, 0.35)), int(h * rng.uniform(0.1, 0.35))
            col = tuple(int(c) for c in rng.uniform(0, 255, 3)) + (255,)
            vis_before = (mout > 128).sum()
            occ = np.zeros_like(mout)
            cv2.rectangle(occ, (ox, oy), (ox + ow, oy + oh), 255, -1)
            cv2.rectangle(out, (ox, oy), (ox + ow, oy + oh), col, -1)
            mout = np.where(occ > 0, 0, mout).astype(np.uint8)
            if vis_before and (mout > 128).sum() < 0.6 * vis_before:   # 너무 많이 가리면 그 판은 빼기
                continue
        blend(img, out, info["box"], light)
        if kind == "fire":
            ys, xs = np.nonzero(mout > 128)
            if len(xs) < 20:
                continue
            x0, y0 = info["box"][0] + xs.min(), info["box"][1] + ys.min()
            x1, y1 = info["box"][0] + xs.max() + 1, info["box"][1] + ys.max() + 1
            labels.append((x0, y0, x1, y1))
            infos.append(info)
    img = photometric(img, rng)
    return img, labels, infos


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=3000)
    ap.add_argument("--name", default="synth_v1")
    ap.add_argument("--backgrounds", nargs="*", default=None, help="배경 사진 폴더(여러 개 가능)")
    ap.add_argument("--fire", default=common.path("assets", "emoji", "fire.png"))
    ap.add_argument("--negatives", default=common.path("assets", "emoji", "negatives"))
    ap.add_argument("--dist", nargs=2, type=float, default=[0.6, 4.0], help="카메라~판 거리 범위 [m]")
    ap.add_argument("--yaw-max", type=float, default=60.0, help="판이 비스듬히 보이는 최대 각 [deg]")
    ap.add_argument("--empty-frac", type=float, default=0.15, help="불 없는 사진 비율")
    ap.add_argument("--hfov", type=float, default=100.0, help="camera_intrinsics.yaml이 없을 때 가정 화각")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--preview", action="store_true", help="상자를 그린 미리보기도 저장")
    a = ap.parse_args()

    st = common.site()
    fcfg = common.load_yaml("fire_model.yaml")
    w, h = st["camera"]["width"], st["camera"]["height"]
    cam = Cam(w, h, a.hfov)
    fire = load_rgba(a.fire)
    negs = [load_rgba(f) for f in sorted(glob.glob(os.path.join(a.negatives, "*.png")))]
    bgs = find_backgrounds(a.backgrounds)
    out = common.path("dataset", "synth", a.name)
    if os.path.exists(out):
        raise SystemExit(f"이미 있음: {out} (--name을 바꾸세요)")
    for sub in ("images", "labels") + (("preview",) if a.preview else ()):
        os.makedirs(os.path.join(out, sub), exist_ok=True)
    print(f"카메라: {cam.source}, {w}x{h} | 배경 사진 {len(bgs)}장 | 헷갈리는 그림 {len(negs)}개 | "
          f"불 그림 높이 {fcfg['fire_model_height_m']} m")
    if not bgs:
        print("※ 배경 사진이 없어 무늬 배경을 씀 → 효과가 약함. 03에서 n 모드로 시연장 사진을 찍거나 --backgrounds 지정")
    rng = np.random.default_rng(a.seed)
    rows = []
    for i in range(a.n):
        img, labels, infos = synth_one(cam, bgs, fire, negs, fcfg["fire_model_height_m"], rng, a)
        name = f"{a.name}_{i:05d}"
        cv2.imwrite(os.path.join(out, "images", name + ".jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(os.path.join(out, "labels", name + ".txt"), "w") as f:
            for x0, y0, x1, y1 in labels:
                f.write(f"0 {(x0 + x1) / 2 / w:.6f} {(y0 + y1) / 2 / h:.6f} {(x1 - x0) / w:.6f} {(y1 - y0) / h:.6f}\n")
        rows.append({"file": name + ".jpg", "n_boxes": len(labels),
                     "dist_m": ";".join(f"{x['dist_m']:.2f}" for x in infos)})
        if a.preview:
            vis = img.copy()
            for x0, y0, x1, y1 in labels:
                cv2.rectangle(vis, (int(x0), int(y0)), (int(x1), int(y1)), (0, 255, 0), 2)
            cv2.imwrite(os.path.join(out, "preview", name + ".jpg"), vis)
        if (i + 1) % 200 == 0:
            print(f"  {i + 1}/{a.n}")
    with open(os.path.join(out, "meta.csv"), "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    nb = sum(r["n_boxes"] for r in rows)
    print(f"완료: {out}  사진 {len(rows)}장, 불 상자 {nb}개, 불 없는 사진 {sum(r['n_boxes'] == 0 for r in rows)}장")
    print(f"다음: python 05_build_dataset.py --name <이름> --synth {a.name}")


if __name__ == "__main__":
    main()
