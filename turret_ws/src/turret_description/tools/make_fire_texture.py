#!/usr/bin/env python3
"""
make_fire_texture.py — Gazebo 불 판 텍스처(fire_board.png) 만들기

  python3 tools/make_fire_texture.py
  python3 tools/make_fire_texture.py --fire ~/어딘가/fire.png --out /tmp/fire_board.png

turret_tools/assets/emoji/fire.png(불 그림, 저장소에 없음)를 단색 판 위 가운데에 붙여
models/fire_board/materials/textures/fire_board.png 를 만든다. 이 결과물도 저장소에 올리지 않는다.

크기 약속 (models/fire_board/model.sdf와 같음, 1 px = 0.5 mm)
  - 판 0.25 m(가로) x 0.30 m(세로) → 500 x 600 px
  - 그림의 '투명하지 않은 부분'(alpha > 16) 높이 0.15 m → 300 px, 판 가운데
    (turret_tools 12_make_fire_target.py가 인쇄 크기를 재는 기준과 같음)
  - 판 색 RGB (238, 238, 236)
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image

PKG = Path(__file__).resolve().parent.parent          # turret_description (소스 폴더)
CAPSTONE = PKG.parents[2]                              # ~/dev/capstone
DEFAULT_FIRE = CAPSTONE / "turret_tools" / "assets" / "emoji" / "fire.png"
DEFAULT_OUT = PKG / "models" / "fire_board" / "materials" / "textures" / "fire_board.png"

ALPHA_MIN = 16          # 이보다 옅은 픽셀은 '투명'으로 봄 (그림 둘레의 옅은 번짐 제외)


def crop_alpha(img):
    """투명하지 않은 부분(alpha > ALPHA_MIN)만 잘라냄"""
    a = np.array(img.split()[-1])
    ys, xs = np.nonzero(a > ALPHA_MIN)
    if len(xs) == 0:
        raise SystemExit("그림에 투명하지 않은 부분이 없음")
    return img.crop((xs.min(), ys.min(), xs.max() + 1, ys.max() + 1))


def make_texture(fire_path, board_m=(0.25, 0.30), graphic_h_m=0.15, mm_per_px=0.5,
                 board_rgb=(238, 238, 236)):
    """판 텍스처(RGB)와 붙인 그림의 픽셀 크기·위치를 돌려줌"""
    src = Image.open(fire_path)
    if src.mode != "RGBA":
        raise SystemExit(f"{fire_path}: 배경이 투명한 RGBA PNG가 필요함 (지금 {src.mode})")
    em = crop_alpha(src)
    bw, bh = (int(round(v * 1000 / mm_per_px)) for v in board_m)
    gh = int(round(graphic_h_m * 1000 / mm_per_px))
    gw = int(round(em.width * gh / em.height))
    if gw > bw or gh > bh:
        raise SystemExit(f"그림({gw}x{gh} px)이 판({bw}x{bh} px)보다 큼")
    em = em.resize((gw, gh), Image.LANCZOS)
    board = Image.new("RGB", (bw, bh), tuple(board_rgb))
    x0, y0 = (bw - gw) // 2, (bh - gh) // 2
    board.paste(em, (x0, y0), em)
    return board, (gw, gh, x0, y0)


def main():
    ap = argparse.ArgumentParser(description="Gazebo 불 판 텍스처 만들기")
    ap.add_argument("--fire", default=str(DEFAULT_FIRE), help="불 그림 (RGBA PNG)")
    ap.add_argument("--out", default=str(DEFAULT_OUT), help="결과 텍스처 경로")
    ap.add_argument("--board-m", nargs=2, type=float, default=[0.25, 0.30], help="판 가로 세로 [m]")
    ap.add_argument("--graphic-h-m", type=float, default=0.15, help="그림(투명하지 않은 부분) 높이 [m]")
    ap.add_argument("--mm-per-px", type=float, default=0.5)
    a = ap.parse_args()

    if not Path(a.fire).exists():
        raise SystemExit(f"불 그림이 없음: {a.fire}\n"
                         "→ turret_tools/assets/emoji/fire.png를 먼저 넣을 것 (저장소에 없음)")
    board, (gw, gh, x0, y0) = make_texture(a.fire, a.board_m, a.graphic_h_m, a.mm_per_px)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    board.save(a.out)
    print(f"저장: {a.out}  ({board.width} x {board.height} px)")
    print(f"그림 {gw} x {gh} px = {gw * a.mm_per_px:.1f} x {gh * a.mm_per_px:.1f} mm, 왼쪽 위 ({x0}, {y0}) px")


if __name__ == "__main__":
    main()
