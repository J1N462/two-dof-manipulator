"""
01_make_checkerboard.py — 카메라 보정용 체커보드 인쇄 파일 만들기

  python 01_make_checkerboard.py                     # A4, 칸 25 mm, 내부 꼭짓점 9x6
  python 01_make_checkerboard.py --square-mm 30 --cols 8 --rows 5

인쇄할 때: 반드시 "실제 크기(100%)"로 인쇄하고, 프린터의 '용지에 맞춤'은 끄기.
인쇄 후 자로 한 칸 크기를 재서 02_calib_camera.py의 --square-mm에 그 값을 넣기 (가장 중요!).
종이는 판자나 두꺼운 상자에 평평하게 붙이기 (휘면 보정이 틀어짐).
"""
import argparse

import numpy as np
from PIL import Image

ap = argparse.ArgumentParser()
ap.add_argument("--cols", type=int, default=9, help="가로 '내부 꼭짓점' 수 (칸 수 - 1)")
ap.add_argument("--rows", type=int, default=6, help="세로 '내부 꼭짓점' 수")
ap.add_argument("--square-mm", type=float, default=25.0)
ap.add_argument("--dpi", type=int, default=300)
ap.add_argument("--paper", choices=["A4", "A3"], default="A4")
ap.add_argument("--out", default="checkerboard.png")
a = ap.parse_args()

paper = {"A4": (297, 210), "A3": (420, 297)}[a.paper]       # 가로로 눕힌 크기 mm
mm2px = a.dpi / 25.4
W, H = int(paper[0] * mm2px), int(paper[1] * mm2px)
sq = a.square_mm * mm2px
nx, ny = a.cols + 1, a.rows + 1                              # 칸 수
bw, bh = nx * sq, ny * sq
if bw > W - 20 * mm2px or bh > H - 20 * mm2px:
    raise SystemExit(f"용지보다 큼: 판 {nx * a.square_mm:.0f}x{ny * a.square_mm:.0f} mm. --square-mm를 줄이세요")
img = np.full((H, W), 255, np.uint8)
x0, y0 = (W - bw) / 2, (H - bh) / 2
for j in range(ny):
    for i in range(nx):
        if (i + j) % 2 == 0:
            img[int(y0 + j * sq):int(y0 + (j + 1) * sq), int(x0 + i * sq):int(x0 + (i + 1) * sq)] = 0
Image.fromarray(img).save(a.out, dpi=(a.dpi, a.dpi))
print(f"저장: {a.out}  ({a.paper}, 칸 {a.square_mm} mm, 내부 꼭짓점 {a.cols}x{a.rows})")
print("→ 100% 크기로 인쇄 → 자로 칸 크기 확인 → python 02_calib_camera.py --cols", a.cols, "--rows", a.rows,
      "--square-mm <잰 값>")
