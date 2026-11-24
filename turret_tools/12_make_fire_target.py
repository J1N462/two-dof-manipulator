"""
12_make_fire_target.py — 불 모형(이모티콘) 인쇄용 PDF 만들기. 정확한 크기로 인쇄되게 PDF에 실제 크기를 넣음

  python 12_make_fire_target.py                     # 불 그림 높이 150 mm, A4
  python 12_make_fire_target.py --height-mm 120 --copies 3 --update-config
  python 12_make_fire_target.py --negatives         # 헷갈리는 빨간 이모티콘들도 같은 크기로 (오탐 시험·음성 사진용)

인쇄할 때
  - 프린터 설정에서 '실제 크기(100%)'. '페이지에 맞춤'을 끄기
  - 아래쪽 100 mm 막대를 자로 재서 정말 100 mm인지 확인 → 아니면 배율이 틀린 것
  - 무광 종이, 같은 프린터·같은 설정으로 전부 인쇄 (프린터마다 색이 다름)
  - 판(단색 흰색·회색)에 붙이고 휘지 않게. 로봇 쪽을 향해 세우기

결과: prints/fire_target_<높이>mm.pdf  (--update-config면 config/fire_model.yaml의 fire_model_height_m도 바꿈)
※ 크기 기준은 '그림에서 투명하지 않은 부분'의 높이. YOLO 상자가 감싸는 것도 이 부분이라 거리 추정과 맞음
"""
import argparse
import glob
import os

import numpy as np
from PIL import Image, ImageDraw

import common

DPI = 300
PAPER_MM = {"A4": (210, 297), "A3": (297, 420), "Letter": (215.9, 279.4)}


def mm2px(mm):
    return int(round(mm / 25.4 * DPI))


def crop_alpha(img):
    """투명하지 않은 부분만 잘라냄 (반환: RGBA 이미지)"""
    a = np.array(img.split()[-1])
    ys, xs = np.nonzero(a > 16)
    return img.crop((xs.min(), ys.min(), xs.max() + 1, ys.max() + 1))


def make_page(emoji_path, height_mm, paper="A4", label=""):
    pw, ph = (mm2px(v) for v in PAPER_MM[paper])
    page = Image.new("RGB", (pw, ph), "white")
    em = crop_alpha(Image.open(emoji_path).convert("RGBA"))
    h = mm2px(height_mm)
    w = int(round(em.width * h / em.height))
    if w > pw - mm2px(20) or h > ph - mm2px(50):
        raise SystemExit(f"{height_mm} mm는 {paper}에 안 들어감 → --height-mm를 줄이거나 --paper A3")
    em = em.resize((w, h), Image.LANCZOS)
    x0, y0 = (pw - w) // 2, (ph - h) // 2 - mm2px(10)
    page.paste(em, (x0, y0), em)
    d = ImageDraw.Draw(page)
    # 100 mm 확인 막대 (그림에서 멀리, 아래쪽 여백)
    bx0, by = (pw - mm2px(100)) // 2, ph - mm2px(22)
    d.rectangle([bx0, by, bx0 + mm2px(100), by + mm2px(3)], fill="black")
    for i in range(11):
        x = bx0 + mm2px(10 * i)
        d.line([x, by - mm2px(2), x, by], fill="black", width=3)
    d.text((bx0, by + mm2px(5)), f"Print at 100% (actual size). This bar must be 100 mm.  {label}  "
                                 f"graphic height {height_mm:.0f} mm", fill="black")
    return page, (w / DPI * 25.4, h / DPI * 25.4)


def save_pdf(pages, out):
    os.makedirs(os.path.dirname(out), exist_ok=True)
    pages[0].save(out, "PDF", resolution=DPI, save_all=True, append_images=pages[1:])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--height-mm", type=float, default=150.0, help="인쇄될 불 그림 높이 [mm]")
    ap.add_argument("--paper", default="A4", choices=list(PAPER_MM))
    ap.add_argument("--copies", type=int, default=1, help="같은 그림 몇 장")
    ap.add_argument("--negatives", action="store_true", help="헷갈리는 빨간 이모티콘 시트도 만들기")
    ap.add_argument("--update-config", action="store_true", help="fire_model.yaml의 fire_model_height_m 갱신")
    a = ap.parse_args()

    fire = common.path("assets", "emoji", "fire.png")
    pages = []
    for i in range(a.copies):
        p, (wmm, hmm) = make_page(fire, a.height_mm, a.paper, f"fire {i + 1}/{a.copies}")
        pages.append(p)
    out = save_pdf(pages, common.path("prints", f"fire_target_{a.height_mm:.0f}mm.pdf"))
    print(f"저장: {out}  (불 그림 {wmm:.1f} x {hmm:.1f} mm)")

    if a.negatives:
        negs = sorted(glob.glob(common.path("assets", "emoji", "negatives", "*.png")))
        npages = [make_page(f, a.height_mm, a.paper, "NOT fire: " + os.path.basename(f))[0] for f in negs]
        print("저장:", save_pdf(npages, common.path("prints", f"negatives_{a.height_mm:.0f}mm.pdf")))

    if a.update_config:
        f = common.path("config", "fire_model.yaml")
        txt = open(f, encoding="utf-8").read().splitlines()
        txt = [f"fire_model_height_m: {hmm / 1000:.4f}   # 인쇄한 불 그림 높이 [m] (12_make_fire_target.py가 씀)"
               if ln.startswith("fire_model_height_m:") else ln for ln in txt]
        open(f, "w", encoding="utf-8").write("\n".join(txt) + "\n")
        print(f"config/fire_model.yaml: fire_model_height_m = {hmm / 1000:.4f}")
    print("※ 인쇄 후 막대가 100 mm인지 자로 확인. 다르면 fire_model_height_m도 실제 잰 값으로 바꾸기")


if __name__ == "__main__":
    main()
