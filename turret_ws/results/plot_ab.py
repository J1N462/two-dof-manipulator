"""A(one-shot)·B(비주얼 서보잉) 비교 그래프: results/aim_ab_*.csv → results/aim_ab.png
  python3 results/plot_ab.py
색: 범주 4개 (검증한 팔레트, 밝은 배경). 색만으로 구분하지 않게 범례 + 막대 위 숫자. 같은 값의 표는 turret_aiming README
"""
import csv
import glob
import os
import statistics as st

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SERIES = [("oneshot_pinhole", "A one-shot · pinhole", "#2a78d6"), ("servo_pinhole", "B 서보잉 · pinhole", "#eb6834"),
          ("oneshot_wideangle", "A one-shot · wideangle", "#1baf7a"), ("servo_wideangle", "B 서보잉 · wideangle", "#eda100")]
BOARDS = ["fire_1", "fire_2", "fire_3"]


def load():
    out = {}
    for tag, _, _ in SERIES:
        rows = [r for r in csv.DictReader(open(os.path.join(HERE, f"aim_ab_{tag}.csv"), encoding="utf-8")) if r.get("err_mm")]
        out[tag] = {b: [r for r in rows if r["board"] == b] for b in BOARDS}
    return out


def main():
    # 한글 글꼴: matplotlib가 .ttc를 자동으로 안 읽는 경우가 있어 직접 등록 (없으면 기본 글꼴)
    for path in glob.glob("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
        matplotlib.font_manager.fontManager.addfont(path)
    names = {x.name for x in matplotlib.font_manager.fontManager.ttflist}
    for f in ("Noto Sans CJK KR", "Noto Sans CJK JP", "NanumGothic"):
        if f in names:
            plt.rcParams["font.family"] = f
            break
    d = load()
    dist = {b: st.mean(float(r["true_ray_m"]) for r in d["oneshot_pinhole"][b]) for b in BOARDS}
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6), facecolor="#fcfcfb")
    w = 0.19
    for ax, key, title, unit, fmt in ((axes[0], "err_mm", "판 위 조준 오차 (평균)", "mm", "{:.0f}"),
                                      (axes[1], "total_s", "안정 → 조사 준비까지 시간 (평균)", "s", "{:.2f}")):
        ax.set_facecolor("#fcfcfb")
        for i, (tag, label, color) in enumerate(SERIES):
            xs = [j + (i - 1.5) * (w + 0.01) for j in range(len(BOARDS))]
            ys = [st.mean(float(r[key]) for r in d[tag][b]) for b in BOARDS]
            bars = ax.bar(xs, ys, w, color=color, label=label, edgecolor="#fcfcfb", linewidth=2)
            for b, y in zip(bars, ys):
                ax.text(b.get_x() + b.get_width() / 2, y, fmt.format(y), ha="center", va="bottom", fontsize=8, color="#3d3d3a")
        ax.set_xticks(range(len(BOARDS)))
        ax.set_xticklabels([f"{b}\n{dist[b]:.2f} m" for b in BOARDS], color="#3d3d3a")
        ax.set_ylabel(unit, color="#3d3d3a")
        ax.set_title(title, loc="left", fontsize=11, color="#1f1f1e")
        ax.grid(axis="y", color="#e4e3df", linewidth=0.8)
        ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color("#c3c2b7")
    axes[0].legend(frameon=False, fontsize=9, loc="upper left")
    fig.suptitle("정지 상태 조준 A·B 비교 (시뮬 aim_range, 판마다 7회, 2026-11-27) — 시뮬 결과, 실물 미검증",
                 x=0.01, ha="left", fontsize=10, color="#3d3d3a")
    fig.tight_layout()
    out = os.path.join(HERE, "aim_ab.png")
    fig.savefig(out, dpi=110)
    print("저장:", out)


if __name__ == "__main__":
    main()
