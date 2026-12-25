"""17쪽 'OpenCat 보행 궤적' 칸 그림 — 같은 다리(FL) 발끝 궤적: OpenCat 그대로 vs CMA-ES 최적화 후 (현재 로봇 관절 규약).

  python3 slides/build_opencat_fig.py      → slides/opencat_vs_es_loop.png (1800x1200)
데이터: out_robot_dynamic1/gaits_opencat.json (OpenCat wkF 를 이 로봇 규약으로 변환), out_robot_dynamic2/gaits.json (CMA-ES 결과).
궤적은 고관절(J1) 기준 바퀴 중심 W 위치, 2 링크 FK (L1 = L2 = 100 mm). 색은 오른쪽 '생성된 보행궤적' 그림과 같은 코발트 + 회색.
"""
import json, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import footloop as fl  # noqa: E402

COBALT, GRAYL, INK, INK2 = "#1F2BE0", "#9AA0A8", "#14182B", "#5B6170"
plt.rcParams["font.family"] = ["Noto Sans CJK KR", "Noto Sans CJK JP", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def loop(F, leg=0, cmd="fwd", sub=4):
    N = F.n_frames(cmd)
    return np.array([F.foot(cmd, k / sub)[leg] for k in range(N * sub)]) * 1000, N / F.rate


def arrow(ax, P, col):
    """스윙 꼭대기(가장 높은 점)에서 진행 방향 화살표."""
    i = int(np.argmax(P[:, 1]))
    a, b = P[(i - 3) % len(P)], P[(i + 3) % len(P)]
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=26, color=col, lw=0))


def main():
    oc = fl.FootLoops(json.load(open(os.path.join(ROOT, "out_robot_dynamic1", "gaits_opencat.json"))))
    es = fl.FootLoops(json.load(open(os.path.join(ROOT, "out_robot_dynamic2", "gaits.json"))))
    Po, To = loop(oc)
    Pe, Te = loop(es)
    fig, ax = plt.subplots(figsize=(6, 4), dpi=300)
    ax.plot(*np.vstack([Po, Po[:1]]).T, color=GRAYL, lw=3.2, ls=(0, (5, 3)))
    ax.plot(*np.vstack([Pe, Pe[:1]]).T, color=COBALT, lw=3.6)
    arrow(ax, Po, GRAYL)
    arrow(ax, Pe, COBALT)
    so, se = np.ptp(Po[:, 0]), np.ptp(Pe[:, 0])
    ax.text(0.02, 0.97, f"OpenCat 그대로   주기 {To:.2f} s · 보폭 {so:.0f} mm", transform=ax.transAxes, fontsize=12.5,
            color=INK2, va="top")
    ax.text(0.02, 0.86, f"CMA-ES 최적화 후   주기 {Te:.2f} s · 보폭 {se:.0f} mm", transform=ax.transAxes, fontsize=12.5,
            color=COBALT, va="top", fontweight="bold")
    ax.plot([0.02, 0.0], [0, 0], alpha=0)
    ax.set_xlim(-105, 80)
    ax.set_ylim(-166, -112)
    ax.set_xlabel("앞뒤 y (mm, 고관절 기준, 앞 +)", fontsize=11, color=INK2)
    ax.set_ylabel("높이 z (mm)", fontsize=11, color=INK2)
    ax.tick_params(labelsize=10, colors=INK2)
    for s_ in ("top", "right"):
        ax.spines[s_].set_visible(False)
    for s_ in ("left", "bottom"):
        ax.spines[s_].set_color("#C9CDD3")
    ax.grid(color="#ECEEF1", lw=0.8)
    ax.set_axisbelow(True)
    fig.tight_layout()
    out = os.path.join(HERE, "opencat_vs_es_loop.png")
    fig.savefig(out, facecolor="white")
    print("wrote", out, f"OpenCat 주기 {To:.2f}s 보폭 {so:.0f}mm / CMA-ES 주기 {Te:.2f}s 보폭 {se:.0f}mm")


if __name__ == "__main__":
    main()
