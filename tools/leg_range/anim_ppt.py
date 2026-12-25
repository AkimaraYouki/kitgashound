"""PPT 용 높이 범위 애니메이션 — plot_ppt.py 그림과 같은 표기·2 색 (j1 · j2 · w, h, H, z, 50 mm).

  ~/.placo-env/bin/python anim_ppt.py     → videos/leg_height_range_ppt.mp4
최소 높이 방향만: 다 편 자세(j1 0°, h 200) ↔ 최소 높이(j1 −63.25°, h 90), 바퀴축 Z 축 조건(j2 = −2·j1), 양 끝에서 잠깐 멈춤.
지면 고정(몸통이 내려옴). 최소 높이에서만 한계 부품(허벅지판 ↔ 무릎서보)과 접촉점을 주황으로 (그림과 같음).
각도 값은 관절 옆에서 튀지 않게 오른쪽 위 고정 위치에 표시.
"""
import math, os, subprocess, sys, tempfile
from multiprocessing import Pool
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import plot_ppt as PP  # noqa: E402  (rcParams, 색, text/arc/dim/mix/scale_bar)

P = PP.P
MAIN, ACC, FS = PP.MAIN, PP.ACC, PP.FS
FPS = 30
HOLD_TOP, MOVE, HOLD_LOW, CYCLES = 0.7, 2.4, 1.2, 2
W_IN, H_IN, DPI = 6.0, 5.8, 200          # 1200 x 1160 px
SIDE = -1                                # 치수는 늘 왼쪽 (무릎이 오른쪽으로 접힘)


def profile():
    """j1 [deg] 시퀀스: 폄 정지 → 최소 높이로 (cos 가감속) → 정지 → 폄으로, CYCLES 번."""
    lo = P.lo
    seq = []
    for _ in range(CYCLES):
        seq += [0.0] * int(HOLD_TOP * FPS)
        seq += [lo * (1 - math.cos(math.pi * k / (MOVE * FPS))) / 2 for k in range(int(MOVE * FPS))]
        seq += [lo] * int(HOLD_LOW * FPS)
        seq += [lo * (1 + math.cos(math.pi * k / (MOVE * FPS))) / 2 for k in range(int(MOVE * FPS))]
    seq += [0.0] * int(HOLD_TOP * FPS)
    return seq


def draw(ax, t1d, hot, cp):
    t1, t2 = math.radians(t1d), -2 * math.radians(t1d)
    H, K, W = P.joints_mm(t1, t2)
    tris = P.pose_tris(t1, t2)
    depth = np.concatenate([y for _, y, _, _ in tris])
    y0, y1 = depth.min(), depth.max()
    items = []
    for Pt, y, _, lab in tris:
        h_ = hot and lab in PP.LIMIT_PARTS
        for tri, yy in zip(Pt, y):
            t = 0.22 + 0.38 * (yy - y0) / (y1 - y0)
            items.append((yy, tri * 1000, PP.mix(ACC if h_ else MAIN, t + (0.25 if h_ else 0))))
    items.sort(key=lambda it: it[0])
    ax.add_collection(PolyCollection([it[1] for it in items], facecolors=[it[2] for it in items], edgecolors="none", zorder=2))
    g = W[1] - P.WHEEL_R
    ax.plot([-170, 170], [g, g], color=MAIN, lw=1.6, zorder=4)
    ax.fill_between([-170, 170], g - 6, g, color=PP.mix(MAIN, 0.12), lw=0, zorder=1)
    ax.plot([0, 0], [42, g], color=MAIN, lw=1.0, ls=(0, (6, 4)), zorder=3)
    PP.text(ax, 4, 42, r"$z$", ha="left", va="top")
    # 각도 호 (라벨은 오른쪽 위 고정)
    ax.plot([H[0], H[0]], [H[1], H[1] - 55], color=MAIN, lw=1.0, ls=":", zorder=5)
    if abs(t1d) > 0.5:
        PP.arc(ax, H, 36, -90, P._ang(K - H))
        ext = K + (K - H) / np.linalg.norm(K - H) * 48
        ax.plot([K[0], ext[0]], [K[1], ext[1]], color=MAIN, lw=1.0, ls=":", zorder=5)
        PP.arc(ax, K, 30, P._ang(K - H), P._ang(W - K))
    # 관절 표시
    for pt, name, off in ((H, r"$j_1$", (-16, 10)), (K, r"$j_2$", (16, 10)), (W, r"$w$", (14, -14))):
        ax.plot(*pt, "o", ms=7, mfc="white", mec=MAIN, mew=2, zorder=9)
        PP.text(ax, pt[0] + off[0], pt[1] + off[1], name, ha="center", va="center", fontsize=FS + 3)
    # 치수: h (j1 → w), H (지면 → j1)
    xh, xH = SIDE * 72, SIDE * 112
    ax.plot([H[0], xH + SIDE * 4], [H[1], H[1]], color=MAIN, lw=0.7, zorder=4)
    ax.plot([W[0], xh + SIDE * 4], [W[1], W[1]], color=MAIN, lw=0.7, zorder=4)
    PP.dim(ax, xh, H[1], W[1], rf"$h = {H[1] - W[1]:.1f}$ mm", SIDE)
    PP.dim(ax, xH, H[1], g, rf"$H = {H[1] - g:.1f}$ mm", SIDE)
    if hot and cp is not None:
        ax.add_patch(plt.Circle(cp, 6, fill=False, ec=ACC, lw=2.2, zorder=9))
    PP.text(ax, 168, g + 292, rf"$j_1 = {t1d:+.1f}^{{\circ}}$" + "\n" + rf"$j_2 = {math.degrees(t2):+.1f}^{{\circ}}$",
            ha="right", va="top", fontsize=FS + 4, linespacing=1.5)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_xlim(-170, 170)
    ax.set_ylim(g - 30, g + 300)
    PP.scale_bar(ax, 100, g - 14)


def render(args):
    i, t1d, hot, cp, out = args
    fig = plt.figure(figsize=(W_IN, H_IN), dpi=DPI)
    ax = fig.add_axes([0, 0, 1, 1])
    draw(ax, t1d, hot, cp)
    fig.savefig(os.path.join(out, f"f{i:04d}.png"), dpi=DPI, facecolor="white")
    plt.close(fig)


def main():
    seq = profile()
    lo = P.lo
    cp, dist = PP.contact_point(math.radians(lo), -2 * math.radians(lo))
    print(f"한계 쌍 최근접 {dist:.2f} mm at ({cp[0]:.1f}, {cp[1]:.1f})")
    tmp = tempfile.mkdtemp(prefix="leganim_", dir=os.environ.get("CLAUDE_JOB_TMP", None))
    jobs = [(i, t, abs(t - lo) < 0.6, cp, tmp) for i, t in enumerate(seq)]
    with Pool(min(16, os.cpu_count() or 4)) as pool:
        pool.map(render, jobs, chunksize=4)
    os.makedirs(os.path.join(HERE, "videos"), exist_ok=True)
    mp4 = os.path.join(HERE, "videos", "leg_height_range_ppt.mp4")
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-framerate", str(FPS), "-i", os.path.join(tmp, "f%04d.png"),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "16", mp4], check=True)
    print("wrote", mp4, f"{len(seq)} 프레임 ({len(seq) / FPS:.1f} s), 프레임 폴더 {tmp}")


if __name__ == "__main__":
    main()
