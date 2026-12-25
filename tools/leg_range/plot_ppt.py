"""PPT 용 영문 그림 — 최소 높이 자세 (export 13 다리, 바퀴축 Z 축 조건).

  ~/.placo-env/bin/python plot_ppt.py      → plots_ppt/min_height_pose.{png,svg}, extended_to_min.{png,svg}
2 색 (코발트 + 주황 강조), 투명 배경, 기호는 mathtext(LaTeX), 제목·캡션 없음.
관절 이름: 위에서부터 j1 (hip, pitch2) · j2 (knee, pitch1) · w (wheel).
"""
import math, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.colors as mcolors
import matplotlib.patheffects as pe
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Arc

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import plot as P  # noqa: E402  (데이터·자세 함수 재사용)

MAIN, ACC = "#1F2BE0", "#EB6834"          # 코발트, 주황 (발표 덱과 같은 2 색)
OUT = os.path.join(HERE, "plots_ppt")
LIMIT_PARTS = {"허벅지판(part_4)", "무릎서보"}  # v13 최소 높이 쪽 한계 쌍
FS = 15
plt.rcParams.update({"font.family": ["Liberation Sans", "DejaVu Sans"], "mathtext.fontset": "cm", "font.size": FS,
                     "axes.unicode_minus": False, "svg.fonttype": "none"})
HALO = [pe.withStroke(linewidth=4, foreground="white")]


def mix(c, t):
    c = np.array(mcolors.to_rgb(c))
    return tuple((1 - t) * np.ones(3) + t * c)


def text(ax, x, y, s, **kw):
    kw.setdefault("color", MAIN)
    kw.setdefault("zorder", 10)
    return ax.text(x, y, s, path_effects=HALO, **kw)


def contact_point(t1, t2):
    """한계 쌍의 최근접점 (실제 메시, hpp-fcl) → (x, z) mm, 거리 mm."""
    import analyze as A
    S = A._setup()
    a = [i for i, lab in S["label"].items() if lab == "허벅지판(part_4)"][0]
    b = [i for i, lab in S["label"].items() if lab == "무릎서보"][0]
    A._place(A._q(t1, t2))
    h = S["hppfcl"]
    req, res = h.DistanceRequest(), h.DistanceResult()
    req.enable_nearest_points = True
    h.distance(S["cm"].geometryObjects[a].geometry, A._tf(a), S["cm"].geometryObjects[b].geometry, A._tf(b), req, res)
    p = (np.array(res.getNearestPoint1()) + np.array(res.getNearestPoint2())) / 2
    return np.array([p[0], p[2]]) * 1000, res.min_distance * 1000


def arc(ax, c, r, a, b):
    d = (b - a) % 360
    if d > 180:
        a, d = b, 360 - d
    ax.add_patch(Arc(c, 2 * r, 2 * r, theta1=a, theta2=a + d, color=MAIN, lw=1.8, zorder=6))
    return math.radians(a + d / 2)


def dim(ax, x, y_top, y_bot, label, side):
    """수직 치수선 + 화살표 바깥쪽 세로 글자."""
    ax.annotate("", xy=(x, y_bot), xytext=(x, y_top), arrowprops=dict(arrowstyle="<->", color=MAIN, lw=1.4), zorder=6)
    text(ax, x + side * 7, (y_top + y_bot) / 2, label, rotation=90, ha="center", va="center")


def draw_pose(ax, t1d, limit=False):
    t1, t2 = math.radians(t1d), -2 * math.radians(t1d)
    H, K, W = P.joints_mm(t1, t2)
    tris = P.pose_tris(t1, t2)
    depth = np.concatenate([y for _, y, _, _ in tris])
    y0, y1 = depth.min(), depth.max()
    items = []
    for Pt, y, _, lab in tris:
        hot = limit and lab in LIMIT_PARTS
        for tri, yy in zip(Pt, y):
            t = 0.22 + 0.38 * (yy - y0) / (y1 - y0)
            items.append((yy, tri * 1000, mix(ACC if hot else MAIN, t + (0.25 if hot else 0))))
    items.sort(key=lambda it: it[0])
    ax.add_collection(PolyCollection([it[1] for it in items], facecolors=[it[2] for it in items],
                                     edgecolors="none", zorder=2))
    g = W[1] - P.WHEEL_R
    # 지면, z 축
    ax.plot([-150, 150], [g, g], color=MAIN, lw=1.6, zorder=4)
    ax.fill_between([-150, 150], g - 6, g, color=mix(MAIN, 0.12), lw=0, zorder=1)
    ax.plot([0, 0], [42, g], color=MAIN, lw=1.0, ls=(0, (6, 4)), zorder=3)
    text(ax, 4, 42, r"$z$", ha="left", va="top")
    side = 1 if K[0] <= 0.5 else -1                    # 치수는 무릎 반대쪽
    # 각도
    if abs(t1d) > 0.5:
        ax.plot([H[0], H[0]], [H[1], H[1] - 55], color=MAIN, lw=1.0, ls=":", zorder=5)
        arc(ax, H, 36, -90, P._ang(K - H))
        text(ax, H[0] + side * 6, H[1] - 44, rf"$j_1 = {t1d:+.1f}^{{\circ}}$", ha="left" if side > 0 else "right", va="center")
        ext = K + (K - H) / np.linalg.norm(K - H) * 48
        ax.plot([K[0], ext[0]], [K[1], ext[1]], color=MAIN, lw=1.0, ls=":", zorder=5)
        m = arc(ax, K, 30, P._ang(K - H), P._ang(W - K))
        text(ax, K[0] + 54 * math.cos(m), K[1] + 54 * math.sin(m), rf"$j_2 = {math.degrees(t2):+.1f}^{{\circ}}$",
             ha="center", va="center")
    else:
        text(ax, H[0] - side * 18, (H[1] + K[1]) / 2, r"$j_1 = 0^{\circ}$" + "\n" + r"$j_2 = 0^{\circ}$",
             ha="right" if side > 0 else "left", va="center")
    # 관절 표시
    knee_off = (14, 12) if K[0] > 0.5 else (-16, 0)
    for pt, name, off in ((H, r"$j_1$", (-16, 10)), (K, r"$j_2$", knee_off), (W, r"$w$", (14, -14))):
        ax.plot(*pt, "o", ms=7, mfc="white", mec=MAIN, mew=2, zorder=9)
        text(ax, pt[0] + off[0], pt[1] + off[1], name, ha="center", va="center", fontsize=FS + 3)
    # 치수: h (j1 → w), H (지면 → j1)
    xh, xH = side * 72, side * 112
    ax.plot([H[0], xH + side * 4], [H[1], H[1]], color=MAIN, lw=0.7, zorder=4)
    ax.plot([W[0], xh + side * 4], [W[1], W[1]], color=MAIN, lw=0.7, zorder=4)
    dim(ax, xh, H[1], W[1], rf"$h = {H[1] - W[1]:.1f}$ mm", side)
    dim(ax, xH, H[1], g, rf"$H = {H[1] - g:.1f}$ mm", side)
    if limit:
        cp, dist = contact_point(t1, t2)
        ax.add_patch(plt.Circle(cp, 6, fill=False, ec=ACC, lw=2.2, zorder=9))
        print(f"한계 쌍 최근접 거리 {dist:.2f} mm at ({cp[0]:.1f}, {cp[1]:.1f})")
    ax.set_aspect("equal")
    ax.axis("off")
    return g


def scale_bar(ax, x0, y0):
    ax.plot([x0, x0 + 50], [y0, y0], color=MAIN, lw=2.5, solid_capstyle="butt")
    text(ax, x0 + 25, y0 - 5, "50 mm", ha="center", va="top", fontsize=FS - 2)


def main():
    os.makedirs(OUT, exist_ok=True)
    lo = P.lo                        # 최소 높이 쪽 = θ1 음수 쪽 (-63.25°, h 90 mm)
    # 1) 최소 높이 자세 한 장
    fig, ax = plt.subplots(figsize=(6.6, 5.4))
    g = draw_pose(ax, lo, limit=True)
    ax.set_xlim(-150, 150)
    ax.set_ylim(g - 30, 60)
    scale_bar(ax, 80, g - 14)
    for ext in ("png", "svg"):
        fig.savefig(os.path.join(OUT, f"min_height_pose.{ext}"), dpi=300, transparent=True, bbox_inches="tight")
    plt.close(fig)
    # 2) 같은 접힘 방향: 다 편 자세 → 최소 높이 (지면 높이 맞춤)
    fig, axs = plt.subplots(1, 2, figsize=(14.5, 9.4))   # 한 장짜리와 글자/그림 비율을 맞춤
    for ax, t1d, lim in ((axs[0], 0.0, False), (axs[1], lo, True)):
        g = draw_pose(ax, t1d, limit=lim)
        ax.set_xlim(-160, 160)
        ax.set_ylim(g - 30, g + 300)
    scale_bar(axs[1], 90, P.joints_mm(math.radians(lo), -2 * math.radians(lo))[2][1] - P.WHEEL_R - 14)
    fig.subplots_adjust(wspace=0.08)
    for ext in ("png", "svg"):
        fig.savefig(os.path.join(OUT, f"extended_to_min.{ext}"), dpi=300, transparent=True, bbox_inches="tight")
    print("wrote", sorted(os.listdir(OUT)))


if __name__ == "__main__":
    main()
