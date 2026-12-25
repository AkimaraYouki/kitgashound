"""analyze.py 결과 → plots/*.png

  ~/.placo-env/bin/python plot.py
1_pair_limits.png   부품 쌍별 '안 부딪히는 최대 각' (Z 축 조건 경로) + 경로 위 최소 거리
2_cspace.png        고관절 θ1 × 무릎 θ2 충돌 지도 + Z 축 조건선 (θ2 = -2θ1)
3_limit_poses.png   한계 자세 옆모습 (X-Z), 한계를 정한 부품 빨강
4_interface.png     결합부 단면 겹침 넓이 vs 상대각 (맞댄 면 미끄럼은 0)
"""
import json, math, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

plt.rcParams["font.family"] = ["Noto Sans CJK JP", "NanumBarunGothic YetHangul", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "plots")
R = json.load(open(os.path.join(HERE, "results.json")))
D = np.load(os.path.join(HERE, "data", "sweep.npz"))
A = np.load(os.path.join(HERE, "data", "anim.npz"))
lo, hi = R["overall"]["theta1_deg"]


def fig1():
    pairs = R["pairs"]
    ok = [p for p in pairs if abs(p["theta1_min_deg"]) < 89.5 or abs(p["theta1_max_deg"]) < 89.5]
    ok.sort(key=lambda p: min(abs(p["theta1_min_deg"]), abs(p["theta1_max_deg"])), reverse=True)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10), gridspec_kw=dict(height_ratios=[1.2, 1]))
    for k, p in enumerate(ok):
        a, b = p["theta1_min_deg"], p["theta1_max_deg"]
        lim = (a == lo) or (b == hi)
        ax1.barh(k, b - a, left=a, color="#d9534f" if lim else "#5bc0de", alpha=0.85)
        ax1.text(a - 1, k, f"{a:+.1f}°", ha="right", va="center", fontsize=8)
        ax1.text(b + 1, k, f"{b:+.1f}°", ha="left", va="center", fontsize=8)
    ax1.set_yticks(range(len(ok)))
    ax1.set_yticklabels([p["pair"] for p in ok], fontsize=8)
    ax1.axvspan(lo, hi, color="#5cb85c", alpha=0.12, label=f"전체 안전 범위 θ1 {lo:+.2f}° ~ {hi:+.2f}°")
    ax1.axvline(0, color="k", lw=0.5)
    ax1.set_xlim(-95, 95)
    ax1.set_xlabel("고관절 θ1 [deg]  (무릎 θ2 = -2·θ1, 바퀴축 x = 0)")
    ax1.set_title("부품 쌍별 '부딪히지 않는 최대 고관절각' — 바퀴 조인트가 Z 축 위에 있는 조건 (빨강 = 전체 한계를 정한 쌍)")
    ax1.legend(loc="lower right", fontsize=9)
    path = np.degrees(D["path"])
    PD = D["PD"] * 1000
    labels = list(D["labels"])
    for k in range(PD.shape[1]):
        if np.all(np.isnan(PD[:, k])) or np.nanmin(PD[:, k]) > 15:
            continue
        ax2.plot(path, PD[:, k], lw=1.2, label=labels[k])
    ax2.axhline(0, color="r", lw=0.8)
    ax2.axvspan(lo, hi, color="#5cb85c", alpha=0.12)
    ax2.set_ylim(-1, 15)
    ax2.set_xlim(-90, 90)
    ax2.set_xlabel("고관절 θ1 [deg]")
    ax2.set_ylabel("최소 거리 [mm]")
    ax2.set_title("Z 축 조건 경로 위 부품 쌍 최소 거리 (15 mm 안으로 들어오는 쌍만, 결합부 쌍은 그림 4)")
    ax2.legend(fontsize=7, ncol=2, loc="upper center")
    sec = ax2.secondary_xaxis("top", functions=(lambda x: -2 * x, lambda x: -x / 2))
    sec.set_xlabel("무릎 θ2 [deg]")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "1_pair_limits.png"), dpi=130)


def fig2():
    t1, t2, G = np.degrees(D["t1s"]), np.degrees(D["t2s"]), D["grid"]
    cnt = np.vectorize(lambda v: bin(int(v)).count("1"))(G)
    fig, ax = plt.subplots(figsize=(11, 7))
    im = ax.pcolormesh(t2, t1, cnt, cmap="Reds", shading="nearest", vmin=0, vmax=max(1, cnt.max()))
    fig.colorbar(im, ax=ax, label="충돌하는 부품 쌍 수 (0 = 안전)")
    x = np.linspace(-90, 90, 361)
    ax.plot(-2 * x, x, "k--", lw=1, label="바퀴축 Z 축 위: θ2 = -2·θ1")
    s = np.linspace(lo, hi, 200)
    ax.plot(-2 * s, s, color="#2ca02c", lw=4, label=f"안전 구간 θ1 {lo:+.1f}°~{hi:+.1f}°")
    for v in (lo, hi):
        ax.plot(-2 * v, v, "o", color="#2ca02c", ms=9, mec="k")
        ax.annotate(f"θ1 {v:+.1f}°\nθ2 {-2*v:+.1f}°", (-2 * v, v), textcoords="offset points", xytext=(10, 6), fontsize=9)
    k1, k2 = R["knee_only_deg"]
    ax.plot([k1, k2], [0, 0], color="#1f77b4", lw=3, label=f"무릎 단독 {k1:+.1f}°~{k2:+.1f}°")
    ax.set_xlabel("무릎 θ2 [deg]")
    ax.set_ylabel("고관절 θ1 [deg]")
    ax.set_title("관절 공간 충돌 지도 (2° 격자, 삼각형 메시 그대로)")
    ax.legend(loc="lower left", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "2_cspace.png"), dpi=130)


def _rot(P, th, pivot):
    c, s = math.cos(th), math.sin(th)
    d = P - pivot
    return np.stack([d[..., 0] * c + d[..., 1] * s, -d[..., 0] * s + d[..., 1] * c], -1) + pivot


def pose_tris(t1, t2):
    """(삼각형 xz, 깊이 y, 색, 라벨) 목록 — 영점 투영 삼각형을 2D 회전."""
    hip, knee = A["hip"], A["knee"]
    out = []
    for i in range(int(A["n_geom"])):
        P, y, col, link = A[f"g{i}_xz"], A[f"g{i}_y"], A[f"g{i}_col"], str(A[f"g{i}_link"])
        if link in ("pitch2", "pitch1", "wheel"):
            P = _rot(P, t1, hip)
        if link in ("pitch1", "wheel"):
            P = _rot(P, t2, _rot(knee[None], t1, hip)[0])
        out.append((P, y, col, str(A[f"g{i}_label"])))
    return out


WHEEL_R = 30.0   # mm (part_6 메시에서 잰 값)
C_T1, C_T2, C_IN, C_H, C_G = "#1f77b4", "#ff7f0e", "#9467bd", "#2ca02c", "#8c564b"


def _ang(v):
    return math.degrees(math.atan2(v[1], v[0]))


def _arc(ax, c, r, a, b, color, label, lab_r=None, fs=10):
    """c 중심, a→b 중 짧은 쪽 호 + 라벨 (도, 수학 방향 = Z 위 기준)."""
    from matplotlib.patches import Arc
    d = (b - a) % 360
    if d > 180:
        a, d = b, 360 - d
    if d < 0.5:
        return
    ax.add_patch(Arc(c, 2 * r, 2 * r, theta1=a, theta2=a + d, color=color, lw=1.8, zorder=5))
    m = math.radians(a + d / 2)
    rr = lab_r or r + 13
    ax.text(c[0] + rr * math.cos(m), c[1] + rr * math.sin(m), label, color=color, fontsize=fs, ha="center",
            va="center", fontweight="bold", zorder=6, bbox=dict(fc="white", ec=color, lw=0.6, alpha=0.85, pad=1.5))


def joints_mm(t1, t2):
    H = A["hip"] * 1000
    K = _rot((A["knee"] * 1000)[None], t1, H)[0]
    W = _rot((A["wheel"] * 1000)[None], t1 + t2, A["knee"] * 1000)[0] - A["knee"] * 1000 + K
    return H, K, W


def annotate_pose(ax, t1, t2):
    """θ1(고관절, 수직 기준) · θ2(무릎, 허벅지 연장선 기준) · 무릎 사이각 · 높이 h · 지면 표기."""
    t1d, t2d = math.degrees(t1), math.degrees(t2)
    H, K, W = joints_mm(t1, t2)
    ax.plot([H[0], H[0]], [H[1], H[1] - 55], color=C_T1, lw=1.2, ls=":", zorder=5)
    box = dict(fc="white", lw=0.6, alpha=0.85, pad=1.5)
    if abs(t1d) > 0.5:
        _arc(ax, H, 34, -90, _ang(K - H), C_T1, f"θ1 {t1d:+.1f}°")
    else:
        ax.text(H[0] + 22, H[1] - 22, "θ1 0.0°", color=C_T1, fontsize=10, fontweight="bold", zorder=6, bbox={**box, "ec": C_T1})
    if abs(t2d) > 0.5:
        ext = K + (K - H) / np.linalg.norm(K - H) * 45
        ax.plot([K[0], ext[0]], [K[1], ext[1]], color=C_T2, lw=1.2, ls="--", zorder=5)
        _arc(ax, K, 28, _ang(K - H), _ang(W - K), C_T2, f"θ2 {t2d:+.1f}°", lab_r=48)
        _arc(ax, K, 18, _ang(H - K), _ang(W - K), C_IN, f"사이각 {180 - abs(t2d):.1f}°", lab_r=-34, fs=9)
    else:   # 다 편 자세: 치수선 반대쪽(왼쪽)에 글자
        ax.text(K[0] - 22, K[1], "θ2 0.0°\n사이각 180°", color=C_T2, fontsize=10, fontweight="bold", zorder=6,
                va="center", ha="right", bbox={**box, "ec": C_T2})
    for P in (H, K, W):
        ax.plot(*P, "o", color="k", ms=4, zorder=7)
    side = 1 if K[0] <= 0.5 else -1                 # 치수선은 무릎 반대쪽
    xd = H[0] + side * 62
    ax.annotate("", xy=(xd, W[1]), xytext=(xd, H[1]),
                arrowprops=dict(arrowstyle="<->", color=C_H, lw=1.5), zorder=6)
    ax.plot([H[0], xd + side * 4], [H[1], H[1]], color=C_H, lw=0.7, zorder=5)
    ax.plot([W[0], xd + side * 4], [W[1], W[1]], color=C_H, lw=0.7, zorder=5)
    ax.text(xd + side * 5, (H[1] + W[1]) / 2, f"h {H[1] - W[1]:.1f} mm\n(고관절축→바퀴축)", color=C_H, fontsize=9,
            ha="left" if side > 0 else "right", va="center", fontweight="bold")
    g = W[1] - WHEEL_R
    ax.axhline(g, color=C_G, lw=1.2, zorder=4)
    ax.text(xd, g - 4, f"지면까지 {H[1] - g:.1f} mm", color=C_G, fontsize=9, ha="center", va="top", fontweight="bold")
    return xd


def fig3():
    lims = {}
    for p in R["pairs"]:
        if p["theta1_min_deg"] == lo:
            lims["lo"] = p["pair"]
        if p["theta1_max_deg"] == hi:
            lims["hi"] = p["pair"]
    poses = [(lo, "lo"), (0.0, None), (hi, "hi")]
    fig, axs = plt.subplots(1, 3, figsize=(15, 6.5))
    for ax, (t1d, key) in zip(axs, poses):
        t1 = math.radians(t1d)
        red = set(lims.get(key, "").split(" ↔ ")) if key else set()
        tris = pose_tris(t1, -2 * t1)
        allp = np.concatenate([P.reshape(-1, 2) for P, *_ in tris])
        items = []
        for P, y, col, lab in tris:
            c = np.array([0.85, 0.15, 0.15, 0.9]) if lab in red else col
            for tri, yy in zip(P, y):
                items.append((yy, tri, c))
        items.sort(key=lambda t: t[0])
        pc = PolyCollection([t[1] * 1000 for t in items], facecolors=[t[2] for t in items], edgecolors="none")
        ax.add_collection(pc)
        ax.axvline(0, color="k", ls="--", lw=0.8)
        wz = -200 * math.cos(t1)
        ax.plot([0], [A["wheel"][1] * 0 + wz], "o", color="#2ca02c", ms=7)
        xd = annotate_pose(ax, t1, -2 * t1)
        ax.set_aspect("equal")
        xs = [allp[:, 0].min() * 1000 - 12, allp[:, 0].max() * 1000 + 12, xd - 70, xd + 70]
        ax.set_xlim(min(xs), max(xs))
        ax.set_ylim(-250, 60)
        ttl = f"θ1 {t1d:+.2f}°  θ2 {-2*t1d:+.2f}°\n바퀴 높이 {wz:.1f} mm"
        if key:
            ttl += f"\n한계: {lims.get(key, '')}"
        ax.set_title(ttl, fontsize=10)
        ax.set_xlabel("X [mm]")
        ax.set_ylabel("Z [mm]")
    fig.suptitle("한계 자세 옆모습 — θ1: 수직(-Z)→허벅지, θ2: 허벅지 연장선→정강이, 사이각 = 180°-|θ2|, "
                 "h: 고관절축→바퀴축 (빨강 = 한계를 정한 부품)", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "3_limit_poses.png"), dpi=130)


def fig4():
    import sys
    sys.path.insert(0, HERE)
    import analyze  # 결합부 겹침 곡선은 몇 초면 다시 계산됨
    itf = analyze.find_interfaces()
    S = analyze._setup()
    fig, ax = plt.subplots(figsize=(10, 4.5))
    for (a, b), v in itf.items():
        ax.plot(np.degrees(v["angles"]), v["overlap"] * 1e6, label=f"{S['label'][a]} ↔ {S['label'][b]} (축 {v['axis']})")
    ax.axhline(analyze.TUNE["overlap_tol_mm2"], color="r", ls="--", lw=0.8, label="충돌 판정 문턱")
    ax.set_xlabel("결합부 상대각 [deg] (고관절축 쌍 = θ1, 무릎축 쌍 = θ2)")
    ax.set_ylabel("맞댄 면을 피한 단면 겹침 [mm²]")
    ax.set_title("결합부 실제 간섭: 판을 맞대고 미끄러지는 면 접촉은 0, 파고들면 양수")
    ax.set_ylim(-5, 60)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "4_interface.png"), dpi=130)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    fig1()
    fig2()
    fig3()
    fig4()
    print("wrote", sorted(os.listdir(OUT)))
