"""벽 따라가기 좌표계 (위에서 본 그림): ψ, ψ_벽, d_R, d_ref, e, v, ω, u_L, u_R. 블록선도 (lec_pid_loop.png) 와 같은 기호.
→ fig/pid_frame.png"""
import os, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Polygon, FancyArrowPatch, Arc, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
for nm in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
    if nm in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams["font.family"] = nm
        break
plt.rcParams["mathtext.fontset"] = "cm"
NAVY, ORANGE, GRAY, INK, PALE = "#3D5888", "#C55A11", "#8C939C", "#262626", "#EEF2F8"

fig = plt.figure(figsize=(6.4, 7.0))
ax = fig.add_axes([0, 0, 1, 1]); ax.set_aspect("equal"); ax.axis("off")
ax.set_xlim(-46, 12); ax.set_ylim(-26, 37)

# 벽 (x = 0 이 벽 면, 오른쪽이 벽 안)
ax.add_patch(Rectangle((0, -26), 6, 63, fc="#D9DDE3", ec="none"))
for y in range(-26, 37, 3):
    ax.plot([0, 3], [y, y + 3], color=GRAY, lw=0.8)
ax.plot([0, 0], [-26, 37], color=INK, lw=2)
ax.text(3, 34.5, "오른쪽 벽", ha="center", va="center", fontsize=11, color=INK, rotation=-90)

# 목표선 d_ref
xr = -19
ax.plot([xr, xr], [-24, 33], color=NAVY, lw=1.3, ls=(0, (5, 4)))
ax.annotate("", (xr, 30), (0, 30), arrowprops=dict(arrowstyle="<->", color=NAVY, lw=1.2))
ax.text(xr / 2, 31.6, r"$d_{ref}$ = 19 cm", ha="center", fontsize=12, color=NAVY)

# 로봇 (중심, 방향)
cx, cy, psi = -15.5, 2.0, math.radians(-13)        # 벽 쪽으로 13° 돌아 있음 (ψ < 0)
Lb, Wb = 26.0, 15.0
Rm = np.array([[math.cos(psi), -math.sin(psi)], [math.sin(psi), math.cos(psi)]])
def P(u, v):  # 로봇 좌표 (x_r 앞, y_r 왼쪽) → 그림 좌표 (위 = 벽 방향)
    q = Rm @ np.array([v * -1, u])  # x_r 이 그림 +y, y_r 이 그림 -x
    return (cx + q[0], cy + q[1])
body = [P(-Lb / 2, -Wb / 2), P(Lb / 2, -Wb / 2), P(Lb / 2, Wb / 2), P(-Lb / 2, Wb / 2)]
ax.add_patch(Polygon(body, closed=True, fc=PALE, ec=NAVY, lw=2, zorder=3))
for u in (-8.5, 8.5):
    for v in (-Wb / 2 - 1.6, Wb / 2 + 1.6):
        w = [P(u - 3.5, v - 1.4), P(u + 3.5, v - 1.4), P(u + 3.5, v + 1.4), P(u - 3.5, v + 1.4)]
        ax.add_patch(Polygon(w, closed=True, fc="#3A3A3A", ec="none", zorder=3))

# 로봇 좌표축
o = np.array([cx, cy])
def arr(p, q, c, lw=1.8, ms=14, z=5, style="-|>"):
    ax.add_patch(FancyArrowPatch(tuple(p), tuple(q), arrowstyle=style, mutation_scale=ms, color=c, lw=lw, zorder=z))
xa, ya = np.array(P(17, 0)), np.array(P(0, 13))
arr(o, xa, INK, lw=1.5); arr(o, ya, INK, lw=1.5)
ax.text(*(xa + [0.5, 1.6]), r"$x_r$ (앞)", fontsize=11, color=INK, ha="center")
ax.text(*(ya + [-4.5, -0.4]), r"$y_r$ (왼쪽)", fontsize=11, color=INK, ha="center")
ax.plot(*o, "o", color=INK, ms=4, zorder=6)

# 벽 방향 기준선과 ψ
ax.plot([cx, cx], [cy, cy + 22], color=GRAY, lw=1.2, ls=(0, (3, 3)), zorder=2)
ax.text(cx - 0.6, cy + 23.0, r"$\psi_{벽}$ (벽 방향)", fontsize=11, color=GRAY, ha="center")
ax.add_patch(Arc(tuple(o), 30, 30, theta1=90 + math.degrees(psi), theta2=90, color=ORANGE, lw=1.8, zorder=4))
ax.text(cx + 3.6, cy + 16.6, r"$\psi$", fontsize=15, color=ORANGE, ha="center")

# 오른쪽 초음파 → 벽 거리 d_R
s = np.array(P(0, -Wb / 2))
ax.plot(*s, "s", color=ORANGE, ms=6, zorder=6)
hit = np.array([0.0, s[1] + (0 - s[0]) * math.tan(-psi) * 0])  # 벽에 수직으로 잰 거리로 표시
ax.annotate("", tuple(hit), tuple(s), arrowprops=dict(arrowstyle="-|>", color=NAVY, lw=1.4))
ax.text((s[0] + 0) / 2 + 0.3, s[1] + 1.2, r"$d_R$", fontsize=13, color=NAVY, ha="center")
ax.text(-4.0, s[1] - 3.3, "초음파 R", fontsize=9.5, color=NAVY, ha="center")

# e = d_ref − d_R
ye = s[1] - 7.5
ax.plot([s[0], s[0]], [s[1] - 1, ye - 1], color=ORANGE, lw=0.9, ls=":")
ax.annotate("", (xr, ye), (s[0], ye), arrowprops=dict(arrowstyle="<->", color=ORANGE, lw=1.4))
ax.text((xr + s[0]) / 2, ye - 3.2, r"$e = d_{ref} - d_R$", fontsize=13, color=ORANGE, ha="center")

# v, ω
vt = np.array(P(Lb / 2 + 1, 0)); vh = np.array(P(Lb / 2 + 9, 0))
arr(vt, vh, NAVY, lw=2.2)
ax.text(*(vh + [-2.6, 0.6]), r"$v$", fontsize=14, color=NAVY)
ax.add_patch(FancyArrowPatch(P(-4, 13.5), P(-13.5, 4), connectionstyle="arc3,rad=0.45", arrowstyle="-|>",
                             mutation_scale=15, color=ORANGE, lw=2, zorder=5))
ax.text(*(np.array(P(-12.5, 13)) + [-1.5, 0]), r"$\omega$", fontsize=15, color=ORANGE, ha="center")

# 바퀴 속도 u_L, u_R (u_R 이 더 큼 → 왼쪽으로 돎)
for v, L, nm in ((Wb / 2 + 1.6, 5.5, r"$u_L = v - d$"), (-Wb / 2 - 1.6, 10, r"$u_R = v + d$")):
    a, b = np.array(P(-14, v)), np.array(P(-14 - 0.0 + 0, v))
    t0 = np.array(P(-17, v)); t1 = np.array(P(-17 + L, v))
    t0, t1 = np.array(P(-21, v)), np.array(P(-21 + L, v))
    arr(t0, t1, NAVY, lw=1.8)
for v, nm, dx in ((Wb / 2 + 1.6, r"$u_L = v - d$", -6.5), (-Wb / 2 - 1.6, r"$u_R = v + d$", 6.0)):
    q = np.array(P(-24, v))
    ax.text(q[0] + dx, q[1] - 1.5, nm, fontsize=12, color=NAVY, ha="center")

ax.text(-45, -24.5, "반시계 (왼쪽) 회전을 + 로 잡음:  벽에 가까우면 e > 0 → ω > 0 → 벽에서 멀어짐",
        fontsize=9.5, color=GRAY, va="bottom")
fig.savefig(os.path.join(HERE, "fig", "pid_frame.png"), dpi=230)
print("ok")
