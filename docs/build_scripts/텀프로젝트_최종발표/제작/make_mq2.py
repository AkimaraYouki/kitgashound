"""MQ-2 장 왼쪽 그림: 감지막 R_S 와 모듈 부하 R_L 의 분압 회로 → 메가 A0 · A1, 아래에 ADC 식 (LaTeX).
색: 가스에 따라 바뀌는 쪽 주황, 고정된 회로 남색. → fig/mq2_divider.png"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import FancyBboxPatch, Rectangle
from PIL import Image
from make_pid_eqs import tex, PRE  # noqa: F401  (같은 LaTeX 설정)

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fig", "mq2_divider.png")
for nm in ("Noto Sans CJK KR", "Noto Sans KR", "NanumGothic"):
    if nm in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams["font.family"] = nm
        break
NAVY, ORANGE, INK, GRAY, PALE = "#3D5888", "#C55A11", "#262626", "#7F7F7F", "#E8ECF3"

fig = plt.figure(figsize=(7.1, 3.9), dpi=230)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 10); ax.set_ylim(0, 5.5); ax.axis("off")
lw = 2.2
x0 = 2.2
# 5 V → R_S → AO → R_L → GND
ax.text(x0, 5.22, "5 V", ha="center", va="center", fontsize=13, color=NAVY, fontweight="bold")
ax.plot([x0, x0], [5.0, 4.45], color=NAVY, lw=lw)
ax.add_patch(Rectangle((x0 - 0.28, 3.25), 0.56, 1.2, fc="white", ec=ORANGE, lw=lw))
ax.text(x0, 3.85, r"$R_S$", ha="center", va="center", fontsize=15, color=ORANGE)
ax.text(x0 + 0.5, 4.2, "감지막 (SnO₂)", ha="left", va="center", fontsize=11, color=INK)
ax.text(x0 + 0.5, 3.75, "가스가 많을수록 저항이 작아짐", ha="left", va="center", fontsize=10.5, color=ORANGE)
ax.plot([x0, x0], [3.25, 2.5], color=NAVY, lw=lw)
ax.add_patch(plt.Circle((x0, 2.6), 0.09, color=ORANGE, zorder=5))
ax.plot([x0, x0], [2.6, 2.05], color=NAVY, lw=lw)
ax.add_patch(Rectangle((x0 - 0.28, 0.85), 0.56, 1.2, fc="white", ec=NAVY, lw=lw))
ax.text(x0, 1.45, r"$R_L$", ha="center", va="center", fontsize=15, color=NAVY)
ax.text(x0 + 0.5, 1.45, "모듈 부하 1 kΩ", ha="left", va="center", fontsize=11, color=INK)
ax.plot([x0, x0], [0.85, 0.45], color=NAVY, lw=lw)
for i, w in enumerate((0.42, 0.28, 0.14)):
    ax.plot([x0 - w, x0 + w], [0.45 - i * 0.11] * 2, color=NAVY, lw=lw)
# AO → 메가
ax.plot([x0, 6.55], [2.6, 2.6], color=NAVY, lw=lw)
ax.text(4.3, 2.78, "AO", ha="center", va="bottom", fontsize=12, color=ORANGE, fontweight="bold")
ax.add_patch(FancyBboxPatch((6.55, 2.05), 2.95, 1.1, boxstyle="round,pad=0.02,rounding_size=0.12", fc=PALE, ec=NAVY, lw=lw))
ax.text(8.02, 2.82, "메가 A0, A1", ha="center", va="center", fontsize=12.5, color=NAVY, fontweight="bold")
ax.text(8.02, 2.35, "ADC 0–1023", ha="center", va="center", fontsize=11, color=INK)
fig.savefig("/tmp/_mq2_top.png", dpi=230, facecolor="white")
plt.close(fig)

top = Image.open("/tmp/_mq2_top.png").convert("RGB")
eq = tex(r"{\color{o}\mathrm{ADC}} = 1023\,\frac{R_L}{{\color{o}R_S} + R_L}")
s = 0.62 * top.size[1] * 0.28 / eq.size[1]
eq = eq.resize((int(eq.size[0] * s), int(eq.size[1] * s)), Image.LANCZOS)
pad = 40
out = Image.new("RGB", (top.size[0], top.size[1] + eq.size[1] + 2 * pad), "white")
out.paste(top, (0, 0))
out.paste(eq, ((top.size[0] - eq.size[0]) // 2, top.size[1] + pad), eq)
out.save(OUT)
print(OUT, out.size)
