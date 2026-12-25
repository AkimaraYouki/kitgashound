"""최종 발표 v2 그림: 핀 단위 회로도 (12-20 펌웨어 servo_zero_assembly.ino 핀), PCA9685 주기 보정 수식."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import FancyBboxPatch, Rectangle

H = os.path.dirname(os.path.abspath(__file__))
for nm in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
    if nm in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams["font.family"] = nm
        break
plt.rcParams["mathtext.fontset"] = "cm"
NAVY, ORANGE, INK, GRAY = "#3D5888", "#C55A11", "#262626", "#7F7F7F"


def eq(name, lines, fs=26, w=9.0, lh=0.62):
    fig = plt.figure(figsize=(w, lh * len(lines) + 0.15))
    for i, s in enumerate(lines):
        fig.text(0.01, 1 - (i + 0.5) / len(lines), s, fontsize=fs, va="center", ha="left", color=INK)
    fig.savefig(os.path.join(H, "eq", name), dpi=240, bbox_inches="tight", pad_inches=0.04, transparent=True)
    plt.close(fig)


eq("pca.png", [r"$n = \mathrm{round}\!\left(4096\,\dfrac{t}{T}\right)$",
               r"$T = 20000\,\mu s$ 로 계산하면 실제 펄스  $t\,' = t\,\dfrac{17213}{20000} = 0.86\,t$",
               r"$1500\,\mu s \;\rightarrow\; 1291\,\mu s$   (MG996R 약 $19^\circ$)"], fs=24, w=12, lh=0.95)


def circuit():
    fig, ax = plt.subplots(figsize=(16, 9))
    ax.set_xlim(0, 16); ax.set_ylim(0.3, 8.7); ax.axis("off")

    def blk(x0, y0, x1, y1, title, subs=(), ec=NAVY, fs=14):
        ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle="round,pad=0.02,rounding_size=0.1",
                                    fc="white", ec=ec, lw=2.0, zorder=3))
        n = len(subs)
        ty = (y0 + y1) / 2 + 0.2 * n
        ax.text((x0 + x1) / 2, ty, title, ha="center", va="center", fontsize=fs, fontweight="bold", color=INK, zorder=4)
        for i, s in enumerate(subs):
            ax.text((x0 + x1) / 2, ty - 0.42 * (i + 1), s, ha="center", va="center", fontsize=11, color="#4D4D4D", zorder=4)

    def line(xs, ys, color=NAVY, ls="-", arrow=True, lw=1.8):
        ax.plot(xs[:-1] + [xs[-1]], ys, color=color, lw=lw, ls=ls, zorder=2) if not arrow else None
        if arrow:
            ax.plot(xs[:-1], ys[:-1], color=color, lw=lw, ls=ls, zorder=2) if len(xs) > 2 else None
            ax.annotate("", (xs[-1], ys[-1]), (xs[-2], ys[-2]),
                        arrowprops=dict(arrowstyle="-|>", color=color, lw=lw, ls=ls, mutation_scale=14), zorder=2)

    # 메가
    MX0, MX1 = 6.3, 9.3
    ax.add_patch(FancyBboxPatch((MX0, 0.9), MX1 - MX0, 7.3, boxstyle="round,pad=0.02,rounding_size=0.15", fc=NAVY, ec=NAVY, zorder=3))
    ax.text((MX0 + MX1) / 2, 4.75, "Arduino\nMega 2560", ha="center", va="center", fontsize=17, fontweight="bold", color="white", zorder=4, linespacing=1.3)
    pinL = lambda y, s: ax.text(MX0 + 0.12, y, s, ha="left", va="center", fontsize=11, color="white", zorder=4, family="monospace")
    pinR = lambda y, s: ax.text(MX1 - 0.12, y, s, ha="right", va="center", fontsize=11, color="white", zorder=4, family="monospace")

    # 초음파 5 (Trig · Echo)
    blk(0.3, 5.25, 3.5, 8.25, "HC-SR04 × 5", ())
    us = [("앞 F", "47 · 49"), ("앞왼 FL", "51 · 53"), ("앞오른 FR", "43 · 45"), ("왼 L", "35 · 37"), ("오른 R", "39 · 41")]
    for i, (n, p) in enumerate(us):
        y = 7.45 - 0.47 * i
        ax.text(0.65, y, n, ha="left", va="center", fontsize=11.5, color=INK, zorder=4)
        ax.text(3.2, y, "T · E", ha="right", va="center", fontsize=10, color=GRAY, zorder=4)
        ax.plot([3.5, MX0], [y, y], color=NAVY, lw=1.6, zorder=2)
        pinL(y, p)
    ax.text(4.9, 8.0, "Trig · Echo", ha="center", va="center", fontsize=11, color=NAVY)
    # MQ-2, 스위치 (오감)
    blk(0.3, 3.85, 3.5, 4.85, "MQ-2 × 2", ("후각: 가스, AO 출력",), ec=ORANGE)
    line([3.5, MX0], [4.35, 4.35], color=ORANGE); pinL(4.35, "A0 · A1")
    blk(0.3, 2.45, 3.5, 3.55, "리밋 스위치 × 2", ("촉각: COM → 핀, NO → GND",), ec=ORANGE)
    line([3.5, MX0], [3.0, 3.0], color=ORANGE); pinL(3.0, "A2 · A3")
    ax.text(4.9, 2.75, "내부 풀업", ha="center", va="center", fontsize=10.5, color=ORANGE)

    # 전원 (실제 구성 미확인)
    ax.add_patch(Rectangle((0.3, 0.6), 5.4, 1.35, fc="white", ec=GRAY, lw=1.4, ls="--", zorder=3))
    ax.text(3.0, 1.5, "전원: 18650 × 3 (CAD) → 서보 V+ · L298N · 메가", ha="center", va="center", fontsize=11.5, color=INK, zorder=4)
    ax.text(3.0, 0.98, "전압 · 레귤레이터 [확인 필요],  GND 모두 공통", ha="center", va="center", fontsize=11, color=GRAY, zorder=4)

    # I2C
    pinR(7.55, "20 SDA · 21 SCL")
    ax.plot([MX1, 10.2], [7.55, 7.55], color=NAVY, lw=1.8, zorder=2)
    ax.plot([10.2, 10.2], [6.15, 7.95], color=NAVY, lw=1.8, zorder=2)
    ax.text(10.05, 6.6, "I2C", ha="right", va="center", fontsize=11, color=NAVY)
    blk(10.8, 7.45, 13.2, 8.45, "MPU6050", ("0x68, 방향 · 기울기",))
    line([10.2, 10.8], [7.95, 7.95])
    blk(10.8, 5.6, 13.2, 6.7, "PCA9685", ("0x40, 16 채널",))
    line([10.2, 10.8], [6.15, 6.15])
    # PCA → 서보, L298N
    blk(13.8, 6.85, 15.9, 7.95, "MG996R × 8", ("고관절 · 무릎",))
    line([13.2, 13.8], [6.45, 7.3]); ax.text(13.45, 7.15, "ch 0–7", ha="right", va="bottom", fontsize=10.5, color=NAVY)
    blk(13.8, 4.5, 15.9, 5.7, "L298N", ("EN · IN",))
    line([13.2, 13.8], [5.85, 5.1]); ax.text(13.45, 5.25, "ch 8–13", ha="right", va="top", fontsize=10.5, color=NAVY)
    blk(13.8, 2.55, 15.9, 3.75, "TT 모터 × 4", ("왼 2 · 오른 2 병렬",))
    line([14.85, 14.85], [4.5, 3.75])
    # 주기 측정 점퍼
    ax.plot([11.6, 11.6, MX1], [5.6, 5.0, 5.0], color=ORANGE, lw=1.6, ls="--", zorder=2)
    pinR(5.0, "D8")
    ax.text(10.4, 5.15, "ch15 → D8  주기 측정", ha="center", va="bottom", fontsize=10.5, color=ORANGE)
    # 블루투스
    pinR(3.15, "14 TX3 · 15 RX3")
    blk(10.8, 2.6, 13.2, 3.7, "HC-06", ("블루투스 9600",))
    line([MX1, 10.8], [3.15, 3.15])
    blk(10.8, 0.6, 13.2, 1.7, "휴대폰 앱", ("시작 · 상태 · 경보",))
    ax.annotate("", (12.0, 1.7), (12.0, 2.6), arrowprops=dict(arrowstyle="<|-|>", color=NAVY, lw=1.7, mutation_scale=14))
    pinR(1.4, "USB")
    ax.plot([MX1, 9.9], [1.4, 1.4], color=GRAY, lw=1.6)
    ax.text(9.95, 1.4, "PC 조립 GUI", ha="left", va="center", fontsize=10.5, color=GRAY)
    fig.savefig(os.path.join(H, "fig", "circuit_ko.png"), dpi=200, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


circuit()
print("ok")
