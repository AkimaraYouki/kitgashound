"""21쪽 코스 주행 FSM 을 강의 (회전문 24쪽) 형식으로: 상태 = 원, 전이 = 조건이 붙은 화살표, 검은 점 = 초기 상태.
상태 9 개 = 제출 펌웨어 enum CourseState (quad_patrol.ino 10 절 표와 같은 이름), 전이 17 개:
  대기→벽 1, 벽→(문, 오른, 왼, 상자, 턱) 5, 동작 끝→벽 6, 턱→우회 1, 오른→대기 (END_NO_WALL) 1,
  모든 상태→가스 경보 1, 가스 경보→이전 상태 1, 모든 상태→대기 (앱 비상 정지 'E') 1.
색: ① 주행 연한 남색, ② 장애물 남색, ③ 가스 연한 주황 (발표 ①②③ 묶음).
그림 1 in = 슬라이드 1 in (글자 pt 그대로) → fig/fsm_textbook.png"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Circle, FancyArrowPatch

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fig", "fsm_textbook.png")
for nm in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
    if nm in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams["font.family"] = nm
        break
NAVY, ORANGE, INK, GRAY = "#3D5888", "#C55A11", "#262626", "#7F7F7F"
PALE_N, PALE_O = "#EEF2F8", "#FBEEE4"
W, H = 12.2, 5.2
R, RH = 0.47, 0.64                       # 원 반지름 [in], 가운데 (벽 따라가기)
LS = 10.5                                # 조건 글자 [pt]

G1 = dict(fc=PALE_N, ec=NAVY, tc=NAVY)   # ① 주행
G2 = dict(fc=NAVY, ec=NAVY, tc="white")  # ② 장애물
G3 = dict(fc=PALE_O, ec=ORANGE, tc=ORANGE)  # ③ 가스
S = {  # 이름: (x, y, 글, 묶음, 반지름)
    "follow": (6.10, 2.55, "벽\n따라가기", G1, RH),
    "idle": (2.30, 4.30, "대기", G1, R),
    "right": (6.10, 4.50, "오른쪽\n회전", G1, R),
    "left": (9.40, 3.80, "왼쪽\n회전", G1, R),
    "avoid": (10.55, 2.55, "상자\n회피", G2, R),
    "climb": (9.40, 1.30, "턱 넘기", G2, R),
    "detour": (6.10, 0.55, "우회", G2, R),
    "door": (1.70, 2.55, "문 가스\n측정", G3, R),
    "alert": (2.80, 0.85, "가스\n경보", G3, R),
}

fig = plt.figure(figsize=(W, H), dpi=220)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")


def P(k): return np.array(S[k][:2])


def arrow(a, b, rad=0.0, color=NAVY, ra=None, rb=None, ls="-"):
    """a, b: 상태 이름 또는 (x, y). 원 가장자리에서 끊음."""
    pa = P(a) if isinstance(a, str) else np.array(a)
    pb = P(b) if isinstance(b, str) else np.array(b)
    ra = (S[a][4] if isinstance(a, str) else 0.0) if ra is None else ra
    rb = (S[b][4] if isinstance(b, str) else 0.0) if rb is None else rb
    ax.add_patch(FancyArrowPatch(pa, pb, connectionstyle=f"arc3,rad={rad}", arrowstyle="-|>", mutation_scale=15,
                                 lw=1.7, color=color, shrinkA=ra * 72 + 2, shrinkB=rb * 72 + 2, linestyle=ls, zorder=2))
    return pa, pb


def label(pa, pb, rad, text, t=0.5, gap=0.13, color=INK, side=1.0):
    """arc3 곡선 위 t 지점에서 곡선이 휜 쪽 (side=1) 으로 gap 만큼 떨어뜨려 글자."""
    d = pb - pa; c = (pa + pb) / 2 + rad * np.array([d[1], -d[0]])
    q = (1 - t) ** 2 * pa + 2 * (1 - t) * t * c + t ** 2 * pb
    n = np.array([d[1], -d[0]]); n = n / np.linalg.norm(n) * (np.sign(rad) if rad else 1.0) * side
    x, y = q + n * gap
    if abs(n[0]) > abs(n[1]): ha, va = ("left" if n[0] > 0 else "right"), "center"
    else: ha, va = "center", ("bottom" if n[1] > 0 else "top")
    ax.text(x, y, text, ha=ha, va=va, fontsize=LS, color=color, zorder=5,
            bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.92))


def pair(k, out_txt, back_txt, rad=0.16, t_out=0.5, t_back=0.5):
    pa, pb = arrow("follow", k, rad); label(pa, pb, rad, out_txt, t_out)
    pa, pb = arrow(k, "follow", rad); label(pa, pb, rad, back_txt, t_back)


def single(a, b, txt, rad=0.0, t=0.5, side=1.0, color=NAVY, tcolor=INK, **kw):
    pa, pb = arrow(a, b, rad, color=color, **kw); label(pa, pb, rad, txt, t, color=tcolor, side=side)


# ---- 전이 ----
single("idle", "follow", "앱 코스 시작", rad=0.0, t=0.42, side=1.0)
pair("door", "R 4 cm 이상 증가", "4 초 측정 끝", t_out=0.62, t_back=0.5)
pair("right", "R > 40 cm", "벽 다시 찾음")
pair("left", "F < 12 cm, FL < 35 cm", "90° 회전 끝", t_out=0.5, t_back=0.5)
pair("avoid", "F < 12 cm, 그 밖", "복귀 끝")
pair("climb", "리밋 스위치 눌림, F 비어 있음", "넘음", t_out=0.5)
single("climb", "detour", "못 넘음", rad=-0.18, side=1.0)
single("detour", "follow", "복귀 끝", rad=0.0, side=1.0)
single("right", "idle", "1.2 m 가도 벽 없음, 코스 끝", rad=0.16, t=0.5)
# 모든 상태에서 들어가는 전이 (강의 신호등의 비상 모드처럼 따로 표시)
ax.text(0.30, 4.30, "모든\n상태", ha="center", va="center", fontsize=LS, color=GRAY, weight="bold", linespacing=1.1)
single((0.62, 4.30), "idle", "앱 비상 정지", side=1.0, t=0.45)
ax.text(0.30, 0.85, "모든\n상태", ha="center", va="center", fontsize=LS, color=GRAY, weight="bold", linespacing=1.1)
single((0.62, 0.85), "alert", "MQ-2 > 문턱", side=1.0, t=0.45, color=ORANGE, tcolor=ORANGE)
ax.text(4.70, 0.85, "이전\n상태", ha="center", va="center", fontsize=LS, color=GRAY, weight="bold", linespacing=1.1)
single("alert", (4.40, 0.85), "앱 확인", side=1.0, t=0.5, color=ORANGE, tcolor=ORANGE)
# 초기 상태 (검은 점)
ax.add_patch(Circle((2.30, 5.05), 0.07, fc=INK, ec="none", zorder=3))
arrow((2.30, 5.05), "idle", 0.0, color=INK, ra=0.07)

# ---- 상태 원 ----
for k, (x, y, txt, g, r) in S.items():
    ax.add_patch(Circle((x, y), r, fc=g["fc"], ec=g["ec"], lw=2.2, zorder=3))
    ax.text(x, y, txt, ha="center", va="center", fontsize=13.5 if k == "follow" else 12.5, color=g["tc"], weight="bold",
            linespacing=1.15, zorder=4)

# ---- 범례 ----
for i, (g, t) in enumerate(((G1, "① 주행"), (G2, "② 장애물"), (G3, "③ 가스 점검"))):
    x = 9.05 + i * 1.08
    ax.add_patch(Circle((x, 4.95), 0.09, fc=g["fc"], ec=g["ec"], lw=1.6, zorder=3))
    ax.text(x + 0.15, 4.95, t, ha="left", va="center", fontsize=LS, color=INK)

fig.savefig(OUT, dpi=220, facecolor="white")
print("그림:", OUT)
