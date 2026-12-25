"""21쪽 코스 주행 FSM, 강의 21–22 차시 27쪽 형식 + 수치는 제출 펌웨어 그대로 (PWM, 초).
- 왼쪽: 대기 (초기 상태), 비상 정지와 가스 경보 ('임의 상태에서'), 가운데: 벽 따라가기, 오른쪽: 동작 상태 6 개 한 줄씩
- 들어가는 전이 = 실선 + 조건 상자 (벽 따라가기 옆 왼쪽 정렬), 끝나고 복귀 = 회색 점선 + 회색 글자 (동작 상태 옆)
- 오른쪽 끝: 속도 추정 (엔코더 없음) 과 제자리 90° 회전 기준
수치 출처 quad_patrol.ino: MTune (v_fwd 0.65, v_slow 0.45, v_side 0.50, v_turn 0.80, turn_min 0.50, turn_slow 25°, turn_tol 3°,
turn_tmax 6 s, corner_fwd 0.155 + icr_y 0.049, reacq_turn 0.50, END 1.2 m, door_confirm 0.08, door_stop_after 0.30, door_dwell 4,
open_confirm 4 (15 Hz), dec_n 5, obst_tall 0.12, corner_fl 0.35, recess_max 0.40, jump 0.04, dt_lat 0.60, dt_pass 1.50),
climb CREEP_PWM 0.40, CREEP_MAX 0.25, CLIMB_TMAX 60, 표 24 단계 19 s, V_A 0.613 V_B -0.0566 (v = 0.613 u - 0.057 m/s)."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fig", "fsm_clean.png")
for nm in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
    if nm in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams["font.family"] = nm
        break
NAVY, ORANGE, DGRAY, INK = "#3D5888", "#C55A11", "#595959", "#262626"
RET, RET_T = "#A6A6A6", "#7F7F7F"
DASH = (0, (4, 2.5))
PALE = {NAVY: "#EEF2F8", DGRAY: "#F2F2F2", ORANGE: "#FBEEE4"}
W, H = 12.2, 5.2

fig = plt.figure(figsize=(W, H), dpi=220)
ax = fig.add_axes((0, 0, 1, 1)); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")


def v_of(u):  # 펌웨어 속도 추정 [cm/s]
    return 100 * (0.613 * u - 0.0566)


# 펌웨어 수치에서 계산한 시간 (그림 글자와 맞는지 확인용)
assert round(120 / v_of(0.45), 1) == 5.5 and round(50 / v_of(0.45), 1) == 2.3
assert [round(v_of(u)) for u in (0.45, 0.50, 0.65)] == [22, 25, 34]


def box(x0, x1, yc, h, name, out, c):
    ax.add_patch(FancyBboxPatch((x0, yc - h / 2), x1 - x0, h, boxstyle="round,pad=0,rounding_size=0.08",
                                fc=PALE[c], ec=c, lw=1.7, zorder=3))
    ax.text((x0 + x1) / 2, yc + 0.17, name, ha="center", va="center", fontsize=12, weight="bold", color=c, zorder=4)
    ax.text((x0 + x1) / 2, yc - 0.13, out, ha="center", va="center", fontsize=9.5, color=INK, zorder=4,
            linespacing=1.3)


def tag(x, y, t, c, ha="center", fs=10):
    ax.text(x, y, t, ha=ha, va="center", fontsize=fs, color=c, weight="bold", zorder=6,
            bbox=dict(boxstyle="round,pad=0.25,rounding_size=0.3", fc="white", ec=c, lw=1.0))


def ret_label(x, y, t):
    ax.text(x, y, t, ha="right", va="center", fontsize=9.5, color=RET_T, zorder=6,
            bbox=dict(boxstyle="square,pad=0.1", fc="white", ec="none"))


def path(pts, c, lw=1.5, ls="-"):
    for (xa, ya), (xb, yb) in zip(pts[:-2], pts[1:-1]):
        ax.plot([xa, xb], [ya, yb], color=c, lw=lw, ls=ls, zorder=2, solid_capstyle="butt")
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=12, color=c, lw=lw,
                                 linestyle=ls, shrinkA=0, shrinkB=0, zorder=2))


# 가운데: 벽 따라가기
HX0, HX1, HY0, HY1 = 3.25, 5.05, 0.20, 4.84
ax.add_patch(FancyBboxPatch((HX0, HY0), HX1 - HX0, HY1 - HY0, boxstyle="round,pad=0,rounding_size=0.08",
                            fc=PALE[NAVY], ec=NAVY, lw=2.0, zorder=3))
ax.text((HX0 + HX1) / 2, 2.85, "벽 따라가기", ha="center", va="center", fontsize=14, weight="bold", color=NAVY, zorder=4)
ax.text((HX0 + HX1) / 2, 2.30, "PWM 65 %\n34 cm/s\n벽 거리 20 cm PID", ha="center", va="center", fontsize=10,
        color=INK, zorder=4, linespacing=1.45)

# 오른쪽: 동작 상태 6 개 (이름, 출력 두 줄, 색, 들어가는 조건, 복귀 조건)
RX0, RX1 = 7.70, 10.20
ROWS = [("오른쪽 회전", "PWM 45 % 20 cm 전진 → 90°\n벽 없으면 2.3 초마다 90° 2번 더", NAVY, "R ≥ 40 cm,  0.27 초", "R < 40 cm"),
        ("왼쪽 회전", "정지, 0.33 초 동안 5번 측정\n→ 제자리 90°", NAVY, "F < 12 cm,  FL < 35 cm", "90° 도달"),
        ("문 가스 측정", "PWM 45 % 문 30 cm 지점 정지\n4 초 동안 MQ-2 최대값", ORANGE, "R 4 cm 이상 증가,  8 cm 지속", "4 초 끝"),
        ("상자 회피", "PWM 50 % 후진 → 옆 → 지나감\n→ 복귀,  90° 네 번", DGRAY, "F < 12 cm,  FL ≥ 35 cm", "복귀 끝"),
        ("턱 넘기", "PWM 40 % 접근 (25 cm 안)\n각도 표 24 단계 19 초", DGRAY, "리밋 스위치 눌림,  F > 20 cm", "넘음"),
        ("우회", "PWM 50 % 옆 60 cm → 1.5 m\n→ 복귀,  90° 네 번", DGRAY, None, "복귀 끝")]
Y0, DY, BH = 4.47, 0.78, 0.68
TAG_X = HX1 + 0.12
for i, (nm, out, c, cin, cret) in enumerate(ROWS):
    y = Y0 - i * DY
    box(RX0, RX1, y, BH, nm, out, c)
    if cin:
        path([(HX1, y + 0.13), (RX0, y + 0.13)], c)
        tag(TAG_X, y + 0.13, cin, c, ha="left")
    yr = y - 0.13 if cin else y
    path([(RX0, yr), (HX1, yr)], RET, lw=1.3, ls=DASH)
    ret_label(RX0 - 0.08, yr, cret)

# 턱 넘기 → 우회
yk, yd = Y0 - 4 * DY, Y0 - 5 * DY
path([(RX1, yk), (RX1 + 0.28, yk), (RX1 + 0.28, yd), (RX1, yd)], DGRAY)
tag(RX1 + 0.40, (yk + yd) / 2, "못 넘음", DGRAY, ha="left")

# 왼쪽: 대기
LX0, LX1 = 0.22, 2.30
LXC = (LX0 + LX1) / 2
YI, IH = 4.25, 0.80
box(LX0, LX1, YI, IH, "대기", "바퀴 정지\n출발 때 2 초 자이로 보정", NAVY)
ax.add_patch(Circle((0.62, 5.03), 0.075, color=INK, zorder=5))
path([(0.62, 4.955), (0.62, YI + IH / 2)], INK, lw=1.4)
path([(LX1, YI), (HX0, YI)], NAVY)
tag((LX1 + HX0) / 2, YI + 0.24, "앱 코스 시작", NAVY)
# 오른쪽 회전 → 대기: 위쪽 한 줄
YT = 5.03
path([(9.10, Y0 + BH / 2), (9.10, YT), (1.75, YT), (1.75, YI + IH / 2)], NAVY)
tag(6.10, YT, "그래도 5.5 초 (1.2 m) 벽 없음,  코스 끝", NAVY)
# 임의 상태 → 대기
tag(LXC, 3.40, "임의 상태에서  앱 비상 정지", NAVY)
path([(LXC, 3.53), (LXC, YI - IH / 2)], NAVY)

# 왼쪽 아래: 가스 경보
YG = 1.62
tag(LXC, 2.47, "임의 상태에서  MQ-2 > 300", ORANGE)
path([(LXC, 2.34), (LXC, YG + IH / 2)], ORANGE)
box(LX0, LX1, YG, IH, "가스 경보", "바퀴 정지\n휴대폰 경보", ORANGE)
path([(LXC, YG - IH / 2), (LXC, 0.58)], ORANGE)
tag(LXC, 0.91, "앱 확인", ORANGE)
ax.add_patch(FancyBboxPatch((LXC - 0.72, 0.16), 1.44, 0.42, boxstyle="round,pad=0,rounding_size=0.06",
                            fc="white", ec=ORANGE, lw=1.2, ls=(0, (3, 2)), zorder=3))
ax.text(LXC, 0.37, "이전 상태로", ha="center", va="center", fontsize=10, color=ORANGE, weight="bold", zorder=4)

# 오른쪽 끝: 범례
LGX = 10.62
for k, (c, t) in enumerate([(NAVY, "① 주행"), (DGRAY, "② 장애물"), (ORANGE, "③ 가스 점검")]):
    yy = 4.72 - k * 0.25
    ax.add_patch(FancyBboxPatch((LGX, yy - 0.08), 0.28, 0.16, boxstyle="round,pad=0,rounding_size=0.03",
                                fc=PALE[c], ec=c, lw=1.1, zorder=3))
    ax.text(LGX + 0.40, yy, t, ha="left", va="center", fontsize=9.5, color=INK)
for k, (c, ls, t) in enumerate([(NAVY, "-", "조건 맞으면"), (RET, DASH, "끝나면 복귀")]):
    yy = 3.97 - k * 0.25
    path([(LGX, yy), (LGX + 0.28, yy)], c, lw=1.3, ls=ls)
    ax.text(LGX + 0.40, yy, t, ha="left", va="center", fontsize=9.5, color=INK)

# 오른쪽 끝: 주행 기준
PX0, PX1, PY1 = 10.52, 12.16, 3.50
lines = [("속도 추정, 엔코더 없음", True), ("PWM 45 %   22 cm/s", False), ("PWM 50 %   25 cm/s", False),
         ("PWM 65 %   34 cm/s", False), ("거리 = 속도 × 시간", False), ("", False),
         ("제자리 90° 회전", True), ("좌우 반대 PWM 80 %", False), ("25° 남으면 50 % 까지", False),
         ("±3° 안 정지, 최대 6 초", False)]
LH = 0.205
PY0 = PY1 - 0.14 - LH * len(lines)
ax.add_patch(FancyBboxPatch((PX0, PY0), PX1 - PX0, PY1 - PY0, boxstyle="round,pad=0,rounding_size=0.06",
                            fc="white", ec="#BFBFBF", lw=1.0, zorder=1))
for k, (t, b) in enumerate(lines):
    ax.text(PX0 + 0.10, PY1 - 0.17 - k * LH, t, ha="left", va="center", fontsize=9, zorder=4,
            color=NAVY if b else INK, weight="bold" if b else "normal")

fig.savefig(OUT, dpi=220, facecolor="white")
print(OUT, "패널 아래", round(PY0, 2))
