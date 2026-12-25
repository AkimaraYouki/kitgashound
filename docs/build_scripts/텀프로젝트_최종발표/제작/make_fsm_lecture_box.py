"""21쪽 코스 주행 FSM, 강의 21–22 차시 27쪽 (장애물 회피 FSM 상태전이도) 형식:
상태 = 둥근 사각형 (굵은 이름 + 출력 동작), 전이 = 꺾인 직선 화살표 + 조건 상자, '임의 상태에서' 비상 전이, 검은 점 = 초기 상태.
상태 9 개 = 제출 펌웨어 enum CourseState, 전이 17 개 (make_fsm_textbook.py 와 같은 내용).
색: ① 주행 남색, ② 장애물 회색, ③ 가스 주황 (덱 색 규칙). 그림 1 in = 슬라이드 1 in → fig/fsm_lecture_box.png"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fig", "fsm_lecture_box.png")
for nm in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
    if nm in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams["font.family"] = nm
        break
NAVY, ORANGE, DGRAY, GRAY, INK = "#3D5888", "#C55A11", "#595959", "#7F7F7F", "#262626"
PALE = {NAVY: "#EEF2F8", DGRAY: "#F2F2F2", ORANGE: "#FBEEE4"}
W, H = 12.2, 5.2
TS = 10.0                                   # 조건 상자 글자 [pt]

fig = plt.figure(figsize=(W, H), dpi=220)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")


def box(x0, x1, yc, h, name, out, c, y_name=None):
    ax.add_patch(FancyBboxPatch((x0, yc - h / 2), x1 - x0, h, boxstyle="round,pad=0,rounding_size=0.09",
                                fc=PALE[c], ec=c, lw=1.8, zorder=3))
    yn = yc + 0.12 if y_name is None else y_name
    ax.text((x0 + x1) / 2, yn, name, ha="center", va="center", fontsize=12.5, weight="bold", color=c, zorder=4)
    ax.text((x0 + x1) / 2, yn - 0.27, out, ha="center", va="center", fontsize=9.5, color=INK, zorder=4, linespacing=1.25)


def tag(x, y, t, c):
    ax.text(x, y, t, ha="center", va="center", fontsize=TS, color=c, weight="bold", zorder=6,
            bbox=dict(boxstyle="round,pad=0.28,rounding_size=0.35", fc="white", ec=c, lw=1.0))


def path(pts, c, lw=1.5):
    """꺾인 선, 마지막 마디에 화살촉."""
    for (x0, y0), (x1, y1) in zip(pts[:-2], pts[1:-1]):
        ax.plot([x0, x1], [y0, y1], color=c, lw=lw, solid_capstyle="butt", zorder=2)
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=13, lw=lw, color=c,
                                 shrinkA=0, shrinkB=1, zorder=2))


# ---- 상태 9 개 ----
HX0, HX1 = 3.05, 5.05                       # 벽 따라가기 (가운데, 세로로 긴 상자)
RX0, RX1 = 7.65, 9.95                       # 오른쪽 열
RH = 0.70
ROWS = [  # (이름, 출력, 색, 나가는 조건)
    ("문 가스 측정", "30 cm 더 가서 멈춤, 4초 측정", ORANGE, "R 4 cm 이상 증가", "4초 측정 끝"),
    ("오른쪽 회전", "전진 후 90° 회전", NAVY, "R > 40 cm", "벽 다시 찾음"),
    ("왼쪽 회전", "5번 재고 90° 회전", NAVY, "F < 12 cm, FL < 35 cm", "90° 회전 끝"),
    ("상자 회피", "후진, 옆, 지나감, 복귀", DGRAY, "F < 12 cm, 그 밖", "복귀 끝"),
    ("턱 넘기", "다리 동작 표 재생", DGRAY, "리밋 스위치 눌림, F 비어 있음", "넘음"),
]
YC = [4.30, 3.46, 2.62, 1.78, 0.94]
box(HX0, HX1, 2.62, 3.90, "벽 따라가기", "벽 거리 20 cm\nPID 주행", NAVY, y_name=2.75)
ax.text((HX0 + HX1) / 2, 2.17, "", ha="center")
for (nm, out, c, cond, back), y in zip(ROWS, YC):
    box(RX0, RX1, y, RH, nm, out, c)
    path([(HX1, y + 0.16), (RX0, y + 0.16)], c); tag((HX1 + RX0) / 2, y + 0.16, cond, c)
    path([(RX0, y - 0.16), (HX1, y - 0.16)], GRAY); tag((HX1 + RX0) / 2 + 0.55, y - 0.16, back, GRAY)
# 우회: 턱 넘기 오른쪽, 복귀는 아래로 돌아 벽 따라가기 밑으로
DX0, DX1 = 10.65, 12.05
box(DX0, DX1, 0.94, RH, "우회", "옆으로 비켜 지나감", DGRAY)
path([(RX1, 0.94), (DX0, 0.94)], DGRAY); tag((RX1 + DX0) / 2, 1.24, "못 넘음", DGRAY)
path([((DX0 + DX1) / 2, 0.94 - RH / 2), ((DX0 + DX1) / 2, 0.22), ((HX0 + HX1) / 2, 0.22), ((HX0 + HX1) / 2, 2.62 - 3.90 / 2)], GRAY)
tag(7.0, 0.22, "복귀 끝", GRAY)
# 대기 (왼쪽 위), 초기 상태, 코스 시작
IX0, IX1, IY = 0.35, 2.05, 4.30
box(IX0, IX1, IY, RH, "대기", "모터 정지", NAVY)
ax.add_patch(Circle((0.80, 5.02), 0.065, fc=INK, ec="none", zorder=3))
path([(0.80, 4.96), (0.80, IY + RH / 2)], INK)
path([(IX1, IY), (HX0, IY)], NAVY); tag((IX1 + HX0) / 2, IY + 0.30, "앱 코스 시작", NAVY)
# 오른쪽 회전 → 대기 (코스 끝): 위로 돌아서
y_top = 5.02
path([(RX1, 3.46), (10.35, 3.46), (10.35, y_top), (1.60, y_top), (1.60, IY + RH / 2)], NAVY)
tag(6.35, y_top, "1.2 m 가도 벽 없음, 코스 끝", NAVY)
# 임의 상태에서: 앱 비상 정지 → 대기, MQ-2 > 문턱 → 가스 경보
tag(1.20, 3.38, "임의 상태에서  앱 비상 정지", NAVY)
path([(1.20, 3.52), (1.20, IY - RH / 2)], NAVY)
GY = 1.70
box(IX0, IX1, GY, RH, "가스 경보", "정지, 휴대폰 경보", ORANGE)
tag(1.20, 2.62, "임의 상태에서  MQ-2 > 문턱", ORANGE)
path([(1.20, 2.48), (1.20, GY + RH / 2)], ORANGE)
path([(1.20, GY - RH / 2), (1.20, 0.42)], ORANGE); tag(1.20, 0.98, "앱 확인", ORANGE)
ax.text(1.20, 0.27, "이전 상태로", ha="center", va="center", fontsize=TS, color=ORANGE, weight="bold", zorder=6,
        bbox=dict(boxstyle="round,pad=0.30,rounding_size=0.12", fc="white", ec=ORANGE, lw=1.0, ls="--"))
# 범례
for i, (c, t) in enumerate(((NAVY, "① 주행"), (DGRAY, "② 장애물"), (ORANGE, "③ 가스 점검"))):
    y = 4.60 - i * 0.30
    ax.add_patch(FancyBboxPatch((10.75, y - 0.09), 0.30, 0.18, boxstyle="round,pad=0,rounding_size=0.04",
                                fc=PALE[c], ec=c, lw=1.4, zorder=3))
    ax.text(11.15, y, t, ha="left", va="center", fontsize=TS, color=INK)

fig.savefig(OUT, dpi=220, facecolor="white")
print("그림:", OUT)
