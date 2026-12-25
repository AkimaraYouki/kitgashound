"""강의자료 (21·22 차시) 형식의 상태전이도 + PID 루프 블록선도.
상태 = 이름 (굵게) + 코드 상태 이름 + 출력, 화살표 위에 전이 조건 태그, 비상 상태는 주황.
→ fig/lec_fsm_course.png, fig/lec_fsm_climb.png, fig/lec_fsm_walk.png, fig/lec_pid_loop.png"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Circle

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fig")
for nm in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
    if nm in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams["font.family"] = nm
        break
NAVY, ORANGE, GRAY, INK, PALE, PALE_O = "#3D5888", "#C55A11", "#8C939C", "#262626", "#EEF2F8", "#FBEEE4"


def canvas(w, h):
    fig = plt.figure(figsize=(w, h))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, w); ax.set_ylim(0, h); ax.axis("off")
    return fig, ax


def state(ax, x, y, w, h, name, code, out, color=NAVY, fill="white", ns=15):
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0,rounding_size=0.12",
                                fc=fill, ec=color, lw=2.0, zorder=3))
    ax.text(x, y + h * 0.20, name, ha="center", va="center", fontsize=ns, color=color, weight="bold", zorder=4)
    if code:
        ax.text(x, y - h * 0.05, code, ha="center", va="center", fontsize=8.5, color=GRAY, family="monospace", zorder=4)
    ax.text(x, y - h * 0.30, out, ha="center", va="center", fontsize=9.5, color=INK, zorder=4, linespacing=1.25)


def tag(ax, x, y, text, color=NAVY, fs=9.5):
    ax.text(x, y, text, ha="center", va="center", fontsize=fs, color=color, zorder=6, linespacing=1.2,
            bbox=dict(boxstyle="round,pad=0.28,rounding_size=0.15", fc="white", ec=color, lw=1.1))


def arrow(ax, p, q, color=NAVY, lw=1.6, rad=0.0, ls="-"):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=14, color=color, lw=lw, ls=ls,
                                 connectionstyle=f"arc3,rad={rad}", zorder=2, shrinkA=0, shrinkB=0))


def poly(ax, pts, color=NAVY, lw=1.6, ls="-", head=True):
    xs, ys = zip(*pts)
    ax.plot(xs[:-1] if head else xs, ys[:-1] if head else ys, color=color, lw=lw, ls=ls, zorder=2, solid_capstyle="round")
    if head:
        arrow(ax, pts[-2], pts[-1], color=color, lw=lw, ls=ls)


# ------------------------------------------------------------------ 코스 주행
def course():
    W, H = 13.0, 6.2
    fig, ax = canvas(W, H)
    # 왼쪽: 대기, 벽 따라가기
    state(ax, 1.55, 5.25, 2.5, 1.05, "대기", "CS_IDLE", "정지")
    state(ax, 1.55, 2.75, 2.5, 1.25, "벽 따라가기", "CS_FOLLOW", "오른쪽 벽 19 cm 유지\n(PID)", fill=PALE, ns=16)
    arrow(ax, (1.55, 4.72), (1.55, 3.38))
    tag(ax, 1.55, 4.05, "앱 '코스 시작'\n2 초 정지, 방향 기준 0")
    # 오른쪽 행동 상태
    xs, bw, bh = 7.15, 2.85, 0.86
    rows = [
        (5.55, "문 가스 측정", "CS_DOOR", "30 cm 더 가서 멈춤, MQ-2 4 초", "R 이 5 cm 이상 증가"),
        (4.50, "오른쪽 회전", "CS_TURN_RIGHT", "15 cm 전진 → 90° 회전", "R > 55 cm (4 번 연속)"),
        (3.45, "왼쪽 회전", "CS_TURN_LEFT", "정지 후 90° 회전", "F < 12 cm,  FL < 35 cm"),
        (2.40, "상자 회피", "CS_AVOID", "후진 → 옆 → 지나감 → 복귀", "F < 12 cm,  그 밖"),
        (1.35, "턱 넘기", "CS_CLIMB", "턱 넘기 FSM 이 다리 · 바퀴 맡음", "정강이 스위치 눌림"),
    ]
    x0, xb = 2.80, 3.55
    ax.plot([x0, xb], [2.75, 2.75], color=NAVY, lw=1.6, zorder=2)
    ax.plot([xb, xb], [rows[-1][0], rows[0][0]], color=NAVY, lw=1.6, zorder=2)
    for y, nm, code, out, cond in rows:
        state(ax, xs, y, bw, bh, nm, code, out, ns=13)
        arrow(ax, (xb, y), (xs - bw / 2, y))
        tag(ax, 4.55, y, cond)
    # 우회
    state(ax, 11.25, 1.35, 2.5, bh, "우회", "CS_DETOUR", "옆 → 지나감 → 복귀", ns=13)
    arrow(ax, (xs + bw / 2, 1.35), (11.25 - 1.25, 1.35))
    tag(ax, 9.3, 1.35, "턱 면 못 찾음 (25 cm)\n또는 60 초 넘음")
    # 돌아오기
    yr = 0.42
    poly(ax, [(xs + bw / 2, 2.40), (8.95, 2.40), (8.95, yr), (1.55, yr), (1.55, 2.12)], color=GRAY, lw=1.3, ls="--")
    for y in (5.55, 4.50, 3.45):
        ax.plot([xs + bw / 2, 8.95], [y, y], color=GRAY, lw=1.3, ls="--", zorder=2)
    ax.plot([8.95, 8.95], [2.40, 5.55], color=GRAY, lw=1.3, ls="--", zorder=2)
    ax.plot([xs, xs], [1.35 - bh / 2, yr], color=GRAY, lw=1.3, ls="--", zorder=2)
    ax.plot([11.25, 11.25], [1.35 - bh / 2, yr], color=GRAY, lw=1.3, ls="--", zorder=2)
    ax.plot([8.95, 11.25], [yr, yr], color=GRAY, lw=1.3, ls="--", zorder=2)
    ax.text(5.0, yr + 0.17, "동작이 끝나면 벽 따라가기로 복귀", ha="center", fontsize=9.5, color=GRAY)
    # 가스 경보 (비상)
    state(ax, 11.25, 4.35, 2.5, 1.05, "가스 경보", "CS_ALERT", "정지, 휴대폰 경보", color=ORANGE, fill=PALE_O, ns=15)
    tag(ax, 11.25, 5.65, "임의 상태에서  MQ-2 > 문턱", color=ORANGE)
    arrow(ax, (11.25, 5.43), (11.25, 4.88), color=ORANGE)
    tag(ax, 11.25, 3.1, "앱에서 확인 (R)\n→ 경보 직전 상태", color=ORANGE)
    arrow(ax, (11.25, 3.82), (11.25, 3.42), color=ORANGE)
    ax.text(0.25, 0.08, "F · FL · R : 앞 · 앞왼 · 오른쪽 초음파       정강이 스위치 : 앞다리 리밋 스위치 (왼 · 오)",
            fontsize=9, color=GRAY, va="bottom")
    fig.savefig(os.path.join(OUT, "lec_fsm_course.png"), dpi=220)
    plt.close(fig)


# ------------------------------------------------------------------ 턱 넘기
def climb():
    W, H = 13.0, 3.3
    fig, ax = canvas(W, H)
    y, bw, bh = 2.35, 1.72, 1.0
    S = [("대기", "C_IDLE", "정지"),
         ("다가감", "C_CREEP", "좌우 따로 전진\nPWM 40 %"),
         ("밀기", "C_PUSH", "PWM 30 %\n0.6 초"),
         ("살짝 후진", "C_BACK0", "20 mm 후진"),
         ("각도 표 재생", "(rig)", "24 단계\n관절 90°/s"),
         ("성공", "C_DONE", "주행 자세 127 mm\n→ 벽 따라가기")]
    C = ["정강이\n스위치 눌림", "양쪽 스위치\n눌림", "0.6 초", "20 mm", "마지막 단계"]
    xs = [0.95 + i * 2.22 for i in range(6)]
    for i, (n, c, o) in enumerate(S):
        state(ax, xs[i], y, bw, bh, n, c, o, ns=12.5, fill=PALE if i == 4 else "white")
    for i in range(5):
        arrow(ax, (xs[i] + bw / 2, y), (xs[i + 1] - bw / 2, y))
        tag(ax, (xs[i] + xs[i + 1]) / 2, y + 0.78, C[i], fs=8.8)
        ax.plot([(xs[i] + xs[i + 1]) / 2] * 2, [y + 0.5, y + 0.05], color=NAVY, lw=0.8, zorder=1)
    # 실패
    fx = 7.6
    state(ax, fx, 0.62, 2.3, 0.86, "실패", "C_FAIL", "멈춤 → 우회", color=ORANGE, fill=PALE_O, ns=13)
    poly(ax, [(xs[1], y - bh / 2), (xs[1], 0.62), (fx - 1.15, 0.62)], color=ORANGE, lw=1.4)
    tag(ax, (xs[1] + fx - 1.15) / 2 + 0.2, 0.62, "25 cm 가도 안 눌림", color=ORANGE, fs=8.8)
    tag(ax, 11.0, 0.62, "임의 상태에서  50° 넘게 기욺\n또는 60 초 넘음", color=ORANGE, fs=8.8)
    arrow(ax, (9.85, 0.62), (fx + 1.15, 0.62), color=ORANGE, lw=1.4)
    fig.savefig(os.path.join(OUT, "lec_fsm_climb.png"), dpi=220)
    plt.close(fig)


# ------------------------------------------------------------------ 4족 보행
def walk():
    W, H = 11.0, 2.3
    fig, ax = canvas(W, H)
    y, bw, bh = 1.45, 2.4, 1.0
    xs = [1.4, 5.5, 9.6]
    state(ax, xs[0], y, bw, bh, "정지", "WK_IDLE", "네 발 땅, 걷기 자세 160 mm", ns=13)
    state(ax, xs[1], y, bw, bh, "걷기", "WK_WALK", "36 프레임 루프 재생\n좌 / 우 보폭 배율", fill=PALE, ns=13)
    state(ax, xs[2], y, bw, bh, "멈추기", "WK_STOP", "보폭 → 0, 발 내림", ns=13)
    arrow(ax, (xs[0] + bw / 2, y), (xs[1] - bw / 2, y)); tag(ax, 3.45, y, "보행 명령\n(보폭 ≠ 0)", fs=9)
    arrow(ax, (xs[1] + bw / 2, y), (xs[2] - bw / 2, y)); tag(ax, 7.55, y, "정지 명령 또는\n0.5 초 명령 끊김", fs=9)
    poly(ax, [(xs[2], y - bh / 2), (xs[2], 0.25), (xs[0], 0.25), (xs[0], y - bh / 2)], color=NAVY, lw=1.6)
    tag(ax, 5.5, 0.25, "발이 다 내려옴", fs=9)
    fig.savefig(os.path.join(OUT, "lec_fsm_walk.png"), dpi=220)
    plt.close(fig)


# ------------------------------------------------------------------ PID 루프
def block(ax, x, y, w, h, top, bot="", color=NAVY, fill="white", fs=12):
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0,rounding_size=0.08",
                                fc=fill, ec=color, lw=1.8, zorder=3))
    if bot:
        ax.text(x, y + h * 0.17, top, ha="center", va="center", fontsize=fs, color=color, weight="bold", zorder=4)
        ax.text(x, y - h * 0.22, bot, ha="center", va="center", fontsize=9, color=INK, zorder=4, linespacing=1.2)
    else:
        ax.text(x, y, top, ha="center", va="center", fontsize=fs, color=color, weight="bold", zorder=4, linespacing=1.2)


def summ(ax, x, y, signs):
    ax.add_patch(Circle((x, y), 0.2, fc="white", ec=NAVY, lw=1.8, zorder=3))
    ax.text(x, y, "Σ", ha="center", va="center", fontsize=11, color=NAVY, zorder=4)
    for (dx, dy, s) in signs:
        ax.text(x + dx, y + dy, s, ha="center", va="center", fontsize=11, color=INK, weight="bold", zorder=4)


def lab(ax, x, y, t, color=INK, fs=10.5, **kw):
    ax.text(x, y, t, ha="center", va="center", fontsize=fs, color=color, zorder=5, **kw)


def pid():
    W, H = 13.0, 4.6
    fig, ax = canvas(W, H)
    ym, yy = 3.35, 1.95  # 위 줄 (거리), 가운데 줄 (방향)
    # FSM 이 목표를 줌
    block(ax, 0.95, ym, 1.6, 0.95, "코스 주행 FSM", "벽 따라가기 상태", fs=10.5)
    arrow(ax, (1.75, ym), (2.35, ym)); lab(ax, 2.05, ym + 0.25, "d_ref = 19 cm", fs=9)
    summ(ax, 2.55, ym, [(-0.32, 0.22, "+"), (0.22, -0.36, "−")])
    arrow(ax, (2.75, ym), (3.6, ym)); lab(ax, 3.17, ym + 0.22, "e", fs=12, style="italic")
    # P
    block(ax, 4.4, ym, 1.6, 0.8, "P  (비례)", "K = 12", fs=11)
    arrow(ax, (5.2, ym), (8.4, ym))
    # I : e → b (기준 방향 옮김)
    poly(ax, [(3.3, ym), (3.3, yy + 0.9), (3.6, yy + 0.9)])
    block(ax, 4.4, yy + 0.9 - 0.02, 1.6, 0.62, "I  (적분)", "", fs=11)
    lab(ax, 4.4, yy + 0.38, "b += 0.3 · e / 15\n|e| < 4 cm 일 때, ±10° 제한", fs=8.5, color=INK)
    poly(ax, [(5.2, yy + 0.9), (5.75, yy + 0.9), (5.75, yy + 0.2)])
    lab(ax, 6.15, yy + 0.62, "ψ_ref\n= ψ_벽 + b", fs=9)
    summ(ax, 5.75, yy, [(-0.3, 0.22, "+"), (0.0, -0.36, "−")])
    # D : 방향 오차
    arrow(ax, (5.95, yy), (6.75, yy))
    block(ax, 7.55, yy, 1.6, 0.8, "D  (방향)", "K = 4", fs=11)
    poly(ax, [(8.35, yy), (8.6, yy), (8.6, ym - 0.2)])
    summ(ax, 8.6, ym, [(-0.3, 0.22, "+"), (0.27, -0.3, "+")])
    # 출력 쪽
    arrow(ax, (8.8, ym), (9.25, ym)); lab(ax, 9.02, ym + 0.22, "ω", fs=12, style="italic")
    block(ax, 10.0, ym, 1.5, 0.95, "좌우 배분", "d = 0.5 ω (±0.35)\nu_L = v − d\nu_R = v + d", fs=10.5)
    arrow(ax, (10.75, ym), (11.2, ym))
    block(ax, 12.05, ym, 1.6, 0.95, "L298N → 바퀴", "스키드 조향\nv = 0.65", fs=10.5, fill=PALE)
    # 로봇 → 측정
    poly(ax, [(12.05, ym - 0.48), (12.05, 0.55), (2.55, 0.55), (2.55, ym - 0.2)])
    block(ax, 7.6, 0.55, 2.4, 0.62, "초음파 R  (15 Hz)", "", fs=10.5)
    lab(ax, 11.3, 0.78, "오른쪽 벽 거리 d_R", fs=9.5)
    poly(ax, [(12.05, 1.95), (10.3, 1.95)], head=False)
    block(ax, 9.75, 1.95, 1.4, 0.62, "MPU6050", "", fs=10.5)
    poly(ax, [(9.05, 1.95), (8.85, 1.95), (8.85, 1.25), (5.75, 1.25), (5.75, yy - 0.2)])
    lab(ax, 7.2, 1.43, "자이로 방향 ψ  (200 Hz)", fs=9.5)
    fig.savefig(os.path.join(OUT, "lec_pid_loop.png"), dpi=220)
    plt.close(fig)


if __name__ == "__main__":
    course(); climb(); walk(); pid()
    print("ok")
