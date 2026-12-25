"""27쪽 턱 넘기 세부 FSM (강의 형식). 전이 조건마다 PWM, 시간, 거리를 펌웨어 값 그대로.
→ fig/lec_fsm_climb2.png  (13 × 3.3 in, 기존 lec_fsm_climb.png 와 같은 비율)

펌웨어 (quad_patrol.ino) 근거
- 들어옴: 코스 FSM isStep(): 리밋 스위치 눌림 (50 Hz 로 두 번 연속 = 40 ms) 그리고 앞 초음파 F 응답 없음 또는 F > obst_tall + 0.08 = 20 cm
- 다가감 C_CREEP: CREEP_PWM 0.40, 스위치 눌리면 밀기, odo - mark > CREEP_MAX 0.25 m 면 실패 (NO_FACE)
- 밀기 C_PUSH: PUSH_PWM 0.30, PUSH_T 0.6 s
- 살짝 후진 C_BACK0: -BACKOFF_PWM 0.30, autoBackD 20 mm 또는 0.4 + 20 × 0.02 = 0.8 s
- 각도 표 재생: RIG_CLIMB 24 단계 합 19.1 s, 관절 90°/s, 끝 = 주행 자세 127 mm, C_DONE
- 실패: up[2] < 0.64 (50°) 는 모든 상태, 60 s (CLIMB_TMAX) 는 0.6 s 후진 뒤 실패 → 코스 FSM 우회
- 거리 = 자로 잰 속도식 0.613 × PWM − 0.0566 m/s × 시간, PWM 변화율 2.5 /s 넣어 50 Hz 로 계산"""
import os
from make_lecture_fsm import canvas, state, tag, arrow, poly, plt, OUT, NAVY, ORANGE, GRAY, PALE, PALE_O

VA, VB, SLEW, DT = 0.613, -0.0566, 2.5, 0.02


def t_to(pwm, dist, u0=0.0):  # 펌웨어 Climber 와 같은 적분으로 dist [m] 까지 걸리는 시간
    toward = lambda a, b, s: b if abs(b - a) <= s else a + (s if b > a else -s)
    u, odo, t = u0, 0.0, 0.0
    while abs(odo) < dist:
        if abs(u) > 0.05:
            odo += (VA * u + (VB if u > 0 else -VB)) * DT
        u = toward(u, pwm, SLEW * DT)
        t += DT
    return t


T_CREEP = t_to(0.40, 0.25)
T_BACK = t_to(-0.30, 0.020, u0=0.25)
assert round(T_CREEP, 1) == 1.4 and round(T_BACK, 1) == 0.4, (T_CREEP, T_BACK)
assert round((VA * 0.40 + VB) * 100, 1) == 18.9


def climb():
    W, H = 13.0, 3.3
    fig, ax = canvas(W, H)
    y, bw, bh = 2.08, 1.86, 1.0
    S = [("벽 따라가기", "PWM 65 %\n벽 거리 20 cm PID", GRAY, "white"),
         ("다가감", "PWM 40 % 전진\n18.9 cm/s", NAVY, "white"),
         ("밀기", "PWM 30 %\n앞바퀴를 턱 면에", NAVY, "white"),
         ("살짝 후진", "PWM 30 % 후진", NAVY, "white"),
         ("각도 표 재생", "관절 8 개 24 단계\n관절마다 90°/s", NAVY, PALE),
         ("성공", "주행 자세 127 mm\n→ 벽 따라가기", NAVY, "white")]
    C = ["리밋 스위치 40 ms 눌림\nF > 20 cm 또는 응답 없음",
         "리밋 스위치 눌림",
         "0.6 초 지남",
         f"20 mm 후진\n약 {T_BACK:.1f} 초, 최대 0.8 초",
         "24 단계 끝\n19.1 초"]
    xs = [1.06 + i * 2.176 for i in range(6)]
    for i, (n, o, c, f) in enumerate(S):
        state(ax, xs[i], y, bw, bh, n, None, o, color=c, fill=f, ns=12.5)
    for i in range(5):
        arrow(ax, (xs[i] + bw / 2, y), (xs[i + 1] - bw / 2, y))
        tag(ax, (xs[i] + xs[i + 1]) / 2, y + 0.86, C[i], fs=8.8)
    # 실패
    fx, fy = 7.55, 0.55
    state(ax, fx, fy, 2.5, 0.84, "실패", None, "바퀴 정지 → 우회", color=ORANGE, fill=PALE_O, ns=13)
    poly(ax, [(xs[1], y - bh / 2), (xs[1], fy), (fx - 1.25, fy)], color=ORANGE, lw=1.4)
    tag(ax, (xs[1] + fx - 1.25) / 2 + 0.15, fy, f"PWM 40 % 로 25 cm, {T_CREEP:.1f} 초\n가도 스위치 안 눌림", color=ORANGE, fs=8.8)
    tag(ax, 11.05, fy, "임의 상태에서  기울기 50° 넘음\n또는 시작 뒤 60 초 넘음", color=ORANGE, fs=8.8)
    arrow(ax, (9.78, fy), (fx + 1.25, fy), color=ORANGE, lw=1.4)
    fig.savefig(os.path.join(OUT, "lec_fsm_climb2.png"), dpi=220)
    plt.close(fig)


if __name__ == "__main__":
    climb()
    print(f"ok  다가감 25 cm {T_CREEP:.2f} s, 후진 20 mm {T_BACK:.2f} s")
