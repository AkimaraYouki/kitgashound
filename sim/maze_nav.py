"""미로 자율주행 — 칸 단위 오른손 법칙 상태머신 (지도 없음, 센서값만 → 아두이노로 옮기기 쉬운 구조).

  QUAD_ROBOT=robot_dynamic2 python3 maze_nav.py [--video] [--seed N] [--no-noise]
센서: 초음파 5 (앞·앞좌·앞우·좌·우), IMU 자이로 z, MQ2.  (IR 은 out 배치에서 바닥에 붙어 포화라 안 씀)
동작: 다리 높이 130 mm(무릎 out) 로 서서 바퀴 주행(스키드 스티어).
  MOVE   : 한 칸(0.5 m) 전진. 거리 = 앞 초음파 감소량 (앞이 비면 속도 추정 × 시간). 좌우 초음파로 가운데, 자이로로 방향 유지.
  DECIDE : 칸 가운데에서 좌·앞·우 벽 확인 → 오른쪽 열림 > 앞 열림 > 왼쪽 열림 > 막힘(180°).
  TURN   : 자이로 적분으로 ±90°·180° 제자리 회전.
  DONE   : MQ2 가 경보값을 넘거나(출구 밖 가스원), 좌·앞·우가 모두 비면(미로 밖) 정지.
결과: out_<robot>/maze_run.json, maze_path.png, (videos/maze_nav.mp4)
"""
import argparse, json, math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

# ============================== TUNE (제어기 — 아두이노로 옮길 값) ==============================
TUNE = dict(
    rate_hz=15,          # 제어 주기 (초음파 5 개를 2 m 타임아웃으로 차례로 쏘면 약 60 ms)
    cell=0.50,           # m   칸 크기
    v_fwd=0.55,          # PWM 직진
    v_turn=0.60,         # PWM 회전 최대
    turn_min=0.32,       # PWM 회전 최소 (정지 마찰 넘기)
    wall=0.33,           # m   옆·앞 이보다 가까우면 벽 있음
    front_stop=0.135,    # m   앞벽이 이 거리면 칸 가운데 (센서가 몸 중심 앞 0.117 m)
    lead=0.03,           # m   제동 거리만큼 일찍 멈춤
    d_ref=0.1775,        # m   한쪽 벽만 있을 때 옆 센서 목표 거리 (칸 가운데)
    k_yaw=2.0,           # 방향 오차 → 회전 명령
    k_c=4.0,             # 가운데 오차 [m] → 회전 명령
    k_steer=0.30,        # 회전 명령 → 좌우 PWM 차
    steer_max=0.30,
    safe=0.09,           # m   대각 센서가 이보다 가까우면 반대로 비킴
    settle=0.25,         # s   칸 가운데·회전 뒤 멈춰 기다림
    v_est=0.25,          # m/s 앞이 비었을 때 거리 추정용 속도 (앞 초음파로 계속 갱신)
    mq2_alarm=150.0,     # ppm (모델) 가스 경보
    out_open=0.80,       # m   좌·앞·우가 모두 이보다 멀거나 없으면 미로 밖
)
# 시뮬 센서 현실화 (제어기와 무관)
NOISE = dict(us_sigma=0.003, us_drop=0.03, gyro_bias=0.004, gyro_sigma=0.01)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class MazeController:
    """입력: 초음파 F·FL·FR·L·R [m 또는 None], 자이로 z [rad/s, 반시계 +], MQ2 [ppm]. 출력: 왼쪽·오른쪽 바퀴 PWM (전진 +)."""

    def __init__(self, T=TUNE):
        self.T = T
        self.state, self.t_state = "SETTLE", 0.0
        self.next_after_settle = "DECIDE"
        self.yaw, self.yaw_t = 0.0, 0.0
        self.f0 = None                 # MOVE 시작 때 앞 거리
        self.travel = 0.0              # MOVE 중 추정 이동 거리
        self.f_prev = None
        self.v_est = T["v_est"]
        self.events = []
        self.cells = 0

    def _go(self, s, t):
        self.state, self.t_state = s, t

    @staticmethod
    def _open(d, th):
        return d is None or d > th

    def step(self, t, dt, F, FL, FR, L, R, gz, mq2):
        T = self.T
        self.yaw = wrap(self.yaw + gz * dt)
        if self.state != "DONE" and mq2 > T["mq2_alarm"]:
            self.events.append((t, "GAS", round(mq2)))
            self._go("DONE", t)
        st = self.state
        if st == "DONE":
            return 0.0, 0.0
        if st == "SETTLE":
            if t - self.t_state >= T["settle"]:
                self._go(self.next_after_settle, t)
            return 0.0, 0.0
        if st == "DECIDE":
            oL, oF, oR = self._open(L, T["wall"]), self._open(F, T["wall"]), self._open(R, T["wall"])
            if all(self._open(x, T["out_open"]) for x in (L, F, R)) and self.cells > 0:
                self.events.append((t, "OUT", None))
                self._go("DONE", t)
                return 0.0, 0.0
            turn = -math.pi / 2 if oR else (0.0 if oF else (math.pi / 2 if oL else math.pi))
            self.events.append((t, "DECIDE", dict(L=oL, F=oF, R=oR, turn=round(math.degrees(turn)))))
            if turn == 0.0:
                self._start_move(t, F)
            else:
                self.yaw_t = wrap(self.yaw_t + turn)
                self._go("TURN", t)
            return 0.0, 0.0
        if st == "TURN":
            err = wrap(self.yaw_t - self.yaw)
            if abs(err) < math.radians(2.0):
                self.next_after_settle = "MOVE_START"
                self._go("SETTLE", t)
                return 0.0, 0.0
            u = float(np.clip(1.2 * err, -T["v_turn"], T["v_turn"]))
            u = math.copysign(max(abs(u), T["turn_min"]), u)
            return -u, u                     # 반시계(+) = 왼쪽 뒤로, 오른쪽 앞으로
        if st == "MOVE_START":
            self._start_move(t, F)
            return 0.0, 0.0
        if st == "MOVE":
            # 이동 거리: 앞 초음파 감소량 (튀는 값·없음이면 속도 추정 × dt)
            if F is not None and self.f_prev is not None and 0.0 <= self.f_prev - F < 0.08:
                self.travel += self.f_prev - F
                self.v_est = 0.8 * self.v_est + 0.2 * (self.f_prev - F) / dt
            else:
                self.travel += self.v_est * dt
            if F is not None:
                self.f_prev = F
            done = self.travel >= T["cell"] - T["lead"] or (F is not None and F <= T["front_stop"] + T["lead"])
            if done:
                self.cells += 1
                self.next_after_settle = "DECIDE"
                self._go("SETTLE", t)
                return 0.0, 0.0
            # 가운데 유지 → 방향 오프셋
            wL, wR = not self._open(L, T["wall"]), not self._open(R, T["wall"])
            if wL and wR:
                e = (L - R) / 2
            elif wR:
                e = T["d_ref"] - R
            elif wL:
                e = L - T["d_ref"]
            else:
                e = 0.0
            w = T["k_yaw"] * wrap(self.yaw_t - self.yaw) + T["k_c"] * e
            if FL is not None and FL < T["safe"]:
                w -= 1.0
            if FR is not None and FR < T["safe"]:
                w += 1.0
            dlt = float(np.clip(T["k_steer"] * w, -T["steer_max"], T["steer_max"]))
            return T["v_fwd"] - dlt, T["v_fwd"] + dlt
        return 0.0, 0.0

    def _start_move(self, t, F):
        self.travel, self.f_prev = 0.0, F
        self._go("MOVE", t)


# ============================== 시뮬레이션 ==============================
def run(video=False, noise=True, seed=0, t_max=240.0):
    import mujoco
    import sim
    import footloop as fl
    import maze as MZ
    import vsensors as VS
    from sensor_test import stance_reset, settle
    rng = np.random.default_rng(seed)
    mz = MZ.generate()
    gx, gy = MZ.exit_point(mz)
    gas = (gx, gy, 0.0, 2000.0)
    m, c = sim.build_model({"wheel_drive": True}, edit=lambda s: MZ.add_to_spec(s, mz, gas))
    vs = VS.VirtualSensors(m, tune=dict(gas_sigma=0.25), gas_sources=[gas])
    d = mujoco.MjData(m)
    q = stance_reset(m, d, 0.13, fl.KNEES_OUT)
    settle(m, d, 0.5)
    base = m.body("base_link").id
    walls = {g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("wall")}
    ctl = MazeController()
    dt_c = 1.0 / TUNE["rate_hz"]
    nctl = max(1, int(round(dt_c / m.opt.timestep)))
    bias = rng.normal(0, NOISE["gyro_bias"]) if noise else 0.0
    log, frames, hits, uL, uR = [], [], 0, 0.0, 0.0
    renderer = None
    if video:
        import teleop as TP
        TP.apply_vis(m, 1280, 720)
        renderer = mujoco.Renderer(m, 720, 1280)
    nframe = int(round((1 / 15) / m.opt.timestep))
    k = 0
    contact_prev = False
    while k * m.opt.timestep < t_max:
        t = k * m.opt.timestep
        if k % nctl == 0:
            us = {}
            for key in VS.US:
                r_ = vs.ultrasonic(d, key)[0]
                if noise and r_ is not None:
                    r_ = None if rng.random() < NOISE["us_drop"] else r_ + rng.normal(0, NOISE["us_sigma"])
                us[key] = r_
            gz = vs.imu_read(d)[1][2] + (bias + rng.normal(0, NOISE["gyro_sigma"]) if noise else 0.0)
            mq = max(vs.mq2(d, dt_c).values())
            uL, uR = ctl.step(t, dt_c, us["front"], us["frontleft"], us["frontright"], us["left"], us["right"], gz, mq)
            d.ctrl[:8] = q
            d.ctrl[8:12] = [-uL, -uR, -uL, -uR]          # 바퀴 + 회전 = 뒤로 → 전진은 음수 (sim.wheel_pwm 과 같음)
            R = d.xmat[base].reshape(3, 3)
            log.append(dict(t=t, x=float(d.xpos[base][0]), y=float(d.xpos[base][1]),
                            yaw=float(math.atan2(-R[0, 1], R[1, 1])), yaw_est=ctl.yaw, state=ctl.state,
                            us={kk: (None if v is None else float(v)) for kk, v in us.items()}, mq2=float(mq), u=[uL, uR]))
            if ctl.state == "DONE" and log[-2]["state"] != "DONE" if len(log) > 1 else False:
                pass
        mujoco.mj_step(m, d)
        touching = any((d.contact[i].geom1 in walls) != (d.contact[i].geom2 in walls) for i in range(d.ncon))
        if touching and not contact_prev:
            hits += 1
        contact_prev = touching
        if renderer is not None and k % nframe == 0:
            frames.append(frame(m, d, renderer, ctl, log[-1], mz))
        k += 1
        if ctl.state == "DONE" and t - ctl.t_state > 1.0:
            break
    res = dict(done=ctl.state == "DONE", reason=(ctl.events[-1][1] if ctl.events and ctl.state == "DONE" else None),
               time_s=log[-1]["t"], cells=ctl.cells, wall_contacts=hits,
               decisions=[e for e in ctl.events if e[1] == "DECIDE"],
               final_xy=[log[-1]["x"], log[-1]["y"]], exit_xy=[float(gx), float(gy)], noise=noise, seed=seed)
    return res, log, frames, mz


def frame(m, d, r, ctl, e, mz):
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    import maze as MZ
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cx, cy = (mz["cols"] - 1) * MZ.CELL / 2, (mz["rows"] - 1) * MZ.CELL / 2
    cam.lookat[:] = [cx, cy - 0.15, 0.0]
    cam.azimuth, cam.elevation, cam.distance = 90.0, -62.0, 3.3
    base = m.body("base_link").id
    m.light_pos[0] = d.xpos[base] + np.array([-0.4, -0.55, 1.6])
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    r.update_scene(d, cam, scene_option=opt)
    img = Image.fromarray(r.render())
    dr = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 22)
    except OSError:
        font = ImageFont.load_default()
    f = lambda v: "  -- " if v is None else f"{v * 100:5.1f}"    # noqa: E731
    u = e["us"]
    txt = (f"t {e['t']:5.1f} s   상태 {e['state']}   칸 {ctl.cells}\n"
           f"초음파 cm  L {f(u['left'])}  FL {f(u['frontleft'])}  F {f(u['front'])}  FR {f(u['frontright'])}  R {f(u['right'])}\n"
           f"자이로 방향 {math.degrees(e['yaw_est']):+6.1f}°   MQ2 {e['mq2']:6.0f} ppm")
    dr.rectangle([12, 12, 760, 104], fill=(255, 255, 255))
    dr.multiline_text((22, 16), txt, fill=(20, 24, 43), font=font, spacing=4)
    return np.asarray(img)


def plot(res, log, mz, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import maze as MZ
    plt.rcParams["font.family"] = ["Noto Sans CJK KR", "Noto Sans CJK JP", "DejaVu Sans"]
    fig, ax = plt.subplots(figsize=(8, 6.8))
    MZ.draw(ax, mz)
    x, y = [e["x"] for e in log], [e["y"] for e in log]
    sc = ax.scatter(x, y, c=[e["t"] for e in log], s=4, cmap="viridis")
    fig.colorbar(sc, ax=ax, label="시간 (s)")
    ax.plot(x[0], y[0], "o", color="#1F2BE0", ms=9, label="출발")
    ax.plot(*res["exit_xy"], "*", color="#EB6834", ms=16, label="가스원 (출구 밖)")
    ax.plot(x[-1], y[-1], "s", color="#14182B", ms=8, label="정지")
    ax.set_aspect("equal")
    ax.set_xlim(-0.45, (mz["cols"] - 0.5) * MZ.CELL + 0.2)
    ax.set_ylim(-0.45, (mz["rows"] - 0.5) * MZ.CELL + 0.6)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.legend(loc="lower right", fontsize=9)
    ax.set_title(f"미로 자율주행 (오른손 법칙) — {res['time_s']:.1f} s, {res['cells']} 칸, 벽 접촉 {res['wall_contacts']} 회, 종료: {res['reason']}", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=130)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--no-noise", action="store_true")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    import sim
    res, log, frames, mz = run(video=a.video, noise=not a.no_noise, seed=a.seed)
    print(f"완료 {res['done']} ({res['reason']}), {res['time_s']:.1f} s, {res['cells']} 칸, 벽 접촉 {res['wall_contacts']} 회, "
          f"정지 위치 ({res['final_xy'][0]:.2f}, {res['final_xy'][1]:.2f}) / 가스원 ({res['exit_xy'][0]:.2f}, {res['exit_xy'][1]:.2f})")
    print("판단:", " ".join(f"{e[2]['turn']:+d}" for e in res["decisions"]))
    json.dump(dict(res=res, log=log, tune=TUNE, noise=NOISE), open(os.path.join(sim.OUT, "maze_run.json"), "w"), default=float)
    png = os.path.join(sim.OUT, "maze_path.png")
    plot(res, log, mz, png)
    print("경로 그림", png)
    if frames:
        mp4 = os.path.join(HERE, "videos", "maze_nav.mp4")
        h, w = frames[0].shape[:2]
        ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", "30",
                               "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", mp4], stdin=subprocess.PIPE)
        for fimg in frames:
            ff.stdin.write(fimg.tobytes())
        ff.stdin.close()
        ff.wait()
        print("영상 (2배속)", mp4)


if __name__ == "__main__":
    main()
