"""걷기만으로 주행 (2026-11-24 사용자: "완전히 걷는 거만으로") — 바퀴는 잠그고 사용자 트롯(gaits_dog.json 'fwd')을
좌우 보폭 배율로 재생. 미션 제어기(mission.py)가 내는 좌우 PWM 을 그대로 받아 바퀴 대신 다리로 움직임.

  QUAD_ROBOT=robot_dynamic2 python3 walkdrive.py            # 평지 보정 (직진·곡선·제자리 회전 속도)
  s_L, s_R = 왼·오른 다리 보폭 배율 (−1…1). 둘 다 1 = 원래 걸음, 다르면 곡선, 반대 부호면 제자리 회전.
  발이 땅에 있을 땐 배율을 안 바꿈 (바꾸면 발이 미끄러짐) → 다리마다 공중 구간에서만 목표 배율로.
  멈출 땐 보폭 → 0 다음 발 들기 크기 → 0 (발이 다 땅에 닿으면 걸음 위상 멈춤).
"""
import json, math, os, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import footloop as fl  # noqa: E402

LEGS = ["FL", "FR", "BL", "BR"]
LEFT = (0, 2)

# ============================== TUNE ==============================
WD = dict(
    h=0.150,             # m    걸을 때 다리 높이 (발끝 = 바퀴축, 고관절 기준)
    rate=1.0,            # -    걸음 재생 배율 (서보 속도 한계 배율과 곱함)
    qd_max=5.0,          # rad/s 서보 속도 한계 (MG996R 4.8 V 5.5–6.2)
    u_full=0.65,         # PWM  미션 제어기 출력이 이 값이면 보폭 100 % (바퀴 v_fwd)
    s_rate=4.0,          # 1/s  공중 다리 보폭 배율 변화 한계
    a_rate=3.0,          # 1/s  발 들기 크기 변화 한계
    s_stop=0.06,         # -    양쪽 목표 |s| 가 이보다 작으면 멈춤 (발 들기 → 0)
    v_full=0.30,         # m/s  s = 1 (양쪽) 일 때 전진 속도 — 평지 보정으로 고침
    w_full=0.50,         # rad/s s_L = −1, s_R = +1 일 때 회전 — 평지 보정으로 고침
    wheel_hold=0.03,     # N·m  걸을 때 바퀴 잠금 (L298N 브레이크)
)


class WalkDrive:
    def __init__(self, T=WD):
        self.T = T
        out = os.path.join(HERE, f"out_{os.environ['QUAD_ROBOT']}")
        F = fl.FootLoops(json.load(open(os.path.join(out, "gaits_dog.json"))))
        rp = os.path.join(out, "dog_remap.json")
        if os.path.exists(rp):
            F.remap = json.load(open(rp))
        self.F, self.cmd = F, "fwd"
        A = F.loops["fwd"]
        self.N = len(A)
        self.zg = A[:, :, 1].min(0)                          # 다리별 땅 높이 (루프에서 가장 낮은 발)
        self.ym = F.ymean["fwd"]
        self.air = A[:, :, 1] > self.zg + 0.002              # (N, 4) 공중 프레임
        self.phase = 0.0
        self.s = np.zeros(4)                                  # 다리별 지금 보폭 배율
        self.tgt = np.zeros(2)                                # 왼·오른 목표
        self.a = 0.0                                          # 발 들기 크기 0…1
        self.moving = False
        self.scale = F.speed_scale("fwd", T["h"], fl.KNEES_ALL_BACK, T["qd_max"]) * T["rate"]
        self.off = np.zeros(4)                                # 수평 보정 (다리 길이 더하기)

    def command(self, uL, uR):
        T = self.T
        self.tgt[:] = np.clip(np.array([uL, uR]) / T["u_full"], -1.0, 1.0)

    def _is_air(self, i):
        f = int(math.floor(self.phase)) % self.N
        return bool(self.air[f, i] or self.air[(f + 1) % self.N, i])

    def step(self, dt):
        T = self.T
        go = np.abs(self.tgt).max() > T["s_stop"]
        for i in range(4):
            tg = self.tgt[0] if i in LEFT else self.tgt[1]
            if not go:
                tg = 0.0
            if self._is_air(i) or self.a < 0.05:              # 땅에 있는 발은 보폭 안 바꿈
                self.s[i] += float(np.clip(tg - self.s[i], -T["s_rate"] * dt, T["s_rate"] * dt))
        a_tgt = 1.0 if go or np.abs(self.s).max() > 0.02 else 0.0
        self.a += float(np.clip(a_tgt - self.a, -T["a_rate"] * dt, T["a_rate"] * dt))
        self.moving = self.a > 0.0
        if self.moving:
            self.phase = (self.phase + dt * self.F.rate * self.scale) % self.N
        return self.joints()

    def joints(self):
        T, F = self.T, self.F
        feet = F.foot("fwd", self.phase)
        dz = T["h"] - F.h_nom["fwd"]
        sF, cF = F.front_sc("fwd", T["h"])
        out = []
        for i, ((y, z), k) in enumerate(zip(feet, fl.KNEES_ALL_BACK)):
            y = self.ym[i] + self.s[i] * (y - self.ym[i])
            if i < 2 and (sF < 1.0 or cF > 0.0):
                y = self.ym[i] + cF + sF * (y - self.ym[i])
            z = self.zg[i] + self.a * (float(z) - self.zg[i]) - dz - self.off[i]
            out += list(fl.ik(float(y), z, k))
        return out

    def stance(self):
        self.a, self.s[:] = 0.0, 0.0
        return self.joints()

    def velocity(self):
        """속도 추정 (v [m/s], ω [rad/s]) — 보폭 배율과 평지 보정값으로."""
        T = self.T
        sl, sr = (self.s[0] + self.s[2]) / 2, (self.s[1] + self.s[3]) / 2
        return T["v_full"] * self.a * (sl + sr) / 2, T["w_full"] * self.a * (sr - sl) / 2


def test_flat(sL, sR, T=WD, t_run=8.0, seed=0, video=None):
    """평지에서 (s_L, s_R) 로 t_run 초 걸음 → 전진 속도·회전 속도·옆 밀림·최대 기울기."""
    import mujoco
    import sim
    from sensor_test import stance_reset, settle
    from climb import _tilt
    m, c = sim.build_model({"wheel_drive": True, "self_collision": True})
    d = mujoco.MjData(m)
    W = WalkDrive(T)
    stance_reset(m, d, T["h"], fl.KNEES_ALL_BACK)
    d.ctrl[:8] = W.stance()
    mujoco.mj_forward(m, d)
    settle(m, d, 0.6)
    base = m.body("base_link").id
    wd = [m.jnt_dofadr[m.joint(f"{L}_wheel").id] for L in LEGS]
    m.dof_frictionloss[wd] = T["wheel_hold"]
    dt = 0.02
    n = int(round(dt / m.opt.timestep))
    p0, R0 = d.xpos[base].copy(), d.xmat[base].reshape(3, 3).copy()
    yaw0 = math.atan2(-R0[0, 1], R0[1, 1])
    tilt, yaws, k, t0m = 0.0, [], 0, 1.5
    pm = None
    frames = []
    r = None
    if video:
        import teleop as TP
        TP.apply_vis(m, 960, 540)
        r = mujoco.Renderer(m, 540, 960)
    while k * dt < t_run:
        W.command(sL * T["u_full"], sR * T["u_full"])
        d.ctrl[:8] = W.step(dt)
        d.ctrl[8:12] = 0.0
        for _ in range(n):
            mujoco.mj_step(m, d)
        t = k * dt
        rr, pp = _tilt(d, base)
        tilt = max(tilt, abs(rr), abs(pp))
        R = d.xmat[base].reshape(3, 3)
        yaws.append(math.atan2(-R[0, 1], R[1, 1]))
        if pm is None and t >= t0m:
            pm, ym0, tm0 = d.xpos[base].copy(), yaws[-1], t
        if r is not None and k % 2 == 0:
            r.update_scene(d, camera=-1)
            frames.append(r.render().copy())
        k += 1
    yaw = np.unwrap(yaws)
    dp = d.xpos[base] - pm
    tt = k * dt - tm0
    yaw_e = math.atan2(-R0[0, 1], R0[1, 1])
    fwd = np.array([-math.sin(ym0), math.cos(ym0)])          # 몸통 +y 가 앞
    return dict(sL=sL, sR=sR, v=float(dp[:2] @ fwd / tt), side=float(dp[:2] @ np.array([fwd[1], -fwd[0]]) / tt),
                w=float((yaw[-1] - yaw[int(t0m / dt)]) / tt), tilt=tilt, z=float(d.xpos[base][2]), frames=frames)


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--h", type=float, default=WD["h"])
    ap.add_argument("--rate", type=float, default=WD["rate"])
    a = ap.parse_args()
    T = dict(WD, h=a.h, rate=a.rate)
    for sL, sR in [(1, 1), (0.5, 0.5), (0.5, 1), (1, 0.5), (-1, 1), (1, -1), (-1, -1)]:
        r = test_flat(sL, sR, T)
        print(f"[h {T['h']*1000:.0f} ×{T['rate']}] s_L {sL:+.1f} s_R {sR:+.1f}: 전진 {r['v']*100:5.1f} cm/s  옆 {r['side']*100:5.1f} cm/s  "
              f"회전 {math.degrees(r['w']):6.1f}°/s  최대 기울기 {r['tilt']:4.1f}°  몸 z {r['z']*1000:.0f} mm")


if __name__ == "__main__":
    main()
