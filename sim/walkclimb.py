"""턱을 걸어서 넘기 — 강아지 자세 전진 트롯(gaits_dog.json 'fwd')에 '발 높이 들기' 를 더함. 수평 유지 없음 (몸은 기울어도 됨).

  QUAD_ROBOT=robot_dynamic2 python3 walkclimb.py 0.05 [--lift 0.07] [--h 0.16] [--video]
다리마다 공중 구간(원래 루프에서 발이 바닥보다 3 mm 이상 뜬 프레임)에 들기 모양 p(u) 를 더함:
  u = 공중 구간 안 위치 0→1, 빨리 들고(0–rise) 버티다(… 1−fall) 끝에서 내림. z += lift·p(u).
  발이 턱 위에 먼저 닿으면 위치 제어 서보가 그만큼 몸을 밀어 올림 → 몸이 앞으로 들림 (수평 유지 안 함).
고관절-바퀴축 거리 d_safe 이하로는 안 들음 (무릎 한계). 관절 속도가 서보 한계를 넘으면 걸음 재생을 느리게.
"""
import argparse, json, math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import footloop as fl  # noqa: E402

LEGS = ["FL", "FR", "BL", "BR"]

# ============================== TUNE ==============================
WT = dict(
    h=0.160,             # m    걸을 때 몸 높이 (발끝 기준, 원래 걸음새 h_nom ≈ 158 mm)
    lift=0.070,          # m    공중 구간에 더 드는 높이 (턱 + 여유)
    rise=0.30, fall=0.25,  # -  공중 구간 앞 30 % 에 들고, 끝 25 % 에 내림
    d_safe=0.094,        # m    고관절-바퀴축 최소 거리 (무릎 한계)
    qd_max=5.0,          # rad/s 서보 속도 한계 → 넘으면 재생 느리게
    wheel_hold=0.03,     # N·m  걸을 때 바퀴 (TT 기어박스 역구동 마찰, 시뮬 기본 추정값)
)


def _prof(u, rise, fall):
    if u < rise:
        x = u / rise
        return x * x * (3 - 2 * x)
    if u > 1 - fall:
        x = (1 - u) / fall
        return x * x * (3 - 2 * x)
    return 1.0


class StepWalker:
    """FootLoops 'fwd' + 높이 들기. joints(phase) → 8 관절."""

    def __init__(self, F, cmd="fwd", T=WT, knees=fl.KNEES_ALL_BACK):
        self.F, self.cmd, self.T, self.knees = F, cmd, T, knees
        A = F.loops[cmd]
        self.N = len(A)
        self.u = np.full((self.N, 4), -1.0)         # 공중 구간 안 위치 (지지 중이면 −1)
        for L in range(4):
            z = A[:, L, 1]
            air = z > z.min() + 0.003
            if not air.any():
                continue
            start = int(np.argmax(air & ~np.roll(air, 1)))
            n_air = int(air.sum())
            for k in range(n_air):
                self.u[(start + k) % self.N, L] = (k + 0.5) / n_air

    def lift_at(self, phase, L):
        f = math.floor(phase)
        a = phase - f
        u0, u1 = self.u[int(f) % self.N, L], self.u[(int(f) + 1) % self.N, L]
        p0 = _prof(u0, self.T["rise"], self.T["fall"]) if u0 >= 0 else 0.0
        p1 = _prof(u1, self.T["rise"], self.T["fall"]) if u1 >= 0 else 0.0
        return (1 - a) * p0 + a * p1

    def joints(self, phase, lift=None):
        T, F = self.T, self.F
        lift = T["lift"] if lift is None else lift
        feet = F.foot(self.cmd, phase)
        dz = T["h"] - F.h_nom[self.cmd]
        s, c = F.front_sc(self.cmd, T["h"])
        out = []
        for L, ((y, z), k) in enumerate(zip(feet, self.knees)):
            if L < 2 and (s < 1.0 or c > 0.0):
                ym = F.ymean[self.cmd][L]
                y = ym + c + s * (y - ym)
            z = float(z) - dz + lift * self.lift_at(phase, L)
            zmax = -math.sqrt(max(T["d_safe"] ** 2 - y * y, 0.0))      # 무릎 한계: 이보다 위로는 못 듦
            out += list(fl.ik(float(y), min(z, zmax), k))
        return out

    def speed_scale(self, lift=None):
        Q = np.array([self.joints(k, lift) for k in range(self.N)])
        qd = float(np.abs(np.diff(np.vstack([Q, Q[:1]]), axis=0)).max() * self.F.rate)
        return min(1.0, self.T["qd_max"] / qd)


def load_walker(T=WT):
    out = os.path.join(HERE, f"out_{os.environ['QUAD_ROBOT']}")
    F = fl.FootLoops(json.load(open(os.path.join(out, "gaits_dog.json"))))
    rp = os.path.join(out, "dog_remap.json")
    if os.path.exists(rp):
        F.remap = json.load(open(rp))
    return StepWalker(F, T=T)


def test(H, T=WT, gap0=0.10, t_max=14.0, video=False, seed=0, cond=None):
    """앞바퀴 앞 gap0 에 높이 H 턱 (깊이 0.6 m). 걸어서 넘기 → 네 바퀴 위·최대 기울기·넘어짐."""
    import mujoco
    import sim
    from climb import _render, _tilt, _write_mp4
    from sensor_test import stance_reset, settle
    W = load_walker(T)
    Y0 = 0.07 + 0.03 + gap0

    def edit(s):
        if H > 0:
            g = s.worldbody.add_geom()
            g.name, g.type = "step_test", mujoco.mjtGeom.mjGEOM_BOX
            g.size, g.pos = [0.5, 0.3, H / 2], [0, Y0 + 0.3, H / 2]
            g.rgba = [0.62, 0.56, 0.48, 1]
    m, c = sim.build_model({"self_collision": True, **(cond or {})}, edit=edit)     # 바퀴 구동 없음 = 기어박스 마찰로 잡힘
    for L in LEGS:
        m.dof_frictionloss[m.jnt_dofadr[m.joint(f"{L}_wheel").id]] = T["wheel_hold"]
    d = mujoco.MjData(m)
    q0 = np.array(W.joints(0.0))
    stance_reset(m, d, T["h"], fl.KNEES_ALL_BACK)
    for i, j in enumerate(sim.JOINTS):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = q0[i]
    mujoco.mj_kinematics(m, d)
    zmin = min(d.xpos[m.body(f"{L}_wheel_link").id][2] for L in LEGS)
    d.qpos[2] += 0.03 - zmin + 0.002
    d.ctrl[:8] = q0
    mujoco.mj_forward(m, d)
    settle(m, d, 0.6)
    base = m.body("base_link").id
    sc = W.speed_scale()
    r, frames = None, []
    if video:
        import teleop as TP
        TP.apply_vis(m, 1280, 720)
        r = mujoco.Renderer(m, 720, 1280)
    nfr = int(round((1 / 30) / m.opt.timestep))
    tilt_max, pitch_max, k, ph = 0.0, 0.0, 0, 0.0
    wids = [m.body(f"{L}_wheel_link").id for L in LEGS]
    fell = False
    while k * m.opt.timestep < t_max:
        t = k * m.opt.timestep
        ph = t * W.F.rate * sc
        d.ctrl[:8] = W.joints(ph)
        mujoco.mj_step(m, d)
        rr, pp = _tilt(d, base)
        tilt_max = max(tilt_max, abs(rr), abs(pp))
        pitch_max = max(pitch_max, pp)
        if abs(rr) > 60 or abs(pp) > 60:
            fell = True
            break
        if r is not None and k % nfr == 0:
            frames.append(_render(m, d, r, f"걸어서 턱 넘기  턱 {H * 1000:.0f} mm  발 들기 {T['lift'] * 1000:.0f} mm  몸 높이 {T['h'] * 1000:.0f} mm\n"
                                              f"roll {rr:+5.1f}°  pitch {pp:+5.1f}°  재생 배율 {sc:.2f}", dist=0.9))
        k += 1
        if min(d.xpos[w][1] for w in wids) > Y0 + 0.12:        # 뒷바퀴까지 다 지나감
            break
    wz = [float(d.xpos[w][2]) for w in wids]
    wy = [float(d.xpos[w][1]) for w in wids]
    on_top = all(z > H + 0.03 - 0.008 and y > Y0 + 0.01 for z, y in zip(wz, wy))
    res = dict(H=H, lift=T["lift"], h=T["h"], ok=bool(on_top and not fell), fell=fell, on_top=on_top, time=round(t, 1),
               tilt_max=round(tilt_max, 1), pitch_max=round(pitch_max, 1), speed_scale=round(sc, 2),
               dist=round(float(d.xpos[base][1]), 3))
    if frames:
        p = os.path.join(HERE, "videos", f"walkclimb_{H * 1000:.0f}mm.mp4")
        _write_mp4(frames, p)
        res["video"] = p
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("H", type=float)
    ap.add_argument("--lift", type=float, default=WT["lift"])
    ap.add_argument("--h", type=float, default=WT["h"])
    ap.add_argument("--video", action="store_true")
    a = ap.parse_args()
    T = dict(WT, lift=a.lift, h=a.h)
    print(test(a.H, T, video=a.video))


if __name__ == "__main__":
    main()
