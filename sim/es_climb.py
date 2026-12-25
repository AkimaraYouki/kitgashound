"""턱을 걸어서 넘는 느린 걸음새 CMA-ES (2026-11-24): 평지 10 cm/s 까지만 보상, 30·50 mm 턱 넘기, 기울기·넘어짐·관절 속도 벌점.

  QUAD_ROBOT=robot_dynamic2 python3 es_climb.py [--gens 40] [--pop 24] [--workers 24]   → out_<robot>/gait_climb.json, es_climb_log.txt
  QUAD_ROBOT=robot_dynamic2 python3 es_climb.py --eval out_robot_dynamic2/gait_climb.json [--video]

걸음새 (발끝 궤적, 고관절 기준 y 앞 z 위, 무릎 뒤로 = 강아지 자세):
  다리 L 위상 = t/주기 + 위상차_L. 지지 (0 ≤ 위상 < duty): 발 y 가 ym + S/2 → ym − S/2 로 일정하게 (몸이 앞으로).
  공중: 앞 rise 동안 lift 만큼 들고 → 앞으로 S → 끝 25 % 에 내림. 몸 높이 h. 앞·뒤 발 가운데 ymF·ymR.
  IMU 수평 보정: 모서리 높이 차 × k 를 다리 길이에 적분 (턱 위로 앞이 들리면 뒷다리를 늘림).
바퀴는 잠금 (TT 기어박스 역구동 마찰 0.03 N·m).
"""
import argparse, json, math, os, sys, time
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
from multiprocessing import Pool
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import footloop as fl  # noqa: E402

# ============================== 탐색 범위·목표 ==============================
#        이름        최소    최대
SPACE = [("period", 0.8, 3.0), ("duty", 0.50, 0.85), ("phFR", 0.0, 1.0), ("phBL", 0.0, 1.0), ("phBR", 0.0, 1.0),
         ("stride", 0.02, 0.10), ("lift", 0.02, 0.09), ("rise", 0.15, 0.45), ("h", 0.13, 0.18),
         ("ymF", -0.06, 0.06), ("ymR", -0.06, 0.06), ("k", 0.0, 0.06)]
OBJ = dict(v_cap=0.10, w_flat=1.0, w30=1.5, w50=2.0, w_tilt=0.03, w_fall=3.0, qd_ok=6.5, w_qd=0.5)
SCEN = [("flat", 0.0, 10.0), ("s30", 0.03, 30.0), ("s50", 0.05, 30.0)]     # (이름, 턱 높이, 시간 [s])
PCORNER = [(-0.05, 0.085), (0.05, 0.085), (-0.05, -0.085), (0.05, -0.085)]
LEGS = ["FL", "FR", "BL", "BR"]
D_SAFE, D_MAX = 0.094, 0.192


def decode(x):
    x = np.clip(np.asarray(x, float), 0, 1)
    return {n: lo + (hi - lo) * v for (n, lo, hi), v in zip(SPACE, x)}


def _prof(u, a, b=0.25):
    if u < a:
        s = u / a
        return s * s * (3 - 2 * s)
    if u > 1 - b:
        s = (1 - u) / b
        return s * s * (3 - 2 * s)
    return 1.0


class Gait:
    def __init__(self, p):
        self.p = p
        self.ph = (0.0, p["phFR"], p["phBL"], p["phBR"])
        self.off = [0.0, 0.0, 0.0, 0.0]

    def foot(self, t, L):
        p = self.p
        ph = (t / p["period"] + self.ph[L]) % 1.0
        S, D, ym = p["stride"], p["duty"], (p["ymF"] if L < 2 else p["ymR"])
        if ph < D:
            return ym + S / 2 - S * ph / D, -p["h"]
        u = (ph - D) / (1 - D)
        a = p["rise"]
        v = min(max((u - a) / (1 - a - 0.25), 0.0), 1.0)
        return ym - S / 2 + S * v * v * (3 - 2 * v), -p["h"] + p["lift"] * _prof(u, a)

    def joints(self, t):
        out = []
        for L in range(4):
            y, z = self.foot(t, L)
            z -= self.off[L]
            d = math.hypot(y, z)
            if d < D_SAFE:
                s = D_SAFE / d
                y, z = y * s, z * s
            elif d > D_MAX:
                s = D_MAX / d
                y, z = y * s, z * s
            out += list(fl.ik(y, z, +1))
        return out

    def qd_req(self, n=240):
        ts = np.linspace(0, self.p["period"], n, endpoint=False)
        Q = np.array([self.joints(t) for t in ts])
        return float(np.abs(np.diff(np.vstack([Q, Q[:1]]), axis=0)).max() / (self.p["period"] / n))


def simulate(p, H, T, video=False):
    """턱 H (0 = 평지) 앞에서 걷기 T 초. → 진행 [0..1] (네 바퀴가 턱 위 = 1), 평지 속도, 최대 기울기, 넘어짐."""
    import mujoco
    import sim
    from sensor_test import stance_reset, settle
    gap0 = 0.08
    Y0 = 0.07 + 0.03 + gap0

    def edit(s):
        if H > 0:
            g = s.worldbody.add_geom()
            g.name, g.type = "step_test", mujoco.mjtGeom.mjGEOM_BOX
            g.size, g.pos = [0.5, 0.4, H / 2], [0, Y0 + 0.4, H / 2]
            g.rgba = [0.62, 0.56, 0.48, 1]
    m, c = sim.build_model({"self_collision": True}, edit=edit)
    for L in LEGS:
        m.dof_frictionloss[m.jnt_dofadr[m.joint(f"{L}_wheel").id]] = 0.03
    d = mujoco.MjData(m)
    G = Gait(p)
    q0 = np.array(G.joints(0.0))
    stance_reset(m, d, p["h"], fl.KNEES_ALL_BACK)
    for i, j in enumerate(sim.JOINTS):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = q0[i]
    mujoco.mj_kinematics(m, d)
    zmin = min(d.xpos[m.body(f"{L}_wheel_link").id][2] for L in LEGS)
    d.qpos[2] += 0.03 - zmin + 0.002
    d.ctrl[:8] = q0
    mujoco.mj_forward(m, d)
    settle(m, d, 0.5)
    base = m.body("base_link").id
    wids = [m.body(f"{L}_wheel_link").id for L in LEGS]
    y_start = float(d.xpos[base][1])
    tilt_max, fell, k, frames, r = 0.0, False, 0, [], None
    if video:
        import teleop as TP
        TP.apply_vis(m, 1280, 720)
        r = mujoco.Renderer(m, 720, 1280)
    nfr = int(round((1 / 30) / m.opt.timestep))
    nlv = int(round(0.02 / m.opt.timestep))
    t_on = None
    while k * m.opt.timestep < T:
        t = k * m.opt.timestep
        if k % nlv == 0 and p["k"] > 0:
            up = d.xmat[base].reshape(3, 3)[2, :]
            for i in range(4):
                G.off[i] = float(np.clip(G.off[i] - p["k"] * (PCORNER[i][0] * up[0] + PCORNER[i][1] * up[1]), -0.06, 0.06))
        d.ctrl[:8] = G.joints(t)
        mujoco.mj_step(m, d)
        R = d.xmat[base].reshape(3, 3)
        tl = math.degrees(math.acos(np.clip(R[2, 2], -1, 1)))
        tilt_max = max(tilt_max, tl)
        if tl > 60:
            fell = True
            break
        if r is not None and k % nfr == 0:
            from climb import _render
            rr, pp = math.degrees(math.atan2(-R[2, 0], R[2, 2])), math.degrees(math.asin(np.clip(R[2, 1], -1, 1)))
            frames.append(_render(m, d, r, f"걸어서 턱 넘기 (CMA-ES 걸음새)  턱 {H * 1000:.0f} mm\n"
                                              f"roll {rr:+5.1f}°  pitch {pp:+5.1f}°  주기 {p['period']:.2f} s  발 들기 {p['lift'] * 1000:.0f} mm",
                                  dist=0.9))
        if H > 0 and t_on is None and all(d.xpos[w][2] > H + 0.03 - 0.008 and d.xpos[w][1] > Y0 + 0.01 for w in wids):
            t_on = t
            if not video:
                break
        k += 1
    dist = float(d.xpos[base][1]) - y_start
    if H > 0:
        rear_y = max(min(float(d.xpos[w][1]) for w in wids[2:]) - (Y0 - 0.03), 0.0)     # 뒷바퀴가 턱 모서리까지 온 만큼
        front_up = sum(d.xpos[w][2] > H + 0.03 - 0.008 for w in wids[:2]) / 2
        rear_up = sum(d.xpos[w][2] > H + 0.03 - 0.008 for w in wids[2:]) / 2
        prog = 1.0 if t_on is not None else 0.4 * front_up + 0.4 * rear_up + 0.2 * min(rear_y / 0.2, 1.0)
    else:
        prog = 0.0
    return dict(prog=float(prog), v=dist / max(t, 0.1), tilt_max=tilt_max, fell=fell, t_on=t_on, frames=frames)


def evaluate(x):
    p = decode(x)
    G = Gait(p)
    qd = G.qd_req()
    res = {n: simulate(p, H, T) for n, H, T in SCEN}
    v = res["flat"]["v"]
    J = (-OBJ["w_flat"] * min(max(v, 0.0), OBJ["v_cap"]) / OBJ["v_cap"] - OBJ["w30"] * res["s30"]["prog"] - OBJ["w50"] * res["s50"]["prog"]
         + OBJ["w_tilt"] * np.mean([r["tilt_max"] for r in res.values()]) + OBJ["w_fall"] * sum(r["fell"] for r in res.values())
         + OBJ["w_qd"] * max(0.0, qd - OBJ["qd_ok"]))
    info = dict(J=float(J), v_flat=round(v, 3), p30=round(res["s30"]["prog"], 2), p50=round(res["s50"]["prog"], 2),
                t30=res["s30"]["t_on"], t50=res["s50"]["t_on"], tilt=[round(r["tilt_max"], 1) for r in res.values()],
                fell=[r["fell"] for r in res.values()], qd=round(qd, 2))
    return float(J), info


def main():
    from cmaes import CMA
    import sim
    ap = argparse.ArgumentParser()
    ap.add_argument("--gens", type=int, default=40)
    ap.add_argument("--pop", type=int, default=24)
    ap.add_argument("--workers", type=int, default=24)
    ap.add_argument("--eval", default="")
    ap.add_argument("--video", action="store_true")
    a = ap.parse_args()
    out = os.path.join(sim.OUT, "gait_climb.json")
    if a.eval:
        g = json.load(open(a.eval))
        p = g["params"]
        print(json.dumps(evaluate(np.array([(p[n] - lo) / (hi - lo) for n, lo, hi in SPACE]))[1], ensure_ascii=False))
        if a.video:
            from climb import _write_mp4
            for n, H in (("30", 0.03), ("50", 0.05)):
                r = simulate(p, H, 30.0, video=True)
                path = os.path.join(HERE, "videos", f"gait_climb_{n}mm.mp4")
                _write_mp4(r["frames"], path)
                print("영상", path, "넘음" if r["t_on"] is not None else "못 넘음", r["t_on"])
        return
    # 시작점: 지금 걸음새를 닮은 느린 트롯 (대각 위상 0.5) + 발 높이 들기 + 약한 수평 보정
    x0 = np.array([(v - lo) / (hi - lo) for (n, lo, hi), v in zip(SPACE, [1.4, 0.6, 0.5, 0.5, 0.0, 0.06, 0.06, 0.3, 0.16, 0.0, -0.02, 0.02])])
    opt = CMA(mean=x0, sigma=0.2, bounds=np.array([[0, 1]] * len(SPACE)), population_size=a.pop, seed=0)
    log = open(os.path.join(sim.OUT, "es_climb_log.txt"), "w")
    best = (*evaluate(x0), x0)
    print(f"시작 J {best[0]:+.3f} {best[1]}", flush=True)
    t0 = time.time()
    with Pool(a.workers) as pool:
        for gen in range(a.gens):
            xs = [opt.ask() for _ in range(opt.population_size)]
            res = pool.map(evaluate, xs)
            opt.tell([(x, J) for x, (J, _) in zip(xs, res)])
            for x, (J, info) in zip(xs, res):
                if J < best[0]:
                    best = (J, info, x)
            msg = f"gen {gen:3d}  best J {best[0]:+.3f}  {best[1]}  ({time.time() - t0:.0f} s)"
            print(msg, flush=True)
            log.write(msg + "\n")
            log.flush()
            json.dump(dict(params=decode(best[2]), info=best[1], obj=OBJ, space=SPACE), open(out, "w"), indent=1, ensure_ascii=False)
    print("저장", out)


if __name__ == "__main__":
    main()
