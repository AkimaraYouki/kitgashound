"""걷기 부드럽게 다시 최적화 (CMA-ES): walkdrive 의 전진 발끝 루프 (36 프레임) 를 푸리에 K 차로 표현해
몸 위아래 가속 · 롤/피치 각속도 · 관절 저크 · 기울기를 줄이고, 속도·회전은 지금의 85 % 이상 유지.

  QUAD_ROBOT=robot_dynamic4 python3 es_smooth.py --mass 1.0 1.4 --gens 80
  → out_robot_dynamic4/gaits_dog_smooth.json, es_smooth_log.txt, firmware/servo_zero_assembly/qc_walk_table.h (원본은 .orig)

질량: 시뮬 모델은 전체 1.0 kg (몸통 0.492). --mass 로 실제 전체 질량 [kg] 을 주면 몸통 질량을 늘려 맞춤.
"""
import argparse, json, math, os, sys, time
from multiprocessing import Pool
import numpy as np
from cmaes import CMA

os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import walkdrive as WDR  # noqa: E402
import footloop as fl  # noqa: E402

# ============================== TUNE ==============================
K = 4                 # 푸리에 차수 (낮을수록 매끈)
SIG_M = 0.004         # m   계수 1 단위 변화
V_KEEP = 0.85         # 속도·회전 유지 비율
W = dict(acc=1.0, angv=1.0, jerk=0.3, tilt=0.5, keep=8.0, side=2.0, fall=20.0, box=5.0)
HIP_BOX, KNEE_BOX = (-85.0, 10.0), (30.0, 115.0)     # deg (es_refine 와 같음, 펌웨어 관절각)
CMDS = {"fwd": (1, 1), "bwd": (-1, -1), "turnL": (-1, 1)}
T_RUN, T0 = 6.0, 1.5
BASE_M, REST_M = 0.49166359, 1.0 - 0.49166359
# ==================================================================

OUT = os.path.join(HERE, f"out_{os.environ['QUAD_ROBOT']}")
TOOL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "firmware", "servo_zero_assembly")


def tune():
    return WDR.calibrated(dict(WDR.WD, h=0.16, rate=1.0))


def fourier(A):
    """(N,4,2) → 계수 (4,2,2K+1): c0, a1..aK, b1..bK."""
    N = len(A)
    th = 2 * math.pi * np.arange(N) / N
    C = np.zeros((4, 2, 2 * K + 1))
    for i in range(4):
        for d in range(2):
            x = A[:, i, d]
            C[i, d, 0] = x.mean()
            for n in range(1, K + 1):
                C[i, d, n] = 2 * np.mean(x * np.cos(n * th))
                C[i, d, K + n] = 2 * np.mean(x * np.sin(n * th))
    return C


def synth(C, N):
    th = 2 * math.pi * np.arange(N) / N
    A = np.zeros((N, 4, 2))
    for i in range(4):
        for d in range(2):
            x = np.full(N, C[i, d, 0])
            for n in range(1, K + 1):
                x += C[i, d, n] * np.cos(n * th) + C[i, d, K + n] * np.sin(n * th)
            A[:, i, d] = x
    return A


def set_loop(Wd, A, rate_mul=1.0):
    """WalkDrive 의 전진 루프를 A 로 바꾸고 파생값 다시 계산 (walkdrive.WalkDrive.__init__ 과 같은 식)."""
    F, T = Wd.F, Wd.T
    F.loops["fwd"] = A
    F.h_nom["fwd"] = float(np.mean(-A[:, :, 1].min(0)))
    F.ymean["fwd"] = A[:, :, 0].mean(0)
    F._qd = {}
    Wd.N = len(A)
    Wd.zg = A[:, :, 1].min(0)
    Wd.ym = F.ymean["fwd"]
    Wd.air = A[:, :, 1] > Wd.zg + 0.002
    Wd.scale = F.speed_scale("fwd", T["h"], fl.KNEES_ALL_BACK, T["qd_max"]) * T["rate"] * rate_mul
    sF, cF = F.front_sc("fwd", T["h"])
    Wd.sF, Wd.cF = sF, cF
    Wd.ym_eff = Wd.ym + np.array([cF, cF, 0.0, 0.0])


def decode(x, C0, N):
    x = np.asarray(x, float)
    C = C0 + SIG_M * x[:-1].reshape(C0.shape)
    rate_mul = math.exp(0.25 * float(np.clip(x[-1], -2, 2)))
    return synth(C, N), rate_mul


def box_pen(Wd):
    """표 전체 관절각 (펌웨어 관절각, deg) 이 상자 밖이면 벌점 [deg 합]."""
    F, T = Wd.F, Wd.T
    pen = 0.0
    for k in range(Wd.N):
        q = np.degrees(F.joints("fwd", k, T["h"], fl.KNEES_ALL_BACK))
        h, kn = q[0::2], q[1::2]
        pen += np.clip(HIP_BOX[0] - h, 0, None).sum() + np.clip(h - HIP_BOX[1], 0, None).sum()
        pen += np.clip(KNEE_BOX[0] - kn, 0, None).sum() + np.clip(kn - KNEE_BOX[1], 0, None).sum()
    return pen


_MODELS = {}


def model(mass):
    import sim
    if mass not in _MODELS:
        s = (mass - REST_M) / BASE_M
        _MODELS[mass] = sim.build_model({"wheel_drive": True, "self_collision": True, "base_mass_scale": s})
    return _MODELS[mass]


def run(Wd, mass, sL, sR):
    """평지 걷기 → 지표 (walkdrive.test_flat 과 같은 시작·바퀴 잠금)."""
    import mujoco
    from sensor_test import stance_reset, settle
    from climb import _tilt
    m, c = model(mass)
    d = mujoco.MjData(m)
    T = Wd.T
    stance_reset(m, d, T["h"], fl.KNEES_ALL_BACK)
    d.ctrl[:8] = Wd.stance()
    mujoco.mj_forward(m, d)
    settle(m, d, 0.6)
    base = m.body("base_link").id
    wd = [m.jnt_dofadr[m.joint(f"{L}_wheel").id] for L in WDR.LEGS]
    m.dof_frictionloss[wd] = T["wheel_hold"]
    dt = 0.02
    n = int(round(dt / m.opt.timestep))
    yaws, vz, angv, ctrl = [], [], [], []
    tilt, fell, pm, ym0, tm0, k = 0.0, False, None, 0.0, T0, 0
    while k * dt < T_RUN:
        Wd.command(sL * T["u_full"], sR * T["u_full"])
        d.ctrl[:8] = Wd.step(dt)
        d.ctrl[8:12] = 0.0
        for _ in range(n):
            mujoco.mj_step(m, d)
        t = k * dt
        R = d.xmat[base].reshape(3, 3)
        yaws.append(math.atan2(-R[0, 1], R[1, 1]))
        if t >= T0:
            rr, pp = _tilt(d, base)
            tilt = max(tilt, abs(rr), abs(pp))
            vz.append(float(d.qvel[2]))
            angv.append(np.array(d.qvel[3:5]))
            ctrl.append(np.array(d.ctrl[:8]))
            if pm is None:
                pm, ym0, tm0 = d.xpos[base].copy(), yaws[-1], t
            if d.xpos[base][2] < 0.07 or tilt > 35:
                fell = True
                break
        k += 1
    yaw = np.unwrap(yaws)
    tt = max(k * dt - tm0, 1e-3)
    dp = d.xpos[base] - pm
    fwd = np.array([-math.sin(ym0), math.cos(ym0)])
    acc = np.diff(np.array(vz)) / dt if len(vz) > 2 else np.array([99.0])
    Q = np.array(ctrl)
    jerk = np.diff(Q, 2, axis=0) / dt ** 2 if len(Q) > 3 else np.array([[99.0]])
    return dict(v=float(dp[:2] @ fwd / tt), side=float(dp[:2] @ np.array([fwd[1], -fwd[0]]) / tt),
                w=float((yaw[-1] - yaw[int(T0 / dt)]) / tt) if not fell else 0.0, tilt=float(tilt), fell=fell,
                acc=float(np.sqrt(np.mean(acc ** 2))), angv=float(np.sqrt(np.mean(np.array(angv) ** 2))) if angv else 99.0,
                jerk=float(np.sqrt(np.mean(jerk ** 2))))


def walker(A=None, rate_mul=1.0):
    Wd = WDR.WalkDrive(tune())
    if A is not None:
        set_loop(Wd, A, rate_mul)
    return Wd


def score(r, b, cmd):
    j = W["acc"] * r["acc"] / b["acc"] + W["angv"] * r["angv"] / b["angv"] + W["jerk"] * r["jerk"] / b["jerk"] + W["tilt"] * r["tilt"] / max(b["tilt"], 1.0)
    if cmd == "turnL":
        j += W["keep"] * max(0.0, V_KEEP - abs(r["w"]) / abs(b["w"]))
        j += W["side"] * abs(r["v"]) / 0.05
    else:
        j += W["keep"] * max(0.0, V_KEEP - r["v"] / b["v"])
        j += W["side"] * (abs(r["side"]) / 0.05 + abs(r["w"]) / 0.2)
    if r["fell"]:
        j += W["fall"]
    return j


def evaluate(args):
    x, C0, N, masses, base = args
    A, rm = decode(x, C0, N)
    Wd = walker(A, rm)
    bp = box_pen(Wd)
    if bp > 0:
        return 50.0 + W["box"] * bp / 10, {}
    tot, rs = 0.0, {}
    for mass in masses:
        for cmd, (sL, sR) in CMDS.items():
            r = run(walker(A, rm), mass, sL, sR)
            rs[f"{cmd}@{mass}"] = r
            tot += score(r, base[f"{cmd}@{mass}"], cmd)
    return tot / (len(masses) * len(CMDS)), rs


def baseline(masses):
    out = {}
    for mass in masses:
        for cmd, (sL, sR) in CMDS.items():
            out[f"{cmd}@{mass}"] = run(walker(), mass, sL, sR)
    return out


def fmt(rs):
    return " | ".join(f"{k} v{r['v']:+.3f} w{r['w']:+.2f} acc{r['acc']:.2f} angv{r['angv']:.3f} jerk{r['jerk']:.0f} tilt{r['tilt']:.1f}{' FALL' if r['fell'] else ''}"
                      for k, r in rs.items())


def export(A, rm, masses, info):
    Wd = walker(A, rm)
    F = Wd.F
    g = json.load(open(os.path.join(OUT, "gaits_dog.json")))
    Q = [list(map(float, fl.ik(float(y), float(z), kk))) for y, z, kk in []]  # noqa: F841 (자리)
    q = []
    for k in range(Wd.N):
        row = []
        for i, kk in enumerate(fl.KNEES_ALL_BACK):
            row += list(map(float, fl.ik(float(A[k, i, 0]), float(A[k, i, 1]), kk)))
        q.append(row)
    g["commands"]["fwd"] = dict(g["commands"]["fwd"], q=q, source=f"es_smooth K={K} rate×{rm:.3f} mass {masses}")
    json.dump(g, open(os.path.join(OUT, "gaits_dog_smooth.json"), "w"), indent=1)
    T = Wd.T

    def f(v):
        s = f"{float(v):.7g}"
        return (s if any(c in s for c in ".en") else s + ".0") + "f"
    N = Wd.N
    L = [f"// 자동 생성: arduino_quad/es_smooth.py (부드러운 걷기, 푸리에 {K} 차, 질량 {masses} kg, {info}). 손으로 고치지 말 것.",
         "#pragma once", '#include "qc_base.h"', "namespace qc {",
         f"constexpr int WK_N = {N};",
         f"constexpr float WK_H = {f(T['h'])}, WK_HNOM = {f(F.h_nom['fwd'])}, WK_PHASE_RATE = {f(F.rate * Wd.scale)};   // 프레임/s",
         f"constexpr float WK_SF = {f(Wd.sF)}, WK_CF = {f(Wd.cF)};",
         f"constexpr float WK_U_FULL = {f(T['u_full'])}, WK_S_RATE = {f(T['s_rate'])}, WK_A_RATE = {f(T['a_rate'])}, WK_S_STOP = {f(T['s_stop'])};",
         f"constexpr float WK_V_FULL = {f(T['v_full'])}, WK_W_FULL = {f(T['w_full'])}, WK_TB_L = {f(T['turn_back_l'])}, WK_TB_R = {f(T['turn_back_r'])};",
         "constexpr float WK_ZG[4] = {" + ", ".join(f(v) for v in Wd.zg) + "};",
         "constexpr float WK_YM[4] = {" + ", ".join(f(v) for v in Wd.ym) + "};",
         "constexpr float WK_YM_EFF[4] = {" + ", ".join(f(v) for v in Wd.ym_eff) + "};",
         "// 프레임별 발끝 [다리][y, z] (고관절 기준, m)",
         f"const float WK_FOOT[{N}][4][2] QC_PROGMEM = {{   // 메가는 플래시 (읽을 땐 pgmF)"]
    for k in range(N):
        L.append("  {" + ", ".join("{" + f(A[k, i, 0]) + ", " + f(A[k, i, 1]) + "}" for i in range(4)) + "},")
    L.append("};")
    L.append(f"constexpr unsigned char WK_AIR[{N}] = {{" + ", ".join(str(int(sum(int(Wd.air[k, i]) << i for i in range(4)))) for k in range(N)) + "};   // 비트 i = 다리 i 공중")
    L.append("}  // namespace qc")
    dst = os.path.join(TOOL, "qc_walk_table.h")
    if os.path.exists(dst) and not os.path.exists(dst + ".orig"):
        os.rename(dst, dst + ".orig")
    open(dst, "w").write("\n".join(L) + "\n")
    return dst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mass", type=float, nargs="+", default=[1.0, 1.4])
    ap.add_argument("--gens", type=int, default=80)
    ap.add_argument("--pop", type=int, default=32)
    ap.add_argument("--procs", type=int, default=30)
    ap.add_argument("--no-export", action="store_true")
    a = ap.parse_args()
    log = open(os.path.join(OUT, "es_smooth_log.txt"), "w")

    def say(s):
        print(s, flush=True); log.write(s + "\n"); log.flush()
    W0 = walker()
    A0 = W0.F.loops["fwd"].copy()
    N = len(A0)
    C0 = fourier(A0)
    base = baseline(a.mass)
    say("기준 (지금 걸음): " + fmt(base))
    with Pool(a.procs) as pool:
        lp, rs = pool.map(evaluate, [(np.zeros(C0.size + 1), C0, N, a.mass, base)])[0]
        say(f"푸리에 {K} 차로 자르기만: 점수 {lp:.3f} (기준 = {W['acc'] + W['angv'] + W['jerk'] + W['tilt']:.1f}) " + fmt(rs))
        opt = CMA(mean=np.zeros(C0.size + 1), sigma=0.6, population_size=a.pop, seed=0)
        best, bx, brs = lp, np.zeros(C0.size + 1), rs
        t0 = time.time()
        for g in range(a.gens):
            xs = [opt.ask() for _ in range(opt.population_size)]
            res = pool.map(evaluate, [(x, C0, N, a.mass, base) for x in xs])
            opt.tell([(x, r[0]) for x, r in zip(xs, res)])
            i = int(np.argmin([r[0] for r in res]))
            if res[i][0] < best:
                best, bx, brs = res[i][0], xs[i], res[i][1]
            say(f"세대 {g + 1}/{a.gens}  이번 최고 {res[i][0]:.3f}  전체 최고 {best:.3f}  ({time.time() - t0:.0f} s)")
    A, rm = decode(bx, C0, N)
    say(f"최고 점수 {best:.3f}, 재생 배율 ×{rm:.3f}: " + fmt(brs))
    np.save(os.path.join(OUT, "es_smooth_best.npy"), bx)
    if not a.no_export:
        dst = export(A, rm, a.mass, f"점수 {best:.3f}")
        say(f"→ {dst} (원본 .orig), {OUT}/gaits_dog_smooth.json")


if __name__ == "__main__":
    main()
