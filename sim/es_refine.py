"""강화학습 계열 직접 정책 탐색 (CMA-ES): 위상 → 관절각 개루프 정책을 명령별로 최적화.
아두이노는 센서 없이 테이블만 재생하므로 정책 = 한 주기 관절 궤적.  시드는 OpenCat 걸음새.

  python3 es_refine.py                 # 4 명령 (오른쪽 = 왼쪽 거울) → out/gaits_es.json, out/es_log.txt
  python3 es_refine.py --gens 40       # 짧게

정책 파라미터 (명령당 38 개): 재생 속도 배율, 진폭 배율, 앞/뒤 고관절·무릎 오프셋 4, 관절별 1·2 차 푸리에 잔차 32.
"""
import argparse, json, math, os, sys, time
from multiprocessing import Pool
import numpy as np
from cmaes import CMA

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402
import opencat as oc  # noqa: E402

# ============================== OBJ ==============================
OBJ = dict(
    v_cap=0.30,       # m/s    전진·후진 보상 상한
    w_cap=0.50,       # rad/s  회전 보상 상한
    w_cross=1.0,      # 교차 드리프트 (직진의 옆·요, 회전의 이동)
    w_stab=0.3,       # 기울기
    w_eff=0.1,        # 토크
    fall=10.0,
    qd_ok=6.5,        # rad/s  MG996R 6 V ≈ 7.5 에서 여유
    hip_box=(-85.0, 10.0),    # deg  넘으면 벌점 (crF 가 고관절 -93°·무릎 126° 이상에서 몸통과 충돌)
    knee_box=(30.0, 115.0),
)
SEEDS = {"fwd": [("wkF", 30.0), ("trF", 20.0)], "bwd": [("bk", 30.0)], "left": [("vtL", 30.0)]}
TRAIN_CONDS = {**sim.CONDS, "com_fwd10": dict(base_com_dy=0.010), "com_back10": dict(base_com_dy=-0.010)}
NPAR = 38
# ==================================================================

_M = {}


def _models():
    if not _M:
        for k, c in TRAIN_CONDS.items():
            _M[k] = sim.build_model(c)
        _M["_kin"] = sim.build_model()
    return _M


def decode(x, q0, r0):
    """x(정규화) → 50 Hz 관절 궤적."""
    x = np.asarray(x, float)
    rate = r0 * math.exp(0.3 * float(np.clip(x[0], -2, 2)))
    q = np.asarray(q0, float)
    mean = q.mean(0)
    q = mean + (1 + 0.2 * x[1]) * (q - mean)
    off = 0.1 * x[2:6]
    for k, L in enumerate(sim.LEGS):
        front = L[0] == "F"
        q[:, 2 * k] += off[0] if front else off[2]
        q[:, 2 * k + 1] += off[1] if front else off[3]
    phi = 2 * np.pi * np.arange(len(q)) / len(q)
    F = x[6:].reshape(8, 4) * 0.05
    for j in range(8):
        q[:, j] += (F[j, 0] * np.cos(phi) + F[j, 1] * np.sin(phi) + F[j, 2] * np.cos(2 * phi) + F[j, 3] * np.sin(2 * phi))
    return oc.resample(q, rate), rate


def entry_for(q):
    import mujoco
    m, _ = _models()["_kin"]
    d = mujoco.MjData(m)
    d.qpos[3] = 1
    for i, j in enumerate(sim.JOINTS):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = q[0][i]
    mujoco.mj_kinematics(m, d)
    zmin = min(d.xpos[m.body(f"{L}_wheel_link").id][2] for L in sim.LEGS)
    return dict(q=np.asarray(q).tolist(), base=[[0.0, 0.0, 0.0275 - zmin] + np.eye(3).reshape(-1).tolist()])


def evaluate(args):
    cmd, x, q0, r0 = args
    q, rate = decode(x, q0, r0)
    e = entry_for(q)
    M = _models()
    rs = {k: sim.simulate(m, c, e, oc.OUT_RATE) for k, (m, c) in M.items() if k != "_kin"}
    prog, cross, stab, eff, falls = [], [], [], [], 0
    for r in rs.values():
        if cmd in ("fwd", "bwd"):
            s = 1 if cmd == "fwd" else -1
            prog.append(min(s * r["v_fwd"], OBJ["v_cap"]) / OBJ["v_cap"])
            cross.append(abs(r["v_lat"]) / 0.05 + abs(r["w"]) / 0.10)
        else:
            prog.append(min(r["w"], OBJ["w_cap"]) / OBJ["w_cap"])
            cross.append(math.hypot(r["v_fwd"], r["v_lat"]) / 0.05)
        stab.append(r["tilt_rms"] / 5 + r["tilt_max"] / 20)
        eff.append(r["torque_rms"] + 2 * r["sat_frac"])
        falls += int(r["fell"])
    qd = float(np.abs(np.diff(np.vstack([q, q[:1]]), axis=0)).max() * oc.OUT_RATE)
    deg = np.degrees(q)
    hb, kb = OBJ["hip_box"], OBJ["knee_box"]
    box = (np.clip(hb[0] - deg[:, 0::2], 0, None).sum() + np.clip(deg[:, 0::2] - hb[1], 0, None).sum()
           + np.clip(kb[0] - deg[:, 1::2], 0, None).sum() + np.clip(deg[:, 1::2] - kb[1], 0, None).sum()) / len(q)
    pen = 0.5 * max(0.0, qd - OBJ["qd_ok"]) + 0.2 * box
    J = (-(0.5 * np.mean(prog) + 0.5 * np.min(prog)) + OBJ["w_cross"] * np.mean(cross) + OBJ["w_stab"] * np.mean(stab)
         + OBJ["w_eff"] * np.mean(eff) + OBJ["fall"] * falls + pen)
    info = dict(J=float(J), prog_mean=float(np.mean(prog)), prog_min=float(np.min(prog)), cross=float(np.mean(cross)),
                stab=float(np.mean(stab)), falls=falls, qd=qd, box=float(box), rate=rate,
                per_cond={k: {kk: round(v, 4) for kk, v in r.items() if kk in ("v_fwd", "v_lat", "w", "tilt_max")}
                          for k, r in rs.items()})
    return float(J), info


def run(cmd, seed, r0, gens, pop, pool, log):
    q0 = oc.to_robot(oc.gait(seed), "knee_bwd")
    opt = CMA(mean=np.zeros(NPAR), sigma=0.5, population_size=pop, seed=0)
    J0, info0 = evaluate((cmd, np.zeros(NPAR), q0, r0))
    best = (J0, np.zeros(NPAR), info0)
    log.write(f"[{cmd}/{seed}] seed J={J0:.3f} {json.dumps(info0)}\n")
    t0 = time.time()
    for g in range(gens):
        xs = [opt.ask() for _ in range(opt.population_size)]
        res = pool.map(evaluate, [(cmd, x, q0, r0) for x in xs])
        opt.tell([(x, J) for x, (J, _) in zip(xs, res)])
        for x, (J, info) in zip(xs, res):
            if J < best[0]:
                best = (J, x, info)
        if g % 10 == 0 or g == gens - 1:
            b = best[2]
            msg = (f"[{cmd}/{seed}] gen {g:3d}  best J {best[0]:+.3f}  prog {b['prog_mean']:.2f}/{b['prog_min']:.2f} "
                   f"cross {b['cross']:.2f} stab {b['stab']:.2f} qd {b['qd']:.1f} falls {b['falls']}  ({time.time()-t0:.0f}s)")
            print(msg, flush=True)
            log.write(msg + "\n")
            log.flush()
    return dict(cmd=cmd, seed=seed, r0=r0, J_seed=J0, J=best[0], x=best[1].tolist(), info=best[2])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gens", type=int, default=80)
    ap.add_argument("--pop", type=int, default=24)
    ap.add_argument("--workers", type=int, default=24)
    a = ap.parse_args()
    out = {}
    log = open(os.path.join(HERE, "out", "es_log.txt"), "a")
    with Pool(a.workers) as pool:
        for cmd, seeds in SEEDS.items():
            for seed, r0 in seeds:
                r = run(cmd, seed, r0, a.gens, a.pop, pool, log)
                if cmd not in out or r["J"] < out[cmd]["J"]:
                    out[cmd] = r
    res = dict(params=dict(source="es_refine.py CMA-ES on OpenCat seeds"), rate=oc.OUT_RATE,
               joint_order=sim.JOINTS, legs=sim.LEGS, commands={}, es=out)
    for cmd in ("fwd", "bwd", "left"):
        r = out[cmd]
        q, _ = decode(r["x"], oc.to_robot(oc.gait(r["seed"]), "knee_bwd"), r["r0"])
        res["commands"][cmd] = {**entry_for(q), "source": f"ES({r['seed']}@{r['r0']:.0f}) J {r['J_seed']:.3f}→{r['J']:.3f}"}
    ql = np.array(res["commands"]["left"]["q"])[:, [2, 3, 0, 1, 6, 7, 4, 5]]  # 오른쪽 = 왼쪽 거울
    res["commands"]["right"] = {**entry_for(ql), "source": "mirror(left)"}
    path = os.path.join(HERE, "out", "gaits_es.json")
    json.dump(res, open(path, "w"))
    print("wrote", path, {c: v["source"] for c, v in res["commands"].items()})


if __name__ == "__main__":
    main()
