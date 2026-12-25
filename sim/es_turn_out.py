"""무릎 바깥 배치(앞 무릎 앞·뒤 무릎 뒤)용 회전 걸음새 ES — 높이를 바꿔도 덜 흔들리게.

  QUAD_ROBOT=robot_dynamic2 python3 es_turn_out.py      → out_robot_dynamic2/gaits_teleop.json
후보(관절표) → 발끝 루프(FK) → 높이 HEIGHTS 로 옮겨 IK(KNEES_OUT) → 4 조건 × 2 높이 평가.
전진·후진은 기존 발끝 루프 그대로 (무릎 바깥 배치에서 기울기 5° 이하, 낙상 0 확인됨).
"""
import json, math, os, sys, time
from multiprocessing import Pool
import numpy as np
from cmaes import CMA

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402
import footloop as fl  # noqa: E402
import es_refine as E  # noqa: E402

HEIGHTS = (0.100, 0.160)
CONDS = {k: sim.CONDS[k] for k in ("nominal", "free_wheel", "locked_wheel", "weak_servo")}
_M = {}


def models():
    if not _M:
        _M.update({k: sim.build_model(c) for k, c in CONDS.items()})
    return _M


def retarget(Q, h):
    """관절표 Q (어느 높이든) → 발끝 → 높이 h, 무릎 바깥 IK."""
    Q = np.asarray(Q)
    Y, Z = fl.fk(Q[:, 0::2], Q[:, 1::2])
    h0 = float(np.mean(-Z.min(0)))
    out = []
    for n in range(len(Q)):
        row = []
        for k, kn in enumerate(fl.KNEES_OUT):
            row += list(fl.ik(float(Y[n, k]), float(Z[n, k]) - (h - h0), kn))
        out.append(row)
    return np.array(out)


def evaluate(args):
    x, q0 = args
    q, _ = E.decode(x, q0, 50.0)
    prog, cross, stab, falls = [], [], [], 0
    for h in HEIGHTS:
        Qh = retarget(q, h)
        e = dict(q=Qh.tolist(), base=[[0, 0, 0] + np.eye(3).reshape(-1).tolist()])
        for m, c in models().values():
            r = sim.simulate(m, c, e, 50)
            prog.append(min(r["w"], 0.5) / 0.5)
            cross.append(math.hypot(r["v_fwd"], r["v_lat"]) / 0.05)
            stab.append(r["tilt_rms"] / 5 + r["tilt_max"] / 20)
            falls += int(r["fell"])
    qd = float(np.abs(np.diff(np.vstack([q, q[:1]]), axis=0)).max() * 50)
    J = (-(0.5 * np.mean(prog) + 0.5 * np.min(prog)) + 1.0 * np.mean(cross) + 0.6 * np.mean(stab)
         + 10 * falls + 0.5 * max(0.0, qd - 6.5))
    return float(J), dict(prog=float(np.mean(prog)), prog_min=float(np.min(prog)), stab=float(np.mean(stab)),
                          tilt_note="stab = tilt_rms/5 + tilt_max/20", falls=falls, qd=qd)


def main(gens=60, pop=24):
    src = json.load(open(os.path.join(sim.OUT, "gaits.json")))
    F = fl.FootLoops(src)
    q0 = np.array([F.joints("left", n, F.h_nom["left"], fl.KNEES_OUT) for n in range(F.n_frames("left"))])
    opt = CMA(mean=np.zeros(E.NPAR), sigma=0.4, population_size=pop, seed=1)
    with Pool(pop, initializer=models) as pool:
        J0, i0 = evaluate((np.zeros(E.NPAR), q0))
        best = (J0, np.zeros(E.NPAR), i0)
        print(f"seed J {J0:+.3f} {i0}", flush=True)
        t0 = time.time()
        for gi in range(gens):
            xs = [opt.ask() for _ in range(pop)]
            res = pool.map(evaluate, [(x, q0) for x in xs])
            opt.tell([(x, J) for x, (J, _) in zip(xs, res)])
            for x, (J, inf) in zip(xs, res):
                if J < best[0]:
                    best = (J, x, inf)
            if gi % 10 == 0 or gi == gens - 1:
                print(f"gen {gi:3d} best J {best[0]:+.3f} {best[2]} ({time.time()-t0:.0f}s)", flush=True)
    q_left, _ = E.decode(best[1], q0, 50.0)
    out = dict(src)
    out["params"] = dict(source="teleop: fwd/bwd = dynamic1 ES 발끝 루프, left = es_turn_out (무릎 바깥, h 100·160 강건), right = 거울",
                         knees="KNEES_OUT", es_turn=dict(J_seed=J0, J=best[0], info=best[2]))
    out["commands"] = dict(src["commands"])
    out["commands"]["left"] = dict(q=np.asarray(q_left).tolist(), base=src["commands"]["left"]["base"])
    ql = np.asarray(q_left)[:, [2, 3, 0, 1, 6, 7, 4, 5]]
    out["commands"]["right"] = dict(q=ql.tolist(), base=src["commands"]["right"]["base"])
    out.pop("es", None)
    p = os.path.join(sim.OUT, "gaits_teleop.json")
    json.dump(out, open(p, "w"))
    print("wrote", p)


if __name__ == "__main__":
    main()
