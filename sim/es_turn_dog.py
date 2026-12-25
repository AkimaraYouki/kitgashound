"""강아지형(무릎 전부 뒤) 회전 걸음새 ES — 낮은 높이(앞다리 조정 포함)에서 덜 흔들리게.

  QUAD_ROBOT=robot_dynamic2 python3 es_turn_dog.py      → out_<robot>/gaits_dog.json (+ dog_remap.json 다시 계산)
후보(관절표) → 발끝 루프 → 높이 HEIGHTS 마다 앞다리 조정(dog_remap.fit) → IK(무릎 뒤) → 서보 속도 감속 → MG996R 조건 평가.
전진·후진은 gaits.json 그대로.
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
import dog_remap as DR  # noqa: E402

HEIGHTS = (0.110, 0.140, 0.170)
CONDS = {"6v": sim.SERVO_SPEC["mg996r_6v"], "4v8": sim.SERVO_SPEC["mg996r_4v8"],
         "4v8_free": {**sim.SERVO_SPEC["mg996r_4v8"], **sim.CONDS["free_wheel"]}}
_M, _G = {}, {}


def init():
    _M.update({k: sim.build_model(c) for k, c in CONDS.items()})
    _G["grid"] = DR.free_grid()


def candidate_loops(q):
    """관절표 q (N, 8) → 'left' 하나짜리 FootLoops."""
    return fl.FootLoops(dict(rate=50, commands={"left": dict(q=np.asarray(q).tolist())}))


def evaluate(args):
    x, q0 = args
    q, _ = E.decode(x, q0, 50.0)
    F = candidate_loops(q)
    prog, cross, stab, falls, pen = [], [], [], 0, 0.0
    for h in HEIGHTS:
        s, c = DR.fit(F, "left", h, _G["grid"])
        if s == 0.0:
            return 50.0, dict(infeasible=h)
        F.remap = {"left": dict(h=[h - 0.01, h + 0.01], s=[s, s], c=[c, c])}
        F._qd = {}
        sc = F.speed_scale("left", h, fl.KNEES_ALL_BACK, 5.0)
        N = F.n_frames("left")
        K = int(math.ceil(N / sc))
        Qh = [F.joints("left", k * N / K, h, fl.KNEES_ALL_BACK) for k in range(K)]
        e = dict(q=Qh, base=[[0, 0, 0] + np.eye(3).reshape(-1).tolist()])
        for m, cc in _M.values():
            r = sim.simulate(m, cc, e, 50)
            prog.append(min(r["w"], 0.5) / 0.5)
            cross.append(math.hypot(r["v_fwd"], r["v_lat"]) / 0.05)
            stab.append(r["tilt_rms"] / 5 + r["tilt_max"] / 20)
            falls += int(r["fell"])
    J = (-(0.5 * np.mean(prog) + 0.5 * np.min(prog)) + 1.0 * np.mean(cross) + 0.8 * np.mean(stab) + 10 * falls)
    return float(J), dict(prog=float(np.mean(prog)), prog_min=float(np.min(prog)), stab=float(np.mean(stab)), falls=falls)


def main(gens=60, pop=24):
    src = json.load(open(os.path.join(sim.OUT, "gaits.json")))
    F = fl.FootLoops(src)
    q0 = np.array([F.joints("left", n, F.h_nom["left"], fl.KNEES_ALL_BACK) for n in range(F.n_frames("left"))])
    opt = CMA(mean=np.zeros(E.NPAR), sigma=0.35, population_size=pop, seed=2)
    with Pool(pop, initializer=init) as pool:
        J0, i0 = pool.apply(evaluate, ((np.zeros(E.NPAR), q0),))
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
    out.pop("es", None)
    out["params"] = dict(source="dog: fwd/bwd = gaits.json, left = es_turn_dog (무릎 전부 뒤, 앞다리 조정, h 110·140·170), right = 거울",
                         knees="KNEES_ALL_BACK", es_turn=dict(J_seed=J0, J=best[0], info=best[2]))
    out["commands"] = dict(src["commands"])
    out["commands"]["left"] = dict(q=np.asarray(q_left).tolist(), base=src["commands"]["left"]["base"])
    out["commands"]["right"] = dict(q=np.asarray(q_left)[:, [2, 3, 0, 1, 6, 7, 4, 5]].tolist(), base=src["commands"]["right"]["base"])
    json.dump(out, open(os.path.join(sim.OUT, "gaits_dog.json"), "w"))
    print("wrote gaits_dog.json")


if __name__ == "__main__":
    main()
