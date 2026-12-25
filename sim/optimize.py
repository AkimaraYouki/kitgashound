"""보행 루프 최적화 — optuna (1 단계 TPE: 이산 선택 포함 → 2 단계 CMA-ES: 연속값).
후보마다 placo 로 4 명령 루프 생성 → MuJoCo 4 조건 × 4 명령 평가 → 비용.

  python3 optimize.py                       # 기본 160 + 320 회, 결과 out/best_params.json · out/opt_log.jsonl
  python3 optimize.py --tpe 64 --cma 128    # 짧게

우선순위: 4방향 추종 > 안정성 > 효율.  목표 속도는 아래 OBJ.
"""
import argparse, json, math, os, subprocess, sys, time
from multiprocessing import Pool
import numpy as np
import optuna

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402
import gait  # noqa: E402  (TUNE 만 씀, placo 는 함수 안에서만 import)

# ============================== OBJ (목표·가중) ==============================
OBJ = dict(
    V_CMD=0.040,     # m/s    전진·후진 목표 속도
    W_CMD=0.150,     # rad/s  좌·우회전 목표 각속도 (≈ 8.6 °/s)
    w_track=1.0,     # 4방향 추종
    w_stab=0.3,      # 안정성 (기울기 RMS/최대, 높이 출렁임)
    w_eff=0.1,       # 효율 (토크 RMS, 포화)
    fall=10.0,       # 넘어짐 1 회당
    qd_ok=7.0,       # rad/s  MG996R 6 V ≈ 7.5 rad/s, 넘으면 벌점
    margin_ok=0.004, # m      정적 여유 이 밑이면 벌점
)
SPACE = dict(       # 연속 탐색 범위
    period=(1.0, 2.6),
    duty=(0.78, 0.93),
    step_height=(0.012, 0.040),
    body_height=(0.150, 0.190),
    foot_y0=(-0.030, 0.030),
    margin_target=(0.000, 0.025),
    stride_fwd=(0.015, 0.075),
    stride_bwd=(0.015, 0.075),
    stride_turn=(0.015, 0.075),
)
CATS = dict(
    sequence=["FL,FR,BL,BR", "FL,BR,FR,BL", "BL,FL,BR,FR"],
    knees=["fwd", "bwd", "in", "out"],
)
# ============================================================================

PLACO_PY = os.path.expanduser("~/.placo-env/bin/python")
TMP = os.path.join(HERE, "out", "tmp")
os.makedirs(TMP, exist_ok=True)

_MODELS = {}


def _sim_job(args):
    i, g = args
    if "error" in g:
        return i, None
    ev = {}
    for cname, cond in sim.CONDS.items():
        if cname not in _MODELS:
            _MODELS[cname] = sim.build_model(cond)
        m, c = _MODELS[cname]
        ev[cname] = {cmd: sim.simulate(m, c, g["commands"][cmd], g["rate"]) for cmd in sim.CMDS}
    return i, ev


def track_err(cmd, r):
    V, W = OBJ["V_CMD"], OBJ["W_CMD"]
    if cmd in ("fwd", "bwd"):
        s = 1 if cmd == "fwd" else -1
        return math.sqrt(((r["v_fwd"] - s * V) / V) ** 2 + (r["v_lat"] / V) ** 2 + (r["w"] / W) ** 2)
    s = 1 if cmd == "left" else -1
    return math.sqrt(((r["w"] - s * W) / W) ** 2 + (math.hypot(r["v_fwd"], r["v_lat"]) / V) ** 2)


def score(g, ev):
    if ev is None:
        return 100.0, {"error": g.get("error", "?")}
    tr, st, ef, falls = [], [], [], 0
    for cname, res in ev.items():
        for cmd, r in res.items():
            tr.append(track_err(cmd, r))
            st.append(r["tilt_rms"] / 5.0 + r["tilt_max"] / 20.0 + r["z_std"] / 0.005)
            ef.append(r["torque_rms"] + 2.0 * r["sat_frac"])
            falls += int(r["fell"])
    pen = 0.0
    for cmd, c in g["commands"].items():
        pen += 5.0 * max(0.0, c["foot_err_max"] - 0.002) / 0.002
        pen += 0.5 * max(0.0, c["qd_max"] - OBJ["qd_ok"])
        pen += 200.0 * max(0.0, OBJ["margin_ok"] - c["margin_min"])
    J = (OBJ["w_track"] * float(np.mean(tr)) + OBJ["w_stab"] * float(np.mean(st))
         + OBJ["w_eff"] * float(np.mean(ef)) + OBJ["fall"] * falls + pen)
    return J, dict(track=float(np.mean(tr)), track_worst=float(np.max(tr)), stab=float(np.mean(st)),
                   eff=float(np.mean(ef)), falls=falls, pen=pen)


def eval_batch(params_list, pool, workers):
    inp, out = os.path.join(TMP, "opt_in.json"), os.path.join(TMP, "opt_out.json")
    json.dump(params_list, open(inp, "w"))
    subprocess.run([PLACO_PY, "-I", os.path.join(HERE, "gait.py"), "--batch", inp, "--out", out,
                    "--workers", str(workers)], check=True, stderr=subprocess.DEVNULL)
    gs = json.load(open(out))
    evs = dict(pool.imap_unordered(_sim_job, list(enumerate(gs))))
    return [(gs[i],) + score(gs[i], evs[i]) for i in range(len(gs))]


def suggest(trial, cats_fixed=None):
    p = {k: trial.suggest_float(k, lo, hi) for k, (lo, hi) in SPACE.items()}
    for k, opts in CATS.items():
        p[k] = cats_fixed[k] if cats_fixed else trial.suggest_categorical(k, opts)
    return p


def run_stage(study, n, batch, pool, workers, log, cats_fixed=None, tag=""):
    try:
        best = study.best_value
    except ValueError:  # 완료된 trial 없음 (enqueue 만 된 상태)
        best = float("inf")
    done = 0
    while done < n:
        k = min(batch, n - done)
        trials = [study.ask() for _ in range(k)]
        plist = [suggest(t, cats_fixed) for t in trials]
        t0 = time.time()
        results = eval_batch(plist, pool, workers)
        for t, p, (g, J, br) in zip(trials, plist, results):
            study.tell(t, J)
            log.write(json.dumps(dict(stage=tag, n=t.number, J=J, params=p, **br)) + "\n")
            if J < best:
                best = J
                json.dump(p, open(os.path.join(HERE, "out", "best_params.json"), "w"), indent=1)
        log.flush()
        done += k
        b = study.best_trial
        print(f"[{tag}] {done}/{n}  batch {time.time() - t0:.1f}s  best J={b.value:.3f}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tpe", type=int, default=160)
    ap.add_argument("--cma", type=int, default=320)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--workers", type=int, default=16)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    log = open(os.path.join(HERE, "out", "opt_log.jsonl"), "a")
    with Pool(a.workers) as pool:
        # 1 단계: 이산 선택(스윙 순서·무릎 방향) 포함 TPE
        s1 = optuna.create_study(sampler=optuna.samplers.TPESampler(seed=a.seed, multivariate=True, n_startup_trials=32))
        s1.enqueue_trial({k: gait.TUNE[k] for k in list(SPACE) + list(CATS)})  # 현재 TUNE 도 후보로
        run_stage(s1, a.tpe, a.batch, pool, a.workers, log, tag="tpe")
        bp = s1.best_trial.params
        cats = {k: bp[k] for k in CATS}
        print("1 단계 최고:", json.dumps(bp), flush=True)
        # 2 단계: 이산 고정, 연속값 CMA-ES (1 단계 최고에서 시작)
        x0 = {k: bp[k] for k in SPACE}
        s2 = optuna.create_study(sampler=optuna.samplers.CmaEsSampler(x0=x0, sigma0=0.15, seed=a.seed,
                                                                      popsize=a.batch))
        s2.enqueue_trial(x0)  # 첫 trial 이 무작위로 뽑히지 않게 1 단계 최고점부터
        run_stage(s2, a.cma, a.batch, pool, a.workers, log, cats_fixed=cats, tag="cma")
        best = s2.best_trial if s2.best_value < s1.best_value else s1.best_trial
        p = {**{k: best.params[k] for k in SPACE}, **cats}
        json.dump(p, open(os.path.join(HERE, "out", "best_params.json"), "w"), indent=1)
        print("최종 J=%.3f" % best.value, json.dumps(p), flush=True)


if __name__ == "__main__":
    main()
