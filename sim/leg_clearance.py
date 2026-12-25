"""다리 ↔ 몸통 간섭 전수 검사 (실제 메시, pinocchio + hpp-fcl) — 높이·무릎 방향별.

  QUAD_ROBOT=robot_dynamic2 ~/.placo-env/bin/python leg_clearance.py
몸통 부품 전체 × 다리 부품(허벅지·정강이·바퀴), 정강이↔바퀴 같은 다리 안쪽 쌍은 빼고 다리끼리(같은 쪽 앞↔뒤)도 봄.
영점(다리 일직선)에서 이미 거리 0 인 쌍 = 조립 결합부(서보 혼·축) → 뺌.
걸음새 4 명령 전 프레임 + 서 있는 자세에서 최소 거리를 높이별로 냄.
"""
import json, os, sys
from multiprocessing import Pool
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import footloop as fl  # noqa: E402

ROBOT = os.environ.get("QUAD_ROBOT", "robot_dynamic2")
LEGS = ["FL", "FR", "BL", "BR"]
_S = {}


def setup():
    if _S:
        return _S
    import warnings
    warnings.filterwarnings("ignore")
    import pinocchio as pin
    import hppfcl
    d = os.path.join(HERE, ROBOT)
    m, cm, _ = pin.buildModelsFromUrdf(os.path.join(d, "robot.urdf"), d)
    data, cd = m.createData(), pin.GeometryData(cm)
    owner = {}
    for i, g in enumerate(cm.geometryObjects):
        jn = m.names[g.parentJoint]
        owner[i] = ("base", None) if jn == "universe" else (jn.split("_")[0], jn.split("_")[1])   # (다리, hip/knee/wheel)
    pairs = []
    for a in range(len(owner)):
        for b in range(a + 1, len(owner)):
            (la, pa), (lb, pb) = owner[a], owner[b]
            if la == lb:
                continue
            if "base" not in (la, lb) and la[1:] != lb[1:]:       # 다리끼리는 같은 쪽(L/R) 앞↔뒤만
                continue
            pairs.append((a, b))
    idx = [m.joints[m.getJointId(f"{L}_{j}")].idx_q for L in LEGS for j in ("hip", "knee")]
    _S.update(pin=pin, h=hppfcl, m=m, cm=cm, data=data, cd=cd, owner=owner, pairs=pairs, idx=idx,
              name={i: f"{owner[i][0]}:{os.path.splitext(os.path.basename(g.meshPath))[0]}" for i, g in enumerate(cm.geometryObjects)})
    return _S


def place(q8):
    S = setup()
    q = S["pin"].neutral(S["m"])
    for i, v in zip(S["idx"], q8):
        q[i] = v
    S["pin"].forwardKinematics(S["m"], S["data"], q)
    S["pin"].updateGeometryPlacements(S["m"], S["data"], S["cm"], S["cd"], q)


def tf(i):
    S = setup()
    M = S["cd"].oMg[i]
    return S["h"].Transform3f(M.rotation, M.translation)


def collide(a, b):
    S = setup()
    req, res = S["h"].CollisionRequest(), S["h"].CollisionResult()
    return S["h"].collide(S["cm"].geometryObjects[a].geometry, tf(a), S["cm"].geometryObjects[b].geometry, tf(b), req, res) > 0


def distance(a, b):
    S = setup()
    req, res = S["h"].DistanceRequest(), S["h"].DistanceResult()
    S["h"].distance(S["cm"].geometryObjects[a].geometry, tf(a), S["cm"].geometryObjects[b].geometry, tf(b), req, res)
    return res.min_distance


def mated_pairs():
    S = setup()
    place([0.0] * 8)
    return {p for p in S["pairs"] if distance(*p) <= 1e-6}


def job(args):
    """(무릎 배치, 높이) → 쌍별 최소 거리 (충돌이면 0). 멀리 있는 쌍은 collide 로 걸러 빠르게."""
    knees, h, mated, cmds_frames = args
    S = setup()
    F = fl.FootLoops(json.load(open(os.path.join(HERE, f"out_{ROBOT}", "gaits.json"))))
    worst = {}
    poses = [fl.stance(h, knees)] + [F.joints(c, n, h, knees) for c in F.loops for n in range(0, F.n_frames(c), cmds_frames)]
    for q8 in poses:
        place(q8)
        for p in S["pairs"]:
            if p in mated:
                continue
            if collide(*p):
                worst[p] = 0.0
            elif worst.get(p, 1.0) > 0.003:      # 3 mm 안쪽만 거리까지 잼 (그 밖은 어차피 여유)
                d = distance(*p)
                if d < 0.003:
                    worst[p] = min(worst.get(p, 1.0), d)
    return knees, h, {f"{S['name'][a]} ↔ {S['name'][b]}": v for (a, b), v in worst.items()}


def main():
    S = setup()
    mated = mated_pairs()
    print(f"검사 쌍 {len(S['pairs'])} 개, 결합부 제외 {len(mated)}: " + ", ".join(f"{S['name'][a]}↔{S['name'][b]}" for a, b in mated))
    configs = {"all_back": fl.KNEES_ALL_BACK, "out": fl.KNEES_OUT}
    heights = [0.090, 0.100, 0.110, 0.125, 0.140, 0.155, 0.170, 0.185]
    jobs = [(k, h, mated, 1) for k in configs.values() for h in heights]
    with Pool(16, initializer=setup) as pool:
        res = pool.map(job, jobs)
    out = {}
    for knees, h, w in res:
        cname = [n for n, v in configs.items() if v == knees][0]
        hits = {k: v for k, v in w.items() if v <= 0.0}
        near = {k: v for k, v in w.items() if 0 < v < 0.003}
        out.setdefault(cname, {})[round(h * 1000)] = dict(hits=sorted(hits), near={k: round(v * 1000, 2) for k, v in near.items()})
        print(f"{cname:9s} h {h*1000:5.0f} mm: 충돌 {len(hits)} 쌍 {sorted(hits)[:3]}  3 mm 안 {len(near)} 쌍 "
              f"{sorted(((round(v*1000,2), k) for k, v in near.items()))[:2]}")
    json.dump(out, open(os.path.join(HERE, f"out_{ROBOT}", "leg_clearance.json"), "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
