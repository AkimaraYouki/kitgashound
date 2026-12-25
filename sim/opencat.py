"""OpenCat (Petoi, MIT License) Bittle 걸음새를 이 로봇에 옮겨 MuJoCo 로 시험.

  python3 opencat.py extract <OpenCat/src/InstinctBittle.h> <commit>   # → opencat_gaits.json
  python3 opencat.py convention                                         # 각도 부호 규약 판별
  python3 opencat.py test                                               # 후보 × 재생 속도 × 보폭 배율 표
  python3 opencat.py export fwd=wkF bwd=bk left=wkL right=wkR rate=30 scale=1.0   # → out/gaits.json

Bittle 은 서보 8 개, 다리당 앞뒤 2 관절 (어깨·무릎) — 이 로봇과 같은 구조. 열 순서 [LF RF RB LB 어깨, LF RF RB LB 무릎].
OpenCat 무릎 0 = 정강이가 허벅지와 직각 (보정 자세).  이 로봇 무릎 0 = 다리 일직선.
"""
import json, math, os, re, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "opencat_gaits.json")
sys.path.insert(0, HERE)

GAIT_NAMES = ["wkF", "wkL", "trF", "trL", "crF", "crL", "bk", "bkL", "vtF", "vtL", "bdF", "phF", "phL", "jpF"]
# OpenCat 열 → 이 로봇 관절 (FL_hip FL_knee FR_hip FR_knee BL_hip BL_knee BR_hip BR_knee)
COLS = [(0, 4), (1, 5), (3, 7), (2, 6)]   # FL←LF, FR←RF, BL←LB, BR←RB


def extract(header, commit):
    txt = open(header).read()
    out = {"source": f"PetoiCamp/OpenCat src/InstinctBittle.h @ {commit}",
           "license": "MIT License, Copyright (c) 2022 Rongzhong Li", "gaits": {}}
    for name in GAIT_NAMES:
        m = re.search(r"const int8_t %s\[\] PROGMEM = \{(.*?)\};" % name, txt, re.S)
        if not m:
            continue
        v = [int(x) for x in re.findall(r"-?\d+", m.group(1))]
        n, roll, pitch, ratio = v[:4]
        if n <= 0:
            continue
        frames = np.array(v[4:4 + 8 * n]).reshape(n, 8)
        out["gaits"][name] = dict(frames=frames.tolist(), roll=roll, pitch=pitch, angle_ratio=ratio)
    json.dump(out, open(SRC, "w"), indent=0)
    print("wrote", SRC, list(out["gaits"]))


def mirror(fr):
    """좌우 거울: LF↔RF, LB↔RB (어깨·무릎)."""
    fr = np.array(fr)
    return fr[:, [1, 0, 3, 2, 5, 4, 7, 6]]


def gait(name):
    G = json.load(open(SRC))["gaits"]
    if name.endswith("R") and name[:-1] + "L" in G:          # 오른쪽 = 왼쪽 거울 (OpenCat 도 이렇게 만듦)
        return mirror(G[name[:-1] + "L"]["frames"])
    return np.array(G[name]["frames"])


# 규약: q_hip = s_hip * a_shoulder,  q_knee = s_knee * a_knee + kappa * 90°   (deg)
CONVENTIONS = {
    "knee_fwd": dict(s_hip=+1, s_knee=+1, kappa=-1),   # 무릎이 앞을 향함
    "knee_bwd": dict(s_hip=-1, s_knee=-1, kappa=+1),   # 무릎이 뒤를 향함 (고양이 다리)
}


def to_robot(frames, conv, scale=1.0):
    c = CONVENTIONS[conv]
    fr = np.array(frames, float)
    fr = fr.mean(0) + scale * (fr - fr.mean(0))           # 보폭 배율: 평균 자세는 두고 진폭만
    q = np.zeros((len(fr), 8))
    for k, (cs, ck) in enumerate(COLS):
        q[:, 2 * k] = np.radians(c["s_hip"] * fr[:, cs])
        q[:, 2 * k + 1] = np.radians(c["s_knee"] * fr[:, ck] + c["kappa"] * 90.0)
    return q


def foot_yz(q_hip, q_knee, L1=0.1, L2=0.1):
    t1, t2 = q_hip, q_hip + q_knee
    return np.stack([L1 * np.sin(t1) + L2 * np.sin(t2), -L1 * np.cos(t1) - L2 * np.cos(t2)], -1)


def convention():
    """서기 자세에서 발이 고관절 아래인지 + wkF 지지 구간에서 발이 뒤로 가는지로 규약 판별."""
    for conv in CONVENTIONS:
        up = to_robot([[30] * 8], conv)[0]
        f_up = foot_yz(up[0], up[1])
        q = to_robot(gait("wkF"), conv)
        res = []
        for k in range(4):
            f = foot_yz(q[:, 2 * k], q[:, 2 * k + 1])
            low = f[:, 1] <= np.percentile(f[:, 1], 40)     # 낮은 40 % = 지지로 봄
            dy = np.diff(f[:, 1 - 1])                         # y 변화
            res.append(float(np.mean(dy[low[:-1]])))
        print(f"{conv:9s} up 자세 발 (y,z)=({f_up[0]*1000:+.0f},{f_up[1]*1000:+.0f}) mm   "
              f"wkF 지지 구간 발 y 속도/프레임 [mm]: " + " ".join(f"{r*1000:+.2f}" for r in res))
    print("→ 전진이면 지지 구간에서 발이 뒤로(-) 가야 맞는 규약")


def build_gait_entry(q, rate):
    """sim.simulate 가 쓰는 형식: q, base(첫 프레임, 가장 낮은 바퀴가 바닥에 닿게)."""
    import mujoco, sim
    m, _ = sim.build_model({"joint_limit": 2.6})
    d = mujoco.MjData(m)
    d.qpos[:] = 0
    d.qpos[3] = 1
    for i, j in enumerate(sim.JOINTS):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = q[0][i]
    mujoco.mj_kinematics(m, d)
    zmin = min(d.xpos[m.body(f"{L}_wheel_link").id][2] for L in sim.LEGS)
    base = [0.0, 0.0, 0.0275 - zmin] + np.eye(3).reshape(-1).tolist()
    return dict(q=np.asarray(q).tolist(), base=[base], v_nom=0.0, w_nom=0.0, margin_min=0.0,
                foot_err_max=0.0, qd_max=float(np.abs(np.diff(q, axis=0)).max() * rate), seam=0.0)


CANDS = {"fwd": ["wkF", "trF", "crF", "bdF", "phF"], "bwd": ["bk"],
         "left": ["wkL", "trL", "crL", "vtL", "phL", "bkL"], "right": ["wkR", "trR", "crR", "vtR", "phR", "bkR"]}


def test(conv="knee_bwd", rates=(20, 30, 40), scales=(0.8, 1.0)):
    import sim
    conds = {k: {**v, "joint_limit": 2.6} for k, v in sim.CONDS.items()}
    models = {k: sim.build_model(c) for k, c in conds.items()}
    G = json.load(open(SRC))["gaits"]
    print(f"규약 {conv}.  값은 4 조건 평균 (v cm/s, w rad/s), 넘어짐 수.  관절 한계 ±149° 로 풀어서 시험")
    best = {}
    for cmd, names in CANDS.items():
        for nm in names:
            base_nm = nm[:-1] + "L" if nm.endswith("R") else nm
            if base_nm not in G:
                continue
            for rate in rates:
                for sc in scales:
                    q = to_robot(gait(nm), conv, sc)
                    entry = build_gait_entry(q, rate)
                    rs = [sim.simulate(m, c, entry, rate) for m, c in models.values()]
                    v = np.mean([r["v_fwd"] for r in rs])
                    lat = np.mean([r["v_lat"] for r in rs])
                    w = np.mean([r["w"] for r in rs])
                    falls = sum(r["fell"] for r in rs)
                    tilt = max(r["tilt_max"] for r in rs)
                    qd = entry["qd_max"]
                    print(f"{cmd:5s} {nm:4s} {rate:3d}Hz x{sc:.1f}  v {v*100:+6.2f}  lat {lat*100:+5.2f}  w {w:+.3f}  "
                          f"tilt {tilt:4.1f}°  qd {qd:5.1f}  falls {falls}")
                    key = {"fwd": v, "bwd": -v, "left": w, "right": -w}[cmd] - (10 if falls else 0)
                    if cmd not in best or key > best[cmd][0]:
                        best[cmd] = (key, nm, rate, sc)
    print("명령별 최고:", {k: v[1:] for k, v in best.items()})


OUT_RATE = 50  # 아두이노 재생 주기 (PCA9685 50 Hz)


def resample(q, r0, rate=OUT_RATE):
    """주기 궤적 q (N0 프레임 @ r0 Hz) → rate Hz 로 선형 보간 (주기 그대로)."""
    q = np.asarray(q, float)
    N0 = len(q)
    N = max(2, int(round(N0 / r0 * rate)))
    s = np.arange(N) * r0 / rate
    i0 = np.floor(s).astype(int) % N0
    a = (s - np.floor(s))[:, None]
    return (1 - a) * q[i0] + a * q[(i0 + 1) % N0]


def export(args):
    """예: fwd=wkF@30 bwd=bk@30 left=vtL@30 right=vtR@30 [scale=1.0] [out=...]  (이름@원래재생Hz[*배율])"""
    import sim
    kv = dict(a.split("=") for a in args)
    conv = kv.get("conv", "knee_bwd")
    res = dict(params=dict(source="OpenCat (MIT) " + json.load(open(SRC))["source"], **kv), rate=OUT_RATE,
               joint_order=sim.JOINTS, legs=sim.LEGS, commands={})
    for cmd in sim.CMDS:
        spec = kv[cmd]
        sc = float(spec.split("*")[1]) if "*" in spec else float(kv.get("scale", 1.0))
        nm, r0 = spec.split("*")[0].split("@")
        q = resample(to_robot(gait(nm), conv, sc), float(r0))
        e = build_gait_entry(q, OUT_RATE)
        e["source"] = spec
        res["commands"][cmd] = e
    out = kv.get("out", os.path.join(HERE, "out", "gaits.json"))
    json.dump(res, open(out, "w"))
    print("wrote", out, {c: len(r["q"]) for c, r in res["commands"].items()})


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "extract":
        extract(a[1], a[2])
    elif a[0] == "convention":
        convention()
    elif a[0] == "test":
        test(*(a[1:2] or []))
    elif a[0] == "export":
        export(a[1:])
