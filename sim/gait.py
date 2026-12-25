"""placo 보행 루프 생성기 — 아두이노가 반복 재생할 4방향 crawl 루프 (전진·후진·좌회전·우회전).

  ~/.placo-env/bin/python gait.py              # TUNE 값으로 out/gaits.json 생성 + 요약
  ~/.placo-env/bin/python gait.py --view       # meshcat 미리보기 (몸통 기준, 러닝머신 시점)
  ~/.placo-env/bin/python gait.py --batch in.json --out res.json   # optimize.py 가 부름

좌표: 앞 = +y (초음파 센서 쪽), 위 = +z, 오른쪽 = +x.  다리: FL FR BL BR.
관절축이 전부 x 라서 다리는 앞뒤로만 움직인다 → 옆걸음 불가, 회전은 좌우 다리를 반대로 미는 탱크식.

루프 한 주기 = 다리 4개가 순서대로 한 번씩 스윙.  스윙 중인 다리 말고 세 발이 지지 삼각형을 만들고,
그 삼각형 안 여유가 가장 큰 앞뒤 위치로 무게중심을 미리 옮긴 뒤 다리를 든다 (네 발 지지 구간에서 이동).
placo KinematicsSolver 가 발 위치 · 무게중심 · 몸통 수평을 한 번에 풀어 8 개 서보 각도를 낸다.
"""
import argparse, json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "robot", "robot.urdf")

# ============================== TUNE (단위·의미) ==============================
# 값 = optimize.py 2026-11-16 결과 (TPE 320 + CMA-ES 640, J 2.04 → 0.354). margin_target 만 아래 메모 참고.
TUNE = dict(
    period=1.479,         # s    루프 한 주기 (다리 4 번 스윙). 50 Hz 프레임 수로 반올림됨
    duty=0.841,           # -    다리별 지지 비율. >0.75 여야 네 발 지지(무게중심 이동) 구간이 생김
    step_height=0.017,    # m    스윙 꼭짓점 높이 (바퀴 바닥 기준)
    body_height=0.155,    # m    고관절 축 ~ 바퀴 중심 수직 거리 (다리 다 펴면 0.200, 무릎 한계로 >=0.145)
    foot_y0=-0.019,       # m    발 기준 위치의 앞뒤 오프셋 (+ 앞)
    margin_target=0.0042, # m    다리 들 때 무게중심이 지지 삼각형 안쪽으로 확보할 여유 (클수록 몸통을 많이 흔듦)
    stride_fwd=0.0351,    # m    전진 보폭 (지지 구간 동안 발이 몸통 대비 미끄러지는 길이)
    stride_bwd=0.0365,    # m    후진 보폭
    stride_turn=0.0734,   # m    회전 보폭 (왼쪽 다리와 오른쪽 다리가 반대로) — 탐색 상한 0.075 근처
    sequence="FL,FR,BL,BR",  #  스윙 순서 (앞 둘 → 뒤 둘: 무게중심 앞뒤 이동이 주기당 2 번뿐)
    knees="bwd",          # -    무릎 꺾임: fwd(전부 앞) bwd(전부 뒤) in(안쪽 ><) out(바깥 <>)
    rate=50,              # Hz   테이블/서보 갱신 주기 (아두이노)
    ik_iters=4,           # -    프레임당 IK 반복
)
# ============================================================================

LEGS = ["FL", "FR", "BL", "BR"]
CMDS = ["fwd", "bwd", "left", "right"]
JOINTS = [f"{L}_{j}" for L in LEGS for j in ("hip", "knee")]
WHEEL_R = 0.0275
THIGH = SHIN = 0.100


def direction(cmd, leg):
    """그 다리 위치에서 몸통이 움직이길 원하는 앞뒤 방향 (+1 앞)."""
    right = leg[1] == "R"
    return {"fwd": 1, "bwd": -1, "left": 1 if right else -1, "right": -1 if right else 1}[cmd]


def stride(p, cmd):
    return {"fwd": p["stride_fwd"], "bwd": p["stride_bwd"]}.get(cmd, p["stride_turn"])


def knee_dir(p, leg):
    front = leg[0] == "F"
    return {"fwd": 1, "bwd": -1, "in": -1 if front else 1, "out": 1 if front else -1}[p["knees"]]


def smooth(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * t * (10 - 15 * t + 6 * t * t)


def poly_margin(P, q):
    """볼록 다각형 P (n,2) 안쪽 여유 [m]. 바깥이면 음수.  q (m,2) 여러 점 한꺼번에."""
    P = np.asarray(P, float)
    c = P.mean(0)
    P = P[np.argsort(np.arctan2(P[:, 1] - c[1], P[:, 0] - c[0]))]
    q = np.atleast_2d(q)
    m = np.full(len(q), np.inf)
    for i in range(len(P)):
        a, b = P[i], P[(i + 1) % len(P)]
        e = b - a
        n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        m = np.minimum(m, (q - a) @ n)
    return m


class Gait:
    def __init__(self, robot):
        import placo
        self.placo = placo
        self.robot = robot
        robot.reset()  # placo 초기 q 에 바퀴 (cos,sin)=(0,0) 이 섞여 있어 QP 가 깨짐 → neutral
        self._wheels_unit()
        robot.set_T_world_frame("base_link", np.eye(4))
        for j in JOINTS:  # 바퀴(continuous)는 (cos,sin) 2 칸이라 set_joint 하면 안 됨
            robot.set_joint(j, 0.0)
        robot.update_kinematics()
        self.hip = {L: robot.get_T_world_frame(f"{L}_thigh")[:3, 3].copy() for L in LEGS}
        self.wheel = {L: robot.get_T_world_frame(f"{L}_wheel_link")[:3, 3].copy() for L in LEGS}

    def _wheels_unit(self):
        q = self.robot.state.q.copy()
        for L in LEGS:
            i = self.robot.get_joint_offset(f"{L}_wheel")
            q[i:i + 2] = (1.0, 0.0)
        self.robot.state.q = q

    # ---------------- 발 궤적 (몸통 기준 프레임, 지면 z=0) ----------------
    def feet(self, p, cmd, t):
        T, beta = p["_T"], p["duty"]
        sig = 1.0 - beta
        seq = p["sequence"].split(",")
        d0 = stride(p, cmd)
        out = {}
        for L in LEGS:
            u = (t / T - seq.index(L) / 4.0) % 1.0
            d = direction(cmd, L) * d0
            yc = self.hip[L][1] + p["foot_y0"]
            x = self.wheel[L][0]
            if u < sig:  # 스윙: 최소저크 앞뒤 + 꼭짓점 step_height
                tau = u / sig
                s = smooth(tau)
                y = (yc - d / 2) + d * s
                z = WHEEL_R + 64.0 * p["step_height"] * tau ** 3 * (1 - tau) ** 3
                out[L] = (np.array([x, y, z]), False)
            else:        # 지지: 몸통 대비 일정 속도로 뒤로(명령 방향 반대)
                pr = (u - sig) / beta
                out[L] = (np.array([x, yc + d * (0.5 - pr), WHEEL_R]), True)
        return out

    # ---------------- 무게중심 계획 ----------------
    def com_plan(self, p, cmd, com_xy):
        T, sig = p["_T"], 1.0 - p["duty"]
        seq = p["sequence"].split(",")
        com_x, y_ref = float(com_xy[0]), float(com_xy[1])
        yk, mstar = [], []
        for k, L in enumerate(seq):
            ts = np.linspace(k / 4 * T, (k / 4 + sig) * T, 7)
            polys = []
            for t in ts:
                f = self.feet(p, cmd, t + 1e-9)
                polys.append([f[M][0][:2] for M in LEGS if M != L])
            ys_all = [pt[1] for poly in polys for pt in poly]
            ys = np.linspace(min(ys_all), max(ys_all), 401)
            q = np.stack([np.full_like(ys, com_x), ys], 1)
            m = np.min([poly_margin(poly, q) for poly in polys], axis=0)
            ok = m >= p["margin_target"]
            # 목표 여유를 만족하는 점 중 지금 무게중심에서 가장 가까운 곳 (다리가 무거워 몸통은 ~2 배 움직임)
            i = int(np.argmin(np.where(ok, np.abs(ys - y_ref), np.inf))) if ok.any() else int(np.argmax(m))
            yk.append(ys[i])
            mstar.append(m[i])

        def com_y(t):
            tm = t % T
            k = min(int(tm // (T / 4)), 3)
            tl = tm - k * T / 4
            if tl < sig * T:
                return yk[k]
            tau = (tl - sig * T) / ((0.25 - sig) * T)
            return yk[k] + (yk[(k + 1) % 4] - yk[k]) * smooth(tau)

        return com_y, mstar

    # ---------------- 한 명령의 루프 ----------------
    def run(self, p, cmd):
        placo, robot = self.placo, self.robot
        p = dict(p)
        N = int(round(p["period"] * p["rate"]))
        p["_T"] = N / p["rate"]
        T = p["_T"]
        z_base = WHEEL_R + p["body_height"] - self.hip["FL"][2]

        solver = placo.KinematicsSolver(robot)
        solver.mask_fbase(False)
        solver.enable_joint_limits(True)
        for L in LEGS:
            solver.mask_dof(f"{L}_wheel")
        ft = {}
        for L in LEGS:
            ft[L] = solver.add_position_task(f"{L}_wheel_link", np.zeros(3))
            ft[L].configure(f"{L}_foot", "soft", 1000.0)
        com = solver.add_com_task(np.zeros(3))
        com.mask.set_axises("y")
        com.configure("com", "soft", 100.0)
        ori = solver.add_orientation_task("base_link", np.eye(3))
        ori.configure("base_ori", "soft", 10.0)
        base = solver.add_position_task("base_link", np.array([0.0, 0.0, z_base]))
        base.mask.set_axises("xz")
        base.configure("base_pos", "soft", 10.0)
        solver.add_regularization_task(1e-5)

        # 초기 자세: 무릎 꺾임 방향을 여기서 고른다 (IK 는 가까운 해를 따라감)
        Tb = np.eye(4)
        Tb[2, 3] = z_base
        robot.set_T_world_frame("base_link", Tb)
        a = math.acos(min(p["body_height"] / (THIGH + SHIN), 0.999))
        for L in LEGS:
            kd = knee_dir(p, L)
            robot.set_joint(f"{L}_hip", kd * a)
            robot.set_joint(f"{L}_knee", -2 * kd * a)
        self._wheels_unit()
        robot.update_kinematics()
        com_y, mstar = self.com_plan(p, cmd, robot.com_world()[:2])

        def set_targets(t):
            f = self.feet(p, cmd, t)
            for L in LEGS:
                ft[L].target_world = f[L][0]
            com.target_world = np.array([0.0, com_y(t), 0.0])
            return f

        set_targets(0.0)
        for _ in range(300):
            solver.solve(True)
            robot.update_kinematics()

        rec = dict(q=[], base=[], com=[], stance=[], margin=[], foot_err=[], feet=[])
        seam = float("nan")
        for cyc in range(2):
            for n in range(N + (1 if cyc == 1 else 0)):
                t = n / p["rate"]
                f = set_targets(t)
                for _ in range(p["ik_iters"]):
                    solver.solve(True)
                    robot.update_kinematics()
                if cyc == 0:
                    continue
                q = [robot.get_joint(j) for j in JOINTS]
                if n == N:  # 루프 이음새 확인용
                    seam = float(np.max(np.abs(np.array(q) - np.array(rec["q"][0]))))
                    break
                Tb = robot.get_T_world_frame("base_link")
                c = robot.com_world()
                wpos = {L: robot.get_T_world_frame(f"{L}_wheel_link")[:3, 3] for L in LEGS}
                sup = [wpos[L][:2] for L in LEGS if f[L][1]]
                rec["q"].append(q)
                rec["base"].append(Tb[:3, 3].tolist() + Tb[:3, :3].reshape(-1).tolist())
                rec["com"].append(c.tolist())
                rec["stance"].append([bool(f[L][1]) for L in LEGS])
                rec["margin"].append(float(poly_margin(sup, c[:2])[0]) if len(sup) >= 3 else -1.0)
                rec["foot_err"].append(max(float(np.linalg.norm(wpos[L] - f[L][0])) for L in LEGS))
                rec["feet"].append([f[L][0].tolist() for L in LEGS])

        Q = np.array(rec["q"])
        dq = np.diff(np.vstack([Q, Q[:1]]), axis=0) * p["rate"]
        lim = 1.5708
        v_nom = stride(p, cmd) / (p["duty"] * T)
        track = np.mean([abs(self.wheel[L][0]) for L in LEGS])
        out = dict(
            q=rec["q"], base=rec["base"], com=rec["com"], stance=rec["stance"], margin=rec["margin"],
            feet=rec["feet"],
            margin_min=float(min(rec["margin"])), margin_plan=[float(m) for m in mstar],
            foot_err_max=float(max(rec["foot_err"])), qd_max=float(np.abs(dq).max()),
            seam=seam, limit_hit=bool(np.any(np.abs(Q) > lim - 1e-3)),
            v_nom=float(v_nom) if cmd in ("fwd", "bwd") else 0.0,
            w_nom=float(v_nom / track) if cmd in ("left", "right") else 0.0,
        )
        return out


def make_robot():
    import placo
    return placo.RobotWrapper(URDF, placo.Flags.ignore_collisions)


def generate(params, gait=None):
    p = dict(TUNE)
    p.update(params or {})
    gait = gait or Gait(make_robot())
    res = dict(params=p, rate=p["rate"], joint_order=JOINTS, legs=LEGS, commands={})
    for cmd in CMDS:
        res["commands"][cmd] = gait.run(p, cmd)
    res["period_actual"] = int(round(p["period"] * p["rate"])) / p["rate"]
    return res


def summary(res):
    print(f"{'cmd':6s} {'v_nom':>7s} {'w_nom':>7s} {'margin_min':>10s} {'foot_err':>9s} {'qd_max':>7s} {'seam':>6s} limit")
    for cmd, r in res["commands"].items():
        print(f"{cmd:6s} {r['v_nom']*100:6.2f}c {r['w_nom']:7.3f} {r['margin_min']*1000:8.1f}mm "
              f"{r['foot_err_max']*1000:7.2f}mm {r['qd_max']:7.2f} {r['seam']:6.3f} {r['limit_hit']}")


# ---------------- 배치 (optimize.py) ----------------
_G = None


def _init():
    global _G
    _G = Gait(make_robot())


def _job(args):
    i, params = args
    try:
        return i, generate(params, _G)
    except Exception as e:  # 실패한 후보는 최적화기에서 큰 비용
        return i, {"error": repr(e)}


def batch(inp, out, workers):
    from multiprocessing import Pool
    jobs = list(enumerate(json.load(open(inp))))
    with Pool(min(workers, len(jobs)), initializer=_init) as pool:
        res = dict(pool.imap_unordered(_job, jobs))
    json.dump([res[i] for i in range(len(jobs))], open(out, "w"))


def view(res):
    import time
    from placo_utils.visualization import robot_viz, point_viz
    robot = make_robot()
    viz = robot_viz(robot)
    print("meshcat:", viz.viewer.url(), flush=True)
    rate = res["rate"]
    while True:
        for cmd in CMDS:
            r = res["commands"][cmd]
            print("cmd", cmd, flush=True)
            for _ in range(3):
                for n in range(len(r["q"])):
                    b = np.array(r["base"][n])
                    Tb = np.eye(4)
                    Tb[:3, 3] = b[:3]
                    Tb[:3, :3] = b[3:].reshape(3, 3)
                    robot.set_T_world_frame("base_link", Tb)
                    for j, v in zip(JOINTS, r["q"][n]):
                        robot.set_joint(j, v)
                    robot.update_kinematics()
                    viz.display(robot.state.q)
                    c = np.array(r["com"][n])
                    point_viz("com", np.array([c[0], c[1], 0.0]), radius=0.008, color=0xFF0000)
                    time.sleep(1.0 / rate)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--params", help="TUNE 덮어쓸 json")
    ap.add_argument("--out", default=os.path.join(HERE, "out", "gaits.json"))
    ap.add_argument("--batch")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--view", action="store_true")
    a = ap.parse_args()
    if a.batch:
        return batch(a.batch, a.out, a.workers)
    params = json.load(open(a.params)) if a.params else {}
    res = generate(params)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump(res, open(a.out, "w"))
    summary(res)
    print("wrote", a.out)
    if a.view:
        view(res)


if __name__ == "__main__":
    main()
