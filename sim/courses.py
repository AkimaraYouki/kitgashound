"""시험 코스 모음 — 같은 미션 제어기(mission.py)를 여러 상황에서 돌려 봄 (2026-11-25 사용자: "올라운드 되게").

  QUAD_ROBOT=robot_dynamic2 python3 courses.py                 # 모든 코스 → 결과 표 + out_<robot>/courses/<코스>.png
  QUAD_ROBOT=robot_dynamic2 python3 courses.py pop30 maze7     # 고른 코스만
  QUAD_ROBOT=robot_dynamic2 python3 mission.py --view --course pop30   # 무조코 창에서 보기

로봇은 (0, 0) 에서 +y 로 출발 (yaw 0), 오른쪽 = +x. 오른쪽 벽 면 x = 0.25 (오른쪽 초음파 목표 0.19 + 몸 중심까지 0.06).
벽 geom 이름 wall_*, 장애물 box_* (초음파·접촉 판정에 씀). 갑자기 나타나는 장애물 = mocap 상자 (처음엔 멀리, 조건이 되면 옮김).
"""
import math, os, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

WALL_T, WALL_H = 0.02, 0.30
FACE = 0.25                     # 오른쪽 벽 면 x (출발 때 몸 중심에서)
LEFT = -0.35                    # 왼쪽 벽 면 x (복도 폭 0.60)
SENSOR_FWD = 0.117              # 앞 초음파가 몸 중심보다 앞 [m]
ALLROUND = dict(inner_corner=True, wall_ends_max=None)    # 시험장 밖 코스: 안쪽 모서리에서 왼쪽으로, 벽 끝 수로 끝내지 않음


def seg(name, p, q, t=WALL_T, h=WALL_H):
    """p → q 선을 가운데로 하는 두께 t 벽 (어느 각도든)."""
    p, q = np.asarray(p, float), np.asarray(q, float)
    c, L = (p + q) / 2, float(np.linalg.norm(q - p))
    return dict(name=name, pos=[c[0], c[1], h / 2], half=[L / 2 + t / 2, t / 2, h / 2], yaw=math.atan2(q[1] - p[1], q[0] - p[0]))


def rect(name, x0, x1, y0, y1, h=WALL_H):
    return dict(name=name, pos=[(x0 + x1) / 2, (y0 + y1) / 2, h / 2], half=[(x1 - x0) / 2, (y1 - y0) / 2, h / 2], yaw=0.0)


def vwall(name, x_face, y0, y1, side=+1):
    """세로 벽, 면이 x_face (side +1 = 면이 −x 쪽을 봄 = 로봇 오른쪽 벽)."""
    xc = x_face + side * WALL_T / 2
    return seg(name, (xc, y0), (xc, y1))


def hwall(name, y_face, x0, x1, side=+1):
    yc = y_face + side * WALL_T / 2
    return seg(name, (x0, yc), (x1, yc))


def corridor_walls(y0=-0.6, y1=4.6, left=LEFT):
    return [vwall("wall_r", FACE, y0, y1, +1), vwall("wall_l", left, y0, y1, -1)]


def C(name, title, boxes, goal, start=(0.0, 0.0, 0.0), t_max=40.0, gas=None, doors=0, dyn=(), tune=None, what=""):
    return dict(name=name, title=title, boxes=boxes, goal=goal, start=start, t_max=t_max, gas=gas, doors=doors,
                dyn=list(dyn), tune=dict(ALLROUND, **(tune or {})), what=what)


def courses():
    out = {}
    # ---- 벽 거리 유지 ----
    for nm, st, wt in [("corridor", (0.0, 0.0, 0.0), "목표 거리에서 출발"),
                       ("corr_close", (0.08, 0.0, 0.0), "벽에 8 cm 붙어 출발 (오른쪽 11 cm)"),
                       ("corr_far", (-0.10, 0.0, 0.0), "벽에서 10 cm 떨어져 출발 (오른쪽 29 cm)"),
                       ("corr_yaw", (0.0, 0.0, math.radians(15)), "왼쪽으로 15° 비스듬히 출발"),
                       ("corr_yaw_r", (0.0, 0.0, math.radians(-15)), "오른쪽(벽 쪽)으로 15° 비스듬히 출발")]:
        out[nm] = C(nm, "직선 복도", corridor_walls(), ("y>", 4.0), start=st, t_max=25, what=wt)
    # ---- 문 홈 3 개 + 마지막 문 가스 ----
    b, ys = [], [(0.8, 1.5), (2.0, 2.7), (3.2, 3.9)]
    edges = [-0.6] + [v for y in ys for v in y] + [4.8]
    for i in range(0, len(edges), 2):
        b.append(vwall(f"wall_r{i}", FACE, edges[i], edges[i + 1]))
    for k, (a, c) in enumerate(ys):
        b += [vwall(f"wall_d{k}", FACE + 0.15, a, c), hwall(f"wall_da{k}", a, FACE, FACE + 0.15, -1), hwall(f"wall_db{k}", c, FACE, FACE + 0.15, +1)]
    b.append(vwall("wall_l", LEFT, -0.6, 4.8, -1))
    out["doors"] = C("doors", "문 홈 3 개", b, ("alert",), gas=(FACE + 0.10, 3.55, 0.0, 4000.0), doors=3, t_max=60,
                     what="깊이 15 cm·폭 70 cm 문 홈 3 개, 셋째 문에 가스")
    # ---- 바깥 모서리 (오른쪽으로 꺾임) / 안쪽 모서리 (앞이 막혀 왼쪽) ----
    out["outer"] = C("outer", "바깥 모서리", [vwall("wall_r", FACE, -0.6, 1.5), hwall("wall_r2", 1.5, FACE, 2.8, -1),
                                            vwall("wall_l", LEFT, -0.6, 2.1, -1), hwall("wall_t", 2.1, LEFT, 2.8, +1)],
                     ("x>", 2.0), t_max=40, what="오른쪽 벽이 끝나고 오른쪽으로 꺾임")
    out["inner"] = C("inner", "안쪽 모서리", [vwall("wall_r", FACE, -0.6, 2.1), hwall("wall_f", 2.1, -2.4, FACE, +1),
                                            vwall("wall_l", LEFT, -0.6, 1.5, -1), hwall("wall_b", 1.5, -2.4, LEFT, -1)],
                     ("x<", -1.6), t_max=40, what="앞이 벽으로 막히고 왼쪽으로 꺾임")
    # ---- 비스듬한 벽 · 좁은 복도 ----
    for nm, sgn, wt in [("angled_out", +1, "오른쪽 벽이 15° 로 멀어짐"), ("angled_in", -1, "오른쪽 벽이 15° 로 다가옴")]:
        dx = sgn * 2.0 * math.tan(math.radians(15))
        xc = FACE + WALL_T / 2
        out[nm] = C(nm, "비스듬한 벽", [seg("wall_r1", (xc, -0.6), (xc, 1.0)), seg("wall_r2", (xc, 1.0), (xc + dx, 3.0)),
                                       seg("wall_r3", (xc + dx, 3.0), (xc + dx, 5.5)), vwall("wall_l", LEFT - (0.25 if sgn < 0 else 0), -0.6, 5.5, -1)],
                    ("y>", 4.8), t_max=35, what=wt)
    out["narrow"] = C("narrow", "좁은 복도", corridor_walls(left=-0.15), ("y>", 4.0), t_max=30, what="복도 폭 0.40 m (로봇 폭 약 0.2)")
    # ---- 장애물 ----
    out["box_free"] = C("box_free", "복도 가운데 상자", corridor_walls(y1=5.0) + [rect("box_a", -0.10, 0.10, 1.6, 1.8)],
                        ("y>", 4.2), t_max=45, what="벽에서 15 cm 떨어진 20 cm 상자 (진로 위)")
    out["box_wall"] = C("box_wall", "벽에 붙은 상자", corridor_walls(y1=5.0) + [rect("box_a", 0.0, FACE, 1.6, 1.9)],
                        ("y>", 4.2), t_max=45, what="오른쪽 벽에 붙은 25 × 30 cm 상자")
    # ---- 갑자기 나타나는 장애물 ----
    for d in (0.20, 0.30, 0.45):
        nm = f"pop{int(d * 100)}"
        out[nm] = C(nm, "갑자기 나타남", corridor_walls(y1=5.0), ("y>", 4.2), t_max=45,
                    dyn=[dict(kind="pop", at_y=1.0, gap=d, half=[0.10, 0.10, 0.10])],
                    what=f"y 1.0 m 를 지나는 순간 앞 초음파 {d * 100:.0f} cm 앞에 20 cm 상자가 생김")
    out["slide"] = C("slide", "옆에서 들어옴", corridor_walls(y1=5.0), ("y>", 4.2), t_max=45,
                     dyn=[dict(kind="slide", y=2.0, trig=0.6, x0=LEFT - 0.25, x1=0.0, v=0.4, half=[0.10, 0.10, 0.10])],
                     what="로봇이 0.6 m 앞까지 오면 상자가 왼쪽 벽 밖에서 0.4 m/s 로 진로에 미끄러져 들어옴")
    # ---- 미로 ----
    import maze as MZ
    for sd in (7, 3, 11):
        mz = MZ.generate(seed=sd)
        bx = [dict(name=n, pos=list(p), half=list(h), yaw=0.0) for n, p, h in MZ.segments(mz)]
        gx, gy = MZ.exit_point(mz)
        out[f"maze{sd}"] = C(f"maze{sd}", f"미로 (씨앗 {sd})", bx, ("alert_or_y>", (mz["rows"] - 0.4) * MZ.CELL), start=(0.0, -0.05, 0.0),
                             gas=(gx, gy, 0.0, 2000.0), t_max=150, what="5 × 4 칸 (0.5 m), 오른손 법칙, 출구 밖 가스")
    return out


def add_to_spec(spec, W):
    import mujoco
    for bx in W["boxes"]:
        g = spec.worldbody.add_geom()
        g.name, g.type = bx["name"], mujoco.mjtGeom.mjGEOM_BOX
        g.pos, g.size = bx["pos"], bx["half"]
        if bx.get("yaw"):
            q = np.zeros(4)
            mujoco.mju_axisAngle2Quat(q, np.array([0, 0, 1.0]), bx["yaw"])
            g.quat = q
        g.rgba = [0.55, 0.42, 0.30, 1] if bx["name"].startswith("box") else [0.82, 0.83, 0.86, 1]
    for i, dy in enumerate(W.get("dyn", [])):
        b = spec.worldbody.add_body()
        b.name, b.mocap, b.pos = f"dyn{i}", True, [30.0 + i, 30.0, dy["half"][2]]
        g = b.add_geom()
        g.name, g.type, g.size = f"box_dyn{i}", mujoco.mjtGeom.mjGEOM_BOX, dy["half"]
        g.rgba = [0.85, 0.25, 0.20, 1]
    gas = W.get("gas")
    if gas is not None:
        v = spec.worldbody.add_geom()
        v.name, v.type, v.size, v.pos = "vis_gas", mujoco.mjtGeom.mjGEOM_CYLINDER, [0.07, 0.003, 0], [gas[0], gas[1], 0.003]
        v.rgba, v.contype, v.conaffinity = [0.95, 0.55, 0.15, 1], 0, 0


class Dyn:
    """갑자기 나타나는 / 미끄러져 들어오는 장애물 (mocap). step(t, dt, 몸 xy, yaw) → 옮길 위치 목록."""

    def __init__(self, W):
        self.D = [dict(dy, state="wait", t0=None, pos=None) for dy in W.get("dyn", [])]

    def step(self, t, dt, xy, yaw):
        fwd = np.array([-math.sin(yaw), math.cos(yaw)])
        out = []
        for i, dy in enumerate(self.D):
            if dy["kind"] == "pop" and dy["state"] == "wait" and xy[1] > dy["at_y"]:
                c = np.asarray(xy) + fwd * (SENSOR_FWD + dy["gap"] + dy["half"][1])
                dy["pos"], dy["state"], dy["t0"] = [c[0], c[1], dy["half"][2]], "on", t
            elif dy["kind"] == "slide":
                if dy["state"] == "wait" and dy["y"] - xy[1] < dy["trig"]:
                    dy["state"], dy["t0"], dy["x"] = "move", t, dy["x0"]
                if dy["state"] == "move":
                    dy["x"] = min(dy["x1"], dy["x"] + dy["v"] * dt)
                    dy["pos"] = [dy["x"], dy["y"], dy["half"][2]]
            out.append(dy["pos"])
        return out


def reached(W, xy, ctl):
    g = W["goal"]
    if g[0] == "y>":
        return xy[1] > g[1]
    if g[0] == "x>":
        return xy[0] > g[1]
    if g[0] == "x<":
        return xy[0] < g[1]
    if g[0] == "alert":
        return ctl.state == "ALERT"
    if g[0] == "alert_or_y>":
        return ctl.state == "ALERT" or xy[1] > g[1]
    return False


def evaluate(name, seed=0, video=False):
    import mission as MS
    W = courses()[name]
    res, log, frames, A = MS.run(noise=True, seed=seed, t_max=W["t_max"], world=W, video=video)
    xy = np.array([[e["x"], e["y"]] for e in log])
    R = [e["us"]["right"] for e in log if e["state"] == "FOLLOW" and e["us"]["right"] is not None and e["side"] == "wall"]
    err = np.abs(np.array(R) - MS.TUNE["d_ref"]) * 100 if R else np.array([np.nan])
    ok = res.get("goal", False) and (W["doors"] == 0 or res["doors_n"] == W["doors"])
    return dict(name=name, title=W["title"], what=W["what"], ok=bool(ok), goal=res.get("goal", False), state=res["state"],
                time=res["time_s"], contacts=res["contacts"], tilt=res["tilt_max"], doors=res["doors_n"], doors_want=W["doors"],
                wall_err_mean=float(np.nanmean(err)), wall_err_p95=float(np.nanpercentile(err, 95)) if R else float("nan"),
                events=[e[1] for e in res["events"]], res=res, log=log, frames=frames, W=W)


def plot(r, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    W, log = r["W"], r["log"]
    fig, ax = plt.subplots(figsize=(5.2, 5.2))
    for bx in W["boxes"]:
        c, h, a = np.array(bx["pos"][:2]), np.array(bx["half"][:2]), bx.get("yaw", 0.0)
        Rm = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        P = [c + Rm @ np.array([sx * h[0], sy * h[1]]) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        ax.add_patch(Polygon(P, closed=True, fc="#8a6a4a" if bx["name"].startswith("box") else "#56636b", ec="none"))
    for p in r["res"].get("dyn_pos", []):
        if p is not None:
            ax.add_patch(Polygon([(p[0] - 0.1, p[1] - 0.1), (p[0] + 0.1, p[1] - 0.1), (p[0] + 0.1, p[1] + 0.1), (p[0] - 0.1, p[1] + 0.1)],
                                 closed=True, fc="#d9452f", ec="none"))
    xy = np.array([[e["x"], e["y"]] for e in log])
    t = np.array([e["t"] for e in log])
    sc = ax.scatter(xy[:, 0], xy[:, 1], c=t, s=3, cmap="viridis")
    ax.plot(xy[0, 0], xy[0, 1], "o", color="#1d6b86")
    if W.get("gas"):
        ax.plot(W["gas"][0], W["gas"][1], "*", color="#e0812b", ms=14)
    ax.set_aspect("equal")
    ax.set_title(f"{r['name']} — {'성공' if r['ok'] else '실패'} {r['time']:.0f} s, 접촉 {r['contacts']}", fontsize=10)
    allp = np.vstack([xy] + [np.array(bx["pos"][:2])[None] for bx in W["boxes"]])
    lo, hi = allp.min(0) - 0.4, allp.max(0) + 0.4
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1])
    fig.colorbar(sc, ax=ax, shrink=0.7, label="s")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    import sim
    names = sys.argv[1:] or list(courses())
    od = os.path.join(sim.OUT, "courses")
    os.makedirs(od, exist_ok=True)
    rows = []
    for n in names:
        r = evaluate(n)
        plot(r, os.path.join(od, f"{n}.png"))
        rows.append(r)
        print(f"[{n:11s}] {'성공' if r['ok'] else '실패'} {r['state']:9s} {r['time']:5.1f} s 접촉 {r['contacts']} 기울기 {r['tilt']:4.1f}° "
              f"문 {r['doors']}/{r['doors_want']} 벽 거리 오차 평균 {r['wall_err_mean']:.1f} cm (95% {r['wall_err_p95']:.1f}) | "
              + " ".join(e for e in r["events"] if e not in ("DOOR_STOP",))[:150], flush=True)


if __name__ == "__main__":
    main()
