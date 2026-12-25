"""시험장 (hallway2.stp) → MuJoCo 장면. 좌표 = 시뮬 (x 동, y 북, z 위) [m], arena/extract_hallway.py 가 만든 hallway2.json 사용.

  python3 arena.py       → out_<robot>/arena_plan.png (평면도 + 출발 자세)
벽: 높이 150 mm 단면 다각형을 5 mm 격자로 채워 직사각형 상자로 분해 (문 홈 = 벽면이 150–170 mm 들어간 곳).
험지: 30 / 50 / 70 mm 세 층, 층마다 볼록 기둥 (윗층은 약 10° 돌아간 사각형). 상자: 300 mm 정육면체 (속은 무시).
geom 이름: wall_*, step_* (IR 반사율 'step'), box.  시뮬 벽 높이는 WALL_H (영상용, 실제 1.5 m).
"""
import json, math, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "arena", "hallway2.json")
GRID = 0.005          # m  벽 분해 격자
WALL_H = 0.50         # m  시뮬 벽 높이 (센서 0.1–0.25 m, 위에서 보는 영상이 가리지 않게)


def load():
    return json.load(open(SRC))


def _simplify(loop, tol=1e-4):
    """이산화된 다각형 → 꼭짓점만 (일직선 점 제거)."""
    P = np.array(loop)
    keep = []
    n = len(P)
    for i in range(n):
        a, b, c = P[i - 1], P[i], P[(i + 1) % n]
        cr = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        if abs(cr) > tol * max(np.linalg.norm(b - a) * np.linalg.norm(c - b), 1e-12) ** 0.5 and np.linalg.norm(b - a) > 1e-6:
            keep.append(b)
    return np.array(keep)


def wall_boxes(A):
    """벽 다각형 → 축 정렬 직사각형 [(x0, x1, y0, y1)] (격자 채움 + 행 묶기)."""
    from matplotlib.path import Path
    loop = np.array(A["wall"]["loops"][0])
    path = Path(loop)
    x0, y0 = loop.min(0) - GRID
    x1, y1 = loop.max(0) + GRID
    xs = np.arange(x0, x1, GRID) + GRID / 2
    ys = np.arange(y0, y1, GRID) + GRID / 2
    X, Y = np.meshgrid(xs, ys)
    inside = path.contains_points(np.c_[X.ravel(), Y.ravel()]).reshape(X.shape)
    # 행마다 연속 구간 → 같은 구간이 이어지는 행끼리 합침
    runs_prev, rects = {}, []
    for j in range(len(ys)):
        row = inside[j]
        runs = []
        i = 0
        while i < len(xs):
            if row[i]:
                k = i
                while k + 1 < len(xs) and row[k + 1]:
                    k += 1
                runs.append((i, k))
                i = k + 1
            else:
                i += 1
        cur = {}
        for r in runs:
            if r in runs_prev:
                cur[r] = runs_prev[r]
            else:
                cur[r] = j
        for r, js in runs_prev.items():
            if r not in cur:
                rects.append((xs[r[0]] - GRID / 2, xs[r[1]] + GRID / 2, ys[js] - GRID / 2, ys[j - 1] + GRID / 2))
        runs_prev = cur
    for r, js in runs_prev.items():
        rects.append((xs[r[0]] - GRID / 2, xs[r[1]] + GRID / 2, ys[js] - GRID / 2, ys[len(ys) - 1] + GRID / 2))
    return rects


def prisms(A):
    """험지 층·상자 → [(이름, 꼭짓점 xy (N,2), z0, z1)]."""
    out = []
    for k, t in enumerate(A["terrain"]):
        out.append((f"step_{k}", _simplify(t["loops"][0]), t["z0"], t["z1"]))
    outer = max(A["box"]["loops"], key=lambda l: abs(np.ptp(np.array(l)[:, 0]) * np.ptp(np.array(l)[:, 1])))
    out.append(("box", _simplify(outer), 0.0, A["box"]["height"]))
    return out


def add_to_spec(spec, A=None, gas=None):
    import mujoco
    A = A or load()
    for i, (x0, x1, y0, y1) in enumerate(wall_boxes(A)):
        g = spec.worldbody.add_geom()
        g.name, g.type = f"wall_{i}", mujoco.mjtGeom.mjGEOM_BOX
        g.pos, g.size = [(x0 + x1) / 2, (y0 + y1) / 2, WALL_H / 2], [(x1 - x0) / 2, (y1 - y0) / 2, WALL_H / 2]
        g.rgba = [0.82, 0.83, 0.86, 1]
    for name, P, z0, z1 in prisms(A):
        mesh = spec.add_mesh()
        mesh.name = "m_" + name
        mesh.uservert = np.concatenate([np.c_[P, np.full(len(P), z0)], np.c_[P, np.full(len(P), z1)]]).ravel().tolist()
        g = spec.worldbody.add_geom()
        g.name, g.type, g.meshname = name, mujoco.mjtGeom.mjGEOM_MESH, "m_" + name
        g.rgba = [0.62, 0.56, 0.48, 1] if name.startswith("step") else [0.55, 0.42, 0.30, 1]
    if gas is not None:
        v = spec.worldbody.add_geom()
        v.name, v.type, v.size, v.pos = "vis_gas", mujoco.mjtGeom.mjGEOM_CYLINDER, [0.07, 0.003, 0], [gas[0], gas[1], 0.003]
        v.rgba, v.contype, v.conaffinity = [0.95, 0.55, 0.15, 1], 0, 0


def doors(A=None, min_depth=0.10):
    """문 홈 위치 (벽면이 min_depth 이상 들어간 구간) — 시험·그림용 정답. [(이름, 가운데 xy, 폭, 깊이)]."""
    A = A or load()
    P = _simplify(A["wall"]["loops"][0])
    out = []
    # 가로 벽 바깥면 (y 가 가장 큰 쪽) 과 세로 벽 바깥면 (x 가 가장 큰 쪽) 기준
    ymax, xmax = P[:, 1].max(), P[:, 0].max()
    for a, b in zip(P, np.roll(P, -1, axis=0)):
        if abs(a[1] - b[1]) < 1e-6 and ymax - a[1] > min_depth and ymax - a[1] < 0.3 and abs(a[0] - b[0]) > 0.3:
            out.append(("H", np.array([(a[0] + b[0]) / 2, a[1]]), abs(a[0] - b[0]), ymax - a[1]))
        if abs(a[0] - b[0]) < 1e-6 and xmax - a[0] > min_depth and xmax - a[0] < 0.3 and abs(a[1] - b[1]) > 0.3:
            out.append(("V", np.array([a[0], (a[1] + b[1]) / 2]), abs(a[1] - b[1]), xmax - a[0]))
    return out


def plot(path, extra=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Polygon
    plt.rcParams["font.family"] = ["Noto Sans CJK KR", "Noto Sans CJK JP", "DejaVu Sans"]
    A = load()
    fig, ax = plt.subplots(figsize=(9, 10))
    for x0, x1, y0, y1 in wall_boxes(A):
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="#14182B", lw=0))
    for name, P, z0, z1 in prisms(A):
        ax.add_patch(Polygon(P, closed=True, fc=("#EB6834" if name == "box" else "#0DA7B0"), alpha=0.25 + 0.2 * z1 / 0.07 if name != "box" else 0.6,
                             ec="#333", lw=0.6))
    for k, (side, c, w, dep) in enumerate(doors(A)):
        ax.annotate(f"문 {k + 1}\n폭 {w * 1000:.0f}, 깊이 {dep * 1000:.0f} mm", c, fontsize=8, ha="center", va="center", color="#1F2BE0")
    if extra:
        extra(ax)
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.grid(color="#ECEEF1")
    ax.set_xlabel("x 동 (m)")
    ax.set_ylabel("y 북 (m)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)


if __name__ == "__main__":
    os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
    import sys
    sys.path.insert(0, HERE)
    import sim
    A = load()
    rb = wall_boxes(A)
    print("벽 상자", len(rb), "개, 험지·상자", [(n, len(P), z0, z1) for n, P, z0, z1 in prisms(A)])
    for k, (side, c, w, dep) in enumerate(doors(A)):
        print(f"문 {k + 1} ({'가로' if side == 'H' else '세로'} 벽): 가운데 ({c[0]:.3f}, {c[1]:.3f}) m, 폭 {w * 1000:.0f} mm, 깊이 {dep * 1000:.0f} mm")
    m, c = sim.build_model({"wheel_drive": True}, edit=lambda s: add_to_spec(s, A))
    print("MuJoCo 컴파일 OK, geom", m.ngeom)
    plot(os.path.join(sim.OUT, "arena_plan.png"))
    print("평면도", os.path.join(sim.OUT, "arena_plan.png"))
