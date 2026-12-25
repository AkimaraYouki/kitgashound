"""앱 3D 화면용 로봇 모델 만들기: robot_dynamic4 URDF → app/src/main/assets/robot.bin + robot.json
  메시는 링크 좌표로 옮겨 정점 묶기 (격자 CELL m) 로 줄이고, 삼각형마다 평면 법선 (CAD 라 모서리가 또렷하게).
  robot.bin: 링크 순서대로 [삼각형 수 n] 뒤 n·3 정점 × 16 B (위치 int16 ×3 [1e-5 m], 법선 int8 ×3 + 0, 색 RGBA u8 ×4, 패딩 2 B)
  robot.json: 링크 · 관절 (부모, 원점 xyz rpy, 축, 종류), 앱 관절 순서 (fhl fkl fhr fkr thl tkl thr tkr = J 줄) 와 좌우 부호.
  python3 tools/export_model.py [--cell 0.0015] [--check]
"""
import argparse, json, os, struct, sys
import xml.etree.ElementTree as ET
import numpy as np

ROOT = os.path.expanduser("~/arduino_quad/robot_dynamic4")
OUT = os.path.join(os.path.dirname(__file__), "..", "app", "src", "main", "assets")
APP_JOINTS = ["FL_hip", "FL_knee", "FR_hip", "FR_knee", "BL_hip", "BL_knee", "BR_hip", "BR_knee"]   # J 줄 순서
APP_SIDE = [-1, -1, 1, 1, -1, -1, 1, 1]                 # 모델 관절각 = 좌우 × J (조립 GUI 와 같음)


def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_mat(ax, a):
    ax = np.asarray(ax, float); ax = ax / np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def load_stl(path):
    b = open(path, "rb").read()
    if b[:5] == b"solid" and b"facet" in b[:400]:
        v = [list(map(float, l.split()[1:4])) for l in b.decode(errors="ignore").splitlines() if l.strip().startswith("vertex")]
        return np.array(v, np.float64).reshape(-1, 3, 3)
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return a["v"].astype(np.float64)


def vec(s, d="0 0 0"):
    return np.array([float(x) for x in (s or d).split()])


def parse():
    r = ET.parse(os.path.join(ROOT, "robot.urdf")).getroot()
    mats = {m.get("name"): vec(m.find("color").get("rgba")) for m in r.iter("material") if m.find("color") is not None}
    joints = {}
    for j in r.findall("joint"):
        o = j.find("origin")
        joints[j.find("child").get("link")] = dict(
            name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"),
            xyz=list(vec(o.get("xyz") if o is not None else None)), rpy=list(vec(o.get("rpy") if o is not None else None)),
            axis=list(vec(j.find("axis").get("xyz"))) if j.find("axis") is not None else [0, 0, 1])
    links = []
    for l in r.findall("link"):
        vis = []
        for v in l.findall("visual"):
            g = v.find("geometry/mesh")
            if g is None: continue
            o = v.find("origin")
            m = v.find("material")
            rgba = None
            if m is not None:
                c = m.find("color")
                rgba = vec(c.get("rgba")) if c is not None else mats.get(m.get("name"))
            vis.append(dict(file=g.get("filename").split("/")[-1], scale=vec(g.get("scale"), "1 1 1"),
                            xyz=vec(o.get("xyz") if o is not None else None), rpy=vec(o.get("rpy") if o is not None else None),
                            rgba=rgba if rgba is not None else np.array([0.7, 0.7, 0.7, 1])))
        links.append((l.get("name"), vis))
    return links, joints


def cluster(tris, cell):
    """정점 묶기: 격자 칸마다 평균 한 점으로, 납작해진 삼각형은 버림."""
    v = tris.reshape(-1, 3)
    key = np.floor(v / cell).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    cnt = np.bincount(inv); rep = np.zeros((cnt.size, 3))
    for k in range(3): rep[:, k] = np.bincount(inv, v[:, k]) / cnt
    idx = inv.reshape(-1, 3)
    ok = (idx[:, 0] != idx[:, 1]) & (idx[:, 1] != idx[:, 2]) & (idx[:, 0] != idx[:, 2])
    idx = np.unique(np.sort(idx[ok], axis=1) * 0 + idx[ok], axis=0)   # 같은 삼각형 두 번 제거 (방향 유지)
    return rep[idx]


def fk(joints, q):
    """링크 → (R, p) 세계 좌표. q: 관절 이름 → rad."""
    out = {"base_link": (np.eye(3), np.zeros(3))}
    def get(link):
        if link in out: return out[link]
        j = joints[link]
        Rp, pp = get(j["parent"])
        R0 = rpy_mat(*j["rpy"]); a = q.get(j["name"], 0.0) if j["type"] in ("revolute", "continuous") else 0.0
        R = Rp @ R0 @ axis_mat(j["axis"], a); p = pp + Rp @ np.array(j["xyz"])
        out[link] = (R, p); return out[link]
    for l in joints: get(l)
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--cell", type=float, default=0.0015); ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    links, joints = parse()
    if a.check:
        os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4"); sys.path.insert(0, os.path.expanduser("~/arduino_quad"))
        import mujoco, sim
        m, _ = sim.build_model({}); d = mujoco.MjData(m)
        rng = np.random.default_rng(0); worst = 0
        for _ in range(5):
            qj = {n: rng.uniform(-1.2, 1.2) for n in APP_JOINTS}
            d.qpos[:] = 0; d.qpos[3] = 1
            for n, v in qj.items(): d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
            mujoco.mj_kinematics(m, d)
            T = fk(joints, qj); b0 = d.xpos[m.body("base_link").id]; Rb = d.xmat[m.body("base_link").id].reshape(3, 3)
            for ln in ("FL_shin", "FR_wheel_link", "BL_thigh", "BR_wheel_link"):
                pm = Rb.T @ (d.xpos[m.body(ln).id] - b0)
                worst = max(worst, np.linalg.norm(pm - T[ln][1]))
        print(f"FK 대 MuJoCo 최대 위치 차 {worst * 1000:.3f} mm"); return
    os.makedirs(OUT, exist_ok=True)
    blob = bytearray(); meta = []; total = 0; raw = 0
    for name, vis in links:
        parts = []
        for v in vis:
            t = load_stl(os.path.join(ROOT, "assets", v["file"])) * v["scale"]
            raw += len(t)
            t = t @ rpy_mat(*v["rpy"]).T + v["xyz"]
            t = cluster(t, a.cell)
            if len(t): parts.append((t, v["rgba"]))
        tris = np.concatenate([p[0] for p in parts]) if parts else np.zeros((0, 3, 3))
        cols = np.concatenate([np.repeat([p[1]], len(p[0]), 0) for p in parts]) if parts else np.zeros((0, 4))
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        rec = np.zeros(len(tris) * 3, dtype=[("p", "<i2", 3), ("n", "i1", 4), ("c", "u1", 4), ("pad", "<u2")])
        rec["p"] = np.clip(np.round(tris.reshape(-1, 3) / 1e-5), -32767, 32767)
        nn = np.repeat(np.round(n * 127), 3, 0).astype(np.int8); rec["n"][:, :3] = nn
        rec["c"] = np.repeat(np.round(np.clip(cols, 0, 1) * 255), 3, 0).astype(np.uint8)
        blob += struct.pack("<I", len(tris)) + rec.tobytes()
        meta.append(name); total += len(tris)
    jl = {c: j for c, j in joints.items()}
    js = dict(links=meta, joints={c: jl[c] for c in meta if c in jl}, app_joints=APP_JOINTS, app_side=APP_SIDE,
              rest_deg=[49.5, -151, -49.5, 135, 49.5, -151, -49.5, 151])
    open(os.path.join(OUT, "robot.bin"), "wb").write(blob)
    json.dump(js, open(os.path.join(OUT, "robot.json"), "w"), indent=1)
    print(f"삼각형 {raw} → {total} (격자 {a.cell * 1000:.1f} mm), robot.bin {len(blob) / 1e6:.1f} MB, 링크 {len(meta)}")


main()
