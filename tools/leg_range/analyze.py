"""다리 충돌 각도 해석 — 바퀴 조인트가 Z 축 위(x = 0)에 있는 조건에서 각 부품이 안 부딪히는 최대 각.

  ~/.placo-env/bin/python analyze.py        # plots/*.png, data/*.npz, results.json  (pinocchio + hpp-fcl, matplotlib)

좌표 (adep1 = 몸통 쪽 고정): 다리 평면 X-Z, 고관절(pitch2)·무릎(pitch1) 축 = +Y, 영점 = 다리가 -Z 로 일직선.
허벅지 = 정강이 = 100 mm 라서 x_바퀴 = 0 조건 ⇔ 무릎 θ2 = -2·θ1 (θ1 = 고관절).  바퀴 높이 z = -0.2·cos θ1.
충돌: 삼각형 메시 그대로 (hpp-fcl BVH, 볼록 껍질 아님).
  · 일반 쌍: 최소 거리 ≤ CLEARANCE 면 충돌.
  · 결합부 쌍 (영점에서 이미 맞닿은 서보축·핀): 공유 관절축 반경 r_ignore 안 접촉은 결합으로 보고 무시, 밖이면 충돌.
  · 바퀴↔TT 모터처럼 고관절·무릎과 무관한 쌍은 제외.
"""
import json, math, os, sys
from multiprocessing import Pool
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT = os.path.join(HERE, "robot")
URDF = os.path.join(ROBOT, "robot.urdf")

# ============================== TUNE ==============================
TUNE = dict(
    path_step_deg=0.25,   # Z 축 조건 경로 해상도
    grid_step_deg=2.0,    # 전체 각도 공간 지도 해상도
    clearance=0.0,        # m   이 거리 이하면 충돌 (여유를 두려면 0.001 등)
    ignore_margin=0.0015, # m   결합부 무시 반경 = 영점 접촉 최대 반경 + 이 값
    overlap_tol_mm2=0.5,  # mm² 결합부: 맞대는 면을 피한 단면 겹침이 이보다 크면 충돌 (0.1 mm 격자 노이즈 여유)
    workers=24,
)
NAMES = {  # 메시 → 사람이 읽을 이름
    "part_3": "몸통브래킷(part_3)", "adep1": "몸통어댑터(adep1)", "part_4": "허벅지판(part_4)",
    "part_5": "허벅지핀판(part_5)", "adep2": "허벅지어댑터(adep2)", "mg996r_v2@adep2": "고관절서보",
    "part_7": "정강이(part_7)", "one_side_tt_motor_v1": "TT모터", "mg996r_v2@part_7": "무릎서보",
    "part_6": "바퀴(part_6)",
}
# ==================================================================

_S = {}


def _setup():
    if _S:
        return _S
    import warnings
    warnings.filterwarnings("ignore")
    import pinocchio as pin
    import hppfcl
    m, cm, vm = pin.buildModelsFromUrdf(URDF, ROBOT)
    _S.update(pin=pin, hppfcl=hppfcl, m=m, cm=cm, vm=vm, data=m.createData(), cd=pin.GeometryData(cm))
    jid = {m.names[i]: i for i in range(1, m.njoints)}
    _S["jid"] = jid
    geoms = cm.geometryObjects
    link_of = {i: m.names[g.parentJoint] if g.parentJoint else "base" for i, g in enumerate(geoms)}
    _S["link_of"] = link_of
    _S["label"] = {i: _label(g, link_of[i]) for i, g in enumerate(geoms)}
    # 관절 → 자식 '링크' 이름 (부모 joint 이름으로 링크를 부름: base / pitch2=허벅지 / pitch1=정강이 / wheel=바퀴)
    order = ["base", "pitch2", "pitch1", "wheel"]
    pairs = []
    for a in range(len(geoms)):
        for b in range(a + 1, len(geoms)):
            la, lb = link_of[a], link_of[b]
            if la == lb or {la, lb} == {"pitch1", "wheel"}:   # 같은 링크, 정강이↔바퀴(고정 관계) 제외
                continue
            pairs.append((a, b))
    _S["pairs"] = pairs
    return _S


def _label(g, link):
    mesh = os.path.splitext(os.path.basename(g.meshPath))[0]
    key = f"{mesh}@{'adep2' if link == 'pitch2' else 'part_7'}" if mesh == "mg996r_v2" else mesh
    return NAMES.get(key, mesh)


def _q(t1, t2):
    S = _setup()
    q = S["pin"].neutral(S["m"])
    q[S["m"].joints[S["jid"]["pitch2"]].idx_q] = t1
    q[S["m"].joints[S["jid"]["pitch1"]].idx_q] = t2
    return q


def _place(q):
    S = _setup()
    pin = S["pin"]
    pin.forwardKinematics(S["m"], S["data"], q)
    pin.updateGeometryPlacements(S["m"], S["data"], S["cm"], S["cd"], q)


def _tf(i):
    S = _setup()
    M = S["cd"].oMg[i]
    return S["hppfcl"].Transform3f(M.rotation, M.translation)


def _contacts(a, b, nmax=20000):
    S = _setup()
    h = S["hppfcl"]
    req = h.CollisionRequest()
    req.num_max_contacts = nmax
    req.enable_contact = True
    res = h.CollisionResult()
    h.collide(S["cm"].geometryObjects[a].geometry, _tf(a), S["cm"].geometryObjects[b].geometry, _tf(b), req, res)
    return [res.getContact(k).pos for k in range(res.numContacts())]


def _distance(a, b):
    S = _setup()
    h = S["hppfcl"]
    req, res = h.DistanceRequest(), h.DistanceResult()
    h.distance(S["cm"].geometryObjects[a].geometry, _tf(a), S["cm"].geometryObjects[b].geometry, _tf(b), req, res)
    return res.min_distance


def _shared_axis(la, lb):
    """두 링크 사이 관절 (인접일 때) → 그 관절 이름."""
    s = {la, lb}
    if s == {"base", "pitch2"}:
        return "pitch2"
    if s == {"pitch2", "pitch1"}:
        return "pitch1"
    return None


def _axis_world(jname):
    S = _setup()
    M = S["data"].oMi[S["jid"][jname]]
    return M.translation.copy(), M.rotation[:, 2].copy()


def find_interfaces():
    """영점에서 맞닿은 쌍 = 결합부. 무시 반경을 접촉점에서 잰다."""
    S = _setup()
    _place(_q(0, 0))
    out = {}
    for a, b in S["pairs"]:
        if _distance(a, b) > 1e-6:
            continue
        ax = _shared_axis(S["link_of"][a], S["link_of"][b])
        cs = _contacts(a, b)
        if ax is None or not cs:
            print("경고: 인접하지 않은 링크가 영점에서 닿음", S["label"][a], S["label"][b])
            continue
        p0, u = _axis_world(ax)
        r = max(np.linalg.norm(np.cross(c - p0, u)) for c in cs)
        out[(a, b)] = dict(axis=ax, r_ignore=float(r + TUNE["ignore_margin"]), n0=len(cs))
    # 결합부는 접촉점이 아니라 부피 겹침으로 판정 (판을 맞대고 미끄러지는 면 접촉을 충돌로 세지 않게).
    # 2026-11-17: 접촉점 방식은 허벅지핀판↔정강이를 무릎 +31.5° 에서 '충돌' 로 냈는데, 접촉이 전부 맞댄 면(s=46.5 mm) 위였음.
    angs = np.radians(np.arange(-180.0, 180.0001, TUNE["path_step_deg"]))
    for (a, b), v in out.items():
        a_, b_ = (a, b) if S["link_of"][a] in ("base", "pitch2") and S["link_of"][b] != "base" else (b, a)
        if v["axis"] == "pitch1" and S["link_of"][a_] != "pitch2":
            a_, b_ = b_, a_
        ov, info = layer_overlap_curve(a_, b_, v["axis"], angs, v["r_ignore"])
        v.update(angles=angs, overlap=ov, **info)
    return out


def check(t1, t2, interfaces, need_dist=True):
    """각 쌍: (충돌?, 거리[m] 또는 nan).  결합부는 무시 반경 밖 접촉 수로 판정."""
    S = _setup()
    _place(_q(t1, t2))
    res = []
    for a, b in S["pairs"]:
        if (a, b) in interfaces:
            itf = interfaces[(a, b)]
            th = t1 if itf["axis"] == "pitch2" else t2
            th = (th + math.pi) % (2 * math.pi) - math.pi
            ov = float(np.interp(th, itf["angles"], itf["overlap"]))
            res.append((ov > TUNE["overlap_tol_mm2"] * 1e-6, float("nan")))
        elif need_dist:
            d = _distance(a, b)
            res.append((d <= TUNE["clearance"], float(d)))
        else:
            h = S["hppfcl"]
            req, r = h.CollisionRequest(), h.CollisionResult()
            h.collide(S["cm"].geometryObjects[a].geometry, _tf(a), S["cm"].geometryObjects[b].geometry, _tf(b), req, r)
            res.append((r.isCollision(), float("nan")))
    return res


def _world_tris(i):
    S = _setup()
    M = S["cd"].oMg[i]
    bv = S["cm"].geometryObjects[i].geometry
    V = np.array([bv.vertices(k) for k in range(bv.num_vertices)])
    T = np.array([[bv.tri_indices(k)[j] for j in range(3)] for k in range(bv.num_tris)])
    return (V @ M.rotation.T + M.translation)[T]


def _slice_raster(tri, y0, x0, z0, nx, nz, res):
    """메시를 평면 y=y0 로 잘라 단면을 (nz, nx) 불리언 격자로 채움 (짝홀 규칙 스캔라인)."""
    d = tri[:, :, 1] - y0
    segs = []
    for k in range(3):
        a, b = tri[:, k], tri[:, (k + 1) % 3]
        da, db = d[:, k], d[:, (k + 1) % 3]
        m = (da * db) < 0
        t = (da[m] / (da[m] - db[m]))[:, None]
        segs.append((m, a[m] + t * (b[m] - a[m])))
    pts = {}
    for m, p in segs:
        for idx, q in zip(np.nonzero(m)[0], p):
            pts.setdefault(idx, []).append(q[[0, 2]])
    S2 = np.array([v[:2] for v in pts.values() if len(v) >= 2])     # (n, 2 끝점, xz)
    img = np.zeros((nz, nx), bool)
    if len(S2) == 0:
        return img
    zc = z0 + (np.arange(nz) + 0.5) * res
    x1, z1, x2, z2 = S2[:, 0, 0], S2[:, 0, 1], S2[:, 1, 0], S2[:, 1, 1]
    for r, z in enumerate(zc):
        m = (z1 - z) * (z2 - z) < 0
        if not m.any():
            continue
        xs = np.sort(x1[m] + (z - z1[m]) * (x2[m] - x1[m]) / (z2[m] - z1[m]))
        for xa, xb in zip(xs[0::2], xs[1::2]):
            ia, ib = int((xa - x0) / res + 0.5), int((xb - x0) / res + 0.5)
            img[r, max(ia, 0):min(ib, nx)] = True
    return img


def layer_overlap_curve(a, b, axis, angles, r_ignore, res=1e-4, dy=5e-4, plane_tol=2.5e-4):
    """결합부(판을 맞대고 도는 쌍)의 실제 간섭 = 맞대는 면을 피한 단면들의 겹침 넓이 [m²] (핀 반경 밖).
    a 는 부모 쪽(고정), b 는 axis 로 도는 쪽. angles 는 그 관절의 상대각."""
    S = _setup()
    _place(_q(0, 0))
    p0, u = _axis_world(axis)
    A_, B_ = _world_tris(a), _world_tris(b)
    cs = np.array(_contacts(a, b, 20000))
    s = np.round((cs - p0) @ u, 4)
    vals, cnt = np.unique(s, return_counts=True)
    planes = vals[cnt > 0.05 * len(cs)] + p0[1]                    # 맞대는 면 (world y)
    ylo = max(A_[:, :, 1].min(), B_[:, :, 1].min())
    yhi = min(A_[:, :, 1].max(), B_[:, :, 1].max())
    layers = [y for y in np.arange(ylo + dy / 2, yhi, dy) if np.all(np.abs(y - planes) > plane_tol)]
    allxz = np.vstack([A_.reshape(-1, 3), B_.reshape(-1, 3)])[:, [0, 2]]
    span = np.linalg.norm(allxz - p0[[0, 2]], axis=1).max() + 0.002
    x0, z0 = p0[0] - span, p0[2] - span
    n = int(2 * span / res) + 1
    xc = x0 + (np.arange(n) + 0.5) * res
    zc = z0 + (np.arange(n) + 0.5) * res
    XX, ZZ = np.meshgrid(xc, zc)
    far = np.hypot(XX - p0[0], ZZ - p0[2]) > r_ignore
    out = np.zeros(len(angles))
    for y in layers:
        ia = _slice_raster(A_, y, x0, z0, n, n, res) & far
        ib = _slice_raster(B_, y, x0, z0, n, n, res)
        if not ia.any() or not ib.any():
            continue
        px, pz = XX[ia] - p0[0], ZZ[ia] - p0[2]
        for k, th in enumerate(angles):    # a 의 점을 b 의 영점 좌표로: b 가 +th 돌았으니 -th 로 되돌림
            c, s_ = math.cos(-th), math.sin(-th)
            qx, qz = px * c + pz * s_ + p0[0], -px * s_ + pz * c + p0[2]
            jx = ((qx - x0) / res).astype(int)
            jz = ((qz - z0) / res).astype(int)
            ok = (jx >= 0) & (jx < n) & (jz >= 0) & (jz < n)
            out[k] = max(out[k], ib[jz[ok], jx[ok]].sum() * res * res)
    return out, dict(planes_mm=((planes - p0[1]) * 1000).round(2).tolist(), layers=len(layers))


_ITF = None


def _w_init(itf):
    global _ITF
    _ITF = itf
    _setup()


def _w_path(t1):
    r = check(t1, -2 * t1, _ITF, need_dist=True)
    return [x[0] for x in r], [x[1] for x in r]


def _w_grid(args):
    t1, t2 = args
    r = check(t1, t2, _ITF, need_dist=False)
    return sum(1 << k for k, (c, _) in enumerate(r) if c)


def first_limit(angles, coll):
    """0 에서 바깥으로 갈 때 처음 충돌 직전 각 (+쪽, -쪽)."""
    angles, coll = np.asarray(angles), np.asarray(coll)
    i0 = int(np.argmin(np.abs(angles)))
    if coll[i0]:
        return float("nan"), float("nan")
    hi = angles[-1]
    for i in range(i0, len(angles)):
        if coll[i]:
            hi = angles[i - 1]
            break
    lo = angles[0]
    for i in range(i0, -1, -1):
        if coll[i]:
            lo = angles[i + 1]
            break
    return float(lo), float(hi)


def main():
    S = _setup()
    pairs = S["pairs"]
    lab = [f"{S['label'][a]} ↔ {S['label'][b]}" for a, b in pairs]
    itf = find_interfaces()
    print("결합부 (영점에서 맞닿음):")
    for (a, b), v in itf.items():
        print(f"  {S['label'][a]} ↔ {S['label'][b]}  축 {v['axis']}  무시 반경 {v['r_ignore']*1000:.1f} mm")

    step = math.radians(TUNE["path_step_deg"])
    path = np.arange(-math.pi / 2 + step, math.pi / 2 - step / 2, step)
    with Pool(TUNE["workers"], initializer=_w_init, initargs=(itf,)) as pool:
        pr = pool.map(_w_path, path, chunksize=8)
        PC = np.array([p[0] for p in pr])          # (N, pairs) 충돌
        PD = np.array([p[1] for p in pr])          # (N, pairs) 거리
        # 단독 관절 범위 (다른 관절 0)
        sweep = np.arange(-math.pi + step, math.pi, step)
        hip_only = np.array(pool.map(_w_grid, [(t, 0.0) for t in sweep], chunksize=16))
        knee_only = np.array(pool.map(_w_grid, [(0.0, t) for t in sweep], chunksize=16))
        g = math.radians(TUNE["grid_step_deg"])
        t1s = np.arange(-math.pi / 2, math.pi / 2 + 1e-9, g)
        t2s = np.arange(-math.pi, math.pi + 1e-9, g)
        grid = np.array(pool.map(_w_grid, [(a, b) for a in t1s for b in t2s], chunksize=32)).reshape(len(t1s), len(t2s))

    any_c = PC.any(1)
    lo, hi = first_limit(path, any_c)
    per_pair = []
    for k in range(len(pairs)):
        l, h = first_limit(path, PC[:, k])
        per_pair.append(dict(pair=lab[k], interface=pairs[k] in itf,
                             theta1_min_deg=math.degrees(l), theta1_max_deg=math.degrees(h),
                             min_dist_mm=float(np.nanmin(PD[:, k]) * 1000) if not np.all(np.isnan(PD[:, k])) else None))
    hl = first_limit(sweep, hip_only != 0)
    kl = first_limit(sweep, knee_only != 0)
    res = dict(
        condition="바퀴 조인트가 Z 축 위 (x=0) ⇔ θ2 = -2·θ1",
        overall=dict(theta1_deg=[math.degrees(lo), math.degrees(hi)],
                     theta2_deg=[math.degrees(-2 * hi), math.degrees(-2 * lo)],
                     knee_included_deg=[180 - 2 * abs(math.degrees(lo)), 180 - 2 * abs(math.degrees(hi))],
                     wheel_z_mm=[-200 * math.cos(lo), -200 * math.cos(hi)]),
        hip_only_deg=[math.degrees(x) for x in hl], knee_only_deg=[math.degrees(x) for x in kl],
        pairs=per_pair, interfaces={f"{S['label'][a]} ↔ {S['label'][b]}": v for (a, b), v in itf.items()},
        tune=TUNE,
    )
    json.dump(res, open(os.path.join(HERE, "results.json"), "w"), ensure_ascii=False, indent=1)
    np.savez_compressed(os.path.join(HERE, "data", "sweep.npz"), path=path, PC=PC, PD=PD, t1s=t1s, t2s=t2s,
                        grid=grid, labels=np.array(lab), sweep=sweep, hip_only=hip_only, knee_only=knee_only)
    export_anim()
    print(json.dumps(res["overall"], ensure_ascii=False), "고관절 단독", res["hip_only_deg"], "무릎 단독", res["knee_only_deg"])
    for p in sorted(per_pair, key=lambda x: min(abs(x["theta1_min_deg"]), abs(x["theta1_max_deg"]))):
        if abs(p["theta1_min_deg"]) < 89 or abs(p["theta1_max_deg"]) < 89:
            print(f"  {p['pair']:42s} θ1 [{p['theta1_min_deg']:+6.2f}, {p['theta1_max_deg']:+6.2f}]")


def export_anim():
    """pygame 용: 링크별 투영 삼각형(X-Z, 영점 자세 월드 좌표), 깊이(y), 색, 관절 위치."""
    S = _setup()
    pin = S["pin"]
    _place(_q(0, 0))
    out = {}
    for i, g in enumerate(S["cm"].geometryObjects):
        M = S["cd"].oMg[i]
        bv = g.geometry
        V = np.array([bv.vertices(k) for k in range(bv.num_vertices)]) if hasattr(bv, "vertices") else None
        T = np.array([[bv.tri_indices(k)[j] for j in range(3)] for k in range(bv.num_tris)])
        W = V @ M.rotation.T + M.translation
        tri = W[T]                                   # (n,3,3)
        area = 0.5 * np.abs(np.cross(tri[:, 1, [0, 2]] - tri[:, 0, [0, 2]], tri[:, 2, [0, 2]] - tri[:, 0, [0, 2]]))
        keep = area > 2e-8                           # 옆면(투영 넓이 0) 버림
        tri = tri[keep]
        col = S["vm"].geometryObjects[i].meshColor if i < len(S["vm"].geometryObjects) else np.array([.7, .7, .7, 1])
        out[f"g{i}_xz"] = tri[:, :, [0, 2]].astype(np.float32)
        out[f"g{i}_y"] = tri[:, :, 1].mean(1).astype(np.float32)
        out[f"g{i}_col"] = np.asarray(col, np.float32)
        out[f"g{i}_link"] = np.array(S["link_of"][i])
        out[f"g{i}_label"] = np.array(S["label"][i])
    out["n_geom"] = np.array(len(S["cm"].geometryObjects))
    out["hip"] = _axis_world("pitch2")[0][[0, 2]]
    out["knee"] = _axis_world("pitch1")[0][[0, 2]]
    out["wheel"] = _axis_world("wheel")[0][[0, 2]]
    out["pairs"] = np.array([[a, b] for a, b in S["pairs"]])
    np.savez_compressed(os.path.join(HERE, "data", "anim.npz"), **out)


if __name__ == "__main__":
    main()
