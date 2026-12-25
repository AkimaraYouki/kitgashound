"""export (14) 'dynamic1' 전체 로봇 URDF → arduino_quad 규약 (robot_dynamic1/robot.urdf)

  python3 convert_dynamic1.py <원본 robot.urdf (조인트 이름 중복 고친 것)> [--total-mass 1.0]

arduino_quad 규약: 몸통 = base_link, 앞 = +y, 오른쪽 = +x, 위 = +z, 다리 FL FR BL BR,
  관절 FL_hip/FL_knee/FL_wheel, 링크 FL_thigh/FL_shin/FL_wheel_link, 고관절·무릎·바퀴 축 모두 +x
  (고관절·무릎 + = 발이 앞으로, 바퀴 + = 바퀴가 뒤로 굴러감 — 옛 로봇과 같음).
dynamic1 원본: 몸통 adep_pitch1, 앞 = -x, 오른쪽 = +y → 몸통 좌표를 z 축 -90° 돌려서(R0) 맞춤.
질량: export 에 없음(1e-9) → 메시 부피 적분, 균일 밀도로 총 --total-mass kg (이전 로봇과 같은 가정).
"""
import argparse, json, math, os, shutil, struct, sys
import xml.etree.ElementTree as ET
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, "robot_dynamic1")
R0 = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1.0]])     # adep 좌표 → base 좌표 (Rz(-90°))
LEGMAP = {"front_left": "FL", "front_right": "FR", "tail_left": "BL", "tail_right": "BR"}


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_rpy(R):
    sy = -R[2, 0]
    if abs(sy) < 1 - 1e-9:
        return math.atan2(R[2, 1], R[2, 2]), math.asin(sy), math.atan2(R[1, 0], R[0, 0])
    return math.atan2(-R[1, 2], R[1, 1]), math.copysign(math.pi / 2, sy), 0.0


def get_T(el):
    o = el.find("origin")
    xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()])
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return rpy_R(*rpy), xyz


def set_T(el, R, t):
    o = el.find("origin")
    if o is None:
        o = ET.SubElement(el, "origin")
    o.set("xyz", " ".join(f"{v:.9g}" for v in t))
    o.set("rpy", " ".join(f"{v:.9g}" for v in R_rpy(R)))


def load_stl(fn):
    b = open(fn, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    if 84 + 50 * n == len(b):
        a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
        return a["v"].reshape(-1, 3, 3).astype(np.float64)
    vs = [list(map(float, l.split()[1:4])) for l in b.decode(errors="ignore").splitlines() if l.strip().startswith("vertex")]
    return np.array(vs).reshape(-1, 3, 3)


def mass_props(tris):
    """균일 밀도 1 의 부피·무게중심·무게중심 기준 관성 (Eberly)."""
    p0, p1, p2 = tris[:, 0], tris[:, 1], tris[:, 2]
    d = np.cross(p1 - p0, p2 - p0)

    def sub(w0, w1, w2):
        t0 = w0 + w1; f1 = t0 + w2; t1 = w0 * w0; t2 = t1 + w1 * t0; f2 = t2 + w2 * f1
        f3 = w0 * t1 + w1 * t2 + w2 * f2
        return f1, f2, f3, f2 + w0 * (f1 + w0), f2 + w1 * (f1 + w1), f2 + w2 * (f1 + w2)
    (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) = p0.T, p1.T, p2.T
    f1x, f2x, f3x, g0x, g1x, g2x = sub(x0, x1, x2)
    f1y, f2y, f3y, g0y, g1y, g2y = sub(y0, y1, y2)
    f1z, f2z, f3z, g0z, g1z, g2z = sub(z0, z1, z2)
    i = np.array([(d[:, 0] * f1x).sum() / 6, (d[:, 0] * f2x).sum() / 24, (d[:, 1] * f2y).sum() / 24,
                  (d[:, 2] * f2z).sum() / 24, (d[:, 0] * f3x).sum() / 60, (d[:, 1] * f3y).sum() / 60,
                  (d[:, 2] * f3z).sum() / 60, (d[:, 0] * (y0 * g0x + y1 * g1x + y2 * g2x)).sum() / 120,
                  (d[:, 1] * (z0 * g0y + z1 * g1y + z2 * g2y)).sum() / 120,
                  (d[:, 2] * (x0 * g0z + x1 * g1z + x2 * g2z)).sum() / 120])
    if i[0] < 0:
        i = -i
    m = i[0]
    c = i[1:4] / m
    I = np.array([[i[5] + i[6] - m * (c[1] ** 2 + c[2] ** 2), -(i[7] - m * c[0] * c[1]), -(i[9] - m * c[2] * c[0])],
                  [-(i[7] - m * c[0] * c[1]), i[4] + i[6] - m * (c[2] ** 2 + c[0] ** 2), -(i[8] - m * c[1] * c[2])],
                  [-(i[9] - m * c[2] * c[0]), -(i[8] - m * c[1] * c[2]), i[4] + i[5] - m * (c[0] ** 2 + c[1] ** 2)]])
    return m, c, I


def fix_dup_names(txt):
    """export 14·16: 왼쪽 뒷다리 조인트가 front_*_left 로 중복 → 고관절 x 가 큰 쪽(뒤, adep +x)을 tail_*_left 로."""
    import re
    hips = [(m.start(), m.group(0)) for m in re.finditer(r'<joint name="front_hip_left"[\s\S]*?</joint>', txt)]
    if len(hips) < 2:
        return txt
    xs = [float(re.search(r'xyz="([-\d.e]+)', h).group(1)) for _, h in hips]
    tail_idx = int(np.argmax(xs))                       # adep 좌표에서 뒤 = +x
    for part in ("hip", "knee", "wheel"):
        occ = [m.start() for m in re.finditer(f'<joint name="front_{part}_left"', txt)]
        assert len(occ) == 2, (part, len(occ))
        # hip 기준으로 같은 순서(파일에서 다리 블록 순서)라고 보고 같은 번째를 바꿈
        k = occ[tail_idx]
        txt = txt[:k] + txt[k:].replace(f'<joint name="front_{part}_left"', f'<joint name="tail_{part}_left"', 1)
    print(f"조인트 이름 중복 고침: 고관절 x={xs[tail_idx]:+.3f} 쪽 front_*_left → tail_*_left")
    return txt


def save_stl(fn, tris):
    tris = np.asarray(tris, np.float32)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    nrm = (nrm / np.maximum(ln, 1e-30)).astype(np.float32)
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"], rec["v"] = nrm, tris.reshape(-1, 9)
    with open(fn, "wb") as f:
        f.write(b"decimated by convert_dynamic1.py".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(rec.tobytes())


def decimate(tris, target):
    """정점 뭉치기 간소화 (MuJoCo STL 20 만 면 한계 회피용, 충돌은 어차피 볼록 껍질)."""
    V = tris.reshape(-1, 3)
    cell = np.ptp(V, axis=0).max() / 400.0
    for _ in range(40):
        _, inv = np.unique(np.floor(V / cell).astype(np.int64), axis=0, return_inverse=True)
        inv = inv.reshape(-1)
        F = inv.reshape(-1, 3)
        F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
        _, keep = np.unique(np.sort(F, axis=1), axis=0, return_index=True)
        F = F[np.sort(keep)]
        if len(F) <= target:
            break
        cell *= 1.25
    nv = inv.max() + 1
    P = np.zeros((nv, 3))
    np.add.at(P, inv, V)
    P /= np.bincount(inv, minlength=nv)[:, None]
    return P[F]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("--total-mass", type=float, default=1.0)
    ap.add_argument("--out", default="robot_dynamic1", help="출력 로봇 폴더 이름 (arduino_quad 안)")
    a = ap.parse_args()
    global OUT_DIR
    OUT_DIR = os.path.join(HERE, a.out)
    src_dir = os.path.dirname(os.path.abspath(a.src))
    root = ET.fromstring(fix_dup_names(open(a.src).read()))
    tree = ET.ElementTree(root)
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")

    # ---- 이름 바꾸기 표
    lname, jname = {"adep_pitch1": "base_link"}, {}
    for j in joints:
        n = j.get("name")
        for key, L in LEGMAP.items():
            pos, side = key.split("_")
            for part, link_suffix in (("hip", "thigh"), ("knee", "shin"), ("wheel", "wheel_link")):
                if n == f"{pos}_{part}_{side}":
                    jname[n] = f"{L}_{part}"
                    lname[j.find("child").get("link")] = f"{L}_{link_suffix}"
    assert len(jname) == 12, jname

    # ---- 몸통 좌표 회전 (adep → base): 몸통 부품 origin, 몸통에서 나가는 조인트 origin
    base = links["adep_pitch1"]
    for tag in ("visual", "collision"):
        for el in base.findall(tag):
            R, t = get_T(el)
            set_T(el, R0 @ R, R0 @ t)
    for j in joints:
        if j.find("parent").get("link") == "adep_pitch1":
            R, t = get_T(j)
            set_T(j, R0 @ R, R0 @ t)

    # ---- 질량 (균일 밀도, 메시 부피)
    props, vol_total = {}, 0.0
    for name, l in links.items():
        acc = []
        for c in l.findall("collision"):
            mesh = c.find("geometry/mesh")
            if mesh is None:
                continue
            fn = os.path.join(src_dir, mesh.get("filename").replace("package://", ""))
            R, t = get_T(c)
            tris = load_stl(fn) @ R.T + t
            acc.append(mass_props(tris))
        if acc:
            props[name] = acc
            vol_total += sum(v for v, _, _ in acc)
    rho = a.total_mass / vol_total
    report = {}
    for name, acc in props.items():
        m = sum(v for v, _, _ in acc) * rho
        com = sum(v * rho * c for v, c, _ in acc) / m
        I = np.zeros((3, 3))
        for v, c, Ii in acc:
            dv = c - com
            I += Ii * rho + v * rho * (dv @ dv * np.eye(3) - np.outer(dv, dv))
        inert = links[name].find("inertial")
        set_T(inert, np.eye(3), com)
        inert.find("mass").set("value", f"{m:.8g}")
        ii = inert.find("inertia")
        for k, (r_, c_) in zip(("ixx", "ixy", "ixz", "iyy", "iyz", "izz"), ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))):
            ii.set(k, f"{I[r_, c_]:.8g}")
        report[lname.get(name, name)] = round(m * 1000, 1)

    # ---- 이름 적용
    for l in root.findall("link"):
        l.set("name", lname.get(l.get("name"), l.get("name")))
    for j in joints:
        j.set("name", jname.get(j.get("name"), j.get("name")))
        for tag in ("parent", "child"):
            e = j.find(tag)
            e.set("link", lname.get(e.get("link"), e.get("link")))
    root.set("name", "dynamic1")

    # ---- 축 맞추기: 조인트 축을 base 좌표로 계산해 -x 면 뒤집음 (모두 +x 로)
    parent_of = {j.find("child").get("link"): j for j in joints}

    def world_R(link):
        R = np.eye(3)
        while link in parent_of:
            j = parent_of[link]
            Rj, _ = get_T(j)
            R = Rj @ R
            link = j.find("parent").get("link")
        return R
    flipped = []
    for j in joints:
        if j.get("type") not in ("revolute", "continuous"):
            continue
        ax = np.array([float(v) for v in j.find("axis").get("xyz").split()])
        w = world_R(j.find("child").get("link")) @ ax
        if w[0] < -0.5:
            j.find("axis").set("xyz", " ".join(f"{-v:g}" for v in ax))
            flipped.append(j.get("name"))
        elif w[0] < 0.5:
            print("경고: 축이 x 방향이 아님", j.get("name"), w)
    root.insert(0, ET.Comment(" convert_dynamic1.py: dynamic1 → arduino_quad 규약 (앞 +y, 오른쪽 +x, 관절축 +x), "
                              f"균일 밀도 총 {a.total_mass} kg, 축 뒤집음: {' '.join(flipped)} "))

    os.makedirs(OUT_DIR, exist_ok=True)
    if os.path.abspath(os.path.join(OUT_DIR, "assets")) != os.path.abspath(os.path.join(src_dir, "assets")):
        shutil.copytree(os.path.join(src_dir, "assets"), os.path.join(OUT_DIR, "assets"), dirs_exist_ok=True)
    for fn in sorted(os.listdir(os.path.join(OUT_DIR, "assets"))):     # 질량은 원본으로 이미 계산함
        p = os.path.join(OUT_DIR, "assets", fn)
        if fn.endswith(".stl"):
            tris = load_stl(p)
            if len(tris) > 150000:
                dec = decimate(tris, 50000)
                save_stl(p, dec)
                print(f"간소화 {fn}: {len(tris)} → {len(dec)} 면")
    tree.write(os.path.join(OUT_DIR, "robot.urdf"), encoding="unicode", xml_declaration=True)
    json.dump(dict(wheel_r=0.030, total_mass=a.total_mass, density=rho, masses_g=report, flipped=flipped),
              open(os.path.join(OUT_DIR, "robot.json"), "w"), ensure_ascii=False, indent=1)
    print("wrote", OUT_DIR, "density %.0f kg/m3" % rho, "flipped", flipped)
    print({k: v for k, v in report.items()})


if __name__ == "__main__":
    main()
