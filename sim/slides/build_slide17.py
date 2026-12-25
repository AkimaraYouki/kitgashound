"""2차 발표 17쪽 대체 슬라이드 — 보행 궤적 생성과 최적화 (PlaCo 정적 걸음 → OpenCat 걸음 CMA-ES 최적화 → 가변 높이 IK).

  python3 slides/build_slide17.py          → slides/slide17.html + slides/slide17.png (4000x2250)
덱 스타일: 원본 17쪽의 머리글·발표자·쪽 번호를 그대로 배경으로 쓰고 내용만 새로 그림. 색 = 덱 청록 #0DA7B0 + 검정, 결론 띠 #70798F.
그림 ① = 시험 로봇(robot_export9) placo 걸음을 MuJoCo 로 재생해 세 발 지지 순간 렌더 + 지지 삼각형·무게중심,
     ② = slides/gait_compare.json (같은 시험 로봇, 4 조건 재측정), ③ = out_robot_dynamic2/gaits_teleop.json 전진 FL 발끝 루프.
"""
import json, math, os, subprocess, sys
os.environ["QUAD_ROBOT"] = "robot_export9"
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import mujoco  # noqa: E402
import sim  # noqa: E402
import footloop as fl  # noqa: E402

PDF = "/home/parksuho/Downloads/2차 발표.pdf"
TEAL, INK, GRAY, PILL, RULE = "#0DA7B0", "#111111", "#6B7280", "#70798F", "#E3E6EA"
FONT = "Pretendard, 'Noto Sans CJK KR', 'Noto Sans KR', sans-serif"
OUT = HERE


def background():
    """원본 17쪽에서 머리글(위 검은 띠 + '2 설계 과정 - 외형'), 발표자, 쪽 번호만 남기고 지움."""
    tmp = os.path.join(OUT, "_p17")
    subprocess.run(["pdftoppm", "-png", "-f", "17", "-l", "17", "-scale-to-x", "4000", "-scale-to-y", "2250", PDF, tmp], check=True)
    src = [f for f in os.listdir(OUT) if f.startswith("_p17")][0]
    im = Image.open(os.path.join(OUT, src)).convert("RGB")
    os.remove(os.path.join(OUT, src))
    a = np.asarray(im).copy()
    keep = np.zeros(a.shape[:2], bool)
    s = 2                                            # 2000x1125 기준 좌표 → 4000x2250
    keep[: 14 * s, :] = True                         # 위 검은 띠
    keep[: 125 * s, : 380 * s] = True                # 머리글
    keep[1080 * s:, : 95 * s] = True                 # 발표자
    keep[1065 * s:, 1925 * s:] = True                # 쪽 번호
    a[~keep] = 255
    Image.fromarray(a).save(os.path.join(OUT, "slide17_bg.png"))


def render_placo(W=1160, H=800):
    """placo 정적 걸음(전진)을 재생하다 세 발로 서고 한 발이 가장 높이 든 순간을 렌더, 지지 삼각형·무게중심 투영 표시."""
    g = json.load(open(os.path.join(ROOT, "out", "gaits_placo.json")))
    e = g["commands"]["fwd"]
    Q = np.array(e["q"])
    m, c = sim.build_model({})
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    m.light_cutoff[:] = 55.0
    m.light_dir[:] = np.array([0.25, 0.35, -1.0]) / np.linalg.norm([0.25, 0.35, -1.0])
    m.vis.headlight.ambient[:] = [0.42] * 3
    m.vis.headlight.diffuse[:] = [0.5] * 3
    m.mat_reflectance[:] = 0.0
    d = mujoco.MjData(m)
    sim.reset_to(m, d, e)
    for _ in range(int(c["settle"] / m.opt.timestep)):
        mujoco.mj_step(m, d)
    base = m.body("base_link").id
    wids = [m.body(f"{L}_wheel_link").id for L in sim.LEGS]
    qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in sim.JOINTS])
    best = None
    dt = m.opt.timestep
    for k in range(int(2 * len(Q) / g["rate"] / dt)):
        n = int(k * dt * g["rate"]) % len(Q)
        d.ctrl[:8] = sim.servo_cmd(c, Q[n], d.qpos[qadr])
        mujoco.mj_step(m, d)
        if k % 4 or k * dt < 0.6:
            continue
        z = np.array([d.xpos[w][2] for w in wids])
        st = z < sim.WHEEL_R + 0.003
        if st.sum() == 3:
            lift = z.max() - sim.WHEEL_R
            if best is None or lift > best[0]:
                best = (lift, d.qpos.copy(), st.copy())
    lift, qpos, st = best
    d.qpos[:] = qpos
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    pb = d.xpos[base].copy()
    m.light_pos[0] = pb + np.array([-0.4, -0.55, 1.6])
    r = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = pb + np.array([0.0, 0.0, -0.035])
    cam.azimuth, cam.elevation, cam.distance = 32.0, -34.0, 0.62
    r.update_scene(d, cam)
    scn = r.scene

    def add(kind, a, b, width, rgba):
        gg = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(gg, kind, np.zeros(3), np.zeros(3), np.eye(3).reshape(-1), np.array(rgba, np.float32))
        mujoco.mjv_connector(gg, kind, width, np.asarray(a, float), np.asarray(b, float))
        scn.ngeom += 1

    teal = [13 / 255, 167 / 255, 176 / 255, 1.0]
    P = [np.r_[d.xpos[w][:2], 0.003] for w, s_ in zip(wids, st) if s_]
    for i in range(3):
        add(mujoco.mjtGeom.mjGEOM_CAPSULE, P[i], P[(i + 1) % 3], 0.0045, teal)
    com = d.subtree_com[base].copy()
    pc = np.r_[com[:2], 0.003]
    add(mujoco.mjtGeom.mjGEOM_LINE, com, pc, 3.0, [0.1, 0.1, 0.1, 0.9])
    gg = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(gg, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.009, 0, 0]), pc, np.eye(3).reshape(-1),
                        np.array([0.07, 0.07, 0.07, 1.0], np.float32))
    scn.ngeom += 1
    img = r.render()
    Image.fromarray(img).save(os.path.join(OUT, "slide17_placo.png"))
    # 무게중심이 삼각형 안인지 (안쪽 여유 mm)
    A = np.array([p[:2] for p in P])
    def edge_dist(p, a, b):
        t = b - a
        return ((t[0] * (p[1] - a[1]) - t[1] * (p[0] - a[0])) / np.linalg.norm(t))
    sgn = np.sign(edge_dist(A[2], A[0], A[1]))
    margin = min(sgn * edge_dist(pc[:2], A[i], A[(i + 1) % 3]) for i in range(3)) * 1000
    print(f"placo 렌더: 든 발 높이 {lift * 1000:.1f} mm, 무게중심 삼각형 안쪽 여유 {margin:.1f} mm")


def bar_svg(cmp, W=580, H=380):
    rows = [("PlaCo 정적 걸음", cmp["placo"]["fwd"], "#B9BEC7"),
            ("OpenCat 걸음 그대로 (시작점)", cmp["opencat"]["fwd"], "#B9BEC7"),
            ("CMA-ES 최적화 후", cmp["es"]["fwd"], TEAL)]
    x0, span, vmax = 24, W - 24 - 140, 35.0
    sx = span / vmax
    s = [f'<svg viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="{FONT}">',
         f'<text x="{x0}" y="40" font-size="23" font-weight="700" fill="{INK}">전진 속도 (cm/s)</text>',
         f'<text x="{x0}" y="70" font-size="19" fill="{GRAY}">같은 시험 로봇 · 4가지 조건 (MuJoCo)</text>']
    top, row = 104, 82
    yb = top + row * 3 - 14
    for v in (0, 10, 20, 30):
        x = x0 + v * sx
        s.append(f'<line x1="{x:.1f}" y1="{top - 4}" x2="{x:.1f}" y2="{yb}" stroke="{RULE}" stroke-width="2"/>'
                 f'<text x="{x:.1f}" y="{yb + 28}" font-size="18" fill="{GRAY}" text-anchor="middle">{v}</text>')
    for i, (name, r_, col) in enumerate(rows):
        lo, hi = r_["min"] * 100, r_["max"] * 100
        y = top + i * row
        s.append(f'<text x="{x0}" y="{y + 20}" font-size="20" fill="{INK}">{name}</text>')
        s.append(f'<rect x="{x0}" y="{y + 30}" width="{max(hi * sx, 6):.1f}" height="30" rx="4" fill="{col}"/>')
        s.append(f'<text x="{x0 + hi * sx + 12:.1f}" y="{y + 53}" font-size="22" font-weight="{800 if col == TEAL else 500}" '
                 f'fill="{INK}">{lo:.1f}–{hi:.1f}</text>')
    s.append("</svg>")
    return "".join(s)


def leg_svg(W=580, H=380):
    F = fl.load(os.path.join(ROOT, "out_robot_dynamic2", "gaits_teleop.json"))
    cmd, leg, knee = "fwd", 0, fl.KNEES_OUT[0]
    N = F.n_frames(cmd)
    base = F.loops[cmd][:, leg] * 1000
    dy = np.diff(np.r_[base[:, 0], base[0, 0]])
    stf = np.where(dy < 0)[0]
    n_pose = int(stf[np.argmin(np.abs(base[stf, 0] - base[stf, 0].mean()))])
    sc, ox, oy = 1.72, 300, 22
    X = lambda y: ox + sc * y      # noqa: E731
    Y = lambda z: oy - sc * z      # noqa: E731
    s = [f'<svg viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="{FONT}">']
    s.append(f'<rect x="{X(-60):.1f}" y="{Y(0) - 14:.1f}" width="{sc * 120:.1f}" height="11" rx="4" fill="{RULE}"/>')
    pose = None
    for hmm, a in ((100, 0.3), (130, 0.6), (160, 1.0)):
        dz = hmm / 1000 - F.h_nom[cmd]
        L = np.array([F.foot(cmd, k / 4)[leg] * 1000 for k in range(N * 4)]) - [0, dz * 1000]
        s.append(f'<path d="M' + " L".join(f"{X(y):.1f},{Y(z):.1f}" for y, z in L) + f' Z" fill="none" stroke="{TEAL}" stroke-width="3.5" opacity="{a}"/>')
        yf, zf = base[n_pose, 0], base[n_pose, 1] - dz * 1000
        qh, qk = fl.ik(yf / 1000, zf / 1000, knee)
        yk, zk = fl.L * math.sin(qh) * 1000, -fl.L * math.cos(qh) * 1000
        s.append(f'<g opacity="{a}"><polyline points="{X(0):.1f},{Y(0):.1f} {X(yk):.1f},{Y(zk):.1f} {X(yf):.1f},{Y(zf):.1f}" '
                 f'fill="none" stroke="{INK}" stroke-width="8" stroke-linecap="round" stroke-linejoin="round"/>'
                 f'<circle cx="{X(yk):.1f}" cy="{Y(zk):.1f}" r="7" fill="#fff" stroke="{INK}" stroke-width="3"/>'
                 f'<circle cx="{X(yf):.1f}" cy="{Y(zf):.1f}" r="7" fill="{TEAL}"/></g>')
        zc = L[:, 1].mean()
        s.append(f'<text x="{X(L[:, 0].min()) - 12:.1f}" y="{Y(zc) + 7:.1f}" font-size="20" font-weight="700" fill="{INK}" '
                 f'text-anchor="end" opacity="{max(a, 0.55)}">h {hmm}</text>')
        if hmm == 160:
            pose = (yk, zk, yf, zf)
    yk, zk, yf, zf = pose
    s.append(f'<circle cx="{X(0):.1f}" cy="{Y(0):.1f}" r="7" fill="#fff" stroke="{INK}" stroke-width="3"/>')
    s.append(f'<circle cx="{X(yf):.1f}" cy="{Y(zf):.1f}" r="{30 * sc:.1f}" fill="none" stroke="{INK}" stroke-width="2"/>')
    lab = lambda x, y, t: f'<text x="{x:.1f}" y="{y:.1f}" font-size="22" font-weight="800" fill="{INK}">{t}</text>'  # noqa: E731
    s.append(lab(X(0) - 44, Y(0) + 30, "J1"))
    s.append(lab(X(yk) + 14, Y(zk) + 8, "J2"))
    s.append(lab(X(yf) + 30 * sc + 8, Y(zf) + 8, "W"))
    s.append(f'<text x="{W - 8}" y="{H - 10}" font-size="18" fill="{GRAY}" text-anchor="end">선 = W 가 한 걸음 동안 지나는 길 (몸통 기준, mm)</text>')
    s.append("</svg>")
    return "".join(s)


def html(cmp, perf):
    v = {k: round(sum(perf[k]["v"]) / 2) for k in ("100", "130", "160")}
    pl, oc, es = cmp["placo"]["fwd"], cmp["opencat"]["fwd"], cmp["es"]["fwd"]
    cols = [
        dict(n="1", head="PlaCo로 직접 생성",
             fig='<img src="slide17_placo.png"><div class="lg"><span class="tri"></span>세 발 지지 삼각형<span class="dot"></span>무게중심</div>',
             body="발 경로(주기·보폭·발 드는 높이)를 입력하면, 무게중심이 나머지 세 발 삼각형 안에 들도록 관절 각도 제한 안에서 관절각을 계산",
             key=f"{pl['min'] * 100:.1f}–{pl['max'] * 100:.1f} cm/s · 안정적이지만 느림"),
        dict(n="2", head="OpenCat 걸음 → 우리 로봇에 맞게 최적화",
             fig=bar_svg(cmp),
             body="공개 4족 걸음 OpenCat(MIT)을 우리 관절에 맞게 변환한 뒤, 재생 속도·진폭·관절별 보정(38개 변수)을 CMA-ES로 조정. "
                  "후보마다 MuJoCo 6가지 조건(바퀴 잠김·굴러감, 서보 약함, 무게중심 ±10 mm)에서 걸려 보고 속도·흔들림·넘어짐으로 점수",
             key=f"{oc['min'] * 100:.0f}–{oc['max'] * 100:.0f} → {es['min'] * 100:.0f}–{es['max'] * 100:.0f} cm/s · 넘어짐 0"),
        dict(n="3", head="가변 높이: 발끝 궤적 + 역기구학",
             fig=leg_svg(),
             body="최적 걸음을 발끝(W) 궤적으로 저장 → 높이만큼 옮겨 역기구학으로 관절각 재계산. 서보 속도 한계(5 rad/s)를 넘으면 재생 속도를 낮춤",
             key=f"h 100·130·160 mm → {v['100']}·{v['130']}·{v['160']} cm/s"),
    ]
    blocks = []
    for i, c in enumerate(cols):
        blocks.append(f'''<div class="col"><div class="hd"><span class="num">{c["n"]}</span>{c["head"]}</div>
<div class="fig">{c["fig"]}</div><p>{c["body"]}</p><div class="key">{c["key"]}</div></div>''')
        if i < 2:
            blocks.append(f'<svg class="arr" viewBox="0 0 40 60" width="40" height="60"><path d="M8 6 L32 30 L8 54" fill="none" stroke="{TEAL}" '
                          f'stroke-width="6" stroke-linecap="round" stroke-linejoin="round"/></svg>')
    ratio = (es["min"] + es["max"]) / (pl["min"] + pl["max"])
    return f'''<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>보행 궤적 생성과 최적화</title>
<link rel="stylesheet" href="https://cdn.jsdelivr.net/npm/pretendard@1.3.9/dist/web/static/pretendard.css">
<style>
html, body {{ margin: 0; height: 100%; background: #E9EBEF; overflow: hidden; }}
.stage {{ position: absolute; left: 0; top: 0; width: 2000px; height: 1125px; background: #fff url(slide17_bg.png) 0 0 / 2000px 1125px no-repeat;
  transform-origin: 0 0; font-family: {FONT}; color: {INK}; word-break: keep-all; }}
h1 {{ position: absolute; left: 418px; top: 36px; margin: 0; font-size: 76px; font-weight: 800; letter-spacing: -1.5px; }}
.row {{ position: absolute; left: 60px; right: 60px; top: 170px; display: grid; grid-template-columns: 1fr 40px 1fr 40px 1fr; column-gap: 18px; }}
.arr {{ margin-top: 380px; }}
.hd {{ font-size: 30px; font-weight: 800; display: flex; align-items: center; gap: 12px; height: 56px; letter-spacing: -0.5px; }}
.num {{ display: inline-flex; width: 44px; height: 44px; border-radius: 50%; background: {TEAL}; color: #fff; font-size: 26px;
  align-items: center; justify-content: center; flex: none; }}
.fig {{ position: relative; margin-top: 12px; height: 380px; border: 2px solid {RULE}; border-radius: 16px; overflow: hidden;
  display: flex; align-items: center; justify-content: center; background: #fff; }}
.fig img {{ width: 100%; height: 100%; object-fit: cover; }}
.lg {{ position: absolute; left: 14px; top: 12px; background: rgba(255,255,255,.88); border-radius: 8px; padding: 6px 12px; font-size: 18px; color: {INK};
  display: flex; align-items: center; gap: 8px; }}
.lg .tri {{ display: inline-block; width: 26px; height: 5px; background: {TEAL}; border-radius: 3px; }}
.lg .dot {{ display: inline-block; width: 13px; height: 13px; background: #121212; border-radius: 50%; margin-left: 10px; }}
.col p {{ margin: 20px 2px 0; font-size: 22px; line-height: 1.5; color: #333; min-height: 165px; }}
.key {{ margin-top: 10px; font-size: 28px; font-weight: 800; color: {TEAL}; letter-spacing: -0.3px; }}
.pill {{ position: absolute; left: 50%; transform: translateX(-50%); top: 962px; background: {PILL}; color: #fff; border-radius: 40px;
  padding: 20px 56px; font-size: 30px; font-weight: 700; white-space: nowrap; }}
</style></head>
<body><div class="stage" id="stage">
<h1>보행 궤적 생성과 최적화</h1>
<div class="row">{"".join(blocks)}</div>
<div class="pill">정적 걸음 대비 약 {ratio:.0f}배 빠른 걸음, 높이 100–160 mm에서도 넘어짐 없이 보행</div>
</div>
<script>
function fit() {{
  const s = Math.min(innerWidth / 2000, innerHeight / 1125), st = document.getElementById('stage');
  st.style.transform = `translate(${{(innerWidth - 2000 * s) / 2}}px, ${{(innerHeight - 1125 * s) / 2}}px) scale(${{s}})`;
}}
addEventListener('resize', fit); fit();
</script></body></html>
'''


def main():
    background()
    render_placo()
    cmp = json.load(open(os.path.join(HERE, "gait_compare.json")))
    perf = json.load(open(os.path.join(HERE, "height_perf.json")))
    out = os.path.join(OUT, "slide17.html")
    open(out, "w").write(html(cmp, perf))
    png = os.path.join(OUT, "slide17.png")
    subprocess.run(["google-chrome", "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=2",
                    "--window-size=2000,1125", "--virtual-time-budget=10000", f"--screenshot={png}", f"file://{out}"],
                   check=True, capture_output=True)
    print("wrote", out, png)


if __name__ == "__main__":
    main()
