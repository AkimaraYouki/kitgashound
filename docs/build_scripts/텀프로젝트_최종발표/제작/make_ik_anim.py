"""18쪽 다리 역기구학 영상: 시뮬 모델 (실제 메시) 위에 좌표계 {W} {B} {H}, 링크 L, 관절각 q_h q_k, 거리 d, 발끝 p = (y, z).
관절각은 펌웨어 qc_base.h ik() 와 같은 식으로 계산해 모델에 넣고, 그림의 점과 선은 모델에서 잰 관절 위치를 화면에 투영.
1 구간: 몸통 높이 (걷기 160 mm ↔ 주행 92 mm, y = 0), 2 구간: 걷기 높이에서 발끝 앞뒤 (y = ±40 mm).
사용: cd ~/arduino_quad && python3 make_ik_anim.py 출력.mp4  (TEST=1 이면 정지 그림 3 장만 출력.png)"""
import math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4"); os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.expanduser("~/arduino_quad")
sys.path[:0] = [HERE, ROOT, os.path.join(ROOT, "arduino", "sil")]
import numpy as np, mujoco
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch
import sim, bright
bright.patch(sim)

OUT = sys.argv[1]
TEST = os.environ.get("TEST") == "1"
L, WR, FPS = 0.100, 0.03, 30
W, H = 1200, 1160
NAVY, ORANGE, INK, GRAY = "#3D5888", "#C55A11", "#262626", "#7F8790"
plt.rcParams.update({"mathtext.fontset": "stix", "font.family": "STIXGeneral"})
LEG = "FR"                                          # 카메라 쪽 다리


def ik(y, z):                                       # qc_base.h ik() 와 같음
    d = math.hypot(y, z); qk = 2 * math.acos(min(1.0, d / (2 * L))); return math.atan2(y, -z) - qk / 2, qk


def path(t):
    """시간 → 발끝 (y, z). 0~5 s 높이 왕복, 5.6~10.6 s 앞뒤 왕복, 사이 정지."""
    zw, zr = -0.160, -0.0923
    if t < 5.0:
        s = 0.5 - 0.5 * math.cos(2 * math.pi * t / 5.0); return 0.0, zw + (zr - zw) * s
    if t < 5.6: return 0.0, zw
    u = (t - 5.6) / 5.0
    if u < 1.0: return 0.04 * math.sin(2 * math.pi * u), zw
    return 0.0, zw


DUR = 11.2
m, _ = sim.build_model({"wheel_drive": True, "real_body": True})
d = mujoco.MjData(m)
m.vis.global_.offwidth, m.vis.global_.offheight = W, H
for g in range(m.ngeom):                           # 먼 쪽 다리는 흐리게
    nm = m.body(m.geom_bodyid[g]).name
    if nm.startswith(("FL_", "BL_")) or nm.startswith("limit_left"): m.geom_rgba[g][3] = min(m.geom_rgba[g][3], 0.30)
r = mujoco.Renderer(m, H, W)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.azimuth, cam.elevation, cam.distance = 198.0, -9.0, 0.60
opt = mujoco.MjvOption()
base = m.body("base_link").id
jh, jk = m.joint(f"{LEG}_hip").id, m.joint(f"{LEG}_knee").id
wb = m.body(f"{LEG}_wheel_link").id
fovy = m.vis.global_.fovy


def pose(y, z):
    qh, qk = ik(y, z)
    d.qpos[:] = m.qpos0; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[0:3] = [0, 0, 0.4]
    for Lg in ("FL", "FR", "BL", "BR"):
        d.qpos[m.jnt_qposadr[m.joint(f"{Lg}_hip").id]] = qh
        d.qpos[m.jnt_qposadr[m.joint(f"{Lg}_knee").id]] = qk
    mujoco.mj_kinematics(m, d)
    d.qpos[2] += WR - min(d.xpos[m.body(f"{Lg}_wheel_link").id][2] for Lg in ("FL", "FR", "BL", "BR"))
    mujoco.mj_forward(m, d)
    return qh, qk


def P(p):
    az, el = math.radians(cam.azimuth), math.radians(cam.elevation)
    fw = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    pos = np.array(cam.lookat) - cam.distance * fw
    rt = np.cross(fw, [0, 0, 1.0]); rt /= np.linalg.norm(rt); up = np.cross(rt, fw)
    q = np.asarray(p, float) - pos; zc = q @ fw; k = (H / 2) / math.tan(math.radians(fovy) / 2)
    return np.array([W / 2 + k * (q @ rt) / zc, H / 2 - k * (q @ up) / zc])


def draw(y, z):
    qh, qk = pose(y, z)
    hip0 = d.xanchor[jh].copy()
    cam.lookat[:] = [hip0[0] - 0.02, 0.0, 0.135]      # 몸통 높이가 바뀌어도 바닥 기준으로 고정
    r.update_scene(d, cam, scene_option=opt); img = r.render()
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1]); ax.imshow(img); ax.set_xlim(0, W); ax.set_ylim(H, 0); ax.axis("off")

    def arrow(a, b, col, lw=2.6, ms=15):
        ax.add_patch(FancyArrowPatch(P(a), P(b), arrowstyle="-|>", mutation_scale=ms, color=col, lw=lw, shrinkA=0, shrinkB=0, zorder=5))

    def txt(p, s, col, fs=20, dx=0, dy=0, **kw):
        q = P(p) if len(p) == 3 else np.asarray(p)
        ax.text(q[0] + dx, q[1] + dy, s, color=col, fontsize=fs, ha="center", va="center", zorder=6, **kw)

    def frame(o, name, ln, col, nm_off, sub, axes=("x", "y", "z")):
        for vec, a in zip(np.eye(3), "xyz"):
            if a not in axes: continue
            arrow(o, o + ln * vec, col)
            e = P(o + ln * vec); s = P(o + ln * vec) - P(o); s = s / (np.linalg.norm(s) + 1e-9)
            ax.text(e[0] + 17 * s[0], e[1] + 17 * s[1], f"${a}_{{{sub}}}$", color=col, fontsize=17, ha="center", va="center", zorder=6)
        q = P(o); ax.text(q[0] + nm_off[0], q[1] + nm_off[1], name, color=col, fontsize=21, ha="center", va="center", zorder=6)

    hip, knee, wh = d.xanchor[jh].copy(), d.xanchor[jk].copy(), d.xpos[wb].copy()
    # {W} 바닥, {B} 몸통, {H} 고관절 (축 방향은 {B} 와 같고 x_H = 고관절 회전축)
    frame(np.array([hip[0] + 0.03, -0.16, 0.0]), r"$\{W\}$", 0.045, NAVY, (-6, 34), "W")
    frame(d.xpos[base].copy() + np.array([0, -0.03, 0.045]), r"$\{B\}$", 0.035, NAVY, (-34, -12), "B")
    frame(hip, r"$\{H\}$", 0.04, ORANGE, (-30, -30), "H", axes=("y", "z"))
    # 링크
    for a_, b_ in ((hip, knee), (knee, wh)):
        pa, pb = P(a_), P(b_); ax.plot([pa[0], pb[0]], [pa[1], pb[1]], color=ORANGE, lw=4.5, solid_capstyle="round", alpha=0.9, zorder=4)
    for p_ in (hip, knee, wh):
        q = P(p_); ax.plot(q[0], q[1], "o", ms=10, mfc="white", mec=ORANGE, mew=3, zorder=6)
    for a_, b_ in ((hip, knee), (knee, wh)):                         # 링크 바깥쪽에 L
        pa, pb = P(a_), P(b_); mid = (pa + pb) / 2; n = np.array([pb[1] - pa[1], pa[0] - pb[0]]); n /= np.linalg.norm(n)
        if n[0] < 0: n = -n
        ax.text(*(mid + 26 * n), "$L$", color=ORANGE, fontsize=21, ha="center", va="center", zorder=6)
    # d, 그리고 y, −z 성분
    ph, pw = P(hip), P(wh)
    ax.plot([ph[0], pw[0]], [ph[1], pw[1]], ls=(0, (6, 5)), color=NAVY, lw=2.2, zorder=4)
    dm = (ph + pw) / 2; nd = np.array([pw[1] - ph[1], ph[0] - pw[0]]); nd /= np.linalg.norm(nd)
    if nd[0] > 0: nd = -nd
    ax.text(*(dm + 22 * nd), "$d$", color=NAVY, fontsize=21, ha="center", va="center", zorder=6)
    c_ = np.array([hip[0], hip[1], wh[2]])
    pc = P(c_)
    if abs(y) > 0.006:
        ax.plot([pc[0], pw[0]], [pc[1], pw[1]], ls=":", color=INK, lw=2, zorder=4)
        ax.text((pc[0] + pw[0]) / 2, (pc[1] + pw[1]) / 2 + 40, "$y$", color=INK, fontsize=19, ha="center", va="center", zorder=6)
    ax.text(pw[0] + 54, pw[1] + 50, r"$\mathbf{p}=(y,\,z)$", color=INK, fontsize=19, ha="center", va="center", zorder=6)

    def arc(center, v0, ang, rad, name):
        pts = []
        for t in np.linspace(0, ang, 40):
            c, s = math.cos(t), math.sin(t)
            pts.append(P(center + rad * np.array([[1, 0, 0], [0, c, -s], [0, s, c]]) @ v0))
        pts = np.array(pts); ax.plot(pts[:, 0], pts[:, 1], color=ORANGE, lw=2.4, zorder=5)
        if abs(ang) > 0.05:
            ax.add_patch(FancyArrowPatch(pts[-3], pts[-1], arrowstyle="-|>", mutation_scale=13, color=ORANGE, lw=2.2, zorder=5))
        mid = pts[len(pts) // 2]; out = mid - P(center); out /= np.linalg.norm(out) + 1e-9
        ax.text(*(mid + 28 * out), name, color=ORANGE, fontsize=21, ha="center", va="center", zorder=6)

    down = np.array([0, 0, -1.0])
    pd = P(hip + 0.07 * down); ax.plot([ph[0], pd[0]], [ph[1], pd[1]], ls="--", color=GRAY, lw=1.6, zorder=4)
    arc(hip, down, qh, 0.05, "$q_h$")
    th = (knee - hip) / np.linalg.norm(knee - hip)
    pe, pk = P(knee + 0.05 * th), P(knee); ax.plot([pk[0], pe[0]], [pk[1], pe[1]], ls="--", color=GRAY, lw=1.6, zorder=4)
    arc(knee, th, qk, 0.038, "$q_k$")
    # 지금 값
    s1 = rf"$y={y * 1000:+.0f}\ \mathrm{{mm}},\ \ z={z * 1000:.0f}\ \mathrm{{mm}}$"
    s2 = rf"$q_h={math.degrees(qh):+.1f}^\circ,\ \ q_k={math.degrees(qk):.1f}^\circ$"
    fig.text(0.035, 0.955, s1, color=INK, fontsize=21, ha="left", va="top")
    fig.text(0.035, 0.905, s2, color=ORANGE, fontsize=21, ha="left", va="top")
    fig.text(0.965, 0.955, r"$L=100\ \mathrm{mm}$", color=ORANGE, fontsize=19, ha="right", va="top")
    fig.canvas.draw()
    out = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy(); plt.close(fig)
    return out


if TEST:
    from PIL import Image
    ims = [Image.fromarray(draw(*p)) for p in ((0.0, -0.160), (0.0, -0.0923), (0.04, -0.160))]
    c = Image.new("RGB", (W * 3, H), "white")
    for i, im in enumerate(ims): c.paste(im, (W * i, 0))
    c.save(OUT); print("그림:", OUT); sys.exit()

n = int(DUR * FPS)
ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                       "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-movflags", "+faststart", OUT], stdin=subprocess.PIPE)
for i in range(n):
    fr = draw(*path(i / FPS))
    if i == 0:
        from PIL import Image
        Image.fromarray(fr).save(OUT.rsplit(".", 1)[0] + "_첫장.png")
    ff.stdin.write(fr.tobytes())
ff.stdin.close(); ff.wait()
print("영상:", OUT, n, "프레임")
