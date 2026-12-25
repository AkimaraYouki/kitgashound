"""18쪽 다리 역기구학 그림: 시뮬 모델 (실제 메시) 렌더 위에 좌표계 {W} {B} {H}, 링크 L, 관절각 q_h q_k, 거리 d, 발끝 p = (y, z) 표기.
자세는 펌웨어 qc_base.h ik() 그대로 계산해 넣고, 그림의 점은 모델에서 잰 관절 위치를 화면에 투영 (식과 모델이 맞는지 같이 확인).
사용: cd ~/arduino_quad && python3 make_ik_figure.py 출력.png"""
import math, os, sys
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
Y, Z, L, WR = 0.03, -0.14, 0.100, 0.03            # 발끝 (바퀴 중심) 목표: 고관절 기준 앞 30 mm, 아래 140 mm
NAVY, ORANGE, INK, GRAY = "#3D5888", "#C55A11", "#262626", "#8A9099"
plt.rcParams.update({"mathtext.fontset": "stix", "font.family": "STIXGeneral"})


def ik(y, z):                                       # qc_base.h ik() 와 같음
    d = math.hypot(y, z); qk = 2 * math.acos(min(1.0, d / (2 * L))); return math.atan2(y, -z) - qk / 2, qk


m, _ = sim.build_model({"wheel_drive": True, "real_body": True})
d = mujoco.MjData(m)
qh, qk = ik(Y, Z)
d.qpos[:] = m.qpos0; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[2] = 0.4
for Lg in ("FL", "FR", "BL", "BR"):
    d.qpos[m.jnt_qposadr[m.joint(f"{Lg}_hip").id]] = qh
    d.qpos[m.jnt_qposadr[m.joint(f"{Lg}_knee").id]] = qk
mujoco.mj_kinematics(m, d)
d.qpos[2] += WR - min(d.xpos[m.body(f"{Lg}_wheel_link").id][2] for Lg in ("FL", "FR", "BL", "BR"))
mujoco.mj_forward(m, d)
base = m.body("base_link").id
hip = d.xanchor[m.joint("FL_hip").id].copy(); knee = d.xanchor[m.joint("FL_knee").id].copy(); wh = d.xpos[m.body("FL_wheel_link").id].copy()
v = d.xmat[base].reshape(3, 3).T @ (wh - hip)
print(f"모델: 고관절→바퀴 y {v[1] * 1000:.1f} mm, z {v[2] * 1000:.1f} mm (목표 {Y * 1000:.0f}, {Z * 1000:.0f}),  q_h {math.degrees(qh):.1f}°, q_k {math.degrees(qk):.1f}°,"
      f"  허벅지 {np.linalg.norm(knee - hip) * 1000:.1f} mm, 정강이 {np.linalg.norm(wh - knee) * 1000:.1f} mm")

W, H = 2000, 1500
m.vis.global_.offwidth, m.vis.global_.offheight = W, H
r = mujoco.Renderer(m, H, W)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.lookat[:] = [hip[0] + 0.05, hip[1] - 0.06, 0.11]
cam.azimuth, cam.elevation, cam.distance = -28.0, -14.0, 0.78
opt = mujoco.MjvOption(); opt.geomgroup[:] = 1
for g in range(m.ngeom):                           # 앞왼 다리를 빼고 살짝 투명하게 → 표기가 잘 보이게
    b = m.geom_bodyid[g]; nm = m.body(b).name
    if b != 0 and not nm.startswith("FL_"): m.geom_rgba[g][3] = min(m.geom_rgba[g][3], 0.55)
r.update_scene(d, cam, scene_option=opt)
img = r.render()
fovy = m.vis.global_.fovy


def P(p):
    az, el = math.radians(cam.azimuth), math.radians(cam.elevation)
    fw = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    pos = np.array(cam.lookat) - cam.distance * fw
    rt = np.cross(fw, [0, 0, 1.0]); rt /= np.linalg.norm(rt); up = np.cross(rt, fw)
    q = np.asarray(p, float) - pos; zc = q @ fw; k = (H / 2) / math.tan(math.radians(fovy) / 2)
    return np.array([W / 2 + k * (q @ rt) / zc, H / 2 - k * (q @ up) / zc])


fig = plt.figure(figsize=(W / 200, H / 200), dpi=200)
ax = fig.add_axes([0, 0, 1, 1]); ax.imshow(img); ax.set_xlim(0, W); ax.set_ylim(H, 0); ax.axis("off")


def arrow(a, b, col, lw=2.6, ms=16):
    ax.add_patch(FancyArrowPatch(P(a), P(b), arrowstyle="-|>", mutation_scale=ms, color=col, lw=lw, shrinkA=0, shrinkB=0))


def label(p, s, col, dx=0, dy=0, fs=17, **kw):
    q = P(p); ax.text(q[0] + dx, q[1] + dy, s, color=col, fontsize=fs, ha="center", va="center", **kw)


def frame(o, name, ln, col, dxy=(0, 0), axes="xyz", sub=""):
    for k, (vec, nm) in enumerate(zip(np.eye(3), "xyz")):
        if nm not in axes: continue
        arrow(o, o + ln * vec, col)
        e = P(o + ln * 1.18 * vec); ax.text(e[0], e[1], f"${nm}_{{{sub}}}$", color=col, fontsize=15, ha="center", va="center")
    q = P(o); ax.text(q[0] + dxy[0], q[1] + dxy[1], name, color=col, fontsize=18, ha="center", va="center", fontweight="bold")


# {W} 바닥, {B} 몸통 원점
w0 = np.array([hip[0] - 0.13, hip[1] + 0.16, 0.0])
frame(w0, r"$\{W\}$", 0.06, NAVY, (-30, 22), sub="W")
b0 = d.xpos[base].copy()
frame(b0, r"$\{B\}$", 0.06, NAVY, (34, -18), sub="B")
# {H} 앞왼 고관절: y_H 앞, z_H 위, x_H = 고관절 회전축
frame(hip, r"$\{H\}$", 0.05, ORANGE, (-34, -26), sub="H")

# 링크와 관절
for a_, b_ in ((hip, knee), (knee, wh)):
    pa, pb = P(a_), P(b_); ax.plot([pa[0], pb[0]], [pa[1], pb[1]], color=ORANGE, lw=5, solid_capstyle="round", alpha=0.9)
for p_, s_ in ((hip, ""), (knee, ""), (wh, "")):
    q = P(p_); ax.plot(q[0], q[1], "o", ms=11, mfc="white", mec=ORANGE, mew=3)
label((hip + knee) / 2, "$L$", ORANGE, dx=-26, dy=6, fs=20)
label((knee + wh) / 2, "$L$", ORANGE, dx=24, dy=4, fs=20)
# d: 고관절 → 바퀴 중심
ph, pw = P(hip), P(wh); ax.plot([ph[0], pw[0]], [ph[1], pw[1]], ls=(0, (6, 5)), color=NAVY, lw=2.2)
label(hip + 0.55 * (wh - hip), "$d$", NAVY, dx=20, dy=0, fs=20)
# y, −z 성분
c_ = hip + np.array([0, Y, 0])
for a_, b_ in ((hip, c_), (c_, wh)):
    pa, pb = P(a_), P(b_); ax.plot([pa[0], pb[0]], [pa[1], pb[1]], ls=":", color=GRAY, lw=2)
label((hip + c_) / 2, "$y$", INK, dy=-18, fs=18)
label((c_ + wh) / 2, "$-z$", INK, dx=26, fs=18)
label(wh, r"$\mathbf{p}=(y,\,z)$", INK, dx=6, dy=62, fs=18)


def arc(center, v0, ang, rad, col, name, off):
    """중심에서 v0 (단위, y-z 평면) 를 x 축으로 ang 만큼 돌리는 호."""
    pts = []
    for t in np.linspace(0, ang, 40):
        c, s = math.cos(t), math.sin(t)
        R = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
        pts.append(P(center + rad * R @ v0))
    pts = np.array(pts); ax.plot(pts[:, 0], pts[:, 1], color=col, lw=2.4)
    ax.add_patch(FancyArrowPatch(pts[-4], pts[-1], arrowstyle="-|>", mutation_scale=14, color=col, lw=2.4))
    mid = pts[len(pts) // 2]; ax.text(mid[0] + off[0], mid[1] + off[1], name, color=col, fontsize=20, ha="center", va="center")


down = np.array([0, 0, -1.0])
pd = P(hip + 0.065 * down); ax.plot([ph[0], pd[0]], [ph[1], pd[1]], ls="--", color=GRAY, lw=1.6)      # 기준: −z_H
# x 축 둘레 회전: +각 = 아래 방향을 앞(+y) 쪽으로. 아래 벡터 (0,0,-1) 을 θ 돌리면 (0, sinθ, -cosθ)
arc(hip, down, qh, 0.045, ORANGE, "$q_h$", (-30, 8))
th = (knee - hip) / np.linalg.norm(knee - hip)
pe = P(knee + 0.05 * th); pk = P(knee); ax.plot([pk[0], pe[0]], [pk[1], pe[1]], ls="--", color=GRAY, lw=1.6)            # 허벅지 연장선
arc(knee, th, qk, 0.035, ORANGE, "$q_k$", (28, -4))
# 고관절 축 (x_H) 둘레 회전 표시
fig.text(0.985, 0.03, r"$L=100\ \mathrm{mm}$", color=ORANGE, fontsize=17, ha="right", va="bottom")
fig.savefig(OUT, dpi=200)
print("그림:", OUT)
