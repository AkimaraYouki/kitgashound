"""18쪽 영상 (작업영역판): make_ik_anim.py 의 역기구학 동작 (높이 위아래, 발 앞뒤) 다음에 카메라 쪽 앞다리, 뒷다리 순서로 작업영역을 칠함.
작업영역 = 바퀴 중심이 갈 수 있는 곳 (고관절 기준 y-z 평면). 관절 범위는 펌웨어 그대로이고, 몸통에 닿는 자세만 시뮬 모델로 뺌
(leg_workspace.py → fig/leg_workspace.npz (FR), fig/leg_workspace_BR.npz).
  고관절 q_h : 서보 각 = 좌우 부호 × q_h 를 ±90° 로 자름 (servo_zero_assembly J[].lo/hi)
  무릎 q_k  : d = 2L cos(q_k/2) 가 90 mm (qc_legs.h q(), D_SAFE − 4 mm) ~ 198 mm (qc_base.h ik(), D_MAXK) → 16.2° ~ 126.5°
  앞다리 : 뒤로 −70° 부터 정강이가 몸통에 닿음 → q_h −69° ~ +90°, 무릎 전 범위
  뒷다리 : 뒤로는 −90° 까지 괜찮고, 앞으로 갈수록 무릎을 깊이 접으면 정강이가 몸통에 닿음 (q_h 0° 에서 123°, +45° 에서 60°) → +69° 에서 무릎 다 편 자세만 남음
칠하기: 고관절을 한쪽 끝에서 다른 끝으로 돌리는 동안 무릎을 4 번 접었다 폄 (닿지 않는 범위 안에서). 칠한 면 = 지금까지 지난 고관절 각도의 가능한 무릎 범위 전체 (2 링크 정기구학으로 그린 경계).
사용: cd 제작 && python3 make_ik_ws_anim.py 출력.mp4"""
import math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4"); os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.expanduser("~/arduino_quad")
sys.path[:0] = [HERE, ROOT, os.path.join(ROOT, "arduino", "sil")]
import numpy as np, mujoco
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, Polygon
import sim, bright
bright.patch(sim)

OUT = sys.argv[1]
L, WR, FPS = 0.100, 0.03, 30
W, H = 1200, 1160
NAVY, ORANGE, INK, GRAY = "#3D5888", "#C55A11", "#262626", "#7F8790"
plt.rcParams.update({"mathtext.fontset": "stix", "font.family": "STIXGeneral"})
KR = "Noto Sans CJK JP"                             # 한글 들어 있음 (KR 은 matplotlib 목록에 없음)
LEGS = ("FL", "FR", "BL", "BR")
QK_LO, QK_HI = 2 * math.acos(0.198 / (2 * L)), 2 * math.acos(0.090 / (2 * L))
N_FOLD = 4                                          # 칠하는 동안 무릎 접었다 펴기 횟수
LIFT = 0.045                                        # 작업영역 보일 때 몸통을 들어 올림 (198 mm 뻗어도 바닥에 안 닿게)
ZW, ZR = -0.160, -0.0923                            # 걷기, 주행 높이
R90 = math.radians(90.0)


def load_ws(name):
    """npz → (가능한 q_h 처음, 끝, 무릎 상한 함수). 무릎 상한 = q_k 아래 끝부터 이어서 닿지 않는 가장 큰 값."""
    z = np.load(os.path.join(HERE, "fig", name)); qh, qk, ok = z["qh"], z["qk"], z["ok"]
    top = np.full(len(qh), np.nan)
    for i in range(len(qh)):
        if ok[i, 0]:
            j = 0
            while j + 1 < len(qk) and ok[i, j + 1]: j += 1
            top[i] = qk[j]
    return qh, top


# 앞다리: 무릎 전 범위가 되는 구간만 (−69° ~ +90°)
_qh, _top = load_ws("leg_workspace.npz")
_full = np.where(_top >= QK_HI - 1e-6)[0]
FR_A, FR_B = float(_qh[_full[0]]), float(_qh[_full[-1]])
# 뒷다리: 무릎 상한이 줄어드는 모양 그대로 (−90° ~ +69°)
_qhb, _topb = load_ws("leg_workspace_BR.npz")
_v = ~np.isnan(_topb)
BR_A, BR_B = float(_qhb[_v][0]), float(_qhb[_v][-1])
BR_S = float(_qhb[_v][_topb[_v] >= QK_HI - 1e-6][-1])    # 여기까지는 무릎 전 범위


def top_fr(q): return QK_HI
def top_br(q): return float(np.interp(q, _qhb[_v], _topb[_v]))


SPEC = {   # 다리별: 가능한 q_h 범위, 무릎 상한, 색, 몸통에 닿는 곳 (q_h 범위, 아래 경계)
    "FR": dict(a=FR_A, b=FR_B, top=top_fr, col=ORANGE, name="앞다리",
               gray=(-R90, FR_A - math.radians(1), lambda q: QK_LO)),
    "BR": dict(a=BR_A, b=BR_B, top=top_br, col=NAVY, name="뒷다리",
               gray=(BR_S, R90, lambda q: top_br(q) if q <= BR_B else QK_LO)),
}

# ---- 시간표 [s] ----
TA = [0.0, 4.0, 4.5, 8.5, 9.0]                      # 높이 위아래 0–4, 쉼, 발 앞뒤 4.5–8.5, 쉼
T1 = (9.0, 10.2)                                    # 준비: 겹친 그림 흐리게, 몸 들기, 앞다리 시작 자세
SF = (10.2, 16.7)                                   # 앞다리 칠하기
RF = (16.7, 17.6)                                   # 앞다리 경계선, 숫자
T2 = (17.6, 18.9)                                   # 앞다리 걷기 자세로, 뒷다리 시작 자세
SR = (18.9, 25.4)                                   # 뒷다리 칠하기
RR = (25.4, 26.3)                                   # 뒷다리 경계선, 숫자
T4 = (26.3, 27.6)                                   # 뒷다리 걷기 자세로, 두 영역 같이
TH = (27.6, 29.8)                                   # 멈춤
T3 = (29.8, 31.0)                                   # 원래대로 (처음 화면과 이어짐)
DUR = T3[1]


def sm(u): u = min(1.0, max(0.0, u)); return 0.5 - 0.5 * math.cos(math.pi * u)
def ramp(t, a, b): return sm((t - a) / (b - a))
def lerp(a, b, s): return a + (b - a) * s
def lerp2(p, q, s): return (lerp(p[0], q[0], s), lerp(p[1], q[1], s))


def ik(y, z):                                       # qc_base.h ik() 와 같음
    d = math.hypot(y, z); qk = 2 * math.acos(min(1.0, d / (2 * L))); return math.atan2(y, -z) - qk / 2, qk


def fk(qh, qk): return L * math.sin(qh) + L * math.sin(qh + qk), -L * math.cos(qh) - L * math.cos(qh + qk)


QW = ik(0.0, ZW)                                    # 걷기 자세 관절각


def path_a(t):
    """역기구학 구간: 시간 → 발끝 (y, z). 높이 왕복 뒤 앞뒤 왕복."""
    if t < TA[1]:
        s = 0.5 - 0.5 * math.cos(2 * math.pi * t / (TA[1] - TA[0])); return 0.0, ZW + (ZR - ZW) * s
    if TA[2] <= t < TA[3]: return 0.04 * math.sin(2 * math.pi * (t - TA[2]) / (TA[3] - TA[2])), ZW
    return 0.0, ZW


def sweep(leg, u):
    """칠하기 u (0~1) → (q_h, q_k). 고관절은 고르게, 무릎은 아래 끝 ~ 상한 (0.5° 여유) 을 N_FOLD 번 왕복."""
    sp = SPEC[leg]; qh = sp["a"] + (sp["b"] - sp["a"]) * u
    hi = max(QK_LO, sp["top"](qh) - math.radians(0.5))
    return qh, QK_LO + (hi - QK_LO) * (0.5 - 0.5 * math.cos(2 * math.pi * N_FOLD * u))


def state(t):
    """시간 → 다리 관절, 몸 들기, 투명도, 카메라, 칠한 각도."""
    s = dict(lift=0.0, aA=1.0, rFR=1.0, rBR=1.0, cam=("A", "A", 0.0), cover={"FR": None, "BR": None},
             fill={"FR": 0.0, "BR": 0.0}, lab={"FR": 0.0, "BR": 0.0}, w={"FR": 1.0, "BR": 0.0}, hud="FR", paint=None)
    if t < T1[0]:
        q = ik(*path_a(t)); s["q"] = {k: q for k in LEGS}; return s
    q = {k: QW for k in LEGS}
    up, down = ramp(t, *T1), ramp(t, *T3)
    k = up * (1 - down)
    s.update(lift=LIFT * k, aA=1 - k)
    s["fill"]["FR"] = k
    s["rBR"] = 1 - 0.75 * up + 0.75 * ramp(t, *T2)
    s["rFR"] = 1 - 0.75 * ramp(t, *T2) + 0.75 * ramp(t, *T4)
    s["fill"]["BR"] = ramp(t, *T2) * (1 - down)
    s["lab"]["FR"] = ramp(t, *RF) * (1 - down)
    s["lab"]["BR"] = ramp(t, *RR) * (1 - down)
    s["w"]["FR"] = 1 - ramp(t, *T2) + ramp(t, *T4)
    s["w"]["BR"] = ramp(t, *T2) * (1 - down)
    s["hud"] = "BR" if (T2[0] + T2[1]) / 2 <= t < (T4[0] + T4[1]) / 2 else "FR"
    if t < T2[0]: s["cam"] = ("A", "F", up)
    elif t < T4[0]: s["cam"] = ("F", "R", ramp(t, *T2))
    elif t < T3[0]: s["cam"] = ("R", "2", ramp(t, *T4))
    else: s["cam"] = ("2", "A", down)
    f0, r0 = sweep("FR", 0.0), sweep("BR", 0.0)
    # 앞다리
    if t < SF[0]: q["FR"] = lerp2(QW, f0, ramp(t, *T1))
    elif t < SF[1]:
        u = (t - SF[0]) / (SF[1] - SF[0]); q["FR"] = sweep("FR", u); s["cover"]["FR"] = q["FR"][0]; s["paint"] = "FR"
    else: q["FR"] = lerp2(sweep("FR", 1.0), QW, ramp(t, *T2))
    if t >= SF[1]: s["cover"]["FR"] = FR_B
    # 뒷다리
    if t >= T2[0]:
        if t < SR[0]: q["BR"] = lerp2(QW, r0, ramp(t, *T2))
        elif t < SR[1]:
            u = (t - SR[0]) / (SR[1] - SR[0]); q["BR"] = sweep("BR", u); s["cover"]["BR"] = q["BR"][0]; s["paint"] = "BR"
        else: q["BR"] = lerp2(sweep("BR", 1.0), QW, ramp(t, *T4))
        if t >= SR[1]: s["cover"]["BR"] = BR_B
    s["q"] = q
    return s


# ---- 모델 ----
m, _ = sim.build_model({"wheel_drive": True, "real_body": True})
d = mujoco.MjData(m)
m.vis.global_.offwidth, m.vis.global_.offheight = W, H
A0 = m.geom_rgba[:, 3].copy()
GEOMS = {"FR": [], "BR": []}
for g in range(m.ngeom):                            # 먼 쪽 다리는 흐리게, 칠하지 않는 쪽 다리도 그동안 흐리게
    nm = m.body(m.geom_bodyid[g]).name
    if nm.startswith(("FL_", "BL_")) or nm.startswith("limit_left"): A0[g] = min(A0[g], 0.30); m.geom_rgba[g][3] = A0[g]
    for Lg in GEOMS:
        if nm.startswith(Lg + "_"): GEOMS[Lg].append(g)
r = mujoco.Renderer(m, H, W)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.azimuth, cam.elevation = 206.0, -11.0
opt = mujoco.MjvOption()
base = m.body("base_link").id
JH = {Lg: m.joint(f"{Lg}_hip").id for Lg in ("FR", "BR")}
JK = {Lg: m.joint(f"{Lg}_knee").id for Lg in ("FR", "BR")}
WB = {Lg: m.body(f"{Lg}_wheel_link").id for Lg in ("FR", "BR")}
fovy = m.vis.global_.fovy


def pose(q, lift):
    d.qpos[:] = m.qpos0; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[0:3] = [0, 0, 0.4]
    for Lg in LEGS:
        d.qpos[m.jnt_qposadr[m.joint(f"{Lg}_hip").id]], d.qpos[m.jnt_qposadr[m.joint(f"{Lg}_knee").id]] = q[Lg]
    mujoco.mj_kinematics(m, d)
    low = min(d.xpos[m.body(f"{Lg}_wheel_link").id][2] for Lg in ("FL", "BL"))   # 먼 쪽 두 다리는 늘 같은 자세
    d.qpos[2] += WR - low + lift
    mujoco.mj_forward(m, d)


def P(p):
    az, el = math.radians(cam.azimuth), math.radians(cam.elevation)
    fw = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    pos = np.array(cam.lookat) - cam.distance * fw
    rt = np.cross(fw, [0, 0, 1.0]); rt /= np.linalg.norm(rt); up = np.cross(rt, fw)
    q = np.asarray(p, float) - pos; zc = q @ fw; k = (H / 2) / math.tan(math.radians(fovy) / 2)
    return np.array([W / 2 + k * (q @ rt) / zc, H / 2 - k * (q @ up) / zc])


def region(qa, qb, low, high, n=60):
    """관절 영역 {qa ≤ q_h ≤ qb, low(q_h) ≤ q_k ≤ high(q_h)} 의 경계 → (y, z) 점들. q_k 가 0, π 가 아니라 특이점이 없어 경계가 그대로 영역 경계."""
    a = np.linspace(qa, qb, n)
    pts = [fk(x, low(x)) for x in a]
    pts += [fk(qb, y) for y in np.linspace(low(qb), high(qb), n // 3)]
    pts += [fk(x, high(x)) for x in a[::-1]]
    pts += [fk(qa, y) for y in np.linspace(high(qa), low(qa), n // 3)]
    return np.array(pts)


def lo_f(q): return QK_LO


XOFF = {}
pose({k: QW for k in LEGS}, LIFT)
for Lg in ("FR", "BR"):                             # 바퀴 중심 평면은 고관절보다 바깥
    XOFF[Lg] = float(d.xpos[WB[Lg]][0] - d.xanchor[JH[Lg]][0])


def H2W(Lg, hip, yz): return np.array([hip[0] + XOFF[Lg], hip[1] + yz[0], hip[2] + yz[1]])


q_t = {k: QW for k in LEGS}; q_t["FR"] = q_t["BR"] = (0.3, 1.0)
pose(q_t, LIFT)
for Lg in ("FR", "BR"):
    assert np.linalg.norm(d.xpos[WB[Lg]] - H2W(Lg, d.xanchor[JH[Lg]], fk(0.3, 1.0))) < 1.5e-3, Lg


def fit(legs):
    """몸 든 걷기 자세에서 해당 다리들의 ±90° 부채꼴 전체가 여백 안에 들어오는 가장 가까운 카메라."""
    pose({k: QW for k in LEGS}, LIFT)
    pts = np.array([H2W(Lg, d.xanchor[JH[Lg]], p) for Lg in legs for p in region(-R90, R90, lo_f, lambda q: QK_HI)])
    look = np.array([0.0, (pts[:, 1].min() + pts[:, 1].max()) / 2, (pts[:, 2].min() + pts[:, 2].max()) / 2 + 0.012])
    for dist in np.arange(0.45, 1.5, 0.005):
        cam.lookat[:] = look; cam.distance = dist
        sp = np.array([P(p) for p in pts])
        if sp[:, 0].min() > 0.04 * W and sp[:, 0].max() < 0.96 * W and sp[:, 1].min() > 0.17 * H and sp[:, 1].max() < 0.96 * H: break
    return look, float(dist)


CAMS = {"A": (np.array([0.0, -0.005, 0.125]), 0.50), "F": fit(["FR"]), "R": fit(["BR"]), "2": fit(["FR", "BR"])}
print(f"앞다리 q_h {math.degrees(FR_A):+.0f}° ~ {math.degrees(FR_B):+.0f}°, 뒷다리 q_h {math.degrees(BR_A):+.0f}° ~ {math.degrees(BR_B):+.0f}° "
      f"(무릎 전 범위는 {math.degrees(BR_S):+.0f}° 까지), q_k {math.degrees(QK_LO):.1f}° ~ {math.degrees(QK_HI):.1f}°, "
      f"카메라 거리 F {CAMS['F'][1]:.3f} R {CAMS['R'][1]:.3f} 둘 {CAMS['2'][1]:.3f}")

trail = {"FR": [], "BR": []}


def draw(t):
    st = state(t)
    for g in GEOMS["FR"]: m.geom_rgba[g][3] = A0[g] * st["rFR"]
    for g in GEOMS["BR"]: m.geom_rgba[g][3] = A0[g] * st["rBR"]
    pose(st["q"], st["lift"])
    c0, c1, cs = st["cam"]
    cam.lookat[:] = lerp(CAMS[c0][0], CAMS[c1][0], cs); cam.distance = lerp(CAMS[c0][1], CAMS[c1][1], cs)
    r.update_scene(d, cam, scene_option=opt); img = r.render()
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1]); ax.imshow(img); ax.set_xlim(0, W); ax.set_ylim(H, 0); ax.axis("off")
    aA = st["aA"]
    hip = {Lg: d.xanchor[JH[Lg]].copy() for Lg in ("FR", "BR")}
    knee = {Lg: d.xanchor[JK[Lg]].copy() for Lg in ("FR", "BR")}
    wh = {Lg: d.xpos[WB[Lg]].copy() for Lg in ("FR", "BR")}

    def box(a): return dict(boxstyle="round,pad=0.18", fc="white", ec="none", alpha=0.82 * a)

    def arrow(a, b, col, alpha, lw=2.6, ms=15):
        ax.add_patch(FancyArrowPatch(P(a), P(b), arrowstyle="-|>", mutation_scale=ms, color=col, lw=lw, shrinkA=0, shrinkB=0, zorder=5, alpha=alpha))

    def frame(o, name, ln, col, nm_off, sub, alpha, axes=("x", "y", "z")):
        if alpha < 0.02: return
        for vec, a in zip(np.eye(3), "xyz"):
            if a not in axes: continue
            arrow(o, o + ln * vec, col, alpha)
            e = P(o + ln * vec); s = P(o + ln * vec) - P(o); s = s / (np.linalg.norm(s) + 1e-9)
            ax.text(e[0] + 20 * s[0], e[1] + 20 * s[1], f"${a}_{{{sub}}}$", color=col, fontsize=22, ha="center", va="center", zorder=6, bbox=box(alpha), alpha=alpha)
        q = P(o); ax.text(q[0] + nm_off[0], q[1] + nm_off[1], name, color=col, fontsize=26, ha="center", va="center", zorder=6, bbox=box(alpha), alpha=alpha)

    def poly(Lg, pts, **kw):
        ax.add_patch(Polygon(np.array([P(H2W(Lg, hip[Lg], p)) for p in pts]), closed=True, **kw))

    def lab(Lg, yz, s, col, a, fs=24, family=None):
        q = P(H2W(Lg, hip[Lg], yz))
        if -50 < q[0] < W + 50 and -50 < q[1] < H + 50:
            ax.text(q[0], q[1], s, color=col, fontsize=fs, ha="center", va="center", zorder=7, bbox=box(a), alpha=a, family=family)

    # ---- 작업영역: 몸통에 닿는 곳, 칠한 면, 자취, 경계, 숫자 ----
    for Lg in ("FR", "BR"):
        sp, a = SPEC[Lg], st["fill"][Lg]
        if a < 0.01: continue
        ga, gb, glow = sp["gray"]
        poly(Lg, region(ga, gb, glow, lambda q: QK_HI, 40), fc=GRAY, ec=GRAY, lw=1.2, hatch="///", alpha=0.38 * a, zorder=3)
        cv = st["cover"][Lg]
        if cv is not None and cv > sp["a"] + 1e-3:
            poly(Lg, region(sp["a"], cv, lo_f, sp["top"]), fc=sp["col"], ec="none", alpha=0.24 * a, zorder=3)
        if st["paint"] == Lg: trail[Lg].append(fk(*st["q"][Lg]))
        if len(trail[Lg]) > 1:
            tp = np.array([P(H2W(Lg, hip[Lg], p)) for p in trail[Lg]])
            ax.plot(tp[:, 0], tp[:, 1], color=sp["col"], lw=1.6, alpha=0.8 * a, zorder=4, solid_capstyle="round")
    for Lg in ("FR", "BR"):
        sp, a = SPEC[Lg], st["lab"][Lg]
        if a < 0.01: continue
        poly(Lg, region(sp["a"], sp["b"], lo_f, sp["top"], 120), fc="none", ec=sp["col"], lw=2.6, alpha=a, zorder=4)
        ya, za = fk(sp["a"], (QK_LO + sp["top"](sp["a"])) / 2)
        yb, zb = fk(sp["b"], QK_LO)
        if Lg == "FR":
            e1 = 0.198 + 0.030; lab(Lg, (e1 * math.sin(math.radians(55)), -e1 * math.cos(math.radians(55))), r"$d=198\ \mathrm{mm}$", sp["col"], a)
            e2 = 0.090 - 0.030; lab(Lg, (e2 * math.sin(math.radians(58)), -e2 * math.cos(math.radians(58))), r"$d=90\ \mathrm{mm}$", sp["col"], a, fs=21)
            lab(Lg, (yb - 0.005, zb + 0.040), r"$q_h=+90^\circ$", sp["col"], a)
            lab(Lg, (ya + 0.030, za - 0.040), rf"$q_h={math.degrees(sp['a']):.0f}^\circ$", sp["col"], a)
            yg, zg = fk(math.radians(-80), (QK_LO + QK_HI) / 2); lab(Lg, (yg - 0.012, zg + 0.012), "몸통과 닿음", GRAY, a, fs=19, family=KR)
        else:
            lab(Lg, (ya - 0.030, za + 0.030), rf"$q_h={math.degrees(sp['a']):.0f}^\circ$", sp["col"], a)
            lab(Lg, (yb + 0.035, zb - 0.020), rf"$q_h=+{math.degrees(sp['b']):.0f}^\circ$", sp["col"], a)
            qg = math.radians(40); yg, zg = fk(qg, (top_br(qg) + QK_HI) / 2); lab(Lg, (yg, zg), "몸통과 닿음", GRAY, a, fs=19, family=KR)

    # ---- 좌표계, 링크 ----
    frame(np.array([hip["FR"][0] + 0.05, -0.125, 0.0]), r"$\{W\}$", 0.045, NAVY, (-12, 42), "W", aA)
    frame(d.xpos[base].copy() + np.array([0, -0.045, 0.05]), r"$\{B\}$", 0.035, NAVY, (-48, -44), "B", aA)
    for Lg in ("FR", "BR"):
        w, col = st["w"][Lg], SPEC[Lg]["col"]
        if w < 0.02: continue
        frame(hip[Lg], r"$\{H\}$", 0.04, col, (-40, -34), "H", w, axes=("y", "z"))
        for a_, b_ in ((hip[Lg], knee[Lg]), (knee[Lg], wh[Lg])):
            pa, pb = P(a_), P(b_); ax.plot([pa[0], pb[0]], [pa[1], pb[1]], color=col, lw=4.5, solid_capstyle="round", alpha=0.9 * w, zorder=5)
        for p_ in (hip[Lg], knee[Lg], wh[Lg]):
            q = P(p_); ax.plot(q[0], q[1], "o", ms=10, mfc="white", mec=col, mew=3, zorder=6, alpha=w)
    hipF, kneeF, whF = hip["FR"], knee["FR"], wh["FR"]
    qhF, qkF = st["q"]["FR"]; yF, zF = fk(qhF, qkF)
    if aA > 0.02:
        for a_, b_ in ((hipF, kneeF), (kneeF, whF)):                     # 링크 바깥쪽에 L
            pa, pb = P(a_), P(b_); mid = (pa + pb) / 2; n = np.array([pb[1] - pa[1], pa[0] - pb[0]]); n /= np.linalg.norm(n)
            if n[0] < 0: n = -n
            ax.text(*(mid + 30 * n), "$L$", color=ORANGE, fontsize=26, ha="center", va="center", zorder=6, bbox=box(aA), alpha=aA)
        ph, pw = P(hipF), P(whF)
        ax.plot([ph[0], pw[0]], [ph[1], pw[1]], ls=(0, (6, 5)), color=NAVY, lw=2.2, zorder=4, alpha=aA)
        dm = (ph + pw) / 2; nd = np.array([pw[1] - ph[1], ph[0] - pw[0]]); nd /= np.linalg.norm(nd)
        if nd[0] > 0: nd = -nd
        ax.text(*(dm + 26 * nd), "$d$", color=NAVY, fontsize=26, ha="center", va="center", zorder=6, bbox=box(aA), alpha=aA)
        pc = P(np.array([hipF[0], hipF[1], whF[2]]))
        if abs(yF) > 0.006:
            ax.plot([pc[0], pw[0]], [pc[1], pw[1]], ls=":", color=INK, lw=2, zorder=4, alpha=aA)
            ax.text((pc[0] + pw[0]) / 2, (pc[1] + pw[1]) / 2 - 34, "$y$", color=INK, fontsize=24, ha="center", va="center", zorder=6, bbox=box(aA), alpha=aA)
        ax.text(pw[0] + 40, pw[1] + 92, r"$\mathbf{p}=(y,\,z)$", color=INK, fontsize=24, ha="center", va="center", zorder=6, bbox=box(aA), alpha=aA)

        def arc(center, v0, ang, rad, name):
            pts = []
            for tt in np.linspace(0, ang, 40):
                c, s = math.cos(tt), math.sin(tt)
                pts.append(P(center + rad * np.array([[1, 0, 0], [0, c, -s], [0, s, c]]) @ v0))
            pts = np.array(pts); ax.plot(pts[:, 0], pts[:, 1], color=ORANGE, lw=2.4, zorder=5, alpha=aA)
            if abs(ang) > 0.05:
                ax.add_patch(FancyArrowPatch(pts[-3], pts[-1], arrowstyle="-|>", mutation_scale=13, color=ORANGE, lw=2.2, zorder=5, alpha=aA))
            mid = pts[len(pts) // 2]; out = mid - P(center); out /= np.linalg.norm(out) + 1e-9
            ax.text(*(mid + 32 * out), name, color=ORANGE, fontsize=26, ha="center", va="center", zorder=6, bbox=box(aA), alpha=aA)

        down = np.array([0, 0, -1.0])
        pd = P(hipF + 0.07 * down); ax.plot([ph[0], pd[0]], [ph[1], pd[1]], ls="--", color=GRAY, lw=1.6, zorder=4, alpha=aA)
        arc(hipF, down, qhF, 0.05, "$q_h$")
        th = (kneeF - hipF) / np.linalg.norm(kneeF - hipF)
        pe, pk = P(kneeF + 0.05 * th), P(kneeF); ax.plot([pk[0], pe[0]], [pk[1], pe[1]], ls="--", color=GRAY, lw=1.6, zorder=4, alpha=aA)
        arc(kneeF, th, qkF, 0.038, "$q_k$")

    # ---- 지금 값 (칠하는 다리), 범례 ----
    Lh = st["hud"]; qh, qk = st["q"][Lh]; y, z = fk(qh, qk)
    s1 = rf"$y={y * 1000:+.0f}\ \mathrm{{mm}},\ \ z={z * 1000:.0f}\ \mathrm{{mm}}$"
    s2 = rf"$q_h={math.degrees(qh):+.1f}^\circ,\ \ q_k={math.degrees(qk):.1f}^\circ$"
    fig.text(0.035, 0.955, s1, color=INK, fontsize=27, ha="left", va="top")
    fig.text(0.035, 0.895, s2, color=SPEC[Lh]["col"] if aA < 0.5 else ORANGE, fontsize=27, ha="left", va="top")
    fig.text(0.965, 0.955, r"$L=100\ \mathrm{mm}$", color=ORANGE, fontsize=25, ha="right", va="top")
    for i, Lg in enumerate(("FR", "BR")):
        a = st["fill"][Lg]
        if a > 0.01:
            fig.text(0.965, 0.900 - 0.050 * i, SPEC[Lg]["name"], color=SPEC[Lg]["col"], fontsize=21, ha="right", va="top", family=KR, alpha=a,
                     bbox=dict(boxstyle="round,pad=0.25", fc=SPEC[Lg]["col"], ec="none", alpha=0.14 * a))
    fig.canvas.draw()
    out = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy(); plt.close(fig)
    return out


n = int(round(DUR * FPS))
ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                       "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-movflags", "+faststart", OUT], stdin=subprocess.PIPE)
for i in range(n):
    fr = draw(i / FPS)
    if i == 0:
        from PIL import Image
        Image.fromarray(fr).save(OUT.rsplit(".", 1)[0] + "_첫장.png")
    ff.stdin.write(fr.tobytes())
ff.stdin.close(); ff.wait()
print("영상:", OUT, n, "프레임", f"{DUR:.1f} s")
