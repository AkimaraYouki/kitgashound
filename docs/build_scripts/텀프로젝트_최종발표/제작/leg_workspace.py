"""다리 작업영역 (바퀴 중심이 갈 수 있는 곳, 고관절 기준 y-z 평면) 계산.
관절 범위 = 펌웨어 그대로: 고관절 ±90° (서보 500–2500 us, servo_zero_assembly J[].lo/hi), 무릎은 qc_base.h ik() 의 d ≤ D_MAXK (198 mm) 와
qc_legs.h q() 의 d ≥ D_SAFE − 4 mm (90 mm) → q_k = 16.2° … 126.5°.
그 안에서 시뮬 모델 (robot_dynamic4, self_collision: 정강이·바퀴·허벅지 ↔ 몸통) 로 FR 다리를 1° 간격으로 놓아 보고, 몸통과 닿는 자세는 뺌.
→ fig/leg_workspace.npz (qh, qk 격자, ok 마스크), 미리보기 png.
사용: python3 leg_workspace.py [미리보기.png]"""
import math, os, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4"); os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.expanduser("~/arduino_quad")
sys.path[:0] = [HERE, ROOT, os.path.join(ROOT, "arduino", "sil")]
import numpy as np, mujoco
import sim

L = 0.100
D_MIN, D_MAX = 0.094 - 0.004, 0.198
QK_LO, QK_HI = 2 * math.acos(D_MAX / (2 * L)), 2 * math.acos(D_MIN / (2 * L))
QH = np.radians(np.arange(-90, 90.01, 1.0))
QK = np.linspace(QK_LO, QK_HI, int(round(math.degrees(QK_HI - QK_LO))) + 1)
LEG = "FR"

m, _ = sim.build_model({"wheel_drive": True, "real_body": True, "self_collision": True})
d = mujoco.MjData(m)
base = m.body("base_link").id
leg_bodies = {m.body(f"{LEG}_{n}").id for n in ("thigh", "shin", "wheel_link") if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{LEG}_{n}") >= 0}
ah = m.jnt_qposadr[m.joint(f"{LEG}_hip").id]; ak = m.jnt_qposadr[m.joint(f"{LEG}_knee").id]
# 나머지 다리는 걷기 자세 (y 0, z −160 mm)
q0h = math.atan2(0, 0.160) - math.acos(0.160 / (2 * L)); q0k = 2 * math.acos(0.160 / (2 * L))
d.qpos[:] = m.qpos0; d.qpos[0:3] = [0, 0, 0.6]; d.qpos[3:7] = [1, 0, 0, 0]
for Lg in ("FL", "FR", "BL", "BR"):
    d.qpos[m.jnt_qposadr[m.joint(f"{Lg}_hip").id]] = q0h; d.qpos[m.jnt_qposadr[m.joint(f"{Lg}_knee").id]] = q0k

ok = np.zeros((len(QH), len(QK)), bool)
for i, qh in enumerate(QH):
    for j, qk in enumerate(QK):
        d.qpos[ah], d.qpos[ak] = qh, qk
        mujoco.mj_forward(m, d)
        hit = False
        for c in d.contact[:d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if ((b1 == base and b2 in leg_bodies) or (b2 == base and b1 in leg_bodies)) and c.dist < 0:
                hit = True; break
        ok[i, j] = not hit
print(f"격자 {ok.size} 개 중 닿지 않음 {ok.sum()} 개 ({ok.mean() * 100:.0f} %), 다리 몸 {sorted(m.body(b).name for b in leg_bodies)}")
for i in range(0, len(QH), 15):
    row = ok[i]; js = np.where(row)[0]
    print(f"  q_h {math.degrees(QH[i]):+5.0f}°: 무릎 가능 {('%.0f~%.0f°' % (math.degrees(QK[js[0]]), math.degrees(QK[js[-1]]))) if len(js) else '없음'}"
          f"{'' if len(js) == 0 or len(js) == js[-1] - js[0] + 1 else ' (끊김)'}")
np.savez(os.path.join(HERE, "fig", "leg_workspace.npz"), qh=QH, qk=QK, ok=ok)

if len(sys.argv) > 1:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    H, K = np.meshgrid(QH, QK, indexing="ij")
    Y = L * np.sin(H) + L * np.sin(H + K); Z = -L * np.cos(H) - L * np.cos(H + K)
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.scatter(Y[~ok] * 1000, Z[~ok] * 1000, s=2, c="#cccccc", label="몸통과 닿음")
    ax.scatter(Y[ok] * 1000, Z[ok] * 1000, s=2, c="#C55A11", label="가능")
    ax.plot(0, 0, "ko"); ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.set_xlabel("y [mm] (앞 +)"); ax.set_ylabel("z [mm]")
    fig.savefig(sys.argv[1], dpi=110, bbox_inches="tight"); print("미리보기:", sys.argv[1])
