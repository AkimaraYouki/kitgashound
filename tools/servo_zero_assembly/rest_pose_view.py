"""사진 (12-17) 으로 추정한 '바닥에 놓고 힘 뺀 자세' 를 MuJoCo 로 보기.
  python3 rest_pose_view.py            # 창 (마우스로 돌려 보기)
  python3 rest_pose_view.py --shot a.png
펌웨어 관절각 (모든 다리 같음): 고관절 QH, 무릎 QK. MuJoCo 관절각 = 펌웨어 관절각.
서보가 그 자세를 잡은 채 바닥에 내려놓고 1 초 자리 잡게 한 뒤 보여 줌.
"""
import argparse, math, os, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4")
sys.path.insert(0, os.path.expanduser("~/arduino_quad"))
import numpy as np
import mujoco
import sim

QH, QK = -49.5, 151.0          # deg  사진에서 잰 값 (허벅지 뒤아래 49.5°, 무릎 151°)

ap = argparse.ArgumentParser()
ap.add_argument("--shot")
ap.add_argument("--qh", type=float, default=QH)
ap.add_argument("--qk", type=float, default=QK)
a = ap.parse_args()

m, c = sim.build_model({})
d = mujoco.MjData(m)
adr = [m.jnt_qposadr[m.joint(j).id] for j in sim.JOINTS]
q = [math.radians(a.qh), math.radians(a.qk)] * 4
d.qpos[3] = 1
for i, v in enumerate(q):
    d.qpos[adr[i]] = v
d.qpos[2] = 0.3
mujoco.mj_forward(m, d)
zmin = min(d.geom_xpos[g][2] - m.geom_rbound[g] for g in range(m.ngeom) if m.geom_bodyid[g] > 0 and m.geom_contype[g])
d.qpos[2] += 0.01 - zmin
d.ctrl[:8] = q
if m.nu > 8:
    d.ctrl[8:] = 0
mujoco.mj_forward(m, d)
for _ in range(int(1.0 / m.opt.timestep)):
    mujoco.mj_step(m, d)
base = m.body("base_link").id
qn = [math.degrees(d.qpos[adr[i]]) for i in range(8)]
print(f"설정 고관절 {a.qh}° 무릎 {a.qk}° → 자리 잡은 뒤 관절 (펌웨어 각): " + " ".join(f"{v:.0f}" for v in qn))
print(f"몸통 높이 {d.xpos[base][2] * 1000:.0f} mm")
if a.shot:
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    r = mujoco.Renderer(m, 720, 1280)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = d.xpos[base]
    cam.distance, cam.azimuth, cam.elevation = 0.55, 0.0, -5.0
    r.update_scene(d, cam)
    import PIL.Image
    PIL.Image.fromarray(r.render()).save(a.shot)
else:
    import mujoco.viewer
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = d.xpos[base]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 0.6, 0.0, -10.0
        import time
        while v.is_running():
            mujoco.mj_step(m, d)
            v.sync()
            time.sleep(m.opt.timestep)
