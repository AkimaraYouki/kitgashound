"""SIL 수동 모드: 앱 명령 (M,M → W,1 → D,F,60 반복 → 끊김 → W,0 → D,F,60) 을 코어에 그대로 넣어 평지에서 확인."""
import ctypes, math, os, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)
import numpy as np, mujoco, sim, footloop as fl, vsensors as VS, climb as CL, mission as MS
from sensor_test import stance_reset, settle
import sil
L = sil.lib()
L.qc_cmd.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
m, c = sim.build_model({"wheel_drive": True, "self_collision": True})
vs = VS.VirtualSensors(m)
d = mujoco.MjData(m)
stance_reset(m, d, MS.RIDE_H, fl.KNEES_ALL_BACK); settle(m, d, 0.5)
base = m.body("base_link").id
R_bi = d.xmat[base].reshape(3, 3).T @ d.xmat[vs.imu].reshape(3, 3)
wd = [m.jnt_dofadr[m.joint(f"{Lg}_wheel").id] for Lg in CL.LEGS]
R = L.qc_new(0)
ts = m.opt.timestep; nleg, nctl, nimu = round(0.02 / ts), round((1 / 15) / ts), max(1, round(0.005 / ts))
q8, w3, vel6 = sil.D8(), sil.D3(), np.zeros(6)
plan = [(1.5, "M,M"), (2.0, "W,1")] + [(6.0 + 0.3 * i, "D,F,60") for i in range(10)] + [(12.0, "W,0")] + [(16.0 + 0.3 * i, "D,F,60") for i in range(10)]
plan.sort()
buf = ctypes.create_string_buffer(128)
marks = {}
k = 0
while k * ts < 22.0:
    t = k * ts
    while plan and t >= plan[0][0]:
        L.qc_cmd(R, plan.pop(0)[1].encode())
    if k % nleg == 0:
        L.qc_tick50(R, t, 0.02, sil.D2(0, 0), q8, w3)
        d.ctrl[:8] = list(q8); d.ctrl[8:12] = [-w3[0], -w3[1], -w3[0], -w3[1]]
        m.dof_frictionloss[wd] = CL.CT["wheel_hold"] if w3[2] else 0.005
    if k % nctl == 0:
        L.qc_tick15(R, t, 1 / 15, sil.D5(*[float("nan")] * 5), sil.D2(0, 0), 0.0, w3)
        while L.qc_pop(buf, 128):
            if not buf.value.startswith(b"EV"): print(f"  t={t:5.1f} {buf.value.decode()}")
    if k % nimu == 0:
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, vs.imu, vel6, 1)
        up = d.xmat[vs.imu].reshape(3, 3)[2, :]
        L.qc_imu(R, sil.D3(*(R_bi @ vel6[:3])), sil.D3(*(R_bi @ up)), nimu * ts)
    for tm in (5.9, 10.0, 11.9, 15.9, 19.0, 21.9):
        if abs(t - tm) < ts / 2:
            marks[tm] = (float(d.xpos[base][1]), L.qc_state(R).decode(), int(L.qc_get(R, 5)), math.degrees(math.acos(min(1, d.xmat[base][8]))))
    mujoco.mj_step(m, d); k += 1
for tm, (y, st, wk, tilt) in sorted(marks.items()):
    print(f"t={tm:5.1f} y={y:+.3f} m 상태={st} 걷기={wk} 기울기={tilt:.1f}°")
