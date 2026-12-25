"""SIL 걷기 흔들림 (12-19): 펌웨어 C++ 걷기 코어 그대로 (수동 모드 D,F/D,B/D,L), 실기 몸 (1.57 kg, 무게중심 COMY mm) + MG996R 규격 서보.
  지표: 롤 · 피치 RMS (°, 수평 기준), 롤피치 각속도 RMS (°/s), 위아래 가속 RMS (m/s²), 최대 기울기, 전진 cm/s · 회전 °/s.
  QC_LIB=다른.so 로 변형 비교. python3 arduino/sil/walk_level_test.py [fwd bwd turn]"""
import ctypes, math, os, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4")
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)
import numpy as np, mujoco, sim, footloop as fl, vsensors as VS, climb as CL, mission as MS
from sensor_test import stance_reset, settle
import sil

def run(lib_path=None, cmd="fwd", comy=-10, t_walk=8.0, servo="mg996r_6v"):
    L = sil.lib() if not lib_path else None
    if lib_path:
        old = sil.HERE; sil.HERE = os.path.dirname(lib_path)
        L = ctypes.CDLL(lib_path); sil_L = sil.lib.__wrapped__ if hasattr(sil.lib, "__wrapped__") else None
        sil.HERE = old
        for k, v in dict(qc_new=([ctypes.c_int], ctypes.c_void_p), qc_imu=([ctypes.c_void_p, sil.D3, sil.D3, ctypes.c_double], None),
                         qc_tick50=([ctypes.c_void_p, ctypes.c_double, ctypes.c_double, sil.D2, sil.D8, sil.D3], None),
                         qc_tick15=([ctypes.c_void_p, ctypes.c_double, ctypes.c_double, sil.D5, sil.D2, ctypes.c_double, sil.D3], None),
                         qc_pop=([ctypes.c_char_p, ctypes.c_int], ctypes.c_int)).items():
            getattr(L, k).argtypes = v[0]
            if v[1]: getattr(L, k).restype = v[1]
    L.qc_cmd.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    sim.REAL_BODY["com_y"] = comy / 1000
    cond = {"wheel_drive": True, "self_collision": True, "real_body": True, **(sim.SERVO_SPEC[servo] if servo else {})}
    pstep = math.radians(cond.get("pwm_step_deg", 0))
    m, c = sim.build_model(cond)
    vs = VS.VirtualSensors(m); d = mujoco.MjData(m)
    stance_reset(m, d, MS.RIDE_H, fl.KNEES_ALL_BACK); settle(m, d, 0.5)
    base = m.body("base_link").id
    R_bi = d.xmat[base].reshape(3, 3).T @ d.xmat[vs.imu].reshape(3, 3)
    wd = [m.jnt_dofadr[m.joint(f"{Lg}_wheel").id] for Lg in CL.LEGS]
    R = L.qc_new(0)
    ts = m.opt.timestep; nleg, nctl, nimu = round(0.02 / ts), round((1 / 15) / ts), max(1, round(0.005 / ts))
    q8, w3, vel6 = sil.D8(), sil.D3(), np.zeros(6)
    D = {"fwd": "D,F,100", "bwd": "D,B,100", "turn": "D,L,100"}[cmd]
    T0, T1 = 6.0, 6.0 + t_walk
    once = [(1.5, "M,M"), (2.0, "W,1")]
    buf = ctypes.create_string_buffer(128)
    rp, angv, az, tilt_max, p0, p1, k, vz0 = [], [], [], 0.0, None, None, 0, 0.0
    yaw = lambda: math.atan2(-d.xmat[base][1], d.xmat[base][4])
    while k * ts < T1:
        t = k * ts
        while once and t >= once[0][0]: L.qc_cmd(R, once.pop(0)[1].encode())
        if 4.0 <= t and k % round(0.2 / ts) == 0: L.qc_cmd(R, D.encode())
        if k % nleg == 0:
            L.qc_tick50(R, t, 0.02, sil.D2(0, 0), q8, w3)
            d.ctrl[:8] = [round(x / pstep) * pstep for x in q8] if pstep else list(q8)
            d.ctrl[8:12] = [-w3[0], -w3[1], -w3[0], -w3[1]]
            m.dof_frictionloss[wd] = CL.CT["wheel_hold"] if w3[2] else 0.005
        if k % nctl == 0:
            L.qc_tick15(R, t, 1 / 15, sil.D5(*[float("nan")] * 5), sil.D2(0, 0), 0.0, w3)
            while L.qc_pop(buf, 128): pass
        if k % nimu == 0:
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, vs.imu, vel6, 1)
            up = d.xmat[vs.imu].reshape(3, 3)[2, :]
            L.qc_imu(R, sil.D3(*(R_bi @ vel6[:3])), sil.D3(*(R_bi @ up)), nimu * ts)
        if t >= T0 and k % 10 == 0:
            Rm = d.xmat[base].reshape(3, 3)
            rp.append((math.degrees(math.asin(np.clip(Rm[2, 0], -1, 1))), math.degrees(math.asin(np.clip(Rm[2, 1], -1, 1)))))
            angv.append(d.qvel[3:5].copy()); az.append((d.qvel[2] - vz0) / (10 * ts)); vz0 = d.qvel[2]
            tilt_max = max(tilt_max, math.degrees(math.acos(min(1, d.xmat[base][8]))))
            if p0 is None: p0 = (d.xpos[base][:2].copy(), yaw())
        mujoco.mj_step(m, d); k += 1
    p1 = (d.xpos[base][:2].copy(), yaw())
    rp = np.array(rp); angv = np.degrees(np.array(angv)); az = np.array(az[1:])
    dyaw = math.degrees(math.atan2(math.sin(p1[1] - p0[1]), math.cos(p1[1] - p0[1])))
    return dict(roll=float(np.sqrt(np.mean(rp[:, 0] ** 2))), pitch=float(np.sqrt(np.mean(rp[:, 1] ** 2))),
                rollm=float(np.mean(rp[:, 0])), pitchm=float(np.mean(rp[:, 1])),
                angv=float(np.sqrt(np.mean(angv ** 2))), az=float(np.sqrt(np.mean(az ** 2))), tilt=tilt_max,
                v=float(np.linalg.norm(p1[0] - p0[0]) / t_walk * 100), w=dyaw / t_walk, fell=tilt_max > 45)

if __name__ == "__main__":
    for c_ in (sys.argv[1:] or ["fwd", "bwd", "turn"]):
        r = run(os.environ.get("QC_LIB"), c_)
        print(c_, {k: round(v, 2) if isinstance(v, float) else v for k, v in r.items()})
