"""SIL — 메가 펌웨어 제어 코어 (firmware/servo_zero_assembly/qc_*.h) 를 MuJoCo 에서 그대로 돌려 파이썬 제어기(mission.py)와 비교.

  cd ~/arduino_quad && QUAD_ROBOT=robot_dynamic2 python3 arduino/sil/sil.py demo walk 0     # 코스 이름|arena|climb, wheel|walk, 잡음 시드
  (먼저 arduino/sil/build.sh 로 libqc.so)
장면·센서 잡음·주기는 mission.run 과 같음: 다리 50 Hz, 판단 15 Hz, 자이로·가속도 200 Hz. 제어만 C++.
"""
import ctypes, json, math, os, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
import numpy as np

D3 = ctypes.c_double * 3
D8 = ctypes.c_double * 8
D5 = ctypes.c_double * 5
D2 = ctypes.c_double * 2


def lib():
    L = ctypes.CDLL(os.path.join(HERE, "libqc.so"))
    L.qc_new.restype = ctypes.c_void_p
    L.qc_new.argtypes = [ctypes.c_int]
    L.qc_start.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_double]
    L.qc_imu.argtypes = [ctypes.c_void_p, D3, D3, ctypes.c_double]
    L.qc_tick50.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, D2, D8, D3]
    L.qc_tick15.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, D5, D2, ctypes.c_double, D3]
    L.qc_pop.argtypes = [ctypes.c_char_p, ctypes.c_int]
    L.qc_state.restype = ctypes.c_char_p
    L.qc_state.argtypes = [ctypes.c_void_p]
    L.qc_get.restype = ctypes.c_double
    L.qc_get.argtypes = [ctypes.c_void_p, ctypes.c_int]
    L.qc_free.argtypes = [ctypes.c_void_p]
    return L


def run(name="demo", loco="wheel", seed=0, t_max=None, noise=True, video=None):
    import mujoco
    import sim
    import footloop as fl
    import arena as AR
    import vsensors as VS
    import courses as CO
    import climb as CL
    import mission as MS
    from sensor_test import stance_reset, settle
    L = lib()
    rng = np.random.default_rng(seed)
    world, maze_mode = None, False
    if name in ("arena", "climb"):
        A = AR.load()
        if name == "climb":
            A = dict(A, terrain=A["terrain"][:2])
        D = AR.doors(A)
        gx, gy = D[4][1] + np.array([0.06, 0.0]) if D[4][0] == "V" else D[4][1] + np.array([0, 0.06])
        gas = (float(gx), float(gy), 0.0, 4000.0)
        edit = lambda s: AR.add_to_spec(s, A, gas=gas)          # noqa: E731
        p0, yaw0 = MS.start_pose(A)
        t_max = t_max or 400
        dyn = None
    else:
        world = CO.courses()[name]
        maze_mode = "maze_seed" in world
        gas = world.get("gas")
        edit = lambda s: CO.add_to_spec(s, world)                # noqa: E731
        p0, yaw0 = np.array(world["start"][:2]), world["start"][2]
        t_max = t_max or world["t_max"]
        dyn = CO.Dyn(world)
        loco = "wheel" if maze_mode else loco
    walk = loco == "walk"
    m, c = sim.build_model({"wheel_drive": True, "self_collision": True}, edit=edit)
    vs = VS.VirtualSensors(m, tune=dict(gas_sigma=0.25), gas_sources=[gas] if gas else [])
    dyn_ids = [m.body_mocapid[m.body(f"dyn{i}").id] for i in range(len(world.get("dyn", [])))] if world else []
    d = mujoco.MjData(m)
    import walkdrive as WDR
    h0 = WDR.calibrated(dict(WDR.WD, h=0.16))["h"] if walk else MS.RIDE_H
    stance_reset(m, d, h0, fl.KNEES_ALL_BACK)
    d.qpos[0], d.qpos[1] = p0
    qq = np.zeros(4)
    mujoco.mju_axisAngle2Quat(qq, np.array([0, 0, 1.0]), yaw0)
    d.qpos[3:7] = qq
    mujoco.mj_forward(m, d)
    settle(m, d, 0.5)
    base = m.body("base_link").id
    walls = {g for g in range(m.ngeom) if (m.geom(g).name or "").startswith(("wall", "box"))}
    wheel_dofs = [m.jnt_dofadr[m.joint(f"{Lg}_wheel").id] for Lg in CL.LEGS]
    R = L.qc_new(1 if walk else 0)
    L.qc_start(R, 2 if maze_mode else 1, 0.0)
    ts = m.opt.timestep
    nleg, nctl, nimu = round(0.02 / ts), round((1 / 15) / ts), max(1, round(0.005 / ts))
    bias = rng.normal(0, MS.NOISE["gyro_bias"]) if noise else 0.0
    vel6, q8, w3 = np.zeros(6), D8(), D3()
    log, lines, hits, last_touch, goal = [], [], 0, -1.0, False
    buf = ctypes.create_string_buffer(128)
    ir = [0.0, 0.0]
    alert_t = None
    k = 0
    while k * ts < t_max:
        t = k * ts
        if k % nleg == 0:
            ir = [vs.ir_read(d, key)[1] for key in VS.IR]
            L.qc_tick50(R, t, 0.02, D2(*ir), q8, w3)
            d.ctrl[:8] = list(q8)
            d.ctrl[8:12] = [-w3[0], -w3[1], -w3[0], -w3[1]]
            m.dof_frictionloss[wheel_dofs] = CL.CT["wheel_hold"] if w3[2] else 0.005
        if k % nctl == 0:
            us = []
            for key in VS.US:
                r_ = vs.ultrasonic(d, key)[0]
                if noise and r_ is not None:
                    r_ = None if rng.random() < MS.NOISE["us_drop"] else r_ + rng.normal(0, MS.NOISE["us_sigma"])
                us.append(float("nan") if r_ is None else r_)
            ir = [vs.ir_read(d, key)[1] for key in VS.IR]
            mq = max(vs.mq2(d, 1 / 15).values())
            L.qc_tick15(R, t, 1 / 15, D5(*us), D2(*ir), mq, w3)
            d.ctrl[8:12] = [-w3[0], -w3[1], -w3[0], -w3[1]]
            Rm = d.xmat[base].reshape(3, 3)
            if dyn is not None:
                for mid, pos in zip(dyn_ids, dyn.step(t, 1 / 15, d.xpos[base][:2].copy(), math.atan2(-Rm[0, 1], Rm[1, 1]))):
                    if pos is not None:
                        d.mocap_pos[mid] = pos
            st = L.qc_state(R).decode()
            log.append(dict(t=t, x=float(d.xpos[base][0]), y=float(d.xpos[base][1]), yaw=float(math.atan2(-Rm[0, 1], Rm[1, 1])), state=st,
                            us={kk: (None if v != v else v) for kk, v in zip(VS.US, us)}, mq2=float(mq), side=["wall", "recess", "open", "recess+", "-"][int(L.qc_get(R, 9))]))
            while L.qc_pop(buf, 128):
                lines.append(buf.value.decode())
            if world is not None and CO.reached(world, d.xpos[base][:2], type("C", (), {"state": "ALERT" if st in ("ALERT", "DONE") else st})()):
                goal = True
            if st in ("ALERT", "END", "DONE") and alert_t is None:
                alert_t = t
            if alert_t is not None and t - alert_t > 1.5:
                break
            if world is not None and goal and world["goal"][0] not in ("alert",) and (alert_t is None):
                break
            if video is not None:
                pass
        if k % nimu == 0:
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, vs.imu, vel6, 1)
            gz = vel6[2] + (bias + rng.normal(0, MS.NOISE["gyro_sigma"]) if noise else 0.0)
            up_l = d.xmat[vs.imu].reshape(3, 3)[2, :] + (rng.normal(0, 0.003, 3) if noise else 0.0)
            L.qc_imu(R, D3(vel6[0], vel6[1], gz), D3(*up_l), nimu * ts)
        mujoco.mj_step(m, d)
        if any((d.contact[i].geom1 in walls) != (d.contact[i].geom2 in walls) for i in range(d.ncon)):
            if t - last_touch > 0.2:
                hits += 1
            last_touch = t
        k += 1
    while L.qc_pop(buf, 128):
        lines.append(buf.value.decode())
    tilt = max(math.degrees(math.acos(np.clip(d.xmat[base][8], -1, 1))), 0)
    L.qc_free(R)
    ev = [ln.split(",")[2] for ln in lines if ln.startswith("EV,")]
    bt = [ln for ln in lines if not ln.startswith("EV,")]
    return dict(name=name, loco=loco, seed=seed, goal=goal, state=log[-1]["state"], time=round(log[-1]["t"], 1), contacts=hits,
                events=ev, bt=bt, final_tilt=round(tilt, 1)), log


if __name__ == "__main__":
    name = sys.argv[1] if len(sys.argv) > 1 else "demo"
    loco = sys.argv[2] if len(sys.argv) > 2 else "wheel"
    seed = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    res, log = run(name, loco, seed)
    gas = [b for b in res["bt"] if b.startswith("GAS_ALERT")]
    print(f"[SIL {name} {loco} s{seed}] {'도착' if res['goal'] else '미도착'} {res['state']} {res['time']} s 접촉 {res['contacts']} 최종 기울기 {res['final_tilt']}° | "
          + " ".join(e for e in res["events"] if e not in ("DOOR_STOP",))[:300] + " | " + (gas[-1] if gas else "-"))
    if len(sys.argv) > 4:
        json.dump(dict(res=res, log=log), open(sys.argv[4], "w"))
