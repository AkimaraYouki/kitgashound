"""가상 센서 시험 (vsensors.py) — 로봇 = robot_dynamic2, 무릎 배치 KNEES_OUT (조작기 기본).

  QUAD_ROBOT=robot_dynamic2 python3 sensor_test.py [--video]
  1 초음파 정확도     : 센서 축에 수직인 판을 5–450 cm 에 두고 측정값 vs 실제 (판은 충돌 없음, 광선만)
  2 앞 초음파 바닥     : 앞·앞좌·앞우 센서가 아래로 기울어 있어 빔이 바닥에 닿는 거리 (h 100/130/160)
  3 IR 턱 감지        : 평지 거리, 턱(2/4/6 cm)을 바퀴 앞 0–20 cm 에 둘 때 거리 → 감지 시작 거리·임계값
  4 IMU               : 정지·제자리 회전·보행 중 가속도/자이로, 가속도로 구한 기울기 vs 실제
  5 주행 시나리오      : 벽(2 m)·가스원(벽 앞 바닥) 쪽으로 바퀴 주행, 앞 초음파 25 cm 에서 정지 → 그래프(+영상)
결과: out_robot_dynamic2/sensor_test.json, sensor_test.png, (videos/sensor_drive.mp4)
"""
import argparse, json, math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402
import footloop as fl  # noqa: E402
import vsensors as VS  # noqa: E402

KNEES = fl.KNEES_OUT
BOX = mujoco.mjtGeom.mjGEOM_BOX


def add_mocap_box(spec, name, half, rgba):
    b = spec.worldbody.add_body()
    b.name, b.mocap, b.pos = name, True, [0, 0, -5]
    g = b.add_geom()
    g.name, g.type, g.size, g.rgba = name + "_g", BOX, list(half), list(rgba)
    g.contype, g.conaffinity = 0, 0            # 광선만 맞음 (로봇과 충돌 없음)


def stance_reset(m, d, h):
    q = fl.stance(h, KNEES)
    mujoco.mj_resetData(m, d)
    d.qpos[3] = 1
    for i, j in enumerate(sim.JOINTS):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = q[i]
    mujoco.mj_kinematics(m, d)
    zmin = min(d.xpos[m.body(f"{L}_wheel_link").id][2] for L in sim.LEGS)
    d.qpos[2] = sim.WHEEL_R - zmin
    d.ctrl[:8] = q
    if m.nu > 8:
        d.ctrl[8:] = 0
    mujoco.mj_forward(m, d)
    return q


def settle(m, d, T=0.6):
    for _ in range(int(T / m.opt.timestep)):
        mujoco.mj_step(m, d)


def place(d, k, pos, ey):
    """mocap k 를 pos 에, 상자 local y 가 ey 를 향하게."""
    ey = ey / np.linalg.norm(ey)
    ex = np.cross(ey, [0, 0, 1.0])
    if np.linalg.norm(ex) < 1e-6:
        ex = np.array([1.0, 0, 0])
    ex /= np.linalg.norm(ex)
    ez = np.cross(ex, ey)
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.column_stack([ex, ey, ez]).flatten())
    d.mocap_pos[k], d.mocap_quat[k] = pos, q


# ---------------------------------------------------------------- 1
def test_us_accuracy():
    m, c = sim.build_model({"wheel_drive": True}, edit=lambda s: add_mocap_box(s, "panel", (0.5, 0.01, 0.4), (0.9, 0.5, 0.2, 1)))
    vs = VS.VirtualSensors(m)
    d = mujoco.MjData(m)
    stance_reset(m, d, 0.13)
    settle(m, d)
    Ds = [0.05, 0.30, 1.00, 2.00, 3.50, 4.50]
    out = {}
    print("\n[1] 초음파 정확도 (h 130, 판을 센서 축에 수직, 실제 = 판 앞면까지 축 방향 거리)")
    print("   센서        " + " ".join(f"{D * 100:>8.0f}" for D in Ds) + "   (cm, 측정값)")
    for k in VS.US:
        o, x, y, z = vs.us_pose(d, k)
        row = []
        for D in Ds:
            place(d, 0, o + z * (D + 0.01), z)
            mujoco.mj_forward(m, d)
            r, us, _ = vs.ultrasonic(d, k)
            row.append(None if r is None else round(r * 100, 2))
        out[k] = dict(D_cm=[D * 100 for D in Ds], meas_cm=row)
        print(f"   {k:11s} " + " ".join(f"{('없음' if v is None else f'{v:.2f}'):>8s}" for v in row))
    d.mocap_pos[0] = [0, 0, -5]
    mujoco.mj_forward(m, d)
    clear = {k: vs.ultrasonic(d, k)[0] for k in VS.US}
    print("   판 없을 때:", {k: (None if v is None else round(v * 100, 1)) for k, v in clear.items()}, "(바닥 제외 설정 → 다리·바퀴에 안 맞으면 None)")
    out["clear"] = clear
    out["echo_us_at_1m"] = 2 * 1.0 / VS.TUNE["sound"] * 1e6
    return out


# ---------------------------------------------------------------- 2
def test_us_floor():
    m, c = sim.build_model({"wheel_drive": True})
    vs = VS.VirtualSensors(m)
    d = mujoco.MjData(m)
    floor_only = np.array([0, 0, 0, 0, 1, 0], np.uint8)
    a = math.radians(VS.TUNE["us_cone_deg"] / 2)
    out = {}
    print("\n[2] 앞쪽 초음파가 바닥에 닿는 거리 (빔 중심 / 빔 아래 가장자리 7.5°), 센서 높이")
    for h in (0.10, 0.13, 0.16):
        stance_reset(m, d, h)
        for k in ("front", "frontleft", "frontright"):
            o, x, y, z = vs.us_pose(d, k)
            dn = -np.array([0, 0, 1.0]) - z * z[2] * -1
            low = None
            for ph in np.linspace(0, 2 * math.pi, 73):
                v = math.cos(a) * z + math.sin(a) * (math.cos(ph) * x + math.sin(ph) * y)
                if low is None or v[2] < low[2]:
                    low = v
            rc, _ = vs.ray(d, o, z, floor_only)
            rl, _ = vs.ray(d, o, low, floor_only)
            hc = None if rc is None else math.hypot(*(z * rc)[:2])
            hl = None if rl is None else math.hypot(*(low / np.linalg.norm(low) * rl)[:2])
            out[f"{k}@{h * 1000:.0f}"] = dict(height_mm=o[2] * 1000, center_m=hc, edge_m=hl,
                                               tilt_deg=math.degrees(math.asin(-z[2])))
            print(f"   h {h * 1000:.0f}  {k:11s} 높이 {o[2] * 1000:5.0f} mm, 아래로 {math.degrees(math.asin(-z[2])):4.1f}° → "
                  f"중심 {hc if hc is None else f'{hc:.2f} m'}, 아래 가장자리 {hl if hl is None else f'{hl:.2f} m'} 앞 바닥")
    return out


# ---------------------------------------------------------------- 3
def test_ir():
    m, c = sim.build_model({"wheel_drive": True}, edit=lambda s: add_mocap_box(s, "step", (0.5, 0.2, 0.5), (0.6, 0.6, 0.6, 1)))
    vs = VS.VirtualSensors(m)
    d = mujoco.MjData(m)
    out = {}
    print("\n[3] IR (FC-51 류) — 평지 거리와 턱 감지")
    for h in (0.10, 0.13, 0.16):
        stance_reset(m, d, h)
        d.mocap_pos[0] = [0, 0, -5]
        mujoco.mj_forward(m, d)
        flat = {k: vs.ir_read(d, k) for k in VS.IR}
        wy = max(d.xpos[m.body(f"{L}_wheel_link").id][1] for L in ("FL", "FR")) + sim.WHEEL_R
        rec = dict(flat_cm={k: (None if v[0] is None else round(v[0] * 100, 2)) for k, v in flat.items()},
                   flat_hit={k: m.geom(v[2]).name if v[2] >= 0 else None for k, v in flat.items()})
        b = vs.ir["ir_left"]
        R = d.xmat[b].reshape(3, 3)
        rec["ir_height_mm"] = d.xpos[b][2] * 1000
        rec["ir_down_deg"] = math.degrees(math.asin(-R[2, 2]))
        rec["ir_ahead_of_wheel_mm"] = (d.xpos[b][1] - wy) * 1000
        for H in (0.02, 0.04, 0.06):
            gaps, dist = np.arange(0.0, 0.2001, 0.0025), []
            for g in gaps:
                d.mocap_pos[0] = [0, wy + g + 0.2, H - 0.5]          # 상자 윗면 = H, 앞면 = 바퀴 앞 + g
                d.mocap_quat[0] = [1, 0, 0, 0]
                mujoco.mj_forward(m, d)
                dist.append(vs.ir_read(d, "ir_left")[0])
            f0 = flat["ir_left"][0]
            det = [g for g, r in zip(gaps, dist) if r is not None and f0 is not None and r < f0 - 0.005]
            rec[f"step{H * 100:.0f}cm"] = dict(detect_from_gap_cm=(max(det) * 100 if det else None),
                                                min_dist_cm=min(r for r in dist if r is not None) * 100)
        out[f"h{h * 1000:.0f}"] = rec
        s_ = "  ".join(f"턱 {H * 100:.0f} cm: 바퀴 앞 {rec[f'step{H * 100:.0f}cm']['detect_from_gap_cm']} cm 부터"
                       for H in (0.02, 0.04, 0.06))
        print(f"   h {h * 1000:.0f}: IR 높이 {rec['ir_height_mm']:.0f} mm, 아래로 {rec['ir_down_deg']:.0f}°, 평지 거리 {rec['flat_cm']} "
              f"(맞은 것 {rec['flat_hit']})\n           {s_}")
    return out


# ---------------------------------------------------------------- 4
def test_imu():
    m, c = sim.build_model({"wheel_drive": True, **sim.SERVO_SPEC["mg996r_6v"]})
    vs = VS.VirtualSensors(m)
    d = mujoco.MjData(m)
    out = {}
    print("\n[4] IMU (프레임 x = 로봇 뒤, y = 오른쪽, z = 위)")
    stance_reset(m, d, 0.13)
    settle(m, d, 1.0)
    acc, gyr, rpy = vs.imu_read(d)
    out["static"] = dict(acc=acc.tolist(), gyro=gyr.tolist())
    print(f"   정지: 가속도 ({acc[0]:+.2f}, {acc[1]:+.2f}, {acc[2]:+.2f}) m/s², 자이로 ({gyr[0]:+.3f}, {gyr[1]:+.3f}, {gyr[2]:+.3f}) rad/s")
    # 제자리 회전 (바퀴 왼쪽)
    d.ctrl[8:12] = sim.wheel_pwm("left")
    g_imu, g_true = [], []
    base = m.body("base_link").id
    for k in range(int(3.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
        if k * m.opt.timestep > 1.0 and k % 10 == 0:
            v = np.zeros(6)
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, base, v, 0)
            g_imu.append(vs.imu_read(d)[1][2])
            g_true.append(v[2])
    out["spin"] = dict(gyro_z=float(np.mean(g_imu)), true_wz=float(np.mean(g_true)))
    print(f"   제자리 좌회전: 자이로 z {np.mean(g_imu):+.3f} rad/s, 실제 몸통 회전 {np.mean(g_true):+.3f} rad/s")
    # 보행 중: 가속도로 구한 기울기 vs 실제
    F = fl.load(os.path.join(sim.OUT, "gaits_teleop.json"))
    h = 0.13
    s = F.speed_scale("fwd", h, KNEES, 5.0)
    N = F.n_frames("fwd")
    Kf = int(math.ceil(N / s))
    Q = np.array([F.joints("fwd", k * N / Kf, h, KNEES) for k in range(Kf)])
    stance_reset(m, d, h)
    settle(m, d, 0.5)
    qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in sim.JOINTS])
    Rbi = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1.0]])       # imu → 몸통 (열 = imu 축의 몸통 좌표)
    est, tru = [], []
    for k in range(int(4.0 / m.opt.timestep)):
        n = int(k * m.opt.timestep * 50) % len(Q)
        d.ctrl[:8] = sim.servo_cmd(c, Q[n], d.qpos[qadr])
        mujoco.mj_step(m, d)
        if k * m.opt.timestep > 1.0 and k % 10 == 0:
            acc, gyr, (roll, pitch, yaw) = vs.imu_read(d)
            f = Rbi @ acc
            est.append((math.degrees(math.atan2(-f[0], f[2])), math.degrees(math.asin(np.clip(f[1] / np.linalg.norm(f), -1, 1)))))
            tru.append((roll, pitch))
    est, tru = np.array(est), np.array(tru)
    err = est - tru
    out["walk"] = dict(roll_true_range=[float(tru[:, 0].min()), float(tru[:, 0].max())],
                       pitch_true_range=[float(tru[:, 1].min()), float(tru[:, 1].max())],
                       roll_err_rms=float(np.sqrt((err[:, 0] ** 2).mean())), pitch_err_rms=float(np.sqrt((err[:, 1] ** 2).mean())),
                       roll_err_max=float(np.abs(err[:, 0]).max()), pitch_err_max=float(np.abs(err[:, 1]).max()))
    w = out["walk"]
    print(f"   보행(전진, h 130): 실제 roll {w['roll_true_range'][0]:+.1f}~{w['roll_true_range'][1]:+.1f}°, "
          f"pitch {w['pitch_true_range'][0]:+.1f}~{w['pitch_true_range'][1]:+.1f}°")
    print(f"     가속도만으로 구한 기울기 오차: roll RMS {w['roll_err_rms']:.1f}° (최대 {w['roll_err_max']:.1f}°), "
          f"pitch RMS {w['pitch_err_rms']:.1f}° (최대 {w['pitch_err_max']:.1f}°)")
    return out


# ---------------------------------------------------------------- 5
WALL_Y, GAS = 2.0, (0.0, 1.9, 0.0, 2000.0)     # 벽 앞면 y [m], 가스원 (x, y, z, ppm0) — 가스 세기는 가정


def scene_drive(spec):
    g = spec.worldbody.add_geom()
    g.name, g.type, g.size, g.pos = "wall", BOX, [1.0, 0.05, 0.25], [0, WALL_Y + 0.05, 0.25]
    g.rgba = [0.75, 0.75, 0.78, 1]
    s = spec.worldbody.add_geom()
    s.name, s.type, s.size, s.pos = "gas_mark", mujoco.mjtGeom.mjGEOM_CYLINDER, [0.06, 0.003, 0], [GAS[0], GAS[1], 0.003]
    s.rgba, s.contype, s.conaffinity = [0.95, 0.55, 0.15, 1], 0, 0


def test_drive(video=None):
    m, c = sim.build_model({"wheel_drive": True}, edit=scene_drive)
    vs = VS.VirtualSensors(m, gas_sources=[GAS])
    d = mujoco.MjData(m)
    stance_reset(m, d, 0.13)
    settle(m, d, 0.5)
    base = m.body("base_link").id
    dt_log, t, stop_at = 0.05, 0.0, 0.25
    log, stopped = [], None
    frames = []
    r = None
    if video:
        m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
        r = mujoco.Renderer(m, 720, 1280)
    nlog = int(dt_log / m.opt.timestep)
    for k in range(int(7.0 / m.opt.timestep)):
        if k % nlog == 0:
            S = vs.read_all(d, dt_log)
            o = vs.us_pose(d, "front")[0]
            fr = S["us"]["front"][0]
            if stopped is None and fr is not None and fr < stop_at:
                stopped = t
            d.ctrl[8:12] = sim.wheel_pwm("stop" if stopped is not None else "fwd")
            v = np.zeros(6)
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, base, v, 0)
            log.append(dict(t=t, y=float(d.xpos[base][1]), v=float(v[4]), gap=float(WALL_Y - o[1]),
                            us={kk: (None if vv[0] is None else float(vv[0])) for kk, vv in S["us"].items()},
                            ir={kk: (None if vv[0] is None else float(vv[0])) for kk, vv in S["ir"].items()},
                            ir_low={kk: bool(vv[1]) for kk, vv in S["ir"].items()},
                            mq2={kk: float(vv) for kk, vv in S["mq2"].items()},
                            pitch=S["imu"][2][1], gz=float(S["imu"][1][2])))
            if r is not None and (k // nlog) % 1 == 0:
                frames.append(render_frame(m, d, vs, r, S, t))
        mujoco.mj_step(m, d)
        t += m.opt.timestep
    gaps = np.array([e["gap"] for e in log])
    fus = np.array([np.nan if e["us"]["front"] is None else e["us"]["front"] for e in log])
    ok = ~np.isnan(fus)
    err = fus[ok] - gaps[ok]
    res = dict(stop_time=stopped, final_gap_cm=float(gaps[-1] * 100), us_err_mean_cm=float(err.mean() * 100),
               us_err_max_cm=float(np.abs(err).max() * 100), first_seen_gap_cm=float(gaps[ok][0] * 100) if ok.any() else None,
               mq2_start={k: log[0]["mq2"][k] for k in VS.MQ2}, mq2_end={k: log[-1]["mq2"][k] for k in VS.MQ2},
               ir_low_any=any(any(e["ir_low"].values()) for e in log))
    print("\n[5] 주행 시나리오 (벽 2 m, 가스원 벽 앞 바닥, 앞 초음파 25 cm 미만이면 정지)")
    print(f"   앞 초음파가 벽을 처음 잡은 거리 {res['first_seen_gap_cm']:.0f} cm, 측정 − 실제 평균 {res['us_err_mean_cm']:+.2f} cm (최대 {res['us_err_max_cm']:.2f})")
    print(f"   정지 명령 {stopped:.2f} s, 최종 벽까지 {res['final_gap_cm']:.1f} cm (제동 거리 포함)")
    print(f"   MQ2 (모델 ppm): 시작 L {res['mq2_start']['mq2_left']:.0f} R {res['mq2_start']['mq2_right']:.0f} → 끝 L {res['mq2_end']['mq2_left']:.0f} R {res['mq2_end']['mq2_right']:.0f}")
    print(f"   IR LOW 가 한 번이라도 켜졌나 (평지 주행): {res['ir_low_any']}")
    plot(log)
    if frames:
        mp4 = os.path.join(HERE, "videos", "sensor_drive.mp4")
        ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x720", "-r", "20",
                               "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", mp4], stdin=subprocess.PIPE)
        for fimg in frames:
            ff.stdin.write(fimg.tobytes())
        ff.stdin.close()
        ff.wait()
        print("   영상", mp4)
    return res, log


def render_frame(m, d, vs, r, S, t):
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    pb = d.xpos[m.body("base_link").id]
    cam.lookat[:] = [pb[0], pb[1] + 0.35, 0.08]
    cam.azimuth, cam.elevation, cam.distance = 140.0, -28.0, 1.25
    r.update_scene(d, cam)
    scn = r.scene

    def line(a, b, rgba, w=0.004):
        if scn.ngeom >= scn.maxgeom:
            return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).flatten(), np.array(rgba, np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, w, np.asarray(a, float), np.asarray(b, float))
        scn.ngeom += 1

    for k in VS.US:
        o, x, y, z = vs.us_pose(d, k)
        dist = S["us"][k][0]
        line(o, o + z * (dist if dist is not None else 0.4), (0.12, 0.17, 0.88, 0.9) if dist is not None else (0.6, 0.6, 0.7, 0.5))
    for k in VS.IR:
        b = vs.ir[k]
        z = d.xmat[b].reshape(3, 3)[:, 2]
        dist = S["ir"][k][0]
        line(d.xpos[b], d.xpos[b] + z * (dist if dist is not None else 0.1), (0.92, 0.41, 0.2, 1.0) if S["ir"][k][1] else (0.92, 0.7, 0.2, 0.9), 0.003)
    img = r.render()
    return img


def plot(log):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = ["Noto Sans CJK KR", "DejaVu Sans"]
    t = np.array([e["t"] for e in log])
    fig, ax = plt.subplots(4, 1, figsize=(9, 9), sharex=True)
    ax[0].plot(t, [e["gap"] * 100 for e in log], color="#9AA0A8", lw=3, label="실제 (센서→벽)")
    for k, col in (("front", "#1F2BE0"), ("frontleft", "#6B74F0"), ("frontright", "#0DA7B0")):
        ax[0].plot(t, [np.nan if e["us"][k] is None else e["us"][k] * 100 for e in log], color=col, lw=1.6, label=f"초음파 {k}")
    ax[0].axhline(25, color="#EB6834", lw=1, ls="--")
    ax[0].set_ylabel("거리 (cm)")
    ax[0].legend(fontsize=8, ncol=2)
    for k, col in (("ir_left", "#1F2BE0"), ("ir_right", "#0DA7B0")):
        ax[1].plot(t, [np.nan if e["ir"][k] is None else e["ir"][k] * 100 for e in log], color=col, label=k)
    ax[1].axhline(VS.TUNE["ir_thresh"] * 100, color="#EB6834", lw=1, ls="--", label="LOW 임계")
    ax[1].set_ylabel("IR 거리 (cm)")
    ax[1].legend(fontsize=8)
    for k, col in (("mq2_left", "#1F2BE0"), ("mq2_right", "#0DA7B0")):
        ax[2].plot(t, [e["mq2"][k] for e in log], color=col, label=k)
    ax[2].set_ylabel("MQ2 (모델 ppm)")
    ax[2].legend(fontsize=8)
    ax[3].plot(t, [e["pitch"] for e in log], color="#1F2BE0", label="IMU pitch (°)")
    ax[3].plot(t, [e["v"] * 100 for e in log], color="#9AA0A8", label="속도 (cm/s)")
    ax[3].set_ylabel("pitch ° / 속도")
    ax[3].set_xlabel("시간 (s)")
    ax[3].legend(fontsize=8)
    for a in ax:
        a.grid(color="#ECEEF1")
    fig.tight_layout()
    fig.savefig(os.path.join(sim.OUT, "sensor_test.png"), dpi=130)
    print("   그래프", os.path.join(sim.OUT, "sensor_test.png"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    a = ap.parse_args()
    res = dict(tune=VS.TUNE)
    res["us_accuracy"] = test_us_accuracy()
    res["us_floor"] = test_us_floor()
    res["ir"] = test_ir()
    res["imu"] = test_imu()
    res["drive"], _ = test_drive(video=a.video)
    json.dump(res, open(os.path.join(sim.OUT, "sensor_test.json"), "w"), indent=1, default=float)
    print("\nwrote", os.path.join(sim.OUT, "sensor_test.json"))


if __name__ == "__main__":
    main()
