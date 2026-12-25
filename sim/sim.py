"""MuJoCo 물리 평가 — gait.py 루프를 아두이노처럼 50 Hz 로 재생해 4방향 추종·안정성을 잰다.

  python3 sim.py                 # out/gaits.json 4 명령 평가 표 (명목 + 강건 조건)
  python3 sim.py --view          # 뷰어. 키: ↑ 전진  ↓ 후진  ← 좌회전  → 우회전  Space 정지
                                 #       gait.py 저장 → 궤적 재생성, sim.py SIM 은 재시작 시 반영
시스템 python3 (mujoco 3.13, ~/.local).  gait 생성은 ~/.placo-env (placo).
"""
import argparse, json, math, os, subprocess, sys, time
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "robot", "robot.urdf")
GAITS = os.path.join(HERE, "out", "gaits.json")
PLACO_PY = os.path.expanduser("~/.placo-env/bin/python")

# ============================== SIM (단위·의미) ==============================
SIM = dict(
    dt=0.002,                 # s
    servo_kp=6.0,             # N·m/rad    MG996R 위치 루프 강성 (추정: 10° 오차에서 포화)
    servo_tmax=1.10,          # N·m        MG996R 정지 토크 6 V (11 kg·cm)
    servo_damp=0.15,          # N·m·s/rad  tmax/damp ≈ 7.3 rad/s ≈ 0.14 s/60° 속도 한계
    servo_armature=0.001,     # kg·m²      감속기 반영 관성 (추정)
    wheel_frictionloss=0.03,  # N·m        TT 모터 1:48 기어박스 역구동 마찰 (추정, 걸을 때 바퀴를 잡는 힘)
    wheel_damping=0.004,      # N·m·s/rad  L298N 단락 제동 수준 (추정)
    floor_friction=0.6,       # -          바닥-바퀴 미끄럼 마찰
    settle=1.0,               # s          첫 프레임 자세로 서서 안정화
    cycles=4,                 # -          평가 루프 수
    drop=0.003,               # m          시작 높이 여유
    joint_limit=2.6,          # rad        기구 한계 ±149°. 서보 180° 범위는 장착 중심(export 의 GAIT_ZERO)으로 맞춤
    self_collision=False,     # -          True 면 다리(정강이·바퀴)↔몸통 충돌 켬 (selfcheck 용)
    wheel_drive=False,        # -          True 면 TT 모터 4 개 구동 (--wheel). 토크 = τs·PWM − (τs/ω0)·ω (DC 모터)
    wheel_tau_stall=0.08,     # N·m        TT 모터 1:48 출력축 정지 토크 6 V ≈ 0.8 kg·cm (추정)
    wheel_omega0=21.0,        # rad/s      무부하 출력축 속도 ≈ 200 rpm → 바퀴 R 27.5 mm 에서 0.58 m/s (추정)
)
# 바퀴 주행 (--wheel): 다리는 주행 자세로 고정, 왼쪽(FL·BL)·오른쪽(FR·BR) 바퀴 속도 차로 조향 (스키드 스티어)
DRIVE = dict(
    pose_hip=-30.0,           # deg  주행 자세 = OpenCat 'up' (바퀴가 고관절 바로 아래, 고관절 높이 173 mm)
    pose_knee=60.0,           # deg
    duty_fwd=0.8,             # -    전진·후진 PWM
    duty_turn=0.8,            # -    회전 PWM (좌우 반대)
    ramp=2.0,                 # 1/s  PWM 변화율 (급출발·앞들림 방지)
    demo_s=3.0,               # s    --demo 에서 명령당 시간 (× N)
)
WHEEL_CONDS = {               # 주행 평가 조건
    "nominal": {},
    "weak_motor": dict(wheel_tau_stall=0.05, wheel_omega0=17.0),
    "heavy_base": dict(base_mass_scale=1.3),
}
# 강건성 조건 (명목 + 가혹): 최적화·판정 모두 이 셋을 돈다
# 바퀴가 걷는 동안 얼마나 구르는지(TT 기어박스 역구동 마찰)가 결과를 좌우하는데 실측값이 없다 → 범위 전체를 돈다.
# 2026-11-16 측정: 마찰 1.0 이면 전진 2.87 cm/s(기구학 명목 2.94 와 일치), 0.005 면 바퀴가 굴러 4.4 cm/s·회전 거의 0.
CONDS = {
    "nominal": {},
    "free_wheel": dict(wheel_frictionloss=0.008, floor_friction=0.5),
    "locked_wheel": dict(wheel_frictionloss=0.5, floor_friction=0.8),
    "weak_servo": dict(servo_tmax=0.80, servo_kp=4.0),
}
# 최적화에 안 쓴 검증 조건 (python3 sim.py --holdout)
HOLDOUT = {
    "com_fwd10": dict(base_com_dy=+0.010),
    "com_back10": dict(base_com_dy=-0.010),
    "com_side8": dict(base_com_dx=+0.008),
    "heavy_base": dict(base_mass_scale=1.3),
    "wheel_free2": dict(wheel_frictionloss=0.003, floor_friction=0.5),
    "floor_low": dict(floor_friction=0.35),
}
# ============================================================================

LEGS = ["FL", "FR", "BL", "BR"]
CMDS = ["fwd", "bwd", "left", "right"]
JOINTS = [f"{L}_{j}" for L in LEGS for j in ("hip", "knee")]


def _urdf_colors():
    """링크별 visual 색 순서 (collision 과 같은 순서로 들어 있음)."""
    root = ET.parse(URDF).getroot()
    out = {}
    for link in root.findall("link"):
        cols = []
        for v in link.findall("visual"):
            c = v.find("material/color")
            cols.append([float(x) for x in c.get("rgba").split()] if c is not None else [0.7, 0.7, 0.7, 1])
        out[link.get("name")] = cols
    return out


def build_model(cond=None):
    c = dict(SIM)
    c.update(cond or {})
    assets = os.path.join(HERE, "robot", "assets") + "/"
    txt = open(URDF).read().replace(
        '<robot name="test">',
        f'<robot name="test">\n  <mujoco><compiler meshdir="{assets}" strippath="true" '
        f'balanceinertia="true" discardvisual="true" fusestatic="false"/></mujoco>', 1)
    spec = mujoco.MjSpec.from_string(txt)
    spec.compiler.discardvisual = False    # URDF visual 은 이미 파싱 때 버렸음. 켜 두면 바닥 재질·텍스처까지 버려짐
    spec.option.timestep = c["dt"]
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.body("base_link").add_freejoint()

    colors = _urdf_colors()
    for b in spec.bodies:
        if b.name in colors:
            gs = [g for g in b.geoms]
            for g, col in zip(gs, colors[b.name]):
                g.rgba = col
    for g in spec.geoms:
        g.contype, g.conaffinity = 2, 1          # 로봇끼리는 충돌 안 함, 바닥과만
        g.friction = [0.1, 0.005, 0.0001]        # 접촉 마찰 = max(바닥, 로봇) → 바닥 값이 쓰임
    if c.get("self_collision"):                  # 다리↔몸통만 켬 (허벅지-몸통은 부모-자식이라 자동 제외)
        for b in spec.bodies:
            for g in b.geoms:
                if b.name == "base_link":
                    g.conaffinity = 1 | 4
                elif b.name.endswith(("_shin", "_wheel_link", "_thigh")):
                    g.contype = 2 | 4

    floor = spec.worldbody.add_geom()
    floor.name = "floor"
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = [5, 5, 0.05]
    floor.friction = [c["floor_friction"], 0.005, 0.0001]
    floor.contype, floor.conaffinity = 1, 1
    tex = spec.add_texture()               # 5 cm 바둑판 — 추적 카메라에서도 이동이 보이게
    tex.name = "grid"
    tex.type = mujoco.mjtTexture.mjTEXTURE_2D
    tex.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
    tex.rgb1, tex.rgb2 = [0.82, 0.84, 0.86], [0.55, 0.6, 0.65]
    tex.mark = mujoco.mjtMark.mjMARK_EDGE
    tex.markrgb = [0.3, 0.3, 0.3]
    tex.width = tex.height = 256
    mat = spec.add_material()
    mat.name = "grid"
    mat.texuniform = True
    mat.texrepeat = [10, 10]               # 1 m 에 10 타일 × 2 칸 = 5 cm 칸
    tx = list(mat.textures)
    tx[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"
    mat.textures = tx
    floor.material = "grid"
    light = spec.worldbody.add_light()
    light.pos = [0, 0, 3]
    light.dir = [0, 0, -1]

    for j in JOINTS:
        jt = spec.joint(j)
        jt.damping = c["servo_damp"]
        jt.armature = c["servo_armature"]
        a = spec.add_actuator()
        a.name = j
        a.target = j
        a.trntype = mujoco.mjtTrn.mjTRN_JOINT
        a.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        a.gainprm = [c["servo_kp"]] + [0] * 9
        a.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        a.biasprm = [0, -c["servo_kp"], 0] + [0] * 7
        a.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
        a.forcerange = [-c["servo_tmax"], c["servo_tmax"]]
    for L in LEGS:
        jt = spec.joint(f"{L}_wheel")
        jt.frictionloss = c["wheel_frictionloss"]
        jt.damping = c["wheel_damping"]
        jt.armature = 1e-4
    if c.get("joint_limit"):     # 관절 한계 덮어쓰기 [rad] (OpenCat 처럼 무릎을 90° 넘게 굽히는 궤적 시험용)
        for j in JOINTS:
            spec.joint(j).range = [-c["joint_limit"], c["joint_limit"]]
    b = spec.body("base_link")   # 검증용: 몸통 무게중심·질량 섭동 (질량은 균일 밀도 가정이라 틀릴 수 있음)
    b.ipos = list(np.array(b.ipos) + [c.get("base_com_dx", 0.0), c.get("base_com_dy", 0.0), 0.0])
    s = c.get("base_mass_scale", 1.0)
    b.mass = b.mass * s
    b.inertia = list(np.array(b.inertia) * s)
    m = spec.compile()
    return m, c


def _yaw_tilt(R):
    f = R[:, 1]  # 몸통 앞(+y)
    yaw = math.atan2(-f[0], f[1])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
    return yaw, tilt


def reset_to(m, d, r):
    """gait 첫 프레임 자세로 놓기."""
    mujoco.mj_resetData(m, d)
    b = np.array(r["base"][0])
    d.qpos[0:3] = b[:3] + np.array([0, 0, SIM["drop"]])
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, b[3:].reshape(3, 3).flatten())
    d.qpos[3:7] = q
    for i, j in enumerate(JOINTS):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = r["q"][0][i]
    d.ctrl[:] = r["q"][0]
    mujoco.mj_forward(m, d)


def simulate(m, c, r, rate):
    d = mujoco.MjData(m)
    reset_to(m, d, r)
    Q = np.array(r["q"])
    N = len(Q)
    for _ in range(int(c["settle"] / m.opt.timestep)):
        mujoco.mj_step(m, d)
    base = m.body("base_link").id
    qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in JOINTS])
    p0 = d.xpos[base].copy()
    R0 = d.xmat[base].reshape(3, 3).copy()
    yaw0, _ = _yaw_tilt(R0)
    yaw_prev, yaw_acc = yaw0, 0.0
    steps = int(c["cycles"] * N / rate / m.opt.timestep)
    tilts, zs, tq, lag, fell = [], [], [], [], False
    for k in range(steps):
        n = int(k * m.opt.timestep * rate) % N   # 50 Hz 영차 유지 (아두이노 + PCA9685 와 같음)
        d.ctrl[:] = Q[n]
        mujoco.mj_step(m, d)
        R = d.xmat[base].reshape(3, 3)
        yaw, tilt = _yaw_tilt(R)
        dy = (yaw - yaw_prev + math.pi) % (2 * math.pi) - math.pi
        yaw_acc += dy
        yaw_prev = yaw
        if k % 5 == 0:
            tilts.append(tilt)
            zs.append(d.xpos[base][2])
            tq.append(np.abs(d.actuator_force) / c["servo_tmax"])
            lag.append(np.abs(d.qpos[qadr] - d.ctrl))
        if tilt > 40 or d.xpos[base][2] < 0.04:
            fell = True
            break
    Tp = max(k + 1, 1) * m.opt.timestep
    dp = d.xpos[base] - p0
    fwd0 = np.array([-math.sin(yaw0), math.cos(yaw0)])
    right0 = np.array([math.cos(yaw0), math.sin(yaw0)])
    tq = np.array(tq)
    return dict(
        v_fwd=float(dp[:2] @ fwd0 / Tp), v_lat=float(dp[:2] @ right0 / Tp), w=float(yaw_acc / Tp),
        tilt_rms=float(np.sqrt(np.mean(np.square(tilts)))), tilt_max=float(np.max(tilts)),
        z_std=float(np.std(zs)), fell=fell, t=float(Tp),
        torque_rms=float(np.sqrt(np.mean(np.square(tq)))), sat_frac=float(np.mean(tq > 0.98)),
        lag_max=float(np.max(lag)), lag_rms=float(np.sqrt(np.mean(np.square(lag)))),
    )


def selfcheck(r, rate, cond=None):
    """다리↔몸통 충돌 점검: 충돌을 켜고 재생해 최대 침투 깊이[m]와 부딪힌 몸통 부품을 돌려줌."""
    m, c = build_model({**(cond or {}), "self_collision": True})
    d = mujoco.MjData(m)
    reset_to(m, d, r)
    Q = np.array(r["q"])
    base = m.body("base_link").id
    worst, hits = 0.0, {}
    for _ in range(int(c["settle"] / m.opt.timestep)):
        mujoco.mj_step(m, d)
    for k in range(int(2 * len(Q) / rate / m.opt.timestep)):
        d.ctrl[:] = Q[int(k * m.opt.timestep * rate) % len(Q)]
        mujoco.mj_step(m, d)
        for i in range(d.ncon):
            con = d.contact[i]
            b1, b2 = m.geom_bodyid[con.geom1], m.geom_bodyid[con.geom2]
            if base in (b1, b2) and 0 not in (b1, b2):
                other = b2 if b1 == base else b1
                gname = m.geom(con.geom1 if b1 == base else con.geom2).name or str(con.geom1)
                key = f"{m.body(other).name}->{gname}"
                hits[key] = max(hits.get(key, 0.0), -con.dist)
                worst = max(worst, -con.dist)
    return worst, hits


def evaluate(gaits, conds=CONDS):
    out = {}
    for cname, cond in conds.items():
        m, c = build_model(cond)
        out[cname] = {cmd: simulate(m, c, gaits["commands"][cmd], gaits["rate"]) for cmd in CMDS}
    return out


def table(ev, gaits=None):
    print(f"{'cond':10s} {'cmd':5s} {'v_fwd':>8s} {'v_lat':>8s} {'w':>8s} {'tilt':>6s} {'tiltmx':>6s} "
          f"{'tq_rms':>6s} {'sat':>5s} {'lag':>5s} fell")
    for cname, res in ev.items():
        for cmd, r in res.items():
            print(f"{cname:10s} {cmd:5s} {r['v_fwd']*100:6.2f}cm {r['v_lat']*100:6.2f}cm {r['w']:7.3f}r "
                  f"{r['tilt_rms']:5.1f}° {r['tilt_max']:5.1f}° {r['torque_rms']:6.2f} {r['sat_frac']:5.2f} "
                  f"{r['lag_max']:5.2f} {r['fell']}")
    if gaits and all("v_nom" in g for g in gaits["commands"].values()):   # placo 궤적에만 있음
        print("nominal:", ", ".join(f"{k} v {g['v_nom']*100:.2f}cm/s w {g['w_nom']:.3f}"
                                    for k, g in gaits["commands"].items()))


def regenerate():
    subprocess.run([PLACO_PY, "-I", os.path.join(HERE, "gait.py"), "--out", GAITS], check=True,
                   stdout=subprocess.DEVNULL)


def view(demo_loops=0):
    """demo_loops>0 이면 전진→후진→좌회전→우회전 을 명령마다 그 루프 수만큼 자동 순환 (키 입력은 그대로 됨)."""
    import mujoco.viewer
    keymap = {265: "fwd", 264: "bwd", 263: "left", 262: "right", 32: "stop"}
    state = dict(cmd="stop", gaits=json.load(open(GAITS)), mt_gait=os.path.getmtime(os.path.join(HERE, "gait.py")),
                 mt_json=os.path.getmtime(GAITS), n0=0.0)
    m, c = build_model()
    d = mujoco.MjData(m)
    reset_to(m, d, state["gaits"]["commands"]["fwd"])
    order = ["fwd", "bwd", "left", "right"]
    state.update(pending="fwd" if demo_loops else "stop", loops=0, blend=None)
    names = {"fwd": "FWD (전진)", "bwd": "BWD (후진)", "left": "LEFT (좌회전)", "right": "RIGHT (우회전)", "stop": "STOP"}

    def key(k):
        if k in keymap:
            state["pending"] = keymap[k]   # 아두이노처럼 루프 경계에서 바뀜
            print("요청:", keymap[k], flush=True)

    def switch(new, g):
        """루프 경계 전환: BLEND 동안 지금 자세 → 새 루프 0 프레임 (스케치 BLEND_MS 와 같음)."""
        target = g["commands"][new]["q"][0] if new != "stop" else list(d.ctrl)
        state["blend"] = (d.time, np.array(d.ctrl), np.array(target))
        state["cmd"], state["loops"] = new, 0
        print("재생:", new, flush=True)

    with mujoco.viewer.launch_passive(m, d, key_callback=key) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        v.cam.trackbodyid = m.body("base_link").id
        v.cam.distance = 0.9
        v.cam.elevation = -25
        print("↑ 전진  ↓ 후진  ← 좌회전  → 우회전  Space 정지" + (f"  (데모: 명령마다 {demo_loops} 루프)" if demo_loops else ""), flush=True)
        last_check = time.time()
        while v.is_running():
            g = state["gaits"]
            Q = g["commands"][state["cmd"]]["q"] if state["cmd"] != "stop" else None
            blend_s = 0.6
            if state["blend"] is not None:                       # 전환 보간 중
                t_b, q_from, q_to = state["blend"]
                a_ = min(1.0, (d.time - t_b) / blend_s)
                d.ctrl[:] = q_from + (q_to - q_from) * a_
                if a_ >= 1.0:
                    state["blend"] = None
                    state["n0"] = d.time
            elif Q is not None:
                n = int((d.time - state["n0"]) * g["rate"])
                if n >= len(Q):                                    # 루프 경계
                    state["n0"] += len(Q) / g["rate"]
                    state["loops"] += 1
                    n -= len(Q)
                    if demo_loops and state["loops"] >= demo_loops and state["pending"] == state["cmd"]:
                        state["pending"] = order[(order.index(state["cmd"]) + 1) % 4]
                    if state["pending"] != state["cmd"]:
                        switch(state["pending"], g)
                        continue
                d.ctrl[:] = Q[n % len(Q)]
            elif state["pending"] != "stop":                     # 정지 → 출발
                switch(state["pending"], g)
            if hasattr(v, "set_texts"):
                try:
                    bp = d.xpos[m.body("base_link").id]
                    yaw, _ = _yaw_tilt(d.xmat[m.body("base_link").id].reshape(3, 3))
                    v.set_texts((None, None, names[state["cmd"]].split()[0] + f"  loop {state['loops']}",
                                 f"x {bp[0]*100:+6.1f} cm  y {bp[1]*100:+6.1f} cm  yaw {math.degrees(yaw):+6.1f} deg"))
                except Exception:
                    pass
            if time.time() - last_check > 0.5:  # 핫 리로드
                last_check = time.time()
                mg = os.path.getmtime(os.path.join(HERE, "gait.py"))
                if mg != state["mt_gait"]:
                    state["mt_gait"] = mg
                    print("gait.py 변경 → 재생성", flush=True)
                    try:
                        regenerate()
                    except subprocess.CalledProcessError as e:
                        print("재생성 실패:", e, flush=True)
                mj = os.path.getmtime(GAITS)
                if mj != state["mt_json"]:
                    state["mt_json"] = mj
                    state["gaits"] = json.load(open(GAITS))
                    print("gaits.json 다시 읽음", flush=True)
            t0 = time.time()
            for _ in range(int(0.01 / m.opt.timestep)):
                mujoco.mj_step(m, d)
            v.sync()
            time.sleep(max(0.0, 0.01 - (time.time() - t0)))


# ============================== 바퀴 주행 (--wheel) ==============================
def drive_q(D=DRIVE):
    return [math.radians(D["pose_hip"]), math.radians(D["pose_knee"])] * 4


def wheel_pwm(cmd, D=DRIVE):
    """명령 → PWM [FL FR BL BR].  바퀴축 +x 라 + 회전이면 바퀴가 뒤로 굴러감 → 전진 = 음수."""
    f, t = D["duty_fwd"], D["duty_turn"]
    return {"fwd": [-f] * 4, "bwd": [f] * 4,
            "left": [t, -t, t, -t],      # 반시계: 왼쪽 뒤로, 오른쪽 앞으로
            "right": [-t, t, -t, t],
            "stop": [0.0] * 4}[cmd]


def drive_reset(m, d, D=DRIVE):
    q = drive_q(D)
    mujoco.mj_resetData(m, d)
    d.qpos[3] = 1
    for i, j in enumerate(JOINTS):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = q[i]
    mujoco.mj_kinematics(m, d)
    zmin = min(d.xpos[m.body(f"{L}_wheel_link").id][2] for L in LEGS)
    d.qpos[2] = 0.0275 - zmin + SIM["drop"]
    d.ctrl[:8] = q
    d.ctrl[8:] = 0
    mujoco.mj_forward(m, d)


def simulate_drive(m, c, cmd, D=DRIVE, T=5.0):
    """주행 명령 T 초. 처음 1.5 s(가속) 뒤 구간으로 정상 속도 측정."""
    d = mujoco.MjData(m)
    drive_reset(m, d, D)
    for _ in range(int(c["settle"] / m.opt.timestep)):
        mujoco.mj_step(m, d)
    base = m.body("base_link").id
    target = np.array(wheel_pwm(cmd, D))
    u = np.zeros(4)
    dt = m.opt.timestep
    yaw_prev = None
    yaw_acc, tilts, fell, rec = 0.0, [], False, None
    for k in range(int(T / dt)):
        u += np.clip(target - u, -D["ramp"] * dt, D["ramp"] * dt)
        d.ctrl[8:] = u
        mujoco.mj_step(m, d)
        R = d.xmat[base].reshape(3, 3)
        yaw, tilt = _yaw_tilt(R)
        if yaw_prev is not None:
            yaw_acc += (yaw - yaw_prev + math.pi) % (2 * math.pi) - math.pi
        yaw_prev = yaw
        tilts.append(tilt)
        if rec is None and k * dt >= 1.5:
            rec = (d.xpos[base].copy(), yaw, yaw_acc, k)
        if tilt > 40 or d.xpos[base][2] < 0.04:
            fell = True
            break
    p0, yaw0, acc0, k0 = rec if rec else (d.xpos[base].copy(), 0.0, 0.0, k)
    Tm = max((k - k0) * dt, dt)
    dp = d.xpos[base] - p0
    fwd0 = np.array([-math.sin(yaw0), math.cos(yaw0)])
    right0 = np.array([math.cos(yaw0), math.sin(yaw0)])
    wq = [abs(d.qvel[m.jnt_dofadr[m.joint(f"{L}_wheel").id]]) for L in LEGS]
    return dict(v_fwd=float(dp[:2] @ fwd0 / Tm), v_lat=float(dp[:2] @ right0 / Tm), w=float((yaw_acc - acc0) / Tm),
                tilt_max=float(max(tilts)), fell=fell, wheel_speed=float(np.mean(wq)) * 0.0275)


def wheel_table(conds=WHEEL_CONDS):
    print(f"바퀴 주행 (바닥 마찰 {SIM['floor_friction']}, PWM 전진 {DRIVE['duty_fwd']} 회전 {DRIVE['duty_turn']})")
    print(f"{'cond':11s} {'cmd':5s} {'v_fwd':>9s} {'v_lat':>9s} {'w':>9s} {'바퀴 둘레속도':>10s} {'tilt':>6s} fell")
    for cn, cond in conds.items():
        m, c = build_model({**cond, "wheel_drive": True})
        for cmd in CMDS:
            r = simulate_drive(m, c, cmd)
            print(f"{cn:11s} {cmd:5s} {r['v_fwd']*100:7.1f}cm {r['v_lat']*100:7.1f}cm {r['w']:7.3f}r "
                  f"{r['wheel_speed']*100:8.1f}cm/s {r['tilt_max']:5.1f}° {r['fell']}")


def view_wheel(demo=0):
    import mujoco.viewer
    keymap = {265: "fwd", 264: "bwd", 263: "left", 262: "right", 32: "stop"}
    order = ["fwd", "bwd", "left", "right"]
    m, c = build_model({"wheel_drive": True})
    d = mujoco.MjData(m)
    drive_reset(m, d)
    st = dict(cmd="fwd" if demo else "stop", t_cmd=0.0, u=np.zeros(4))
    base = m.body("base_link").id

    def key(k):
        if k in keymap:
            st["cmd"], st["t_cmd"] = keymap[k], d.time
            print("바퀴:", keymap[k], flush=True)

    with mujoco.viewer.launch_passive(m, d, key_callback=key) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        v.cam.trackbodyid = base
        v.cam.distance, v.cam.elevation = 1.0, -30
        print("바퀴 주행: ↑ 전진  ↓ 후진  ← 좌회전  → 우회전  Space 정지" +
              (f"  (데모: 명령마다 {demo * DRIVE['demo_s']:.0f} s)" if demo else ""), flush=True)
        while v.is_running():
            t0 = time.time()
            if demo and d.time - st["t_cmd"] > demo * DRIVE["demo_s"]:
                st["cmd"] = order[(order.index(st["cmd"]) + 1) % 4] if st["cmd"] in order else "fwd"
                st["t_cmd"] = d.time
                print("바퀴:", st["cmd"], flush=True)
            target = np.array(wheel_pwm(st["cmd"]))
            for _ in range(int(0.01 / m.opt.timestep)):
                st["u"] += np.clip(target - st["u"], -DRIVE["ramp"] * m.opt.timestep, DRIVE["ramp"] * m.opt.timestep)
                d.ctrl[8:] = st["u"]
                mujoco.mj_step(m, d)
            try:
                bp = d.xpos[base]
                yaw, _ = _yaw_tilt(d.xmat[base].reshape(3, 3))
                v.set_texts((None, None, f"WHEEL {st['cmd'].upper()}  pwm {np.abs(st['u']).mean():.2f}",
                             f"x {bp[0]*100:+6.1f} cm  y {bp[1]*100:+6.1f} cm  yaw {math.degrees(yaw):+6.1f} deg"))
            except Exception:
                pass
            v.sync()
            time.sleep(max(0.0, 0.01 - (time.time() - t0)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gaits", default=GAITS)
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--nominal-only", action="store_true")
    ap.add_argument("--holdout", action="store_true", help="최적화에 안 쓴 조건으로 평가")
    ap.add_argument("--demo", type=int, default=0, metavar="N", help="--view 에서 명령마다 N 루프씩 자동 순환")
    ap.add_argument("--wheel", action="store_true", help="바퀴 주행(스키드 스티어). --view 와 같이 쓰면 뷰어")
    a = ap.parse_args()
    if a.wheel:
        return view_wheel(a.demo) if a.view else wheel_table()
    if a.view:
        return view(a.demo)
    g = json.load(open(a.gaits))
    t = time.time()
    ev = evaluate(g, {"nominal": {}} if a.nominal_only else (HOLDOUT if a.holdout else CONDS))
    table(ev, g)
    print(f"({time.time() - t:.1f} s)")


if __name__ == "__main__":
    main()
