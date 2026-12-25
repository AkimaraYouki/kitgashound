"""리깅 키프레임 (rig_gui.py 저장 파일) 을 MuJoCo 물리로 재생 (12-19).
  실기와 같게: 1.57 kg 몸, 리깅 앱처럼 0.05 s 마다 사이 각도를 보냄, 서보 `q` 는 90°/s 로 따라감,
  바퀴 `wh` 세기 → TT 모터, 세기 0 = 풀림 (L298N IN1 = IN2 = 0), 다리끼리 · 턱 충돌 켬.
  cd ~/arduino_quad && python3 arduino/sil/rig_play.py ~/Desktop/servo_zero_assembly/rigs/climb75.json
  환경 변수: COMY=-40 (무게중심 mm), BOX=75 (턱 mm, 파일 값 우선), GAP=30 (앞바퀴 앞면 ~ 턱 mm), COAST=0.005 (풀린 바퀴 마찰 N·m),
            VIEW=1 (창으로 보기), VIEW_SPEED=0.5, MESH=1 (FCL 메시 겹침 검사)"""
import json, math, os, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4")
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)
import numpy as np, mujoco, sim

SIDE = [-1, -1, 1, 1, -1, -1, 1, 1]               # MuJoCo 관절각 = side × URDF 각 (rig_gui.JOINTS 와 같은 순서 fhl fkl fhr fkr thl tkl thr tkr)
LEGS = ("FL", "FR", "BL", "BR")
SERVO_DPS = 90.0                                  # 펌웨어 q 램프


def margin(pts, c):
    """지지 다각형 (점들 볼록 껍질) 안쪽으로 무게중심 c 까지 최소 거리 (m, 음수 = 밖). 점 2 개 이하면 −1"""
    if len(pts) < 3: return -1.0
    P = sorted(set(map(tuple, np.round(pts, 5))))
    if len(P) < 3: return -1.0
    def cr(o, a, b): return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in P:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(P):
        while len(hi) >= 2 and cr(hi[-2], hi[-1], p) <= 0: hi.pop()
        hi.append(p)
    H = lo[:-1] + hi[:-1]
    if len(H) < 3: return -1.0
    best = 1e9
    for i in range(len(H)):
        a, b = np.array(H[i]), np.array(H[(i + 1) % len(H)]); e = b - a
        best = min(best, (e[0] * (c[1] - a[1]) - e[1] * (c[0] - a[0])) / (np.linalg.norm(e) + 1e-12))
    return best


def play(path, comy=None, coast=None, view=None, quiet=False):
    rig = json.load(open(path, encoding="utf-8")); keys = rig["keys"]
    H = float(os.environ.get("BOX", rig.get("box", {}).get("h", 75))) / 1000
    gap = float(os.environ.get("GAP", rig.get("box", {}).get("gap", 30))) / 1000
    comy = float(os.environ.get("COMY", -40)) if comy is None else comy
    coast = float(os.environ.get("COAST", 0.005)) if coast is None else coast
    view = os.environ.get("VIEW") == "1" if view is None else view
    sim.REAL_BODY["com_y"] = comy / 1000
    face = 0.07 + 0.030 + gap

    def edit(s):
        g = s.worldbody.add_geom(); g.name, g.type = "step_test", mujoco.mjtGeom.mjGEOM_BOX
        g.size, g.pos = [0.5, 0.3, H / 2], [0, face + 0.3, H / 2]; g.rgba = [0.62, 0.56, 0.48, 1]
    m, _ = sim.build_model({"wheel_drive": True, "self_collision": True, "leg_collision": True, "real_body": True}, edit=edit)
    d = mujoco.MjData(m)
    jadr = [m.jnt_qposadr[m.joint(f"{L}_{k}").id] for L in LEGS for k in ("hip", "knee")]
    wdof = [m.jnt_dofadr[m.joint(f"{L}_wheel").id] for L in LEGS]
    wb = [m.body(f"{L}_wheel_link").id for L in LEGS]
    base = m.body("base_link").id; step_g = m.geom("step_test").id
    q0 = keys[0]["q"]
    d.qpos[3] = 1
    for i in range(8): d.qpos[jadr[i]] = math.radians(SIDE[i] * q0[i])
    d.qpos[2] = 0.4; mujoco.mj_kinematics(m, d)
    d.qpos[2] += 0.031 - min(d.xpos[b][2] for b in wb)
    mujoco.mj_forward(m, d)
    cmd = list(q0); srv = list(q0)
    d.ctrl[:8] = [math.radians(SIDE[i] * srv[i]) for i in range(8)]
    for dof in wdof: m.dof_frictionloss[dof] = coast
    ts = m.opt.timestep
    for _ in range(round(0.8 / ts)): mujoco.mj_step(m, d)        # 내려놓고 자리 잡기
    v = None
    if view:
        import importlib, time as tm; importlib.import_module("mujoco.viewer")
        v = mujoco.viewer.launch_passive(m, d)
        with v.lock():
            v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = 1
            v.cam.lookat[:] = [0, 0.12, 0.12]; v.cam.distance = 1.0; v.cam.azimuth = 180; v.cam.elevation = -12
        wall0 = tm.perf_counter(); speed = float(os.environ.get("VIEW_SPEED", "0.5"))
    if os.environ.get("MESH") == "1":
        from mesh_check import MeshCheck
        ck = MeshCheck(m)
    else: ck = None
    hits, rows, fail = {}, [], None
    t = 0.0; qa = list(q0)
    sim_t0 = d.time

    def contacts():
        on = set()
        for ci in range(d.ncon):
            c_ = d.contact[ci]
            for k, b in enumerate(wb):
                if m.geom_bodyid[c_.geom1] == b or m.geom_bodyid[c_.geom2] == b:
                    if c_.geom1 in (0, step_g) or c_.geom2 in (0, step_g) or m.geom_bodyid[c_.geom1] == 0 or m.geom_bodyid[c_.geom2] == 0: on.add(k)
        return sorted(on)

    def state():
        R_ = d.xmat[base].reshape(3, 3)
        pitch = math.degrees(math.asin(np.clip(R_[2, 1], -1, 1)))      # + = 코 들림
        roll = math.degrees(math.atan2(-R_[2, 0], R_[2, 2]))
        on = contacts(); com = d.subtree_com[base][:2]
        mg = margin([d.xpos[wb[k]][:2] for k in on], com)
        return pitch, roll, on, mg, R_[2, 2]

    for ki, k in enumerate(keys):
        T = max(0.05, k["t"]); wl, wr = k.get("wl", 0), k.get("wr", 0)
        nxt = keys[ki + 1] if ki + 1 < len(keys) else None
        n = max(1, round(T / 0.05)); mg_min = 9.0; worst = (0, 0)
        for j in range(1, n + 1):
            a = j / n
            cmd = [qa[i] + a * (k["q"][i] - qa[i]) for i in range(8)]
            u = [wl / 255, wr / 255]
            d.ctrl[8:12] = [-u[0], -u[1], -u[0], -u[1]]
            for _ in range(round(0.05 / ts)):
                for i in range(8):                      # 서보 90°/s
                    dlt = cmd[i] - srv[i]; mx = SERVO_DPS * ts
                    srv[i] += max(-mx, min(mx, dlt))
                d.ctrl[:8] = [math.radians(SIDE[i] * srv[i]) for i in range(8)]
                mujoco.mj_step(m, d)
                if v is not None and round(d.time / ts) % round((1 / 60) / ts) == 0:
                    if not v.is_running(): return None
                    v.sync()
                    lag = (d.time - sim_t0) / speed - (tm.perf_counter() - wall0)
                    if lag > 0: tm.sleep(lag)
            p, r, on, mg, upz = state()
            if len(on) >= 3: mg_min = min(mg_min, mg)
            worst = (max(worst[0], abs(p)), max(worst[1], abs(r)))
            if upz < 0.64 and fail is None: fail = f"{ki + 1}번에서 넘어짐 (피치 {p:+.0f}° 롤 {r:+.0f}°)"
            if ck is not None and j % 2 == 0:
                for a_, b_, dp in ck.check(d, 0.003):
                    h = hits.setdefault((a_, b_), [ki + 1, 0]); h[1] = max(h[1], dp)
        if nxt is None or not (nxt.get("wl", 0) or nxt.get("wr", 0)): d.ctrl[8:12] = 0
        qa = list(k["q"])
        p, r, on, mg, _ = state()
        rows.append(dict(i=ki + 1, name=k.get("name", ""), y=float(d.xpos[base][1]), pitch=p, roll=r, on="".join(LEGS[x][0] + LEGS[x][1].lower() for x in on),
                         wz=[float(d.xpos[b][2]) - 0.030 for b in wb], wy=[float(d.xpos[b][1]) - face for b in wb], mg=mg_min, worst=worst))
        if fail: break
    for _ in range(round(1.0 / ts)): mujoco.mj_step(m, d)       # 1 s 더 두고 확인
    p, r, on, mg, upz = state()
    wz = [float(d.xpos[b][2]) - 0.030 for b in wb]
    ok = fail is None and upz > 0.9 and all(z > H - 0.008 for z in wz)
    if v is not None:
        print("[창] 끝났어요. 창을 닫으면 끝납니다.", flush=True)
        while v.is_running(): v.sync(); tm.sleep(0.05)
    if not quiet:
        print(f"무게중심 {comy:+.0f} mm, 턱 {H * 1000:.0f} mm, 앞바퀴~턱 {gap * 1000:.0f} mm, 풀린 바퀴 마찰 {coast} N·m")
        print("  번 이름                몸 y   피치   롤  닿은 바퀴   여유(최소)  바퀴 높이 FL FR BL BR / 턱 끝에서 y")
        for x in rows:
            print(f"  {x['i']:2d} {x['name'][:16]:16s} {x['y'] * 1000:5.0f} {x['pitch']:+5.0f} {x['roll']:+5.0f}  {x['on']:9s} {x['mg'] * 1000 if x['mg'] < 9 else float('nan'):+6.0f} mm  "
                  + " ".join(f"{z * 1000:3.0f}" for z in x["wz"]) + "  / " + " ".join(f"{yy * 1000:+4.0f}" for yy in x["wy"]))
        if ck is not None:
            print("  메시 겹침:", "없음" if not hits else ", ".join(f"{a}↔{b} {k}번 {dp * 1000:.1f} mm" for (a, b), (k, dp) in hits.items()))
        print("결과:", "성공 (네 바퀴 턱 위)" if ok else (fail or f"실패: 바퀴 높이 {[round(z * 1000) for z in wz]} mm"))
    return ok, rows, fail, hits


if __name__ == "__main__":
    play(sys.argv[1])
