"""시험장 임무 — 벽 따라가기 · 문 감지(MQ2 측정) · 장애물 회피·복귀 · 턱 감지 · 가스 경보(블루투스).

  QUAD_ROBOT=robot_dynamic2 python3 mission.py [--video] [--seed N] [--no-noise] [--no-terrain]
로봇: 강아지 자세 IMU 100 mm 로 서서 바퀴 주행 (maze_nav.RIDE_H). 벽은 오른쪽 (시험장 ㄱ자 바깥쪽).
상태:
  FOLLOW   오른쪽 벽과 거리 d_ref 유지 (오른쪽 초음파 + 자이로 방향). 오른쪽이 '홈' 이면 방향만 유지.
  DOOR     오른쪽 초음파가 벽 → 홈(150 mm 안쪽) 으로 바뀌고 door_confirm 이상 이어지면 문 → door_stop_after 더 가서 정지,
           door_dwell 동안 MQ2 측정 → 가스면 ALERT, 아니면 다음 벽이 나올 때까지 계속.
  CORNER   오른쪽 벽이 끝나면 (바깥 모서리) corner_fwd 전진 → 오른쪽 90° → 벽이 다시 보일 때까지 전진.
  APPROACH 앞 초음파 obst_see 안에 무엇이 보이면 천천히: 앞 초음파 < obst_tall 이 계속되면 높은 장애물(AVOID),
           초음파에서 사라지고 IR 반사 세기 > ir_step 이면 낮은 턱(STEP).
  AVOID    후진 → 왼쪽 90° → 장애물 옆이 끝날 때까지 + 여유 → 오른쪽 90° → 지나갈 때까지 + 여유 → 오른쪽 90°
           → 옆으로 간 만큼 되돌아감 → 왼쪽 90° → FOLLOW (홈 앞이면 바로 문 측정).
  STEP     턱 넘기 (climb.py 상태머신이 있으면 실행, 없으면 정지).
  ALERT    가스 감지 → 정지, 블루투스 메시지.  END  벽이 두 번째로 끝나면 (코스 끝) 정지.
"""
import argparse, json, math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from maze_nav import ImuYaw, wrap, RIDE_H  # noqa: E402

# ============================== TUNE (아두이노로 옮길 값) ==============================
TUNE = dict(
    rate_hz=15,
    d_ref=0.19,          # m   오른쪽 초음파 → 벽 목표 거리 (몸 중심에서 벽까지 0.25 m)
    v_fwd=0.65, v_slow=0.45, v_side=0.50,   # PWM 직진 / 앞에 뭔가 있을 때 / 회피 이동
    v_a=0.613, v_b=-0.0566,                 # 속도 추정 v = a·PWM + b [m/s] (강아지 IMU 100 mm 자세 실측 0.5 → 25, 0.65 → 34 cm/s)
    wall_near=0.27,      # m   오른쪽 이보다 가까우면 '벽'
    recess_max=0.55,     # m   이보다 멀거나 없으면 '열림' (벽 끝), 그 사이 = '홈'
    door_confirm=0.08,   # m   홈이 이만큼 이어지면 문
    door_stop_after=0.30,  # m 홈 시작에서 이만큼 더 가서 정지 (문 폭 0.67–0.72 m 의 가운데 근처)
    door_dwell=4.0,      # s   문 앞 MQ2 측정 시간 (MQ2 지연 τ ≈ 3 s)
    mq2_alarm=150.0,     # ppm (모델) 가스 경보
    corner_fwd=0.20,     # m   벽 끝을 본 뒤 더 가서 돎
    obst_see=0.40,       # m   앞 초음파 이 안이면 천천히 접근
    obst_tall=0.12,      # m   앞 초음파가 이보다 가까우면 높은 장애물 (낮은 턱은 20 cm 안에서 빔 아래로 사라짐)
    corner_fl=0.35,      # m   장애물 때 앞왼쪽 대각도 이 안이면 안쪽 모서리 (왼쪽으로 돎)
    backup_to=0.22,      # m   회피 전 앞 초음파가 이 거리 될 때까지 후진
    side_clear=0.22,     # m   장애물 옆이 끝난 뒤 더 가는 거리
    pass_clear=0.28,     # m   장애물을 지난 뒤 더 가는 거리
    ir_step=0.10,        # -   IR 반사 세기 (vsensors 정규화) 이보다 크면 바퀴 앞 턱
    k_yaw=4.0, k_c=12.0, k_steer=0.30, steer_max=0.35,
    k_align=1.0, align_emax=0.04, b_max=math.radians(10),
    v_turn=0.80, turn_min=0.50, turn_slow=math.radians(25), turn_tol=math.radians(3), turn_tmax=6.0,
    icr_y=-0.059,        # m   제자리 회전 중심 (강아지 자세: 몸통 뒤 59 mm) → 모서리 회전 전 이만큼 전진
    settle=0.25,
)
NOISE = dict(us_sigma=0.003, us_drop=0.03, gyro_bias=0.004, gyro_sigma=0.01)


class MissionController:
    """입력: 초음파 F·FL·FR·L·R [m|None], IMU yaw [rad], IR 반사 세기 (왼·오), MQ2 [ppm]. 출력: (왼쪽 PWM, 오른쪽 PWM), 블루투스 메시지 목록."""

    def __init__(self, T=TUNE):
        self.T = T
        self.state, self.t_state = "SETTLE", 0.0
        self.after = "FOLLOW"
        self.yaw, self.yaw_grid, self.b = 0.0, 0.0, 0.0
        self.odo = 0.0                  # 누적 이동 거리 추정 [m] (전진 +)
        self.side = "wall"              # 오른쪽 상태 (히스테리시스·2 회 확인)
        self.side_cand, self.side_n = None, 0
        self.door_s0 = None             # 홈 시작 odo
        self.door_n, self.door_done = 0, False
        self.walls_ended = 0
        self.events, self.bt = [], []
        self.u = (0.0, 0.0)
        self.mark = 0.0                 # 상태별 거리 기준점
        self.avoid = {}

    @property
    def yaw_t(self):
        return wrap(self.yaw_grid + self.b)

    def _go(self, s, t, after=None):
        self.state, self.t_state = s, t
        if after:
            self.after = after
        self.mark = self.odo

    def _ev(self, t, kind, info=None):
        self.events.append((round(t, 2), kind, info))

    def _side_class(self, R):
        T = self.T
        c = "open" if (R is None or R >= T["recess_max"]) else ("wall" if R < T["wall_near"] else "recess")
        if c == self.side:
            self.side_cand, self.side_n = None, 0
            return False
        if c == self.side_cand:
            self.side_n += 1
        else:
            self.side_cand, self.side_n = c, 1
        if self.side_n >= 2:
            self.prev_side, self.side = self.side, c
            self.side_cand, self.side_n = None, 0
            return True
        return False

    def _drive(self, v, R=None, follow=True):
        """전진 PWM v 로, 방향 유지 + (follow 이고 오른쪽이 '벽'이면) 벽 거리 유지."""
        T = self.T
        w = T["k_yaw"] * wrap(self.yaw_t - self.yaw)
        if follow and R is not None and self.side == "wall":
            e = T["d_ref"] - R                      # + 면 벽에 너무 가까움 → 왼쪽 (+)
            w += T["k_c"] * e
            if abs(e) < T["align_emax"]:
                self.b = float(np.clip(self.b + T["k_align"] * e / T["rate_hz"], -T["b_max"], T["b_max"]))
        dlt = float(np.clip(T["k_steer"] * w, -T["steer_max"], T["steer_max"]))
        return v - dlt, v + dlt

    def _turn(self, t, ang, then, pre=True):
        """yaw_grid 를 ang 만큼 돌리기 (pre 이면 회전 중심을 맞추려 −icr_y 전진 먼저)."""
        self.turn_ang, self.turn_then = ang, then
        self._go("PRE" if pre and abs(self.T["icr_y"]) > 0.005 else "TURN0", t)

    def step(self, t, dt, F, FL, FR, L, R, yaw, ir, mq2):
        T = self.T
        self.yaw = yaw
        uL, uR = self.u
        self.odo += max(-0.6, min(0.6, T["v_a"] * (uL + uR) / 2 + (T["v_b"] if (uL + uR) / 2 > 0.05 else (-T["v_b"] if (uL + uR) / 2 < -0.05 else 0.0)) if abs(uL + uR) > 0.1 else 0.0)) * dt \
            if (uL > 0) == (uR > 0) else 0.0
        changed = self._side_class(R)
        st = self.state
        if st not in ("ALERT", "END") and mq2 > T["mq2_alarm"]:
            self._ev(t, "GAS", round(mq2))
            self.bt.append(f"GAS_ALERT,t={t:.1f},door={self.door_n},ppm={mq2:.0f}")
            self._go("ALERT", t)
        st = self.state
        out = (0.0, 0.0)
        if st in ("ALERT", "END", "STEP"):
            out = (0.0, 0.0)
        elif st == "SETTLE":
            if t - self.t_state >= T["settle"]:
                self._go(self.after, t)
        elif st == "FOLLOW":
            out = self._follow(t, F, FL, R, ir, changed)
        elif st == "DOOR_GO":            # 문 가운데까지 더 감
            out = self._drive(T["v_slow"], R, follow=False)
            if self.odo - self.door_s0 >= T["door_stop_after"]:
                self._ev(t, "DOOR_STOP", self.door_n)
                self.mq2_max = 0.0
                self._go("DOOR_WAIT", t)
        elif st == "DOOR_WAIT":
            self.mq2_max = max(self.mq2_max, mq2)
            if t - self.t_state >= T["door_dwell"]:
                self.bt.append(f"DOOR,t={t:.1f},door={self.door_n},ppm={self.mq2_max:.0f},gas=0")
                self._go("FOLLOW", t)
        elif st == "CORNER_GO":
            out = self._drive(T["v_slow"], follow=False)
            if self.odo - self.mark >= T["corner_fwd"]:
                self._turn(t, -math.pi / 2, "REACQ")
        elif st == "REACQ":               # 모서리를 돈 뒤 오른쪽 벽이 다시 보일 때까지
            out = self._drive(T["v_slow"], follow=False)
            if self.side == "wall":
                self._go("FOLLOW", t)
            elif self.odo - self.mark > 1.2:
                self._ev(t, "END", "벽 못 찾음")
                self._go("END", t)
        elif st == "PRE":
            out = self._drive(0.45, follow=False)
            if self.odo - self.mark >= abs(T["icr_y"]) - 0.01:
                self._go("TURN0", t)
        elif st == "TURN0":
            self.yaw_grid = wrap(self.yaw_grid + self.turn_ang)
            self.turn_sign = 1 if self.turn_ang > 0 else -1
            self._go("TURN", t)
        elif st == "TURN":
            err = wrap(self.yaw_t - self.yaw)
            if abs(err) > math.radians(170):
                err = self.turn_sign * abs(err)
            if abs(err) < T["turn_tol"] or err * self.turn_sign < 0 or t - self.t_state > T["turn_tmax"]:
                self._go("SETTLE", t, after=self.turn_then)
            else:
                mag = T["v_turn"] if abs(err) > T["turn_slow"] else max(T["turn_min"], T["v_turn"] * abs(err) / T["turn_slow"])
                u = math.copysign(mag, err)
                out = (-u, u)
        elif st == "APPROACH":
            out = self._approach(t, F, FL, R, ir)
        elif st.startswith("AV_"):
            out = self._avoid(t, F, R)
        self.u = out
        return out

    # ---------------- FOLLOW ----------------
    def _follow(self, t, F, FL, R, ir, changed):
        T = self.T
        if changed:
            if self.prev_side == "wall" and self.side == "recess":
                self.door_s0 = self.odo
                self.door_done = False
            if self.side == "wall":
                self.door_s0, self.door_done = None, False
            if self.side == "open" and self.prev_side in ("wall", "recess"):
                self.walls_ended += 1
                self._ev(t, "WALL_END", self.walls_ended)
                if self.walls_ended >= 2:
                    self._go("END", t)
                    return 0.0, 0.0
                self._go("CORNER_GO", t)
                return 0.0, 0.0
        if self.side == "recess" and self.door_s0 is not None and not self.door_done \
                and self.odo - self.door_s0 >= T["door_confirm"]:
            self.door_n += 1
            self.door_done = True
            self._ev(t, "DOOR", self.door_n)
            self._go("DOOR_GO", t)
            return self._drive(T["v_slow"], R, follow=False)
        if F is not None and F < T["obst_see"]:
            self._go("APPROACH", t)
            self.app_seen = True
            return self._drive(T["v_slow"], R)
        return self._drive(T["v_fwd"], R)

    def _approach(self, t, F, FL, R, ir):
        T = self.T
        if F is not None and F < T["obst_tall"]:
            if FL is not None and FL < T["corner_fl"]:
                self._ev(t, "INNER_CORNER")
                self._turn(t, math.pi / 2, "FOLLOW", pre=False)
            else:
                self._ev(t, "OBSTACLE", round(F, 3))
                self.avoid = dict(lat=0.0)
                self._go("AV_BACK", t)
            return 0.0, 0.0
        if max(ir) > T["ir_step"] and (F is None or F > T["obst_tall"] + 0.08):
            self._ev(t, "STEP", round(max(ir), 3))
            self._go("STEP", t)
            return 0.0, 0.0
        if F is None or F > T["obst_see"] + 0.15:       # 낮은 턱이 빔 아래로 사라짐 → IR 볼 때까지 천천히 계속
            if not hasattr(self, "app_lost_odo") or self.app_lost_odo is None:
                self.app_lost_odo = self.odo
            if self.odo - self.app_lost_odo > 0.35:     # 아무것도 없었음 → 다시 따라가기
                self.app_lost_odo = None
                self._go("FOLLOW", t)
        else:
            self.app_lost_odo = None
        return self._drive(T["v_slow"], R)

    # ---------------- AVOID ----------------
    def _avoid(self, t, F, R):
        T, A, st = self.T, self.avoid, self.state
        if st == "AV_BACK":
            if F is not None and F >= T["backup_to"]:
                self._turn(t, math.pi / 2, "AV_SIDE", pre=False)
                return 0.0, 0.0
            return -T["v_side"], -T["v_side"]
        if st == "AV_SIDE":          # 왼쪽으로 돈 뒤: 오른쪽에 장애물, 끝날 때까지 + 여유
            if A.get("seen_end") is None and self.side == "open" and self.odo - self.mark > 0.05:
                A["seen_end"] = self.odo
            if A.get("seen_end") is not None and self.odo - A["seen_end"] >= T["side_clear"]:
                A["lat"] = self.odo - self.mark
                A["seen_end"] = None
                self._turn(t, -math.pi / 2, "AV_PASS", pre=False)
                return 0.0, 0.0
            if self.odo - self.mark > 1.0:
                A["lat"] = self.odo - self.mark
                self._turn(t, -math.pi / 2, "AV_PASS", pre=False)
                return 0.0, 0.0
            return self._drive(T["v_side"], follow=False)
        if st == "AV_PASS":          # 원래 방향: 오른쪽에 장애물 옆면, 지날 때까지 + 여유
            if A.get("saw") is None and self.side in ("wall", "recess"):
                A["saw"] = True
            if A.get("saw") and self.side == "open" and A.get("pass_end") is None:
                A["pass_end"] = self.odo
            if A.get("pass_end") is not None and self.odo - A["pass_end"] >= T["pass_clear"]:
                self._turn(t, -math.pi / 2, "AV_RET", pre=False)
                return 0.0, 0.0
            if self.odo - self.mark > 1.5:
                self._turn(t, -math.pi / 2, "AV_RET", pre=False)
                return 0.0, 0.0
            return self._drive(T["v_side"], follow=False)
        if st == "AV_RET":           # 옆으로 간 만큼 되돌아감
            if self.odo - self.mark >= A["lat"]:
                self._turn(t, math.pi / 2, "AV_DONE", pre=False)
                return 0.0, 0.0
            return self._drive(T["v_side"], follow=False)
        if st == "AV_DONE":
            self._ev(t, "AVOID_DONE", round(A["lat"], 3))
            self.side, self.side_cand, self.side_n = ("recess" if (R is not None and T["wall_near"] <= R < T["recess_max"]) else
                                                      ("wall" if (R is not None and R < T["wall_near"]) else "open")), None, 0
            if self.side == "recess":              # 문 홈 앞으로 돌아옴 → 바로 문 측정
                self.door_s0 = self.odo - T["door_stop_after"]
                self.door_done = False
                self.door_n += 1
                self.door_done = True
                self._ev(t, "DOOR", self.door_n)
                self._go("DOOR_GO", t)
            else:
                self._go("FOLLOW", t)
            return 0.0, 0.0
        return 0.0, 0.0


# ============================== 시뮬레이션 ==============================
def start_pose(A):
    import arena as AR
    rects = AR.wall_boxes(A)
    face = max(y1 for x0, x1, y0, y1 in rects if x1 < 0)          # 가로 벽 북쪽 면 (서쪽 부분)
    return np.array([-1.55, face + 0.0625 + TUNE["d_ref"]]), -math.pi / 2


def run(video=False, noise=True, seed=0, t_max=200.0, terrain=True, gas_door=5):
    import mujoco
    import sim
    import footloop as fl
    import arena as AR
    import vsensors as VS
    from sensor_test import stance_reset, settle
    rng = np.random.default_rng(seed)
    A = AR.load()
    if not terrain:
        A = dict(A, terrain=[])
    D = AR.doors(A)
    gx, gy = D[gas_door - 1][1] + np.array([0.06, 0.0]) if D[gas_door - 1][0] == "V" else D[gas_door - 1][1] + np.array([0, 0.06])
    gas = (float(gx), float(gy), 0.0, 2000.0)

    def edit(s):
        AR.add_to_spec(s, A, gas=gas)
    m, c = sim.build_model({"wheel_drive": True}, edit=edit)
    vs = VS.VirtualSensors(m, tune=dict(gas_sigma=0.25), gas_sources=[gas])
    d = mujoco.MjData(m)
    q = stance_reset(m, d, RIDE_H, fl.KNEES_ALL_BACK)
    p0, yaw0 = start_pose(A)
    d.qpos[0], d.qpos[1] = p0
    qq = np.zeros(4)
    mujoco.mju_axisAngle2Quat(qq, np.array([0, 0, 1.0]), yaw0)
    d.qpos[3:7] = qq
    mujoco.mj_forward(m, d)
    settle(m, d, 0.5)
    base = m.body("base_link").id
    walls = {g for g in range(m.ngeom) if (m.geom(g).name or "").startswith(("wall", "box"))}
    ctl = MissionController()
    dt_c = 1.0 / TUNE["rate_hz"]
    nctl = max(1, int(round(dt_c / m.opt.timestep)))
    imu, n_imu = ImuYaw(), max(1, int(round((1 / 200) / m.opt.timestep)))
    bias = rng.normal(0, NOISE["gyro_bias"]) if noise else 0.0
    vel6 = np.zeros(6)
    log, frames, uL, uR = [], [], 0.0, 0.0
    touch_t, hits, last_touch = 0.0, 0, -1.0
    renderer = None
    if video:
        import teleop as TP
        TP.apply_vis(m, 1280, 720)
        renderer = mujoco.Renderer(m, 720, 1280)
    nframe = int(round((1 / 15) / m.opt.timestep))
    k = 0
    while k * m.opt.timestep < t_max:
        t = k * m.opt.timestep
        if k % nctl == 0:
            us = {}
            for key in VS.US:
                r_ = vs.ultrasonic(d, key)[0]
                if noise and r_ is not None:
                    r_ = None if rng.random() < NOISE["us_drop"] else r_ + rng.normal(0, NOISE["us_sigma"])
                us[key] = r_
            ir = [vs.ir_read(d, key)[1] for key in VS.IR]
            mq = max(vs.mq2(d, dt_c).values())
            if t >= imu.calib_t:
                uL, uR = ctl.step(t, dt_c, us["front"], us["frontleft"], us["frontright"], us["left"], us["right"], imu.yaw, ir, mq)
            d.ctrl[:8] = q
            d.ctrl[8:12] = [-uL, -uR, -uL, -uR]
            R = d.xmat[base].reshape(3, 3)
            log.append(dict(t=t, x=float(d.xpos[base][0]), y=float(d.xpos[base][1]), yaw=float(math.atan2(-R[0, 1], R[1, 1])),
                            state=ctl.state, us={kk: (None if v is None else float(v)) for kk, v in us.items()}, ir=[float(v) for v in ir],
                            mq2=float(mq), imu_z=float(d.xpos[vs.imu][2]), odo=ctl.odo, side=ctl.side))
        if k % n_imu == 0:
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, vs.imu, vel6, 1)
            gz = vel6[2] + (bias + rng.normal(0, NOISE["gyro_sigma"]) if noise else 0.0)
            imu.update(gz, n_imu * m.opt.timestep, uL == 0.0 and uR == 0.0)
        mujoco.mj_step(m, d)
        if any((d.contact[i].geom1 in walls) != (d.contact[i].geom2 in walls) for i in range(d.ncon)):
            touch_t += m.opt.timestep
            if t - last_touch > 0.2:
                hits += 1
            last_touch = t
        if renderer is not None and k % nframe == 0:
            frames.append(frame(m, d, renderer, ctl, log[-1]))
        k += 1
        if ctl.state in ("ALERT", "END", "STEP") and t - ctl.t_state > 1.5:
            break
    res = dict(state=ctl.state, time_s=log[-1]["t"], events=ctl.events, bt=ctl.bt, contacts=hits, touch_s=touch_t,
               imu_z_mm=[min(e["imu_z"] for e in log) * 1000, max(e["imu_z"] for e in log) * 1000], gas=gas[:2],
               final=[log[-1]["x"], log[-1]["y"]], doors=[[float(v) for v in dd[1]] for dd in D])
    return res, log, frames, A


def frame(m, d, r, ctl, e):
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    base = m.body("base_link").id
    pb = d.xpos[base]
    cam.lookat[:] = [pb[0], pb[1], 0.05]
    cam.azimuth, cam.elevation, cam.distance = 150.0, -48.0, 1.9
    m.light_pos[0] = pb + np.array([-0.4, -0.55, 1.8])
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    r.update_scene(d, cam, scene_option=opt)
    img = Image.fromarray(r.render())
    dr = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 22)
    except OSError:
        font = ImageFont.load_default()
    f = lambda v: "  -- " if v is None else f"{v * 100:5.1f}"    # noqa: E731
    u = e["us"]
    last = [ev for ev in ctl.events if ev[1] not in ("WALL_END",)][-1:] if ctl.events else []
    bt = ctl.bt[-1] if ctl.bt else ""
    txt = (f"t {e['t']:5.1f} s   상태 {e['state']}   오른쪽 {e['side']}   문 {ctl.door_n}\n"
           f"초음파 cm  L {f(u['left'])}  FL {f(u['frontleft'])}  F {f(u['front'])}  FR {f(u['frontright'])}  R {f(u['right'])}\n"
           f"IR 반사 {max(e['ir']):.2f}   MQ2 {e['mq2']:5.0f} ppm   IMU 높이 {e['imu_z'] * 1000:5.1f} mm\n"
           f"블루투스: {bt}")
    dr.rectangle([12, 12, 1000, 134], fill=(255, 255, 255))
    dr.multiline_text((22, 16), txt, fill=(20, 24, 43), font=font, spacing=4)
    return np.asarray(img)


def plot(res, log, path):
    import arena as AR
    def extra(ax):
        x, y = [e["x"] for e in log], [e["y"] for e in log]
        sc = ax.scatter(x, y, c=[e["t"] for e in log], s=3, cmap="viridis")
        ax.figure.colorbar(sc, ax=ax, label="시간 (s)", shrink=0.6)
        ax.plot(*res["gas"], "*", color="#EB6834", ms=16, label="가스원")
        ax.plot(x[0], y[0], "o", color="#1F2BE0", ms=9, label="출발")
        for tt, kind, info in res["events"]:
            if kind in ("DOOR_STOP", "OBSTACLE", "STEP", "GAS"):
                e = min(log, key=lambda q: abs(q["t"] - tt))
                ax.annotate({"DOOR_STOP": f"문 {info} 측정", "OBSTACLE": "장애물", "STEP": "턱", "GAS": "가스!"}[kind],
                            (e["x"], e["y"]), xytext=(8, 8), textcoords="offset points", fontsize=8, color="#14182B",
                            arrowprops=dict(arrowstyle="-", color="#999"))
        ax.legend(loc="lower left", fontsize=8)
        ax.set_title(f"임무 — {res['time_s']:.0f} s, 끝 상태 {res['state']}, 벽·상자 접촉 {res['contacts']} 구간, "
                     f"IMU {res['imu_z_mm'][0]:.0f}–{res['imu_z_mm'][1]:.0f} mm", fontsize=9)
    AR.plot(path, extra=extra)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--no-noise", action="store_true")
    ap.add_argument("--no-terrain", action="store_true")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--t-max", type=float, default=200.0)
    a = ap.parse_args()
    import sim
    res, log, frames, A = run(video=a.video, noise=not a.no_noise, seed=a.seed, terrain=not a.no_terrain, t_max=a.t_max)
    print(f"끝 상태 {res['state']}, {res['time_s']:.1f} s, 접촉 {res['contacts']} 구간 ({res['touch_s']:.1f} s), IMU {res['imu_z_mm'][0]:.1f}–{res['imu_z_mm'][1]:.1f} mm")
    for ev in res["events"]:
        print("  ", ev)
    for msg in res["bt"]:
        print("  BT>", msg)
    json.dump(dict(res=res, log=log, tune=TUNE), open(os.path.join(sim.OUT, "mission_run.json"), "w"), default=float)
    png = os.path.join(sim.OUT, "mission_path.png")
    plot(res, log, png)
    print("경로 그림", png)
    if frames:
        mp4 = os.path.join(HERE, "videos", "mission.mp4")
        h, w = frames[0].shape[:2]
        ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", "30",
                               "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", mp4], stdin=subprocess.PIPE)
        for fimg in frames:
            ff.stdin.write(fimg.tobytes())
        ff.stdin.close()
        ff.wait()
        print("영상 (2배속)", mp4)


if __name__ == "__main__":
    main()
