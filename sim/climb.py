"""턱 넘기 상태머신 + 몸통 수평 유지 (강아지 자세 바퀴-다리, 아두이노로 옮길 수 있는 계산만).

  QUAD_ROBOT=robot_dynamic2 python3 climb.py step 0.05 [--video]   한 턱 시험 (높이 m)
  QUAD_ROBOT=robot_dynamic2 python3 climb.py sweep                 높이 10 mm 간격 → 최대 넘는 높이
  QUAD_ROBOT=robot_dynamic2 python3 climb.py bumpy [--video]       울퉁불퉁 길 주행, 수평 유지 켬/끔 비교

수평 유지 (Legs): IMU 가 주는 '위' 방향 u (몸통 좌표, 가속도계 중력 방향) 로 각 고관절 모서리의 높이 차 dz_i = u · p_i
  (p_i = 고관절 위치 − 네 고관절 가운데) 를 구해, 높은 모서리 다리를 줄이고 낮은 모서리 다리를 늘림: o_i ← o_i − k·dz_i.
  다리 길이 L_i = h_low + o_i − min(o)  (가장 짧은 다리 = h_low, 주행 땐 RIDE_H 라 늘리기만 가능).
턱 넘기 (Climber):
  CREEP   좌우 바퀴를 따로 천천히: 그쪽 IR 반사 세기 ≥ ir_touch 면 그쪽 정지 (턱 모서리에 직각으로 맞춰짐)
  PUSH    약한 PWM 으로 앞바퀴를 턱 면에 붙임 (이 PWM 으로는 10 mm 턱도 못 오름)
  SHIFT_B 발 전부 +shift_front 앞으로 (무게중심 뒤로) + 몸 h_climb 로 올림
  SWING   앞왼 → 앞오: 들기(가능한 최대) → 앞으로 swing_fwd → 천천히 내림, 그 모서리가 td_dz 올라가면 착지
          (착지 높이 = 턱 높이 추정). 앞다리 착지 뒤 가장 짧은 다리 목표 = h_mid.
  DRIVE   뒷바퀴가 턱 면에 닿을 때까지 (발 위치로 거리 계산) + PUSH
  SHIFT_F 발 전부 shift_rear 로 (무게중심 앞으로)
  SWING   뒤왼 → 뒤오: 앞다리 길이 − clr_rear 까지 들기 → 앞으로 → 내려 착지
  CENTER  발 0, 높이 RIDE_H → DONE.   들 수 있는 높이보다 턱이 높으면 FAIL (다리 원위치 후 정지).
"""
import argparse, json, math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import footloop as fl  # noqa: E402
from maze_nav import RIDE_H, wrap  # noqa: E402

LEGS = ["FL", "FR", "BL", "BR"]
HIP = np.array([[-0.05, 0.07, 0.03], [0.05, 0.07, 0.03], [-0.05, -0.10, 0.03], [0.05, -0.10, 0.03]])   # 몸통 (x 오른쪽, y 앞, z 위) [m]
P = HIP - HIP.mean(0)
WHEEL_R = 0.03

# ============================== TUNE (아두이노로 옮길 값) ==============================
CT = dict(
    rate_hz=50,
    h_min=0.0915, h_max=0.185, d_safe=0.094,   # m  다리 수직 길이 범위, 고관절-바퀴축 최소 거리 (무릎 한계)
    k_level=0.12,        # -    수평 유지 이득 (50 Hz 한 번에 높이 차의 몇 배를 고침)
    up_tau=0.04,         # s    '위' 방향 저역 통과 (상보 필터 대신)
    level_db=0.0005,     # m    이 안의 높이 차는 무시
    v_len=0.08, v_y=0.06,  # m/s 다리 길이·발 앞뒤 명령 변화 한계
    creep_pwm=0.40, ir_touch=1.0, creep_max=0.25,
    push_pwm=0.30, push_t=0.6,
    shift_front=0.03, shift_rear=-0.045,       # m  발 앞뒤 (고관절 기준)
    h_climb=0.17, h_mid=0.115,                 # m  앞다리 들 때 몸 높이 / 앞다리가 턱 위일 때 가장 짧은 다리
    swing_fwd=0.065,     # m    스윙 때 발을 앞으로
    v_lift=0.08, v_swing=0.10, v_lower=0.03,   # m/s
    td_dz=0.003,         # m    내리는 중 그 모서리가 이만큼 올라가면 착지
    clr_rear=0.015,      # m    뒷다리 들 때 턱보다 더
    h_flat=0.006,        # m    착지 높이가 이보다 낮으면 턱 없음 (바닥에 내림)
    drive_pwm=0.45, drive_extra=0.03,
    v_a=0.613, v_b=-0.0566,
    k_yaw=4.0, k_steer=0.30, steer_max=0.35,
    settle_t=0.3,
)


def lift_len(y, T=CT):
    """발 y 에서 고관절-바퀴축 거리가 d_safe 이상인 가장 짧은 수직 길이."""
    return math.sqrt(max(T["d_safe"] ** 2 - y * y, 0.0))


def _toward(x, tgt, step):
    return tgt if abs(tgt - x) <= step else x + math.copysign(step, tgt - x)


class Legs:
    """네 다리 발 위치 명령 (고관절 기준 y 앞, z 위) = 수평 유지 + 스윙."""

    def __init__(self, T=CT, h=RIDE_H):
        self.T = T
        self.y = np.zeros(4)
        self.y_tgt = np.zeros(4)
        self.o = np.zeros(4)
        self.h_low, self.h_low_tgt = h, h
        self.L = np.full(4, h)          # 수직 길이 명령
        self.swing = {}                 # 다리 → 스윙 수직 길이 목표
        self.level_on = True
        self.up = np.array([0, 0, 1.0])
        self.dz = np.zeros(4)

    def sense(self, up_raw, dt):
        a = min(1.0, dt / self.T["up_tau"])
        self.up = (1 - a) * self.up + a * np.asarray(up_raw)
        self.up /= np.linalg.norm(self.up)
        self.dz = P @ self.up                    # 모서리 높이 차 (수평이면 0)
        return self.dz

    def support(self):
        return [i for i in range(4) if i not in self.swing]

    def lift(self, i):
        self.swing[i] = self.L[i]

    def join(self, i):
        """스윙 다리를 지지로: 길이가 이어지게 o 를 정하고, 새 최솟값이면 h_low 를 내림."""
        sup = self.support()
        omin = min(self.o[j] for j in sup if j != i)
        self.o[i] = self.L[i] - self.h_low + omin
        if self.o[i] < omin:
            self.h_low -= omin - self.o[i]
        del self.swing[i]

    def update(self, dt):
        T = self.T
        sup = self.support()
        if self.level_on and len(sup) >= 3:
            for i in sup:
                e = self.dz[i]
                if abs(e) > T["level_db"]:
                    self.o[i] -= T["k_level"] * e
        omin = min(self.o[i] for i in sup)
        span = T["h_max"] - T["h_min"]
        for i in sup:                          # 되감기 방지
            self.o[i] = min(self.o[i], omin + span)
        self.h_low = _toward(self.h_low, self.h_low_tgt, 0.5 * T["v_len"] * dt)
        tgt = self.L.copy()
        for i in range(4):
            tgt[i] = self.swing[i] if i in self.swing else self.h_low + self.o[i] - omin
        tgt = np.clip(tgt, T["h_min"] - 0.03, T["h_max"])
        for i in range(4):
            self.L[i] = _toward(self.L[i], tgt[i], T["v_len"] * dt * (1.6 if i in self.swing else 1.0))
            self.y[i] = _toward(self.y[i], self.y_tgt[i], T["v_y"] * dt)

    def settled(self):
        return np.all(np.abs(self.y - self.y_tgt) < 1e-4) and abs(self.h_low - self.h_low_tgt) < 1e-4

    def q(self):
        out = []
        for i in range(4):
            y, z = self.y[i], -self.L[i]
            d = math.hypot(y, z)
            if d < self.T["d_safe"] - 0.004:          # 무릎 한계 보호
                s = (self.T["d_safe"] - 0.004) / d
                y, z = y * s, z * s
            out += list(fl.ik(y, z, +1))
        return np.array(out)


class Climber:
    """턱 넘기 상태머신. step(t, dt, up, ir(좌,우), yaw_err) → (왼 PWM, 오른 PWM). state 가 DONE/FAIL 이면 끝."""

    def __init__(self, legs, T=CT):
        self.T, self.legs = T, legs
        self.state, self.t_state = "IDLE", 0.0
        self.odo = 0.0
        self.H_est = []
        self.queue = []
        self.sw = None
        self.u = (0.0, 0.0)
        self.creep_stop = [False, False]
        self.log = []
        self.fail_why = ""

    def start(self, t):
        self._go("CREEP", t)
        self.odo, self.creep_stop = 0.0, [False, False]

    def _go(self, s, t):
        self.state, self.t_state = s, t
        self.mark = self.odo
        self.log.append((round(t, 2), s))

    def _drive(self, v, yaw_err):
        T = self.T
        w = T["k_yaw"] * yaw_err
        dlt = float(np.clip(T["k_steer"] * w, -T["steer_max"], T["steer_max"]))
        return v - dlt, v + dlt

    def _swing_begin(self, i, y_land, L_lift):
        lg = self.legs
        self.sw = dict(i=i, ph="LIFT", y_land=y_land, L_lift=L_lift, L0=float(lg.L[i]))
        lg.lift(i)

    def _swing_step(self, t, dt):
        T, lg, sw = self.T, self.legs, self.sw
        i = sw["i"]
        if sw["ph"] == "LIFT":
            lg.swing[i] = _toward(lg.swing[i], sw["L_lift"], T["v_lift"] * dt)
            if abs(lg.L[i] - sw["L_lift"]) < 1e-3:
                sw["ph"] = "FWD"
                lg.y_tgt[i] = sw["y_land"]
        elif sw["ph"] == "FWD":
            if abs(lg.y[i] - sw["y_land"]) < 1e-3:
                sw["ph"], sw["dz0"], sw["t0"] = "LOWER", float(lg.dz[i]), t
                lg.level_on = False
        elif sw["ph"] == "LOWER":
            if t - sw["t0"] < 0.15:          # 앞으로 옮긴 직후 흔들림 가라앉힘
                sw["dz0"] = float(lg.dz[i])
                return False
            lg.swing[i] = lg.swing[i] + T["v_lower"] * dt
            touched = lg.dz[i] - sw["dz0"] > T["td_dz"]
            if touched or lg.L[i] >= sw["L0"] + 0.004:
                sw["H"] = sw["L0"] - float(lg.L[i])
                lg.swing[i] = float(lg.L[i])
                lg.join(i)
                lg.level_on = True
                sw["ph"], sw["t1"] = "SETTLE", t
                return False
        elif sw["ph"] == "SETTLE":
            return t - sw["t1"] > T["settle_t"]
        return False

    def step(self, t, dt, up, ir, yaw_err):
        T, lg, st = self.T, self.legs, self.state
        uL, uR = self.u
        um = (uL + uR) / 2
        if abs(um) > 0.05 and (uL > 0) == (uR > 0):
            self.odo += (T["v_a"] * um + math.copysign(T["v_b"], um)) * dt
        lg.sense(up, dt)
        out = (0.0, 0.0)
        if st == "CREEP":
            for k in (0, 1):
                if ir[k] >= T["ir_touch"]:
                    self.creep_stop[k] = True
            if all(self.creep_stop):
                self._go("PUSH", t)
            elif self.odo - self.mark > T["creep_max"]:
                self.fail_why = "턱 면을 못 찾음"
                self._go("FAIL", t)
            else:
                out = (0.0 if self.creep_stop[0] else T["creep_pwm"], 0.0 if self.creep_stop[1] else T["creep_pwm"])
        elif st == "PUSH":
            out = (T["push_pwm"], T["push_pwm"])
            if t - self.t_state > T["push_t"]:
                lg.y_tgt[:] = T["shift_front"]
                lg.h_low_tgt = T["h_climb"]
                self._go("SHIFT_B", t)
        elif st == "SHIFT_B":
            if lg.settled() and t - self.t_state > 0.5:
                self.queue = [(0, "F"), (1, "F")]
                self._go("SWING", t)
        elif st == "SWING":
            if self.sw is None:
                i, kind = self.queue.pop(0)
                y0 = float(lg.y[i])
                y_land = y0 + T["swing_fwd"]
                if kind == "F":
                    L_lift = lift_len(y0)
                else:
                    L_lift = max(min(lg.L[0], lg.L[1]) - T["clr_rear"], lift_len(y0))
                self._swing_begin(i, y_land, L_lift)
            elif self._swing_step(t, dt):
                i, H = self.sw["i"], self.sw["H"]
                self.H_est.append((LEGS[i], round(H, 4)))
                self.sw = None
                if i == 0 and H > T["h_flat"]:
                    lg.h_low_tgt = T["h_mid"]
                if i in (2, 3) and H < max(h for _, h in self.H_est[:2]) - 0.012:
                    self.fail_why = f"{LEGS[i]} 가 턱 위에 못 올라감 (착지 {H * 1000:.0f} mm)"
                if not self.queue:
                    if i == 1:
                        Hf = max(h for _, h in self.H_est[:2])
                        if Hf < T["h_flat"]:
                            self.fail_why = "앞다리 착지가 바닥 높이 — 턱이 들 수 있는 높이보다 높음"
                            lg.y_tgt[:] = 0.0
                            lg.h_low_tgt = RIDE_H
                            self._go("ABORT", t)
                        else:
                            yf, yr = float(lg.y[0:2].mean()), float(lg.y[2:4].mean())
                            front_c = -WHEEL_R + T["swing_fwd"]           # 앞바퀴 중심 − 턱 모서리 (앞바퀴가 면에 붙어 있었다고 봄)
                            gap_r = -(front_c - (0.17 + yf - yr) + WHEEL_R)
                            self.drive_d = gap_r + T["drive_extra"]
                            self._go("DRIVE", t)
                    else:
                        lg.y_tgt[:] = 0.0
                        lg.h_low_tgt = RIDE_H
                        self._go("CENTER", t)
        elif st == "DRIVE":
            out = self._drive(T["drive_pwm"], yaw_err)
            if self.odo - self.mark >= self.drive_d:
                self._go("PUSH2", t)
        elif st == "PUSH2":
            out = (T["push_pwm"], T["push_pwm"])
            if t - self.t_state > T["push_t"]:
                lg.y_tgt[:] = T["shift_rear"]
                self._go("SHIFT_F", t)
        elif st == "SHIFT_F":
            if lg.settled() and t - self.t_state > 0.5:
                self.queue = [(2, "R"), (3, "R")]
                self._go("SWING", t)
        elif st == "CENTER":
            if lg.settled() and t - self.t_state > 0.5:
                self._go("FAIL" if self.fail_why else "DONE", t)
        elif st == "ABORT":
            out = (-0.4, -0.4) if t - self.t_state < 0.6 else (0.0, 0.0)
            if lg.settled() and t - self.t_state > 1.0:
                self._go("FAIL", t)
        lg.update(dt)
        self.u = out
        return out


# ============================== 시뮬레이션 시험 ==============================
def _up_body(d, base):
    return d.xmat[base].reshape(3, 3)[2, :].copy()      # R^T e_z = 몸통 좌표의 '위'


def _setup(edit, cond=None):
    import mujoco
    import sim
    from sensor_test import stance_reset, settle
    m, c = sim.build_model({"wheel_drive": True, "self_collision": True, **(cond or {})}, edit=edit)
    d = mujoco.MjData(m)
    stance_reset(m, d, RIDE_H, fl.KNEES_ALL_BACK)
    return m, d


def _render(m, d, r, txt, cam_az=90.0, dist=0.75, look_dy=0.0):
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    base = m.body("base_link").id
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    pb = d.xpos[base]
    cam.lookat[:] = [pb[0], pb[1] + look_dy, 0.07]
    cam.azimuth, cam.elevation, cam.distance = cam_az, -12.0, dist
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    r.update_scene(d, cam, scene_option=opt)
    img = Image.fromarray(r.render())
    dr = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 22)
    except OSError:
        font = ImageFont.load_default()
    dr.rectangle([12, 12, 820, 16 + 28 * (txt.count("\n") + 1)], fill=(255, 255, 255))
    dr.multiline_text((22, 14), txt, fill=(20, 24, 43), font=font, spacing=6)
    return np.asarray(img)


def _tilt(d, base):
    R = d.xmat[base].reshape(3, 3)
    pitch = math.degrees(math.asin(np.clip(R[2, 1], -1, 1)))
    roll = math.degrees(math.atan2(-R[2, 0], R[2, 2]))
    return roll, pitch


def test_step(H, gap0=0.06, video=False, seed=0, T=CT, t_max=45.0, up_sigma=0.003):
    """앞바퀴 앞면에서 gap0 앞에 높이 H 턱 (폭 1 m, 깊이 0.6 m). 끝 상태·네 바퀴 위치·최대 기울기."""
    import mujoco
    import sim
    import vsensors as VS
    rng = np.random.default_rng(seed)
    Y0 = 0.07 + WHEEL_R + gap0          # 고관절 y 0.07 + 바퀴 반지름 + 간격 (몸통 원점 기준)

    def edit(s):
        g = s.worldbody.add_geom()
        g.name, g.type = "step_test", mujoco.mjtGeom.mjGEOM_BOX
        g.size, g.pos = [0.5, 0.3, H / 2], [0, Y0 + 0.3, H / 2]
        g.rgba = [0.62, 0.56, 0.48, 1]
    m, d = _setup(edit)
    from sensor_test import settle
    base = m.body("base_link").id
    d.qpos[1] = 0.0
    mujoco.mj_forward(m, d)
    settle(m, d, 0.4)
    Y0 += float(d.xpos[base][1]) * 0      # 몸통 원점은 거의 0
    vs = VS.VirtualSensors(m)
    lg = Legs(T)
    cl = Climber(lg, T)
    dt_c = 1.0 / T["rate_hz"]
    nctl = int(round(dt_c / m.opt.timestep))
    step_g = m.geom("step_test").id
    body_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == base}
    frames, r = [], None
    if video:
        r = mujoco.Renderer(m, 720, 1280)
    nfr = int(round((1 / 30) / m.opt.timestep))
    tilt_max, body_hit, k = 0.0, 0.0, 0
    started = False
    uL = uR = 0.0
    trace = []
    while k * m.opt.timestep < t_max:
        t = k * m.opt.timestep
        if k % nctl == 0:
            up = _up_body(d, base) + rng.normal(0, up_sigma, 3)
            ir = [vs.ir_read(d, key)[1] for key in VS.IR]
            if not started and t > 0.3:
                cl.start(t)
                started = True
            yaw = math.atan2(-d.xmat[base][1], d.xmat[base][4])
            if started:
                uL, uR = cl.step(t, dt_c, up, ir, wrap(0.0 - yaw))
            else:
                lg.sense(up, dt_c)
                lg.update(dt_c)
            d.ctrl[:8] = lg.q()
            d.ctrl[8:12] = [-uL, -uR, -uL, -uR]
            rr, pp = _tilt(d, base)
            if t > 0.5:
                tilt_max = max(tilt_max, abs(rr), abs(pp))
            trace.append((t, cl.state, rr, pp, float(d.xpos[base][2]), *lg.L.round(4), *lg.y.round(4)))
        mujoco.mj_step(m, d)
        for i in range(d.ncon):
            cn = d.contact[i]
            if (cn.geom1 == step_g and cn.geom2 in body_geoms) or (cn.geom2 == step_g and cn.geom1 in body_geoms):
                body_hit += m.opt.timestep
                break
        if r is not None and k % nfr == 0:
            rr, pp = _tilt(d, base)
            frames.append(_render(m, d, r, f"턱 {H * 1000:.0f} mm   상태 {cl.state}{(' ' + cl.sw['ph'] + ' ' + LEGS[cl.sw['i']]) if cl.sw else ''}\n"
                                              f"roll {rr:+5.1f}°  pitch {pp:+5.1f}°   다리 길이 mm "
                                              + " ".join(f"{LEGS[i]} {lg.L[i] * 1000:.0f}" for i in range(4))))
        k += 1
        if cl.state in ("DONE", "FAIL") and t - cl.t_state > 1.0:
            break
    wz = [float(d.xpos[m.body(f"{L}_wheel_link").id][2]) for L in LEGS]
    wy = [float(d.xpos[m.body(f"{L}_wheel_link").id][1]) for L in LEGS]
    on_top = all(z > H + WHEEL_R - 0.006 and y > Y0 + 0.005 for z, y in zip(wz, wy))
    rr, pp = _tilt(d, base)
    res = dict(H=H, state=cl.state, ok=bool(cl.state == "DONE" and on_top), on_top=on_top, time=round(t, 1), tilt_max=round(tilt_max, 1),
               final_tilt=(round(rr, 1), round(pp, 1)), body_hit_s=round(body_hit, 2), H_est=cl.H_est, why=cl.fail_why, log=cl.log)
    return res, frames, trace


def _write_mp4(frames, path, fps=30):
    h, w = frames[0].shape[:2]
    ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps),
                           "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", path], stdin=subprocess.PIPE)
    for f in frames:
        ff.stdin.write(f.tobytes())
    ff.stdin.close()
    ff.wait()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["step", "sweep", "bumpy"])
    ap.add_argument("H", nargs="?", type=float, default=0.05)
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    if a.mode == "step":
        res, frames, trace = test_step(a.H, video=a.video, seed=a.seed)
        print({k: v for k, v in res.items() if k != "log"})
        print(" → ".join(f"{t}:{s}" for t, s in res["log"]))
        if frames:
            p = os.path.join(HERE, "videos", f"climb_{a.H * 1000:.0f}mm.mp4")
            _write_mp4(frames, p)
            print("영상", p)


if __name__ == "__main__":
    main()
