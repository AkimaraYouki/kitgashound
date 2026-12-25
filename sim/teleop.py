"""MuJoCo 조작기 (pygame 창) — dynamic2: 방향키 바퀴 스키드 조향 · WASD 4족 보행 · R/F 다리 높이.

  QUAD_ROBOT=robot_dynamic2 python3 teleop.py                      # 조작
  QUAD_ROBOT=robot_dynamic2 python3 teleop.py --record run.mp4     # 조작하면서 녹화
  QUAD_ROBOT=robot_dynamic2 python3 teleop.py --script --record demo.mp4   # 정해진 시나리오 자동 녹화 (영상용)

키 (누르는 동안만 동작):
  ← ↑ → ↓  바퀴 주행 (좌우 바퀴 속도 차로 미끄러지며 조향, 대각 입력 = 곡선)
  W S      보행 전진·후진        A D  보행 좌회전·우회전   (떼면 지금 루프 끝나고 멈춤)
  R F      다리 높이 올림·내림 (h = 고관절축 → 바퀴축, 90–185 mm, 보행·주행 중에도 됨)
  Space    즉시 정지   C 카메라 추적/고정   H 화면 글자   마우스 드래그 회전 · 휠 줌   Esc 종료
보행 = 걸음새 발끝 루프 + 2 링크 IK (footloop.py). 무릎 = 앞다리 앞·뒷다리 뒤 (몸통과 안 부딪히는 배치, leg_clearance.py).
"""
import argparse, json, math, os, subprocess, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402
import footloop as fl  # noqa: E402
import mujoco  # noqa: E402

# ============================== TUNE ==============================
TUNE = dict(
    h_min=0.090, h_max=0.185,   # m    다리 높이 범위 (실제 메시 간섭 검사로 90–185 전부 간섭 없음, 무릎 바깥 배치)
    h_init=0.150,               # m
    h_rate=0.060,               # m/s  R/F 누를 때 높이 변화 속도
    duty_fwd=0.8,               # -    바퀴 전진 PWM
    duty_turn=0.8,              # -    바퀴 제자리 회전 PWM (곡선 땐 0.5 배)
    ramp=2.0,                   # 1/s  PWM 변화율
    blend_s=0.35,               # s    모드 바뀔 때 관절 보간
    knees=fl.KNEES_OUT,         # -    무릎 방향 (FL FR BL BR)
    W=1280, H=720, fps=50,      # 화면·제어 주기 (보행 표 50 Hz)
    gaits="gaits_teleop.json",  # out_<robot>/ 안 걸음새 (없으면 gaits.json)
)
DEMO = [  # (초, 누르는 키) — --script 시나리오
    (1.5, ()), (3.0, ("up",)), (2.4, ("left",)), (2.0, ("up", "right")), (1.0, ()),
    (1.6, ("f",)), (2.5, ("up",)), (1.0, ()),
    (4.0, ("w",)), (2.0, ("w", "r")), (3.5, ("d",)), (3.5, ("a",)), (3.0, ("s",)),
    (1.2, ("f",)), (3.5, ("w",)), (1.5, ()),
]
# ==================================================================

KEYS = {}


class Controller:
    """아두이노에 올릴 상태 흐름과 같게: idle / drive / walk, 보행 명령은 루프 경계에서만 바뀜."""

    def __init__(self, F):
        self.F = F
        self.h = TUNE["h_init"]
        self.mode, self.cmd, self.n = "idle", None, 0
        self.q = np.array(fl.stance(self.h, TUNE["knees"]))
        self.u = np.zeros(4)
        self.blend = None              # (시작 시각, 시작 자세)
        self.t = 0.0

    def _start_blend(self):
        self.blend = (self.t, self.q.copy())

    def step(self, keys, dt):
        self.t += dt
        if "r" in keys:
            self.h = min(TUNE["h_max"], self.h + TUNE["h_rate"] * dt)
        if "f" in keys:
            self.h = max(TUNE["h_min"], self.h - TUNE["h_rate"] * dt)
        fwd = ("up" in keys) - ("down" in keys)
        turn = ("left" in keys) - ("right" in keys)
        walk = "fwd" if "w" in keys else "bwd" if "s" in keys else "left" if "a" in keys else "right" if "d" in keys else None
        if "space" in keys:
            fwd = turn = 0
            walk = None
            if self.mode == "walk":
                self.mode = "idle"
                self._start_blend()
        # ---- 모드
        if fwd or turn:
            if self.mode != "drive":
                self.mode = "drive"
                self._start_blend()
        elif walk:
            if self.mode != "walk":
                self.mode, self.cmd, self.n = "walk", walk, 0
                self._start_blend()
        elif self.mode == "drive":
            self.mode = "idle"
            self._start_blend()
        # ---- 관절 목표
        if self.mode == "walk":
            target = np.array(self.F.joints(self.cmd, self.n, self.h, TUNE["knees"]))
            if self.blend is None:
                self.n += 1
                if self.n >= self.F.n_frames(self.cmd):        # 루프 경계: 명령 바꾸거나 멈춤
                    self.n = 0
                    if walk is None:
                        self.mode = "idle"
                        self._start_blend()
                    elif walk != self.cmd:
                        self.cmd = walk
                        self._start_blend()
        else:
            target = np.array(fl.stance(self.h, TUNE["knees"]))
        if self.blend is not None:
            s = min(1.0, (self.t - self.blend[0]) / TUNE["blend_s"])
            s = s * s * (3 - 2 * s)
            self.q = self.blend[1] + (target - self.blend[1]) * s
            if s >= 1.0:
                self.blend = None
        else:
            self.q = target
        # ---- 바퀴 (축 +x: + 회전이면 뒤로 굴러감 → 전진 = 음수). 보행·정지 땐 0 = L298N 브레이크(역기전력 제동)
        if self.mode == "drive":
            k = 0.5 if (fwd and turn) else 1.0
            uL = -TUNE["duty_fwd"] * fwd + TUNE["duty_turn"] * k * turn
            uR = -TUNE["duty_fwd"] * fwd - TUNE["duty_turn"] * k * turn
            tgt = np.clip([uL, uR, uL, uR], -1, 1)
        else:
            tgt = np.zeros(4)
        self.u += np.clip(tgt - self.u, -TUNE["ramp"] * dt, TUNE["ramp"] * dt)
        return self.q, self.u

    def label(self):
        if self.mode == "walk":
            return f"WALK  {self.cmd}"
        if self.mode == "drive":
            return "DRIVE"
        return "IDLE"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", help="mp4 로 저장")
    ap.add_argument("--script", action="store_true", help="DEMO 시나리오 자동 재생 (창 없이)")
    a = ap.parse_args()
    if a.script:
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    import pygame
    pygame.init()
    W, H = TUNE["W"], TUNE["H"]
    scr = pygame.display.set_mode((W, H))
    pygame.display.set_caption(f"teleop — {sim.ROBOT}")
    font = pygame.font.SysFont("liberationsans,dejavusans", 22)
    small = pygame.font.SysFont("liberationsans,dejavusans", 17)

    gp = os.path.join(sim.OUT, TUNE["gaits"])
    F = fl.load(gp if os.path.exists(gp) else os.path.join(sim.OUT, "gaits.json"))
    m, c = sim.build_model({"wheel_drive": True})
    d = mujoco.MjData(m)
    ctl = Controller(F)
    sim.reset_to(m, d, dict(q=[list(ctl.q)], base=[[0, 0, 0] + np.eye(3).reshape(-1).tolist()]))
    m.vis.global_.offwidth, m.vis.global_.offheight = max(W, 640), max(H, 480)   # 기본 640x480 오프스크린 버퍼 키움
    r = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = 135.0, -22.0, 0.95
    base = m.body("base_link").id
    mq2 = [m.body(n).id for n in ("mq2_left", "mq2_right") if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) >= 0]
    lookat = d.xpos[base].copy()
    follow, hud = True, True
    ff = None
    if a.record:
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                               "-r", str(TUNE["fps"]), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                               a.record], stdin=subprocess.PIPE)
    keymap = {pygame.K_UP: "up", pygame.K_DOWN: "down", pygame.K_LEFT: "left", pygame.K_RIGHT: "right",
              pygame.K_w: "w", pygame.K_s: "s", pygame.K_a: "a", pygame.K_d: "d", pygame.K_r: "r", pygame.K_f: "f",
              pygame.K_SPACE: "space"}
    dt = 1.0 / TUNE["fps"]
    nsub = int(round(dt / m.opt.timestep))
    clock = pygame.time.Clock()
    script_t, script = 0.0, list(DEMO)
    total = sum(s for s, _ in DEMO)
    vel = np.zeros(2)
    drag = None
    running = True
    while running:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT or (ev.type == pygame.KEYDOWN and ev.key == pygame.K_ESCAPE):
                running = False
            elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_c:
                follow = not follow
            elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_h:
                hud = not hud
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                drag = ev.pos
            elif ev.type == pygame.MOUSEBUTTONUP and ev.button == 1:
                drag = None
            elif ev.type == pygame.MOUSEMOTION and drag:
                cam.azimuth -= (ev.pos[0] - drag[0]) * 0.3
                cam.elevation = float(np.clip(cam.elevation - (ev.pos[1] - drag[1]) * 0.3, -85, -2))
                drag = ev.pos
            elif ev.type == pygame.MOUSEWHEEL:
                cam.distance = float(np.clip(cam.distance * (0.9 ** ev.y), 0.3, 3.0))
        if a.script:
            acc = 0.0
            keys = set()
            for dur, ks in DEMO:
                if acc <= script_t < acc + dur:
                    keys = set(ks)
                    break
                acc += dur
            script_t += dt
            if script_t >= total:
                running = False
        else:
            pressed = pygame.key.get_pressed()
            keys = {name for k, name in keymap.items() if pressed[k]}
        q, u = ctl.step(keys, dt)
        d.ctrl[:8] = q
        d.ctrl[8:12] = u
        for _ in range(nsub):
            mujoco.mj_step(m, d)
        # 속도 (몸통 앞 = +y)
        R = d.xmat[base].reshape(3, 3)
        fwdv = R[:, 1][:2] / max(1e-9, np.linalg.norm(R[:, 1][:2]))
        vel = 0.9 * vel + 0.1 * np.array([d.qvel[0:2] @ fwdv, d.qvel[5]])
        # 카메라·렌더
        if follow:
            lookat = 0.85 * lookat + 0.15 * d.xpos[base]
        cam.lookat[:] = lookat + np.array([0, 0, 0.0])
        r.update_scene(d, cam)
        img = r.render()
        surf = pygame.image.frombuffer(img.tobytes(), (W, H), "RGB")
        scr.blit(surf, (0, 0))
        if hud:
            mq = np.mean([d.xpos[i][2] for i in mq2]) * 1000 if mq2 else float("nan")
            lines = [(font, ctl.label()),
                     (small, f"leg height h = {ctl.h*1000:5.1f} mm      MQ2 = {mq:5.1f} mm above ground"),
                     (small, f"v = {vel[0]*100:+5.1f} cm/s      yaw rate = {math.degrees(vel[1]):+6.1f} deg/s")]
            if not a.script:
                lines.append((small, "arrows: wheels   WASD: walk   R/F: height   Space: stop   C: camera   H: hud"))
            y = 14
            for f_, txt in lines:
                s_ = f_.render(txt, True, (20, 30, 120))
                bg = pygame.Surface((s_.get_width() + 12, s_.get_height() + 4), pygame.SRCALPHA)
                bg.fill((255, 255, 255, 170))
                scr.blit(bg, (10, y - 2))
                scr.blit(s_, (16, y))
                y += s_.get_height() + 6
        pygame.display.flip()
        if ff:
            ff.stdin.write(pygame.image.tobytes(scr, "RGB"))
        if not a.script:
            clock.tick(TUNE["fps"])
    if ff:
        ff.stdin.close()
        ff.wait()
        print("saved", a.record)
    pygame.quit()


if __name__ == "__main__":
    main()
