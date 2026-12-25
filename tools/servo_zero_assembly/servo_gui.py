"""MG996R 조립 GUI: URDF 로봇을 보면서 서보를 하나씩 직접 조종 (pygame + pyserial).

  python3 servo_gui.py                      # 포트 자동 (첫 /dev/ttyUSB* · ttyACM*)
  python3 servo_gui.py --port /dev/ttyUSB0

아두이노에는 같은 폴더의 servo_zero_assembly.ino 가 올라가 있어야 한다 (시리얼 모니터는 꺼 둘 것).
아두이노 없이 켜도 모델은 움직인다 (연결 안 됨 표시). 로봇 화면은 ~/arduino_quad 의 MuJoCo 모델 (robot_dynamic2, URDF 와 같은 메시).
각도는 URDF 각 관절 기준: 0° = 다리를 편 상태 (조립 자세). 오른쪽 + = 앞, 왼쪽 + = 뒤.

키: ← → 1°, Shift + ← → 10°, Z 조립 자세 0°, C 가운데, Space 출력 끔, R 방향 뒤집기, [ ] 보정 ∓5 us, S 저장, 1~8 관절
마우스: 로봇 화면 끌기 = 돌려 보기, 휠 = 확대
"""
import argparse
import collections
import math
import os
import sys
import time

QUAD = os.path.expanduser("~/arduino_quad")
HERE = os.path.dirname(os.path.abspath(__file__))
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONT_B = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"

# 아두이노 스케치와 같은 순서·값. side: 오른쪽 +1, 왼쪽 -1 (MuJoCo 모델 관절각 = side × URDF 각)
#        약자   URDF 이름            한국어          side 무릎   아래  위    MuJoCo 관절
JOINTS = [("fhl", "front_hip_left",   "앞왼 고관절",   -1, False, -90, 90, "FL_hip"),
          ("fkl", "front_knee_left",  "앞왼 무릎",     -1, True, -180, 0, "FL_knee"),
          ("fhr", "front_hip_right",  "앞오른 고관절", +1, False, -90, 90, "FR_hip"),
          ("fkr", "front_knee_right", "앞오른 무릎",   +1, True, -45, 135, "FR_knee"),
          ("thl", "tail_hip_left",    "뒤왼 고관절",   -1, False, -90, 90, "BL_hip"),
          ("tkl", "tail_knee_left",   "뒤왼 무릎",     -1, True, -180, 0, "BL_knee"),
          ("thr", "tail_hip_right",   "뒤오른 고관절", +1, False, -90, 90, "BR_hip"),
          ("tkr", "tail_knee_right",  "뒤오른 무릎",   +1, True, 0, 180, "BR_knee")]
AB = [j[0] for j in JOINTS]
US_PER_DEG = 2000.0 / 180.0

W, H = 1400, 880
RW, RH = 860, 600                        # 로봇 화면
NAVY, ORANGE, INK, GRAY, PALE, BACK, WHITE, RED = (61, 88, 136), (197, 90, 17), (38, 38, 38), (138, 144, 153), (232, 236, 243), (245, 246, 248), (255, 255, 255), (198, 40, 40)
CAMS = {"옆": (180.0, -6.0, 1.05), "앞": (270.0, -6.0, 1.05), "위": (180.0, -89.0, 1.2), "비스듬히": (215.0, -24.0, 1.15)}


def direction_text(i):
    ab, _, _, side, knee, *_ = JOINTS[i]
    if knee:
        return "+ 면 발이 앞으로 (무릎 접힘)" if side > 0 else "+ 면 발이 뒤로 (무릎 펴짐), - 면 접힘"
    return "+ 면 무릎이 앞으로" if side > 0 else "+ 면 무릎이 뒤로"


def us_of(i, deg, sgn, trim):
    lo, hi = JOINTS[i][5], JOINTS[i][6]
    us = 1500 + trim + sgn * (deg - (lo + hi) / 2) * US_PER_DEG
    return int(round(min(2500, max(500, us))))


# ============================================================ 렌더 (별도 프로세스: pygame 창과 MuJoCo OpenGL 을 한 프로세스에 두면 창이 검게 나옴)
def render_worker(conn, shm_name):
    sys.path.insert(0, QUAD)
    import numpy as np
    import mujoco
    import sim
    from multiprocessing import shared_memory
    m, _ = sim.build_model({})
    m.vis.global_.offwidth, m.vis.global_.offheight = max(RW, 640), max(RH, 480)
    m.vis.headlight.ambient[:] = [0.42, 0.42, 0.42]
    m.vis.headlight.diffuse[:] = [0.5, 0.5, 0.5]
    m.mat_reflectance[:] = 0.0
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, RH, RW)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    adr = [m.jnt_qposadr[m.joint(j[7]).id] for j in JOINTS]
    geoms = [[g for g in range(m.ngeom) if m.geom_bodyid[g] == m.jnt_bodyid[m.joint(j[7]).id]] for j in JOINTS]
    rgba0 = m.geom_rgba.copy()
    shm = shared_memory.SharedMemory(name=shm_name)
    buf = np.ndarray((RH, RW, 3), np.uint8, buffer=shm.buf)
    conn.send("ready")
    while True:
        msg = conn.recv()
        if msg is None:
            break
        q, sel, (az, el, dist) = msg
        d.qpos[:] = 0
        d.qpos[2], d.qpos[3] = 0.40, 1.0
        for i, a in enumerate(q):
            d.qpos[adr[i]] = math.radians(JOINTS[i][3] * a)
        mujoco.mj_kinematics(m, d)
        m.geom_rgba[:] = rgba0
        if sel >= 0:
            for g in geoms[sel]:
                m.geom_rgba[g] = [0.77, 0.35, 0.07, 1.0]
        cam.lookat[:] = [0.0, 0.0, 0.30]
        cam.azimuth, cam.elevation, cam.distance = az, el, dist
        r.update_scene(d, cam)
        buf[:] = r.render()
        conn.send(1)
    del buf
    shm.close()


# ============================================================ 시리얼
class Link:
    def __init__(self):
        self.ser, self.port, self.rx = None, None, b""
        self.ready = False                         # 아두이노가 켜진 뒤 첫 @S 를 받으면 True

    def ports(self):
        from serial.tools import list_ports
        ps = sorted(p.device for p in list_ports.comports())
        return [p for p in ps if "USB" in p or "ACM" in p] + [p for p in ps if "USB" not in p and "ACM" not in p]

    def open(self, port):
        import serial
        self.close()
        self.ser = serial.Serial(port, 115200, timeout=0)   # 열면 우노가 리셋됨 → 부팅 줄이 끝나면 @S
        self.port, self.rx, self.ready = port, b"", False

    def close(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser, self.ready = None, False

    def send(self, line):
        if not (self.ser and self.ready):
            return False
        try:
            self.ser.write((line + "\n").encode())
            return True
        except Exception:
            self.close()
            return False

    def poll(self):
        if not self.ser:
            return []
        try:
            self.rx += self.ser.read(4096)
        except Exception:
            self.close()
            return ["! 시리얼 끊김"]
        lines = []
        while b"\n" in self.rx:
            ln, self.rx = self.rx.split(b"\n", 1)
            lines.append(ln.decode("utf-8", "replace").rstrip("\r"))
        return lines


# ============================================================ 화면 부품
class Button:
    def __init__(self, rect, text, cb, small=False):
        self.r, self.text, self.cb, self.small = rect, text, cb, small
        self.enabled, self.active = True, False

    def draw(self, scr, f):
        bg = NAVY if self.active else WHITE
        fg = WHITE if self.active else (NAVY if self.enabled else GRAY)
        pygame.draw.rect(scr, bg, self.r, border_radius=8)
        pygame.draw.rect(scr, NAVY if self.enabled else GRAY, self.r, 2, border_radius=8)
        t = f.render(self.text, True, fg)
        scr.blit(t, t.get_rect(center=self.r.center))

    def click(self, pos):
        if self.enabled and self.r.collidepoint(pos):
            self.cb()
            return True
        return False


class Slider:
    def __init__(self, rect):
        self.r, self.lo, self.hi, self.v, self.drag = rect, -90.0, 90.0, 0.0, False

    def x_of(self, v):
        return self.r.x + (v - self.lo) / (self.hi - self.lo) * self.r.w

    def v_of(self, x):
        return self.lo + min(1, max(0, (x - self.r.x) / self.r.w)) * (self.hi - self.lo)

    def draw(self, scr, f, enabled):
        y = self.r.centery
        pygame.draw.line(scr, PALE, (self.r.x, y), (self.r.right, y), 10)
        x0 = self.x_of(0.0)
        pygame.draw.line(scr, NAVY if enabled else GRAY, (x0, y), (self.x_of(self.v), y), 10)
        for v, lab, col in ((self.lo, f"{self.lo:.0f}°", GRAY), (self.hi, f"{self.hi:.0f}°", GRAY), (0.0, "0° 조립", ORANGE),
                            ((self.lo + self.hi) / 2, "가운데", GRAY)):
            x = self.x_of(v)
            pygame.draw.line(scr, col, (x, y - 16), (x, y + 16), 2)
            t = f.render(lab, True, col)
            scr.blit(t, t.get_rect(midtop=(x, y + 18)))
        pygame.draw.circle(scr, ORANGE if enabled else GRAY, (int(self.x_of(self.v)), y), 13)


# ============================================================ 메인
def main():
    global pygame
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="예: /dev/ttyUSB0 (없으면 처음 보이는 USB 시리얼)")
    ap.add_argument("--shot", help="(시험용) 화면을 이 파일로 저장하고 끝냄")
    a = ap.parse_args()

    import multiprocessing as mp
    from multiprocessing import shared_memory
    import numpy as np
    shm = shared_memory.SharedMemory(create=True, size=RW * RH * 3)
    img = np.ndarray((RH, RW, 3), np.uint8, buffer=shm.buf)
    ctx = mp.get_context("spawn")
    rconn, child = ctx.Pipe()
    rproc = ctx.Process(target=render_worker, args=(child, shm.name), daemon=True)
    rproc.start()
    assert rconn.recv() == "ready"

    if a.shot:
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    import pygame as _pg
    pygame = _pg
    pygame.init()
    scr = pygame.display.set_mode((W, H))
    pygame.display.set_caption("MG996R 조립 · URDF 영점")
    f13, f15, f17, f20 = (pygame.font.Font(FONT, s) for s in (13, 15, 17, 20))
    fb20, fb28 = pygame.font.Font(FONT_B, 20), pygame.font.Font(FONT_B, 28)

    link = Link()
    st = dict(sel=-1, q=[0.0] * 8, on=False, us=-1, sgn=[-1] * 8, trim=[0] * 8, cam=list(CAMS["비스듬히"]), busy="")
    log = collections.deque(maxlen=300)
    fw_lines = []
    ports = link.ports()
    pidx = [0]
    if a.port:
        ports = [a.port] + [p for p in ports if p != a.port]

    def say(s):
        log.append(s)

    def connect():
        if link.ser:
            link.close(); say("연결 끊음"); return
        if not ports:
            say("시리얼 포트가 없습니다 (USB 케이블 확인 후 포트 버튼)"); return
        try:
            link.open(ports[pidx[0]])
            say(f"{ports[pidx[0]]} 여는 중 (우노 리셋, 2 초쯤)")
        except Exception as e:
            say(f"못 엶: {e}")

    def next_port():
        nonlocal ports
        ports = link.ports() or ports
        pidx[0] = (pidx[0] + 1) % max(1, len(ports))

    def cmd(line, quiet=False):
        if link.send(line):
            if not quiet:
                say(f"→ {line}")
            return True
        if not quiet:
            say(f"(연결 안 됨, 모델만) {line}")
        return False

    def select(i):
        st["sel"], st["on"], st["us"] = i, False, -1
        slider.lo, slider.hi = float(JOINTS[i][5]), float(JOINTS[i][6])
        slider.v = st["q"][i]
        cmd(AB[i])

    def goto(deg, ramp=True):
        i = st["sel"]
        if i < 0:
            say("먼저 관절을 고르세요"); return
        deg = min(JOINTS[i][6], max(JOINTS[i][5], deg))
        st["q"][i] = slider.v = deg
        if not link.ready:
            st["us"] = us_of(i, deg, st["sgn"][i], st["trim"][i])
        cmd(f"a {deg:.1f}" if ramp else f"g {deg:.1f}", quiet=not ramp)

    def step(dv):
        if st["sel"] >= 0:
            goto(st["q"][st["sel"]] + dv)

    def simple(c, need_sel=True):
        def f():
            if need_sel and st["sel"] < 0:
                say("먼저 관절을 고르세요"); return
            cmd(c)
            if c == "z" and st["sel"] >= 0:
                st["q"][st["sel"]] = slider.v = 0.0
            if c == "c" and st["sel"] >= 0:
                i = st["sel"]; st["q"][i] = slider.v = (JOINTS[i][5] + JOINTS[i][6]) / 2
            if c in ("lo", "hi") and st["sel"] >= 0:
                i = st["sel"]; st["q"][i] = slider.v = float(JOINTS[i][5] if c == "lo" else JOINTS[i][6])
            if c == "sw":
                st["busy"] = "왕복 중 (다른 버튼을 누르면 멈춤)"
            if c == "p":
                fw_lines.clear()
        return f

    # ---------- 오른쪽 패널 배치
    X0 = RW + 20
    btns = []
    b_port = Button(pygame.Rect(X0, 52, 300, 40), "", next_port)
    b_conn = Button(pygame.Rect(X0 + 310, 52, 190, 40), "연결", connect)
    btns += [b_port, b_conn]
    jb = []
    for row, (fk, lab) in enumerate((("fh", "앞 고관절"), ("fk", "앞 무릎"), ("th", "뒤 고관절"), ("tk", "뒤 무릎"))):
        for col, side in enumerate("lr"):
            i = AB.index(fk + side)
            b = Button(pygame.Rect(X0 + col * 255, 150 + row * 50, 245, 42), f"{AB[i]}  {JOINTS[i][2]}", (lambda k=i: select(k)))
            jb.append((i, b))
            btns.append(b)
    slider = Slider(pygame.Rect(X0 + 15, 455, 470, 20))
    row1 = [("0° 조립", simple("z")), ("가운데", simple("c")), ("아래 끝", simple("lo")), ("위 끝", simple("hi")), ("왕복", simple("sw"))]
    row2 = [("-10°", lambda: step(-10)), ("-1°", lambda: step(-1)), ("+1°", lambda: step(1)), ("+10°", lambda: step(10))]
    row3 = [("보정 -5", simple("t-")), ("보정 +5", simple("t+")), ("방향 뒤집기", simple("r"))]
    row4 = [("저장", simple("save")), ("출력 끔", simple("off", need_sel=False)), ("펌웨어 값", simple("p", need_sel=False))]
    for y, row in ((545, row1), (595, row2), (665, row3), (715, row4)):
        n = len(row)
        bw = (500 - 8 * (n - 1)) / n
        for k, (t, cb) in enumerate(row):
            btns.append(Button(pygame.Rect(X0 + k * (bw + 8), y, bw, 40), t, cb))
    cam_btns = [Button(pygame.Rect(12 + k * 92, 12, 84, 32), name, (lambda nm=name: st.__setitem__("cam", list(CAMS[nm]))), small=True)
                for k, name in enumerate(CAMS)]
    btns += cam_btns

    if a.port or ports:
        connect()

    clock = pygame.time.Clock()
    last_g, drag_cam = 0.0, None
    t_start = time.time()
    running = True
    while running:
        # ---------- 시리얼
        for ln in link.poll():
            if ln.startswith("@S,"):
                p = ln.split(",")
                if not link.ready:
                    link.ready = True
                    say(f"아두이노 준비됨 ({link.port})")
                st["busy"] = ""
                if p[1] in AB:
                    i = AB.index(p[1])
                    if st["sel"] != i:
                        st["sel"] = i
                        slider.lo, slider.hi = float(JOINTS[i][5]), float(JOINTS[i][6])
                    st["on"] = p[2] != "nan"
                    if st["on"]:
                        st["q"][i] = float(p[2])
                        if not slider.drag:
                            slider.v = st["q"][i]
                    st["us"] = int(p[3]); st["sgn"][i] = int(p[4]); st["trim"][i] = int(p[5])
            elif ln.startswith("@J,"):
                p = ln.split(",")
                i = int(p[1]); st["sgn"][i] = int(p[3]); st["trim"][i] = int(p[4])
            elif ln.startswith("const ") or ln.startswith("// 펌웨어"):
                fw_lines.append(ln)
                say(ln)
                if ln.startswith("const float ZERO_DEG"):
                    path = os.path.join(HERE, "firmware_values.txt")
                    open(path, "w", encoding="utf-8").write("\n".join(fw_lines) + "\n")
                    say(f"→ {path} 에 저장")
            elif ln.strip() and not ln.startswith(">"):
                say(ln)

        # ---------- 입력
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                running = False
            elif e.type == pygame.MOUSEBUTTONDOWN and e.button == 1:
                if any(b.click(e.pos) for b in btns):
                    continue
                if slider.r.inflate(30, 40).collidepoint(e.pos) and st["sel"] >= 0:
                    slider.drag = True
                    slider.v = slider.v_of(e.pos[0])
                elif e.pos[0] < RW and e.pos[1] < RH:
                    drag_cam = e.pos
            elif e.type == pygame.MOUSEBUTTONUP and e.button == 1:
                if slider.drag:
                    slider.drag = False
                    goto(round(slider.v, 1), ramp=False)
                drag_cam = None
            elif e.type == pygame.MOUSEMOTION:
                if slider.drag:
                    slider.v = slider.v_of(e.pos[0])
                    st["q"][st["sel"]] = slider.v
                    if time.time() - last_g > 0.04:
                        goto(round(slider.v, 1), ramp=False)
                        last_g = time.time()
                elif drag_cam:
                    dx, dy = e.pos[0] - drag_cam[0], e.pos[1] - drag_cam[1]
                    st["cam"][0] -= dx * 0.4
                    st["cam"][1] = max(-89.0, min(10.0, st["cam"][1] - dy * 0.3))
                    drag_cam = e.pos
            elif e.type == pygame.MOUSEWHEEL and pygame.mouse.get_pos()[0] < RW:
                st["cam"][2] = max(0.4, min(3.0, st["cam"][2] * (0.9 if e.y > 0 else 1.1)))
            elif e.type == pygame.KEYDOWN:
                shift = e.mod & pygame.KMOD_SHIFT
                if e.key == pygame.K_LEFT:
                    step(-10 if shift else -1)
                elif e.key == pygame.K_RIGHT:
                    step(10 if shift else 1)
                elif e.key == pygame.K_z:
                    simple("z")()
                elif e.key == pygame.K_c:
                    simple("c")()
                elif e.key == pygame.K_SPACE:
                    simple("off", need_sel=False)()
                elif e.key == pygame.K_r:
                    simple("r")()
                elif e.key == pygame.K_s:
                    simple("save")()
                elif e.key == pygame.K_LEFTBRACKET:
                    simple("t-")()
                elif e.key == pygame.K_RIGHTBRACKET:
                    simple("t+")()
                elif pygame.K_1 <= e.key <= pygame.K_8:
                    select([AB.index(x) for x in ("fhl", "fhr", "fkl", "fkr", "thl", "thr", "tkl", "tkr")][e.key - pygame.K_1])

        # ---------- 로봇 렌더
        rconn.send((list(st["q"]), st["sel"], tuple(st["cam"])))
        rconn.recv()
        surf = pygame.image.frombuffer(img.tobytes(), (RW, RH), "RGB")

        # ---------- 그리기
        scr.fill(BACK)
        scr.blit(surf, (0, 0))
        for b in cam_btns:
            b.draw(scr, f13)
        sel = st["sel"]
        if sel >= 0:
            j = JOINTS[sel]
            box = pygame.Rect(RW - 330, 12, 318, 92)
            pygame.draw.rect(scr, WHITE, box, border_radius=10)
            scr.blit(fb20.render(f"{j[0]}  {j[2]}", True, ORANGE), (box.x + 12, box.y + 6))
            scr.blit(f15.render(j[1], True, GRAY), (box.x + 12, box.y + 36))
            scr.blit(f15.render(f"{st['q'][sel]:+.1f}°   " + ("출력 켜짐" if st["on"] else "출력 꺼짐"), True, INK), (box.x + 12, box.y + 60))
        scr.blit(f13.render("주황 = 고른 관절 · 끌기 돌려 보기 · 휠 확대", True, INK), (12, RH - 24))

        # 기록
        pygame.draw.rect(scr, WHITE, pygame.Rect(0, RH, RW, H - RH))
        y = H - 22
        for ln in reversed(list(log)[-13:]):
            col = RED if ("!" in ln[:2] or "모르는" in ln or "못 " in ln) else (NAVY if ln.startswith("→") else INK)
            scr.blit(f13.render(ln[:120], True, col), (12, y))
            y -= 21

        # 오른쪽 패널
        scr.blit(fb20.render("MG996R 조립 · URDF 영점 (0° = 다리 편 상태)", True, NAVY), (X0, 12))
        b_port.text = ("포트 " + ports[pidx[0]]) if ports else "포트 없음 (눌러서 다시 찾기)"
        b_conn.text = "끊기" if link.ser else "연결"
        stt = ("준비됨" if link.ready else "아두이노 켜지는 중…") if link.ser else "연결 안 됨 (모델만 움직임)"
        pygame.draw.circle(scr, NAVY if link.ready else (ORANGE if link.ser else GRAY), (X0 + 8, 108), 7)
        scr.blit(f15.render(stt, True, INK), (X0 + 22, 97))
        scr.blit(f15.render("왼 (L)", True, GRAY), (X0 + 100, 126))
        scr.blit(f15.render("오른 (R)", True, GRAY), (X0 + 355, 126))
        for i, b in jb:
            b.active = i == sel
        for b in btns:
            if b not in cam_btns:
                b.draw(scr, f15 if b not in (b_port, b_conn) else f15)
        if sel >= 0:
            j = JOINTS[sel]
            scr.blit(f17.render(f"제한 {j[5]}° ~ {j[6]}°   ·   {direction_text(sel)}", True, INK), (X0, 360))
            scr.blit(fb28.render(f"{st['q'][sel]:+.1f}°", True, NAVY), (X0, 392))
            us = st["us"] if st["on"] else -1
            scr.blit(f17.render(f"펄스 {us} us" if us > 0 else "펄스 꺼짐", True, INK), (X0 + 150, 400))
            tr = st["trim"][sel]
            scr.blit(f15.render(f"보정 {tr:+d} us ({tr / US_PER_DEG:+.1f}°)   방향 {'+' if st['sgn'][sel] > 0 else '-'}", True, INK), (X0 + 300, 400))
        else:
            scr.blit(f17.render("위에서 관절을 고르세요. 고르면 출력이 꺼짐 → 그 서보를 D9 에 꽂기", True, INK), (X0, 380))
        slider.draw(scr, f13, sel >= 0)
        scr.blit(f13.render("슬라이더는 바로 움직임 · 버튼은 천천히 (다른 버튼을 누르면 멈춤)", True, GRAY), (X0, 515))
        scr.blit(f13.render("보정·방향은 혼을 끼운 뒤 맞추고 저장", True, GRAY), (X0, 643))
        if st["busy"]:
            scr.blit(f15.render(st["busy"], True, ORANGE), (X0, 765))
        for k, t in enumerate(("순서: 관절 고르기 → 서보 꽂기 → 0° 조립 → 다리 편 상태로 혼 끼우기 → 보정",
                               "      → +1° 로 방향 확인 (틀리면 방향 뒤집기) → 왕복 → 저장 → 출력 끔 → 빼기",
                               "키: ←→ 1° · Shift 10° · Z 0° · Space 끔 · R 방향 · [ ] 보정 · S 저장 · 1~8 관절")):
            scr.blit(f13.render(t, True, GRAY), (X0, 795 + k * 22))
        pygame.display.flip()
        if a.shot and time.time() - t_start > 4.0:
            pygame.image.save(scr, a.shot)
            running = False
        clock.tick(30)

    rconn.send(None)
    rproc.join(timeout=2)
    link.close()
    shm.close()
    shm.unlink()
    pygame.quit()


if __name__ == "__main__":
    main()
