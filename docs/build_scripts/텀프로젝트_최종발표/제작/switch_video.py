"""리밋 스위치 장 영상: 왼쪽 앞 정강이 스위치 클로즈업.
앞부분 = 펌웨어 제어 코어 (SIL) 코스 주행, 75 mm 턱 복도 (stepcorr 의 5 cm 판을 75 mm 로), 앱 설정값.
  벽 따라 주행 → 앞 초음파는 턱을 못 봄 → 정강이 스위치가 턱 면에 닿음 → 턱 넘기 시작 (밀기, 살짝 후진) → SHIFT_B 에서 끊음
뒷부분 = 메가가 SHIFT_B 부터 재생하는 관절 각도 표 (rig_play, 같은 75 mm 턱), 같은 방향 카메라.
사용: cd ~/arduino_quad && python3 .../switch_video.py 출력.mp4"""
import contextlib, copy, inspect, io, math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4"); os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.expanduser("~/arduino_quad")
sys.path[:0] = [HERE, ROOT, os.path.join(ROOT, "arduino", "sil")]
import numpy as np, mujoco
from PIL import Image, ImageDraw, ImageFont
import sim, bright, sil, courses as CO, climb as CL, rig_play
bright.patch(sim)

OUT = os.path.abspath(sys.argv[1])
W, H = 1280, 720
STEP = 0.075
APP = "C,B,150;C,D,40;C,O,400;C,R,200;C,G,245"          # 앱이 로봇에 보내는 지금 설정값 (발표 수치)
RIG = os.path.expanduser("~/Desktop/servo_zero_assembly/rigs/rig_1219_0317_높이.json")
NAVY, ORANGE, INK, GRAY, PALE = (61, 88, 136), (197, 90, 17), (38, 38, 38), (150, 156, 166), (232, 236, 243)
FB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"; FR = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
f_tag, f_row, f_val, f_spd = ImageFont.truetype(FB, 32), ImageFont.truetype(FB, 24), ImageFont.truetype(FR, 24), ImageFont.truetype(FR, 22)
enc = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "30", "-i", "-",
                        "-c:v", "libx264", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", OUT], stdin=subprocess.PIPE)
poster = {}


def overlay(img, tag, rows, speed):
    dr = ImageDraw.Draw(img)
    tw = dr.textlength(tag, font=f_tag)
    dr.rounded_rectangle([22, 20, 22 + tw + 40, 78], 10, fill=NAVY); dr.text((42, 24), tag, font=f_tag, fill=(255, 255, 255))
    x0, y0, w = W - 372, 20, 350
    dr.rounded_rectangle([x0, y0, x0 + w, y0 + 22 + 44 * len(rows)], 12, fill=(255, 255, 255), outline=(205, 210, 218), width=2)
    for k, (name, val, hot) in enumerate(rows):
        y = y0 + 12 + 44 * k
        dr.text((x0 + 18, y + 16), name, font=f_row, fill=INK, anchor="lm")
        if hot is not None:
            dr.ellipse([x0 + w - 150, y + 5, x0 + w - 128, y + 27], fill=ORANGE if hot else (214, 218, 224))
        dr.text((x0 + w - 18, y + 16), val, font=f_val, fill=ORANGE if hot else INK, anchor="rm")
    dr.rounded_rectangle([22, H - 62, 150, H - 22], 8, fill=(255, 255, 255)); dr.text((86, H - 42), speed, font=f_spd, fill=INK, anchor="mm")


def put(img, n=1):
    for _ in range(n): enc.stdin.write(img.tobytes())


def camera(d, base, lever, dist, z):
    Rm = d.xmat[base].reshape(3, 3)
    phi = math.degrees(math.atan2(Rm[1, 1], Rm[0, 1]))      # 몸통 앞 (y 축) 방향
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [d.xpos[base][0], d.xpos[lever][1] + 0.03, z]
    cam.azimuth, cam.elevation, cam.distance = phi - 90.0, -12.0, dist      # 로봇 왼쪽 옆에서
    return cam


def marker(r, pos, on):
    sc = r.scene
    if sc.ngeom < sc.maxgeom:
        mujoco.mjv_initGeom(sc.geoms[sc.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.008, 0, 0]), np.asarray(pos, float),
                            np.eye(3).flatten(), np.array([0.77, 0.35, 0.07, 1.0] if on else [0.80, 0.82, 0.85, 1.0], np.float32))
        sc.ngeom += 1


# ---------------------------------------------------------------- 앞부분: SIL 코스 주행
_orig = CO.courses


def courses():
    out = _orig(); w = copy.deepcopy(out["stepcorr"])
    for b in w["boxes"]:
        if b["name"] == "step_c": b["pos"][2] = STEP / 2; b["half"][2] = STEP / 2
    out["step75"] = w
    return out


CO.courses = courses; sil.CO = CO
FACE_Y = next(b for b in courses()["step75"]["boxes"] if b["name"] == "step_c")
FACE_Y = FACE_Y["pos"][1] - FACE_Y["half"][1]
os.environ["SIL_CMDS"] = APP
src = inspect.getsource(sil.run).replace("        t = k * ts\n        if k % nleg == 0:",
                                          "        t = k * ts\n        if video is not None: video(m, d, L, R, t, ir, vs)\n        if k % nleg == 0:")
assert "video(m, d, L, R, t, ir, vs)" in src
ns = dict(sil.__dict__); exec(src, ns); run = ns["run"]
S = dict(r=None, next=1.0, pressed_at=None, froze=False, dist=None)
STATE_TAG = {"CREEP": "스위치 눌림 → 턱 넘기 시작", "PUSH": "스위치 눌림 → 턱 넘기 시작", "BACK0": "턱 면에 붙인 뒤 살짝 후진"}


class Cut(Exception):
    pass


def hook(m, d, L, R, t, ir, vs):
    if t < S["next"]: return
    st = L.qc_state(R).decode()
    if st == "SHIFT_B": raise Cut()
    if S["r"] is None:
        m.vis.global_.offwidth, m.vis.global_.offheight = W, H
        S["r"] = mujoco.Renderer(m, H, W); S["base"] = m.body("base_link").id; S["lever"] = m.body("limit_left").id
        m.geom_rgba[m.geom("wall_l").id][3] = 0.0           # 카메라 쪽 벽은 화면에서만 숨김 (충돌 · 센서 그대로)
    sw = max(ir) > 0
    if sw and S["pressed_at"] is None: S["pressed_at"] = t
    slow = 4.05 <= t <= 5.05
    S["next"] = t + (1 / 60 if slow else 1 / 30)
    gap = FACE_Y - d.xpos[S["lever"]][1]
    dist = 0.40 + 0.50 * min(1.0, max(0.0, (gap - 0.06) / 0.55))
    S["dist"] = dist if S["dist"] is None else S["dist"] + 0.15 * (dist - S["dist"])
    r = S["r"]; opt = mujoco.MjvOption(); opt.geomgroup[:] = 1
    m.light_pos[0] = d.xpos[S["base"]] + np.array([-0.4, -0.55, 1.6])
    r.update_scene(d, camera(d, S["base"], S["lever"], S["dist"], 0.07), scene_option=opt)
    marker(r, d.xpos[S["lever"]], sw)
    img = Image.fromarray(r.render())
    f = vs.ultrasonic(d, "front")[0]
    tag = STATE_TAG.get(st, "벽 따라 주행") if (sw or st in STATE_TAG) else "벽 따라 주행"
    overlay(img, tag, [("앞 초음파 F", "안 보임" if f is None or f > 0.15 else f"{f * 100:.0f} cm", None),
                       ("리밋 스위치", "눌림" if sw else "안 눌림", sw)], "0.5 배속" if slow else "1 배속")
    if sw and not S["froze"]:
        S["froze"] = True; poster["img"] = img.copy(); put(img, 18)       # 닿는 순간 0.6 초 멈춤
    put(img)


with contextlib.redirect_stdout(io.StringIO()):
    try:
        run("step75", "wheel", 0, t_max=20, video=hook)
    except Cut:
        pass
print("앞부분 끝, 스위치 눌린 시각", S["pressed_at"])

# ---------------------------------------------------------------- 뒷부분: 관절 각도 표 재생 (메가)
R2 = dict(n=0, z0=None, dist=0.40, t0=None)


def render_rig(m, d, r, txt, cam_az=0.0, dist=0.80, look_dy=0.0):
    R2["n"] += 1
    base, lever = m.body("base_link").id, m.body("limit_left").id
    if R2["z0"] is None: R2["z0"] = float(d.xpos[base][2]); R2["t0"] = float(d.time)
    if R2["n"] % 2 == 0:                                     # 2 배속
        tt = float(d.time) - R2["t0"]
        R2["dist"] = 0.40 + 0.22 * min(1.0, tt / 4.0)
        opt = mujoco.MjvOption(); opt.geomgroup[:] = 1
        m.light_pos[0] = d.xpos[base] + np.array([-0.4, -0.55, 1.6])
        z = 0.07 + 0.8 * (float(d.xpos[base][2]) - R2["z0"])
        r.update_scene(d, camera(d, base, lever, R2["dist"], z), scene_option=opt)
        img = Image.fromarray(r.render())
        ln = txt.split("\n")[1].split()
        overlay(img, "관절 각도 표 재생", [("각도 표 단계", ln[0], None), ("리밋 스위치", "쓰지 않음", None)], "2 배속")
        put(img)
    return np.zeros((8, 8, 3), np.uint8)


CL._render = render_rig
os.environ["VIDEO"] = os.path.join(os.path.dirname(OUT), "_rig_dummy.mp4")
os.environ.setdefault("COMY", "-10")
with contextlib.redirect_stdout(io.StringIO()):
    rig_play.play(RIG)
enc.stdin.close(); enc.wait()
if "img" in poster:
    poster["img"].save(os.path.splitext(OUT)[0] + "_poster.jpg", quality=92)
with contextlib.suppress(FileNotFoundError):
    os.remove(os.environ["VIDEO"])
print("영상:", OUT)
