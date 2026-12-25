"""4족 보행 시뮬 영상: 앱 수동 명령을 펌웨어 제어 코어 (SIL libqc.so) 에 그대로 넣음.
M,M → W,1 (걷기 자세) → 전진 · 후진 · 우회전 · 좌회전 각 2 초 (D,*,60 을 0.25 초마다), 두 바퀴.
사용: cd ~/arduino_quad && python3 ~/Desktop/텀프로젝트_최종발표/제작/walk_loop_video.py 출력.mp4"""
import ctypes, math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4")
os.environ.setdefault("MUJOCO_GL", "egl")
ROOT = os.path.expanduser("~/arduino_quad"); SIL = os.path.join(ROOT, "arduino", "sil")
sys.path.insert(0, ROOT); sys.path.insert(0, SIL)
import numpy as np, mujoco, sim, footloop as fl, vsensors as VS, climb as CL, mission as MS
from sensor_test import stance_reset, settle
from PIL import Image, ImageDraw, ImageFont
import sil

OUT = os.path.abspath(sys.argv[1]); SPD = 60; SEG = 2.0; T0 = 5.0
L = sil.lib(); L.qc_cmd.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
m, c = sim.build_model({"wheel_drive": True, "self_collision": True})
vs = VS.VirtualSensors(m); d = mujoco.MjData(m)
stance_reset(m, d, MS.RIDE_H, fl.KNEES_ALL_BACK); settle(m, d, 0.5)
base = m.body("base_link").id
R_bi = d.xmat[base].reshape(3, 3).T @ d.xmat[vs.imu].reshape(3, 3)
wd = [m.jnt_dofadr[m.joint(f"{Lg}_wheel").id] for Lg in CL.LEGS]
R = L.qc_new(0)
ts = m.opt.timestep; nleg, nctl, nimu, nfr = round(0.02 / ts), round((1 / 15) / ts), max(1, round(0.005 / ts)), round((1 / 30) / ts)
q8, w3, vel6 = sil.D8(), sil.D3(), np.zeros(6)
SEQ = [("F", "전진"), ("B", "후진"), ("R", "우회전"), ("L", "좌회전")] * 2
plan = [(0.5, "M,M"), (1.0, "W,1")]
for i, (k_, _) in enumerate(SEQ):
    s0 = T0 + i * SEG
    plan += [(s0 + 0.25 * j, f"D,{k_},{SPD}") for j in range(int(SEG / 0.25))]
plan += [(T0 + len(SEQ) * SEG, "D,S,0")]
plan.sort()
T_END = T0 + len(SEQ) * SEG + 1.0
W_, H_ = 1280, 720
m.vis.global_.offwidth, m.vis.global_.offheight = W_, H_
rnd = mujoco.Renderer(m, H_, W_)
font = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", 40)
font2 = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 24)
ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W_}x{H_}", "-r", "30", "-i", "-",
                       "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", OUT], stdin=subprocess.PIPE)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
opt = mujoco.MjvOption(); opt.geomgroup[:] = 1
buf = ctypes.create_string_buffer(128)
look = None
k = 0
while k * ts < T_END:
    t = k * ts
    while plan and t >= plan[0][0]:
        L.qc_cmd(R, plan.pop(0)[1].encode())
    if k % nleg == 0:
        L.qc_tick50(R, t, 0.02, sil.D2(0, 0), q8, w3)
        d.ctrl[:8] = list(q8); d.ctrl[8:12] = [-w3[0], -w3[1], -w3[0], -w3[1]]
        m.dof_frictionloss[wd] = CL.CT["wheel_hold"] if w3[2] else 0.005
    if k % nctl == 0:
        L.qc_tick15(R, t, 1 / 15, sil.D5(*[float("nan")] * 5), sil.D2(0, 0), 0.0, w3)
        while L.qc_pop(buf, 128): pass
    if k % nimu == 0:
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, vs.imu, vel6, 1)
        up = d.xmat[vs.imu].reshape(3, 3)[2, :]
        L.qc_imu(R, sil.D3(*(R_bi @ vel6[:3])), sil.D3(*(R_bi @ up)), nimu * ts)
    if t >= T0 - 1.0 and k % nfr == 0:
        pb = d.xpos[base].copy()
        look = pb if look is None else 0.9 * look + 0.1 * pb
        cam.lookat[:] = [look[0], look[1], 0.08]; cam.azimuth, cam.elevation, cam.distance = 215.0, -22.0, 1.0
        m.light_pos[0] = pb + np.array([-0.4, -0.55, 1.6])
        rnd.update_scene(d, cam, scene_option=opt)
        img = Image.fromarray(rnd.render()); dr = ImageDraw.Draw(img)
        i = int((t - T0) // SEG)
        lab = SEQ[i][1] if 0 <= i < len(SEQ) else ("정지" if i >= len(SEQ) else "걷기 자세")
        dr.rounded_rectangle([24, 22, 300, 92], 10, fill=(61, 88, 136)); dr.text((44, 30), lab, font=font, fill=(255, 255, 255))
        if 0 <= i < len(SEQ):
            dr.text((320, 44), f"명령 D,{SEQ[i][0]},{SPD} · {t - T0 - i * SEG:.1f} / 2.0 s", font=font2, fill=(40, 40, 40))
        ff.stdin.write(img.tobytes())
    mujoco.mj_step(m, d); k += 1
ff.stdin.close(); ff.wait()
print("saved", OUT, "tilt", round(math.degrees(math.acos(min(1, d.xmat[base][8]))), 1), "state", L.qc_state(R).decode())
