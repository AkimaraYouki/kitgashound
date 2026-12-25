"""코스 주행 상태별 관절 각도 · 바퀴 속도 시뮬 영상.
1 단계 (render): 펌웨어 제어 코어 (SIL, 제출본 헤더 + courseState()) 로 코스 몇 개를 돌려 3D 장면 mp4 + 프레임 기록 json.
2 단계 (compose): 3D 장면 + 오른쪽 상위 상태 9 개 (지금 상태 칠함) + 아래 관절 각도 · 바퀴 속도 그래프 → 1920×1080.
턱 넘기 뒷부분 (각도 표 재생) 은 메가 코드라 SIL 에 없어서 climb_sim_video.py 의 기록을 이어 붙임.
사용: cd ~/arduino_quad && python3 .../course_state_video.py render 작업폴더  /  python3 .../course_state_video.py compose 작업폴더 턱.json 턱.mp4 출력.mp4"""
import inspect, io, contextlib, json, math, os, subprocess, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4"); os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.expanduser("~/arduino_quad")
sys.path[:0] = [HERE, ROOT, os.path.join(ROOT, "arduino", "sil")]
import numpy as np
SIL_LIB = os.environ.get("SIL_LIB", "/home/parksuho/.claude/jobs/9d937131/tmp/sil_top")   # libqc.so (qc_get 30 = courseState)
TOP = ["대기", "벽 따라가기", "문 가스 측정", "오른쪽 회전", "왼쪽 회전", "상자 회피", "턱 넘기", "우회", "가스 경보"]
CS2TOP = [0, 1, 2, 3, 4, 5, 6, 7, 8]          # CourseState 순서 (CS_IDLE .. CS_ALERT) = TOP 순서
SEGS = [("doors", "문 세 곳, 마지막 문에 가스", None), ("outer", "바깥 모서리", None), ("inner", "안쪽 모서리", None),
        ("box_wall", "벽 옆 상자", None), ("stepcorr", "턱 (각도 표 재생 전까지)", 6.9)]
SIDE = [-1, -1, 1, 1, -1, -1, 1, 1]
W3D, H3D = 1280, 720


def render(work):
    import mujoco, sim, bright, sil
    bright.patch(sim)
    sil.HERE = SIL_LIB
    src = inspect.getsource(sil.run).replace("            if video is not None:\n                pass", "            if video is not None:\n                video(m, d, L, R, t, st)")
    ns = dict(sil.__dict__); exec(src, ns); run = ns["run"]
    for name, title, tmax in SEGS:
        st_ = dict(rnd=None, cam_az=None, frames=[])
        out = os.path.join(work, f"{name}.mp4")
        ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W3D}x{H3D}", "-r", "15", "-i", "-",
                               "-c:v", "libx264", "-crf", "17", "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)

        def hook(m, d, L, R, t, stname):
            if st_["rnd"] is None:
                m.vis.global_.offwidth, m.vis.global_.offheight = W3D, H3D
                st_["rnd"] = mujoco.Renderer(m, H3D, W3D)
                st_["base"] = m.body("base_link").id
                st_["jq"] = [m.jnt_qposadr[m.joint(j).id] for j in sim.JOINTS]
                st_["wd"] = [m.jnt_dofadr[m.joint(f"{Lg}_wheel").id] for Lg in sim.LEGS]
            b = st_["base"]; Rm = d.xmat[b].reshape(3, 3); pb = d.xpos[b]
            phi = math.degrees(math.atan2(Rm[1, 1], Rm[0, 1]))
            az = phi - 35.0
            if st_["cam_az"] is None: st_["cam_az"] = az
            st_["cam_az"] += 0.12 * ((az - st_["cam_az"] + 180) % 360 - 180)
            cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            cam.lookat[:] = [pb[0], pb[1], 0.10]; cam.azimuth, cam.elevation, cam.distance = st_["cam_az"], -30.0, 1.45
            m.light_pos[0] = pb + np.array([-0.4, -0.55, 1.6])
            opt = mujoco.MjvOption(); opt.geomgroup[:] = 1
            st_["rnd"].update_scene(d, cam, scene_option=opt)
            ff.stdin.write(st_["rnd"].render().tobytes())
            top = int(L.qc_get(R, 30))
            st_["frames"].append(dict(t=float(t), top=CS2TOP[top] if 0 <= top < 9 else 0, sub=stname,
                                      q=[SIDE[i] * math.degrees(d.qpos[a]) for i, a in enumerate(st_["jq"])],
                                      w=[float(d.qvel[a]) for a in st_["wd"]]))
        with contextlib.redirect_stdout(io.StringIO()):
            res, _ = run(name, "wheel", 0, t_max=tmax, video=hook)
        ff.stdin.close(); ff.wait()
        json.dump(dict(name=name, title=title, fps=15, frames=st_["frames"], events=res["events"]), open(os.path.join(work, f"{name}.json"), "w"), ensure_ascii=False)
        print(name, len(st_["frames"]), "frames", res["time"], "s", res["events"])


def compose(work, climb_json, climb_mp4, out):
    from PIL import Image, ImageDraw, ImageFont
    NAVY, ORANGE, INK, GRAY, PALE = (61, 88, 136), (197, 90, 17), (38, 38, 38), (150, 156, 166), (232, 236, 243)
    FB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"; FR = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    f_tag, f_row, f_sub, f_ax, f_lab = (ImageFont.truetype(FB, 34), ImageFont.truetype(FB, 30), ImageFont.truetype(FB, 30),
                                        ImageFont.truetype(FR, 20), ImageFont.truetype(FB, 24))
    import sim
    WR = sim.WHEEL_R * 100
    segs = []
    for name, title, _ in SEGS:
        J = json.load(open(os.path.join(work, f"{name}.json")))
        segs.append(dict(title=title, mp4=os.path.join(work, f"{name}.mp4"), fps=15, frames=J["frames"], step=1))
    C = json.load(open(climb_json))["frames"]
    for f in C:
        f.update(top=6, sub=f"각도 표 {f['key']}/{f['n']}")
    segs.append(dict(title="턱 (관절 각도 표 재생)", mp4=climb_mp4, fps=30, frames=C, step=2))
    allq = [x for s in segs for f in s["frames"] for x in f["q"]]
    allv = [-x * WR for s in segs for f in s["frames"] for x in f["w"]]
    qlo, qhi = math.floor(min(allq) / 20) * 20, math.ceil(max(allq) / 20) * 20
    vlo, vhi = math.floor(min(-5, np.percentile(allv, 0.5)) / 10) * 10, math.ceil(np.percentile(allv, 99.5) / 10) * 10
    print("관절", qlo, qhi, "바퀴", vlo, vhi)
    enc = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", "30", "-i", "-",
                            "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    hist, T = [], 0.0          # (연속 시간, q, v) — 그래프용
    WIN = 8.0

    def plot(dr, x0, y0, w, h, title, series, lo, hi, legend):
        dr.rectangle([x0, y0, x0 + w, y0 + h], fill=(255, 255, 255))
        px0, py0, pw, ph = x0 + 70, y0 + 50, w - 100, h - 90
        dr.text((x0 + 20, y0 + 10), title, font=f_lab, fill=INK)
        lx = x0 + w - 30
        for lab, col in reversed(legend):
            tw = dr.textlength(lab, font=f_ax); lx -= tw
            dr.text((lx, y0 + 14), lab, font=f_ax, fill=col); lx -= 30
            dr.line([lx + 4, y0 + 27, lx + 24, y0 + 27], fill=col, width=4); lx -= 16
        step = 40 if hi - lo > 150 else (20 if hi - lo > 60 else 10)
        for v in range(int(math.ceil(lo / step) * step), int(hi) + 1, step):
            y = py0 + ph - (v - lo) / (hi - lo) * ph
            dr.line([px0, y, px0 + pw, y], fill=(228, 230, 234) if v else (170, 174, 182), width=1 if v else 2)
            dr.text((px0 - 10, y), f"{v}", font=f_ax, fill=GRAY, anchor="rm")
        dr.text((px0 + pw, py0 + ph + 8), "지금", font=f_ax, fill=GRAY, anchor="ra")
        dr.text((px0, py0 + ph + 8), f"{WIN:.0f} 초 전", font=f_ax, fill=GRAY, anchor="la")
        for col, pts in series:
            xy = [(px0 + pw - (T - t) / WIN * pw, py0 + ph - (min(hi, max(lo, v)) - lo) / (hi - lo) * ph) for t, v in pts if T - t <= WIN]
            if len(xy) > 1: dr.line(xy, fill=col, width=3, joint="curve")

    for s in segs:
        dec = subprocess.Popen(["ffmpeg", "-v", "error", "-i", s["mp4"], "-vf", f"scale={W3D}:{H3D}", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
        fr = s["frames"]; dt = 1.0 / s["fps"]
        follow_since = None
        for i, f in enumerate(fr):
            raw = dec.stdout.read(W3D * H3D * 3)
            if len(raw) < W3D * H3D * 3: break
            T += dt
            v = [-x * WR for x in f["w"]]
            hist.append((T, f["q"], [(v[0] + v[2]) / 2, (v[1] + v[3]) / 2]))
            hist[:] = [h_ for h_ in hist if T - h_[0] <= WIN + 0.2]
            # 오래 이어지는 벽 따라가기는 4 배속 (2 초 뒤부터 한 장 건너뜀)
            if f["top"] == 1:
                follow_since = T if follow_since is None else follow_since
            else:
                follow_since = None
            fast = follow_since is not None and T - follow_since > 2.0
            stride = s["step"] * (2 if fast else 1)
            if i % stride: continue
            img = Image.new("RGB", (1920, 1080), PALE)
            img.paste(Image.frombytes("RGB", (W3D, H3D), raw), (0, 0))
            dr = ImageDraw.Draw(img)
            tw = dr.textlength(s["title"], font=f_tag)
            dr.rounded_rectangle([24, 22, 24 + tw + 40, 86], 10, fill=NAVY); dr.text((44, 28), s["title"], font=f_tag, fill=(255, 255, 255))
            spd = (4 if fast else 2) * (1 if s["fps"] == 15 else 1)
            dr.rounded_rectangle([24, 98, 150, 138], 8, fill=(255, 255, 255)); dr.text((87, 118), f"{spd} 배속", font=f_ax, fill=INK, anchor="mm")
            # 오른쪽: 상위 상태
            x0 = W3D + 30
            dr.text((x0, 26), "상위 상태 (FSM)", font=f_lab, fill=INK)
            for k, nm in enumerate(TOP):
                y = 72 + k * 58
                on = f["top"] == k
                col = ORANGE if k == 8 else NAVY
                dr.rounded_rectangle([x0, y, x0 + 580, y + 48], 10, fill=col if on else (255, 255, 255), outline=col if on else (200, 205, 214), width=2)
                dr.text((x0 + 24, y + 24), nm, font=f_row, fill=(255, 255, 255) if on else (120, 126, 136), anchor="lm")
            dr.text((x0, 612), "세부 단계", font=f_ax, fill=GRAY)
            dr.text((x0, 640), f["sub"], font=f_sub, fill=NAVY)
            # 아래: 그래프
            qs = [(NAVY if j % 2 == 0 else ORANGE, [(t_, q_[j]) for t_, q_, _ in hist]) for j in range(8)]
            plot(dr, 16, 736, 936, 330, "관절 각도 [°]  (다리 4 개)", qs, qlo, qhi, [("고관절", NAVY), ("무릎", ORANGE)])
            ws = [(NAVY, [(t_, v_[0]) for t_, _, v_ in hist]), (ORANGE, [(t_, v_[1]) for t_, _, v_ in hist])]
            plot(dr, 968, 736, 936, 330, "바퀴 속도 [cm/s]", ws, vlo, vhi, [("왼쪽", NAVY), ("오른쪽", ORANGE)])
            enc.stdin.write(img.tobytes())
        dec.kill()
    enc.stdin.close(); enc.wait()


if __name__ == "__main__":
    if sys.argv[1] == "render":
        os.makedirs(sys.argv[2], exist_ok=True); render(sys.argv[2])
    else:
        compose(*sys.argv[2:6])
