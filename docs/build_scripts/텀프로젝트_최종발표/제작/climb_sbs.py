"""턱 넘기 실기 · 시뮬 나란히 영상. 각도 표 단계 시작 시점을 실기 영상에서 눈으로 찾은 기준점에 맞춰 구간별로 시뮬 시간을 늘림.
사용: python3 climb_sbs.py 실기.mp4 시뮬.mp4 (+ 시뮬.json) 출력.mp4"""
import json, os, subprocess, sys
import numpy as np
REAL, SIM, OUT = sys.argv[1:4]
rec = json.load(open(os.path.splitext(SIM)[0] + ".json"))["frames"]
k0 = {}
for i, f in enumerate(rec): k0.setdefault(f["key"], i / 30)
END = len(rec) / 30
# (각도 표 단계, 실기 시각 s): 앞왼 들기 3, 앞왼 내려놓기 6, 앞오른 들기 7, 내려놓기 10, 전진 11, 뒷왼 들기 14, 내려놓기 17, 뒷오른 들기 19, 전진 23, 127 로 24
ANCH = [(1, 4.6), (3, 6.1), (6, 9.0), (7, 9.6), (10, 12.0), (11, 12.5), (14, 15.0), (17, 16.5), (19, 18.5), (23, 20.5), (24, 22.6)]
rt = [a for _, a in ANCH] + [22.6 + (END - k0[24])]
st = [k0[k] for k, _ in ANCH] + [END]
DUR, W, H = 25.9, 960, 540
F = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
dec = subprocess.Popen(["ffmpeg", "-v", "error", "-i", SIM, "-vf", f"crop=1138:640:71:40,scale={W}:{H}", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
enc = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "30", "-i", "-",
                        "-c:v", "libx264", "-crf", "18", "-pix_fmt", "yuv420p", OUT + ".sim.mp4"], stdin=subprocess.PIPE)
n_sim, cur, idx = len(rec), None, -1
for j in range(round(DUR * 30)):
    ts = float(np.interp(j / 30, rt, st))
    want = min(n_sim - 1, round(ts * 30))
    while idx < want:
        b = dec.stdout.read(W * H * 3)
        if len(b) < W * H * 3: break
        cur, idx = b, idx + 1
    enc.stdin.write(cur)
enc.stdin.close(); enc.wait(); dec.kill()
fc = (f"[0:v]fps=30,crop=800:450:300:60,scale={W}:{H},drawtext=fontfile={F}:text='실기':x=20:y=16:fontsize=34:fontcolor=white:box=1:boxcolor=0x3D5888:boxborderw=10[a];"
      f"[1:v]drawtext=fontfile={F}:text='시뮬레이션 (같은 관절 각도 표)':x=20:y=16:fontsize=34:fontcolor=white:box=1:boxcolor=0xC55A11:boxborderw=10[b];"
      f"[a][b]hstack=inputs=2,trim=0:{DUR},setpts=PTS-STARTPTS")
subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", REAL, "-i", OUT + ".sim.mp4", "-filter_complex", fc, "-an", "-c:v", "libx264", "-crf", "21",
                "-pix_fmt", "yuv420p", "-movflags", "+faststart", OUT], check=True)
os.remove(OUT + ".sim.mp4")
print("구간 (실기 s → 시뮬 s):", [(round(a, 1), round(b, 2)) for a, b in zip(rt, st)])
