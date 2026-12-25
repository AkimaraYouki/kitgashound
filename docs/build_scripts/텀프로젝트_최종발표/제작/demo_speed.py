"""5쪽 시스템 시연: 복도 코스 실기 영상 (83.6 s) → 15 s 이내. 휴대폰 경보 화면만 2 배속, 나머지 7 배속. 구간 태그 + 배속 표시.
사용: python3 demo_speed.py 원본.mp4 출력.mp4"""
import subprocess, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

SRC, OUT = sys.argv[1], sys.argv[2]
W, H, FPS = 1280, 720, 30
NAVY, INK = (61, 88, 136), (38, 38, 38)
FB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"; FR = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
f_tag, f_spd = ImageFont.truetype(FB, 32), ImageFont.truetype(FR, 22)
# (원본 시작 s, 끝 s, 배속, 태그) — 구간 경계는 원본 프레임을 보고 정함
SEG = [(0.0, 19.0, 7, "벽 따라 주행"),
       (19.0, 23.3, 7, "문 앞 정지 → 가스 측정"),
       (23.3, 26.6, 2, "가스 감지 → 휴대폰 경보"),
       (26.6, 34.0, 7, "다시 벽 따라 주행"),
       (34.0, 50.0, 7, "상자 우회"),
       (50.0, 83.6, 7, "턱 넘기")]

plan = []                                   # 출력 프레임마다 (원본 시각, 태그, 배속)
for a, b, sp, tag in SEG:
    n = int(round((b - a) / sp * FPS))
    plan += [(a + k * sp / FPS, tag, sp) for k in range(n)]
print(f"출력 {len(plan) / FPS:.1f} s")

probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=r_frame_rate", "-of", "csv=p=0", SRC],
                       capture_output=True, text=True).stdout.strip()
num, den = map(int, probe.split("/")); sfps = num / den
dec = subprocess.Popen(["ffmpeg", "-v", "error", "-i", SRC, "-vf", f"scale={W}:{H}", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
enc = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                        "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-an", OUT], stdin=subprocess.PIPE)


def overlay(img, tag, sp):
    dr = ImageDraw.Draw(img)
    tw = dr.textlength(tag, font=f_tag)
    dr.rounded_rectangle([22, 20, 22 + tw + 40, 78], 10, fill=NAVY); dr.text((42, 24), tag, font=f_tag, fill=(255, 255, 255))
    dr.rounded_rectangle([22, H - 62, 150, H - 22], 8, fill=(255, 255, 255)); dr.text((86, H - 42), f"{sp} 배속", font=f_spd, fill=INK, anchor="mm")


fi, frame, poster = -1, None, None
for k, (ts, tag, sp) in enumerate(plan):
    want = int(round(ts * sfps))
    while fi < want:
        buf = dec.stdout.read(W * H * 3)
        if len(buf) < W * H * 3: break
        frame, fi = buf, fi + 1
    img = Image.frombytes("RGB", (W, H), frame)
    overlay(img, tag, sp)
    if poster is None and ts >= 60.0: poster = img.copy()
    enc.stdin.write(img.tobytes())
enc.stdin.close(); enc.wait(); dec.stdout.close(); dec.wait()
poster.save(OUT.rsplit(".", 1)[0] + "_첫장.jpg", quality=92)
print("영상:", OUT)
