"""29쪽: 턱 넘기 실기 · 시뮬 나란히 영상 아래에 관절 각도 표 (24 단계) 를 붙이고, 지금 재생 중인 단계 열을 주황으로 강조.
단계 시각은 climb_sbs.py 와 같은 기준점 (실기 시각 ↔ 시뮬 시각) 으로 계산.
사용: python3 climb_table_video.py 나란히.mp4 시뮬.json 각도표.json 출력.mp4"""
import json, re, subprocess, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

SBS, SIMJ, RIG, OUT = sys.argv[1:5]
rec = json.load(open(SIMJ))["frames"]
keys = json.load(open(RIG, encoding="utf-8"))["keys"]
k0 = {}
for i, f in enumerate(rec): k0.setdefault(f["key"], i / 30)
END = len(rec) / 30
ANCH = [(1, 4.6), (3, 6.1), (6, 9.0), (7, 9.6), (10, 12.0), (11, 12.5), (14, 15.0), (17, 16.5), (19, 18.5), (23, 20.5), (24, 22.6)]   # climb_sbs.py 와 같음
rt = [a for _, a in ANCH] + [22.6 + (END - k0[24])]
st = [k0[k] for k, _ in ANCH] + [END]

W, VH = 1920, 540
NAVY, ORANGE, INK, GRAY, LINE, PALE = (61, 88, 136), (197, 90, 17), (38, 38, 38), (178, 183, 191), (214, 218, 224), (240, 243, 248)
FB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"; FR = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
f_title, f_head, f_lab, f_num, f_numb = (ImageFont.truetype(FB, 26), ImageFont.truetype(FB, 19), ImageFont.truetype(FB, 19),
                                         ImageFont.truetype(FR, 19), ImageFont.truetype(FB, 19))
ROWS = ["앞왼 고관절", "앞왼 무릎", "앞오른 고관절", "앞오른 무릎", "뒤왼 고관절", "뒤왼 무릎", "뒤오른 고관절", "뒤오른 무릎", "바퀴 세기"]
LW, X0, TOP, HH, RH = 170, 20, 52, 34, 30
CW = (W - X0 * 2 - LW) / 24
TH = TOP + HH + RH * len(ROWS) + 14
vals = [[round(k["q"][r]) for r in range(8)] + [max(k.get("wl", 0), k.get("wr", 0))] for k in keys]
names = [re.sub(r"\s*\(.*?\)", "", k["name"]).strip() for k in keys]


def table(cur):
    img = Image.new("RGB", (W, TH), (255, 255, 255)); dr = ImageDraw.Draw(img)
    head = "관절 각도 표 [°], 바퀴 세기 [PWM]"
    dr.text((X0, 12), head, font=f_title, fill=NAVY)
    if cur:
        tw = dr.textlength(head, font=f_title)
        dr.text((X0 + tw + 40, 12), f"지금 {cur} / 24 단계 : {names[cur - 1]}", font=f_title, fill=ORANGE)
    y0 = TOP
    dr.rectangle([X0, y0, W - X0, y0 + HH], fill=NAVY)
    dr.text((X0 + 12, y0 + HH / 2), "단계", font=f_head, fill=(255, 255, 255), anchor="lm")
    if cur:
        cx = X0 + LW + (cur - 1) * CW
        dr.rectangle([cx, y0, cx + CW, y0 + HH + RH * len(ROWS)], fill=ORANGE)
    for c in range(24):
        cx = X0 + LW + c * CW + CW / 2
        dr.text((cx, y0 + HH / 2), str(c + 1), font=f_head, fill=(255, 255, 255), anchor="mm")
    for r, lab in enumerate(ROWS):
        y = y0 + HH + r * RH
        if r % 2 == 1: dr.rectangle([X0, y, X0 + LW, y + RH], fill=PALE)
        dr.line([X0, y + RH, W - X0, y + RH], fill=LINE, width=1)
        dr.text((X0 + 12, y + RH / 2), lab, font=f_lab, fill=INK, anchor="lm")
        for c in range(24):
            v = vals[c][r]
            txt = ("-" if v == 0 else str(v)) if r == 8 else str(v)
            now = cur and c == cur - 1
            changed = c > 0 and vals[c][r] != vals[c - 1][r]
            col = (255, 255, 255) if now else (INK if cur and c < cur - 1 else GRAY)
            dr.text((X0 + LW + c * CW + CW / 2, y + RH / 2), txt, font=f_numb if (now and changed) else f_num, fill=col, anchor="mm")
    return img


tabs = {k: table(k) for k in range(25)}
H = VH + TH + (TH % 2)
dec = subprocess.Popen(["ffmpeg", "-v", "error", "-i", SBS, "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
enc = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "30", "-i", "-",
                        "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", OUT], stdin=subprocess.PIPE)
j, poster = 0, None
while True:
    b = dec.stdout.read(W * VH * 3)
    if len(b) < W * VH * 3: break
    t = j / 30
    cur = 0 if t < rt[0] else rec[min(len(rec) - 1, round(float(np.interp(t, rt, st)) * 30))]["key"]
    fr = Image.new("RGB", (W, H), (255, 255, 255))
    fr.paste(Image.frombytes("RGB", (W, VH), b), (0, 0)); fr.paste(tabs[cur], (0, VH))
    if poster is None and cur == 7: poster = fr.copy()
    enc.stdin.write(fr.tobytes()); j += 1
enc.stdin.close(); enc.wait(); dec.wait()
poster.save(OUT.rsplit(".", 1)[0] + "_첫장.jpg", quality=92)
print(f"{W}x{H}, {j / 30:.1f} s")
