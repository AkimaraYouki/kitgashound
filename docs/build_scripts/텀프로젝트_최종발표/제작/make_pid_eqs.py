"""22 장 오른쪽: PID 수식 (LaTeX, 기호 색) + 기호 설명. 색: e · ω 주황, 측정값 d_R · ψ 남색.
latex + dvipng 로 수식마다 PNG 를 만들고 PIL 로 한 장에 배치 → fig/pid_eqs.png"""
import os, subprocess, tempfile
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fig", "pid_eqs.png")
FR = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
NAVY, ORANGE, INK, GRAY = (61, 88, 136), (197, 90, 17), (38, 38, 38), (120, 126, 136)
PRE = r"""\documentclass[preview,border=1pt]{standalone}
\usepackage{amsmath}\usepackage{xcolor}
\definecolor{o}{HTML}{C55A11}\definecolor{n}{HTML}{3D5888}\definecolor{k}{HTML}{262626}
\newcommand{\E}{{\color{o}e}}\newcommand{\W}{{\color{o}\omega}}
\newcommand{\DR}{{\color{n}d_R}}\newcommand{\PS}{{\color{n}\psi}}
\begin{document}\color{k}$\displaystyle """
DPI = 900


def tex(expr):
    d = tempfile.mkdtemp()
    open(os.path.join(d, "a.tex"), "w").write(PRE + expr + r"$\end{document}")
    subprocess.run(["latex", "-interaction=nonstopmode", "a.tex"], cwd=d, check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["dvipng", "-D", str(DPI), "-T", "tight", "-bg", "Transparent", "-o", "a.png", "a.dvi"], cwd=d, check=True,
                   stdout=subprocess.DEVNULL)
    return Image.open(os.path.join(d, "a.png")).convert("RGBA")


W = 2400
eqs = [
    r"\W = K_P\,\E + K_I\!\int \E\,dt + K_D\,\frac{d\E}{dt}",
    r"\E = d_{ref} - \DR",
    r"\W = 12\,\E + 4\,(\psi_{ref} - \PS), \qquad \psi_{ref} = \psi_w + b",
    r"u_L = v - d, \qquad u_R = v + d, \qquad d = 0.5\,\W",
]
syms = [
    (r"\PS", "벽 방향 ψw 에 대한 로봇 방향, MPU6050 자이로"),
    (r"\DR", "오른쪽 초음파로 잰 벽 거리,  목표 19 cm"),
    (r"\E", "벽에 가까우면 +"),
    (r"\W", "회전 명령, 반시계 +"),
    (r"b", "I 항: |e| < 4 cm 일 때 b += 0.3 e / 15"),
    (r"u_L,\ u_R", "좌우 바퀴 PWM,  v = 0.65"),
]
rows = []
for e in eqs:
    im = tex(e)
    s = min(1.0, (W - 40) / im.width, 150 / im.height * (1.6 if "int" in e or "frac" in e else 1.0))
    rows.append(im.resize((int(im.width * s), int(im.height * s)), Image.LANCZOS))
H = sum(r.height for r in rows) + 70 * len(rows) + 40 + len(syms) * 128 + 40
can = Image.new("RGBA", (W, H), (255, 255, 255, 0))
dr = ImageDraw.Draw(can)
y = 10
for i, r in enumerate(rows):
    can.alpha_composite(r, (20, y)); y += r.height + 70
    if i == 1:  # 일반형 · 정의 / 펌웨어 값 사이
        dr.text((20, y - 52), "펌웨어 값", font=ImageFont.truetype(FR, 44, index=1), fill=GRAY)
y += 0
dr.line((20, y - 30, W - 20, y - 30), fill=(220, 225, 232), width=4)
f = ImageFont.truetype(FR, 54, index=1)
for s, txt in syms:
    im = tex(s); sc = min(1.0, 92 / im.height); im = im.resize((int(im.width * sc), int(im.height * sc)), Image.LANCZOS)
    can.alpha_composite(im, (40 + (300 - im.width) // 2, y + (110 - im.height) // 2))
    dr.text((380, y + 22), txt, font=f, fill=INK)
    y += 128
can = can.crop((0, 0, W, y + 10))
bg = Image.new("RGB", can.size, "white"); bg.paste(can, mask=can.split()[3]); bg.save(OUT)
print(OUT, bg.size)
