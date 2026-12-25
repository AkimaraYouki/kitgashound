"""18쪽 다리 역기구학 유도 (강의 공식집 2 절 링크 순서): 순기구학 y, z → D → q_k = +cos⁻¹D → q_h = φ − α → 펌웨어 식.
강의 기호와 대응: a1 = a2 = L, θ1 = q_h, θ2 = q_k, 강의 x = 우리 −z (아래), 강의 y = 우리 y (앞).
색: 관절각 q_h, q_k 주황, 거리 d 남색. latex + dvipng → fig/leg_ik_derive.png"""
import os, subprocess, tempfile
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fig", "leg_ik_derive.png")
FB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
FR = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
NAVY, ORANGE, INK, GRAY = (61, 88, 136), (197, 90, 17), (38, 38, 38), (110, 116, 126)
PRE = r"""\documentclass[preview,border=1pt]{standalone}
\usepackage{amsmath}\usepackage{xcolor}
\definecolor{o}{HTML}{C55A11}\definecolor{n}{HTML}{3D5888}\definecolor{k}{HTML}{262626}
\newcommand{\qh}{{\color{o}q_h}}\newcommand{\qk}{{\color{o}q_k}}\newcommand{\dd}{{\color{n}d}}
\begin{document}\color{k}$\displaystyle """
DPI = 430
PX_IN = 300                                            # 그림 300 px = 슬라이드 1 in


def tex(expr):
    d = tempfile.mkdtemp()
    open(os.path.join(d, "a.tex"), "w").write(PRE + expr + r"$\end{document}")
    subprocess.run(["latex", "-interaction=nonstopmode", "a.tex"], cwd=d, check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["dvipng", "-D", str(DPI), "-T", "tight", "-bg", "Transparent", "-o", "a.png", "a.dvi"], cwd=d, check=True,
                   stdout=subprocess.DEVNULL)
    return Image.open(os.path.join(d, "a.png")).convert("RGBA")


rows = [  # (왼쪽 이름, 수식, 오른쪽 덧말)
    ("순기구학", r"y = L\sin\qh + L\sin(\qh+\qk)", ""),
    ("", r"z = -L\cos\qh - L\cos(\qh+\qk)", ""),
    ("① 무릎", r"D = \frac{y^2+z^2-2L^2}{2L^2} = \cos\qk, \qquad \qk = +\cos^{-1}D", "무릎이 뒤로 접히는 해"),
    ("② 고관절", r"\qh = \phi - \alpha, \quad \phi = \mathrm{atan2}(y,\,-z), \quad \alpha = \mathrm{atan2}(L\sin\qk,\ L + L\cos\qk) = \frac{\qk}{2}", ""),
    ("펌웨어 식", r"\dd = \sqrt{y^2+z^2}, \qquad \qk = 2\cos^{-1}\!\frac{\dd}{2L}, \qquad \qh = \mathrm{atan2}(y,\,-z) - \frac{\qk}{2}", ""),
]
ims = [tex(e) for _, e, _ in rows]
LBL, GAP, NOTE_GAP = 330, 40, 26
fl, fn = ImageFont.truetype(FB, 44), ImageFont.truetype(FR, 36)
notes_w = [int(fn.getlength(n)) + NOTE_GAP if n else 0 for _, _, n in rows]
W = LBL + max(im.size[0] + nw for im, nw in zip(ims, notes_w)) + 10
H = sum(im.size[1] for im in ims) + GAP * (len(ims) - 1) + 30
H += 26                                                 # 순기구학과 역기구학 사이 구분선 자리
c = Image.new("RGBA", (W, H), (255, 255, 255, 0)); dr = ImageDraw.Draw(c)
y = 10
for i, ((lab, _, note), im) in enumerate(zip(rows, ims)):
    if i == 2:                                          # 순기구학 ↔ 역기구학 구분
        dr.line([(0, y - GAP // 2 + 6), (W, y - GAP // 2 + 6)], fill=(200, 205, 214, 255), width=3); y += 26
    cy = y + im.size[1] // 2
    if lab: dr.text((0, cy), lab, font=fl, fill=ORANGE + (255,) if i == 4 else NAVY + (255,), anchor="lm")
    c.alpha_composite(im, (LBL, y))
    if note: dr.text((LBL + im.size[0] + NOTE_GAP, cy), note, font=fn, fill=GRAY + (255,), anchor="lm")
    y += im.size[1] + GAP
c = c.crop(c.getbbox())
c.save(OUT)
print("그림:", OUT, c.size, f"슬라이드 {c.size[0] / PX_IN:.2f} x {c.size[1] / PX_IN:.2f} in")
