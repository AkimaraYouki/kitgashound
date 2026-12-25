"""18쪽 다리 기구학 네 줄 (LaTeX, 관절각 주황): 순기구학 y, z 두 줄 + 강의 2 링크 역기구학 두 줄.
강의 공식 θ2 = cos⁻¹D, θ1 = atan2(y, x) − atan2(a2 sin θ2, a1 + a2 cos θ2) 에 a1 = a2 = L, 강의 x 자리에 아래 방향 −z.
펌웨어 ik() (qk = 2 acos(d / 2L), qh = atan2(y, −z) − qk / 2) 와 같은 값.
→ fig/leg_kin.png, fig/leg_kin_rows.json (순기구학, 역기구학 묶음의 세로 가운데 [in], 왼쪽 이름표 자리 맞춤용)
크기는 leg_fk.png 와 같은 PX_IN 600 (슬라이드에서 약 20 pt)."""
import json, os, subprocess, tempfile
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fig", "leg_kin.png")
PRE = r"""\documentclass[preview,border=1pt]{standalone}
\usepackage{amsmath}\usepackage{xcolor}
\definecolor{o}{HTML}{C55A11}\definecolor{k}{HTML}{262626}
\newcommand{\qh}{{\color{o}q_h}}\newcommand{\qk}{{\color{o}q_k}}
\begin{document}\color{k}$\displaystyle """
EXPR = (r"\begin{aligned} y &= L\sin\qh + L\sin(\qh+\qk) \\[4pt] z &= -L\cos\qh - L\cos(\qh+\qk) \\[22pt] "
        r"\qk &= \cos^{-1}\frac{y^2+z^2-2L^2}{2L^2} \\[6pt] "
        r"\qh &= \mathrm{atan2}(y,\,-z) - \mathrm{atan2}(L\sin\qk,\ L+L\cos\qk) \end{aligned}")
DPI, PX_IN = 1200, 600
d = tempfile.mkdtemp()
open(os.path.join(d, "a.tex"), "w").write(PRE + EXPR + r"$\end{document}")
subprocess.run(["latex", "-interaction=nonstopmode", "a.tex"], cwd=d, check=True, stdout=subprocess.DEVNULL)
subprocess.run(["dvipng", "-D", str(DPI), "-T", "tight", "-bg", "Transparent", "-o", "a.png", "a.dvi"], cwd=d, check=True, stdout=subprocess.DEVNULL)
im = Image.open(os.path.join(d, "a.png")).convert("RGBA"); im.save(OUT)
# 빈 가로 띠 중 가장 긴 것 = 순기구학과 역기구학 사이
ink = np.asarray(im)[:, :, 3].max(axis=1) > 20
gaps, run = [], None
for i, v in enumerate(ink):
    if not v and run is None: run = i
    if v and run is not None: gaps.append((i - run, run, i)); run = None
_, g0, g1 = max(gaps)
rows = {"fk": (0 + g0) / 2 / PX_IN, "ik": (g1 + len(ink)) / 2 / PX_IN, "h": len(ink) / PX_IN, "w": im.size[0] / PX_IN}
json.dump(rows, open(os.path.join(HERE, "fig", "leg_kin_rows.json"), "w"))
print("그림:", OUT, im.size, f"슬라이드 {rows['w']:.2f} x {rows['h']:.2f} in, 묶음 가운데 {rows['fk']:.2f} / {rows['ik']:.2f} in")
