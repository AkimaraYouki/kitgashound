"""PPT 용 슬라이드 1 장 (한국어, 학부 2학년 수준) — placo 로 걸음 생성 → CMA-ES 최적화 → 높이 바꿔 IK 재생.

  python3 slides/build_gait_slide.py [--png]   → slides/gait_slide.html (+ gait_slide.png 3840x2160)
요청 정리: Documents/Codex/2026-11-23/d/outputs/요청사항_정리.txt (왼쪽 큰 높이별 궤적 그림 겹침·불투명도,
오른쪽 수식+설명, J1 J2 W L1 L2 표기, 야코비안 J 와 관절 J 혼동 금지) + 2026-11-23 "한국어, 너무 어렵게 말고 최소 수식".
데이터: out_robot_dynamic2/gaits_teleop.json 전진 FL 발끝 루프 (무릎 앞), slides/height_perf.json (MuJoCo 6 V·4.8 V 재측정),
        slides/gait_compare.json (옛 1 kg 시험 로봇, 4 조건 재측정).
"""
import json, math, os, subprocess, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import footloop as fl  # noqa: E402

COBALT, ORANGE = "#1F2BE0", "#EB6834"
INK, INK2, RULE = "#14182B", "#5B6170", "#D9DCE3"
HEIGHTS = [(160, 1.0), (130, 0.55), (100, 0.28)]     # (h mm, 불투명도) — 160 에 기호를 붙임
FONT = "'Noto Sans KR', 'Noto Sans CJK KR', sans-serif"


def leg_figure(perf, W=860, H=900):
    F = fl.load(os.path.join(ROOT, "out_robot_dynamic2", "gaits_teleop.json"))
    cmd, leg, knee = "fwd", 0, fl.KNEES_OUT[0]
    N = F.n_frames(cmd)
    base = F.loops[cmd][:, leg] * 1000                       # (N, 2) h_nom 기준
    # 그림 자세: 지지 구간(발이 뒤로 가는 프레임) 가운데
    dy = np.diff(np.r_[base[:, 0], base[0, 0]])
    st = np.where(dy < 0)[0]
    n_pose = int(st[np.argmin(np.abs(base[st, 0] - base[st, 0].mean()))])
    sc, ox, oy = 3.35, 400, 120                              # px/mm, J1 화면 위치
    X = lambda y: ox + sc * y                                # noqa: E731
    Y = lambda z: oy - sc * z                                # noqa: E731
    s = [f'<svg viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="{FONT}">',
         f'<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
         f'<path d="M0,0 L10,5 L0,10 z" fill="{ORANGE}"/></marker>'
         f'<marker id="ak" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
         f'<path d="M0,0 L10,5 L0,10 z" fill="{INK2}"/></marker></defs>']
    # 몸통 (고관절이 붙은 판)
    s.append(f'<rect x="{X(-95):.1f}" y="{Y(0) - 34:.1f}" width="{sc * 190:.1f}" height="24" rx="6" fill="{RULE}"/>')
    s.append(f'<text x="{X(-95) + 14:.1f}" y="{Y(0) - 15:.1f}" font-size="19" fill="{INK2}">몸통</text>')
    hx = {160: -150, 130: -135, 100: -120}                   # 높이 치수선 y 위치 [mm]
    for hmm, a in sorted(HEIGHTS, key=lambda t: t[1]):      # 옅은 것부터 그림
        dz = hmm / 1000 - F.h_nom[cmd]
        P = base.copy()
        P[:, 1] -= dz * 1000
        d = "M" + " L".join(f"{X(y):.1f},{Y(z):.1f}" for y, z in np.array([F.foot(cmd, k / 4)[leg] * 1000 for k in range(N * 4)]) - [0, dz * 1000]) + " Z"
        s.append(f'<path d="{d}" fill="none" stroke="{COBALT}" stroke-width="4" opacity="{a}"/>')
        yf, zf = P[n_pose]
        qh, qk = fl.ik(yf / 1000, zf / 1000, knee)
        yk, zk = fl.L * math.sin(qh) * 1000, -fl.L * math.cos(qh) * 1000
        g = f'<g opacity="{a}">'
        g += f'<circle cx="{X(yf):.1f}" cy="{Y(zf):.1f}" r="{30 * sc:.1f}" fill="none" stroke="{INK}" stroke-width="2.5"/>'
        g += (f'<polyline points="{X(0):.1f},{Y(0):.1f} {X(yk):.1f},{Y(zk):.1f} {X(yf):.1f},{Y(zf):.1f}" fill="none" stroke="{INK}" '
              f'stroke-width="11" stroke-linecap="round" stroke-linejoin="round"/>')
        for py, pz in ((0, 0), (yk, zk)):
            g += f'<circle cx="{X(py):.1f}" cy="{Y(pz):.1f}" r="11" fill="#fff" stroke="{INK}" stroke-width="4"/>'
        g += f'<circle cx="{X(yf):.1f}" cy="{Y(zf):.1f}" r="9" fill="{COBALT}"/>'
        g += "</g>"
        s.append(g)
        # 높이 치수선 h (J1 → W)
        xh = X(hx[hmm])
        s.append(f'<g opacity="{max(a, 0.45)}"><line x1="{xh:.1f}" y1="{Y(0):.1f}" x2="{xh:.1f}" y2="{Y(zf):.1f}" stroke="{ORANGE}" '
                 f'stroke-width="3" marker-start="url(#ah)" marker-end="url(#ah)"/>'
                 f'<line x1="{xh - 12:.1f}" y1="{Y(zf):.1f}" x2="{X(yf) - 30 * sc:.1f}" y2="{Y(zf):.1f}" stroke="{ORANGE}" stroke-width="1.5" stroke-dasharray="5 6"/></g>')
        # 루프 이름표: 높이 + 측정 속도
        v = perf[str(hmm)]["v"]
        ly = Y(zf) + 8
        s.append(f'<text x="{X(62):.1f}" y="{ly:.1f}" font-size="24" fill="{INK}" opacity="{max(a, 0.6)}">'
                 f'<tspan font-weight="700">h = {hmm} mm</tspan><tspan fill="{INK2}">  ·  {round(sum(v) / 2):.0f} cm/s</tspan></text>')
        if hmm == 160:
            pose160 = (yk, zk, yf, zf, qh, qk)
    xh = X(hx[160])
    s.append(f'<line x1="{xh - 12:.1f}" y1="{Y(0):.1f}" x2="{X(0) - 14:.1f}" y2="{Y(0):.1f}" stroke="{ORANGE}" stroke-width="1.5" stroke-dasharray="5 6"/>')
    s.append(f'<text x="{X(hx[160]) - 14:.1f}" y="{Y(-70):.1f}" font-size="30" fill="{ORANGE}" font-style="italic" text-anchor="end">h</text>')
    # 기호 (h 160 다리)
    yk, zk, yf, zf, qh, qk = pose160
    lab = lambda x, y, t, size=27, anchor="start": (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{INK}" '  # noqa: E731
                                                    f'font-weight="700" text-anchor="{anchor}">{t}</text>')
    s.append(lab(X(0) - 22, Y(0) + 40, "J1", anchor="end"))
    s.append(lab(X(yk) + 22, Y(zk) + 10, "J2"))
    s.append(lab(X(yf) + 34, Y(zf) + 44, "W"))
    nx, nz = math.cos(qh), math.sin(qh)                      # 링크 1 의 법선 (오른쪽)
    s.append(f'<text x="{X(yk / 2) + 26:.1f}" y="{Y(zk / 2) - 4:.1f}" font-size="27" fill="{INK}" font-style="italic">L<tspan font-size="19" dy="6">1</tspan></text>')
    s.append(f'<text x="{X((yk + yf) / 2) + 22:.1f}" y="{Y((zk + zf) / 2) + 28:.1f}" font-size="27" fill="{INK}" font-style="italic">L<tspan font-size="19" dy="6">2</tspan></text>')
    # θ1: 아래 수직선 → 링크 1,  θ2: 링크 1 연장선 → 링크 2
    r1 = 34 * sc / 3.35 * 1.6
    s.append(f'<line x1="{X(0):.1f}" y1="{Y(0):.1f}" x2="{X(0):.1f}" y2="{Y(0) + 95:.1f}" stroke="{INK2}" stroke-width="2" stroke-dasharray="4 5"/>')
    a0, a1 = math.pi / 2, math.pi / 2 - qh                  # 화면 각 (아래 = +90°), 링크 1 방향
    p0 = (X(0) + r1 * math.cos(a0), Y(0) + r1 * math.sin(a0))
    p1 = (X(0) + r1 * math.cos(a1), Y(0) + r1 * math.sin(a1))
    s.append(f'<path d="M{p0[0]:.1f},{p0[1]:.1f} A{r1:.1f},{r1:.1f} 0 0 0 {p1[0]:.1f},{p1[1]:.1f}" fill="none" stroke="{INK}" stroke-width="2.5"/>')
    am = (a0 + a1) / 2
    s.append(f'<text x="{X(0) + (r1 + 22) * math.cos(am):.1f}" y="{Y(0) + (r1 + 22) * math.sin(am) + 8:.1f}" font-size="25" fill="{INK}" font-style="italic">θ<tspan font-size="17" dy="6">1</tspan></text>')
    ux, uz = yk / 100, zk / 100                              # 링크 1 단위벡터 (mm/L)
    s.append(f'<line x1="{X(yk):.1f}" y1="{Y(zk):.1f}" x2="{X(yk + ux * 32):.1f}" y2="{Y(zk + uz * 32):.1f}" stroke="{INK2}" stroke-width="2" stroke-dasharray="4 5"/>')
    r2 = 52
    b0 = math.atan2(-(uz), ux)                                # 화면 각 (y 아래 +)
    v2 = ((yf - yk) / 100, (zf - zk) / 100)
    b1 = math.atan2(-v2[1], v2[0])
    q0 = (X(yk) + r2 * math.cos(b0), Y(zk) + r2 * math.sin(b0))
    q1 = (X(yk) + r2 * math.cos(b1), Y(zk) + r2 * math.sin(b1))
    sweep = 1 if (b1 - b0) % (2 * math.pi) < math.pi else 0
    s.append(f'<path d="M{q0[0]:.1f},{q0[1]:.1f} A{r2},{r2} 0 0 {sweep} {q1[0]:.1f},{q1[1]:.1f}" fill="none" stroke="{INK}" stroke-width="2.5"/>')
    bm = b0 + ((b1 - b0) % (2 * math.pi) if sweep else -((b0 - b1) % (2 * math.pi))) / 2
    s.append(f'<text x="{X(yk) + (r2 + 16) * math.cos(bm) - 6:.1f}" y="{Y(zk) + (r2 + 16) * math.sin(bm) + 10:.1f}" font-size="25" fill="{INK}" font-style="italic">θ<tspan font-size="17" dy="6">2</tspan></text>')
    # 좌표축 + 축척
    cx, cy = 70, H - 70
    s.append(f'<line x1="{cx}" y1="{cy}" x2="{cx + 70}" y2="{cy}" stroke="{INK2}" stroke-width="2.5" marker-end="url(#ak)"/>'
             f'<line x1="{cx}" y1="{cy}" x2="{cx}" y2="{cy - 70}" stroke="{INK2}" stroke-width="2.5" marker-end="url(#ak)"/>'
             f'<text x="{cx + 80}" y="{cy + 8}" font-size="21" fill="{INK2}">y (앞)</text>'
             f'<text x="{cx - 8}" y="{cy - 82}" font-size="21" fill="{INK2}">z (위)</text>')
    bx = W - 60 - 50 * sc
    s.append(f'<line x1="{bx:.1f}" y1="{cy}" x2="{bx + 50 * sc:.1f}" y2="{cy}" stroke="{INK2}" stroke-width="3"/>'
             f'<text x="{bx + 25 * sc:.1f}" y="{cy - 12}" font-size="20" fill="{INK2}" text-anchor="middle">50 mm</text>')
    # 범례: 파란 선 = W 가 지나는 길
    s.append(f'<line x1="{cx + 200}" y1="{cy - 2}" x2="{cx + 250}" y2="{cy - 2}" stroke="{COBALT}" stroke-width="4"/>'
             f'<text x="{cx + 262}" y="{cy + 6}" font-size="21" fill="{INK2}">W 가 한 걸음 동안 지나는 길 (몸통 기준)</text>')
    s.append("</svg>")
    return "".join(s)


BLOCKS = [
    dict(head="다리 모델: 2링크",
         tex=r"\begin{aligned}y_W&=L_1\sin\theta_1+L_2\sin(\theta_1+\theta_2)\\z_W&=-L_1\cos\theta_1-L_2\cos(\theta_1+\theta_2)\end{aligned}",
         body="관절각 θ<sub>1</sub>, θ<sub>2</sub> 를 넣으면 바퀴 중심 W 의 위치가 나온다 (순기구학). "
              "거꾸로 W 위치에서 θ<sub>1</sub>, θ<sub>2</sub> 를 푸는 것이 <b>역기구학(IK)</b>. L<sub>1</sub> = L<sub>2</sub> = 100 mm."),
    dict(head="placo: 걸음 계획 → 관절각",
         tex=r"\theta_{\min}\le\theta_i\le\theta_{\max}",
         body="한 다리씩 드는 걸음(주기·보폭·드는 높이)은 <b>사람이 정해 준다</b>. placo 는 매 순간 네 발 위치와 "
              "‘무게중심이 나머지 세 발 삼각형 안’ 조건을 함께 맞추는 관절각을 IK 로 푼다. 관절 한계는 위 부등식으로 지킨다."),
    dict(head="CMA-ES: 잘 걷는 걸음 찾기",
         tex=r"\mathbf{x}^{*}=\arg\min_{\mathbf{x}}\,f(\mathbf{x})",
         body="<b>x</b> = 걸음 설정값, f = 속도 오차 + 흔들림 + 넘어짐 벌점. 후보마다 MuJoCo 에서 걸려 보고 점수를 매긴다. "
              "발이 닿고 미끄러져서 f 를 미분할 수 없으므로, 미분 없이 좋은 후보 쪽으로 옮겨 가는 CMA-ES 를 쓴다."),
    dict(head="가변 높이: W 궤적을 옮기고 다시 IK",
         tex=r"z_W' = z_W-\Delta h,\qquad \sqrt{y_W^{2}+z_W'^{2}}\le L_1+L_2,\qquad |\dot\theta_i|\le 5\ \text{rad/s}",
         body="찾은 걸음을 W 궤적으로 저장해 두고 높이만큼 아래위로 옮긴 뒤 ① 을 거꾸로 푼다. 낮출수록 관절이 빨리 돌아야 해서 "
              "서보 한계(5 rad/s)를 넘으면 재생을 늦춘다."),
]


def html(cmp, perf):
    blocks = []
    for i, b in enumerate(BLOCKS):
        blocks.append(f'''<section class="blk"><div class="hd"><span class="n">{"①②③④"[i]}</span>{b["head"]}</div>
<div class="tex" data-tex="{b["tex"].replace('"', '&quot;')}"></div><p>{b["body"]}</p></section>''')
    pl, es = cmp["placo"]["fwd"], cmp["es"]["fwd"]
    table = f'''<table class="cmp">
<tr><th></th><th>답하는 질문</th><th>방법</th></tr>
<tr><td>IK</td><td>W 를 여기 두려면 관절각은?</td><td>기하 계산, 한 순간</td></tr>
<tr><td>최적화</td><td>어떻게 움직여야 빠르고 안 넘어지나?</td><td>물리 시뮬, 걸음 한 주기 전체</td></tr>
</table>
<p class="res">전진 속도 (MuJoCo): placo 걸음 설정만 최적화 {pl["min"] * 100:.1f}–{pl["max"] * 100:.1f} cm/s →
관절 궤적까지 CMA-ES 로 최적화 <b>{es["min"] * 100:.1f}–{es["max"] * 100:.1f} cm/s</b></p>'''
    return f'''<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>4족 보행 궤적 생성</title>
<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Noto+Sans+KR:wght@400;500;700&display=block" rel="stylesheet">
<link rel="stylesheet" href="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/katex.min.css">
<style>
:root {{ --cobalt: {COBALT}; --orange: {ORANGE}; --ink: {INK}; --ink2: {INK2}; --rule: {RULE}; }}
html, body {{ margin: 0; height: 100%; background: #E9EBEF; overflow: hidden; }}
.stage {{ position: absolute; left: 0; top: 0; width: 1920px; height: 1080px; background: #fff; color: var(--ink);
  font-family: {FONT}; transform-origin: 0 0; box-sizing: border-box; padding: 50px 80px 0; }}
h1 {{ margin: 0; font-size: 50px; font-weight: 700; letter-spacing: -0.5px; }}
.wrap {{ display: grid; grid-template-columns: 860px 1fr; column-gap: 60px; margin-top: 14px; }}
.right {{ padding-top: 6px; }}
.blk {{ border-left: 4px solid var(--cobalt); padding: 2px 0 2px 20px; margin-bottom: 18px; }}
.hd {{ font-size: 27px; font-weight: 700; display: flex; gap: 10px; align-items: baseline; }}
.n {{ color: var(--cobalt); }}
.tex {{ font-size: 23px; margin: 6px 0 4px; }}
.tex .katex-display {{ margin: 0; text-align: left; }}
.tex .katex-display > .katex {{ text-align: left; }}
.blk p {{ margin: 0; font-size: 20px; line-height: 1.45; color: var(--ink2); }}
.blk p b {{ color: var(--ink); font-weight: 700; }}
table.cmp {{ border-collapse: collapse; font-size: 20px; margin-top: 4px; width: 100%; }}
.cmp th {{ text-align: left; font-weight: 500; color: var(--ink2); padding: 4px 12px 6px 0; border-bottom: 2px solid var(--ink); }}
.cmp td {{ padding: 7px 12px 7px 0; border-bottom: 1px solid var(--rule); }}
.cmp td:first-child {{ font-weight: 700; width: 90px; }}
.res {{ font-size: 20px; color: var(--ink2); margin: 12px 0 0; }}
.res b {{ color: var(--orange); }}
</style></head>
<body><div class="stage" id="stage">
<h1>4족 보행 궤적 생성: placo + CMA-ES</h1>
<div class="wrap"><div class="left">{leg_figure(perf)}</div>
<div class="right">{"".join(blocks)}{table}</div></div>
</div>
<script src="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/katex.min.js"></script>
<script>
document.querySelectorAll('.tex').forEach(el => katex.render(el.dataset.tex, el, {{displayMode: true, throwOnError: false}}));
function fit() {{
  const s = Math.min(innerWidth / 1920, innerHeight / 1080), st = document.getElementById('stage');
  st.style.transform = `translate(${{(innerWidth - 1920 * s) / 2}}px, ${{(innerHeight - 1080 * s) / 2}}px) scale(${{s}})`;
}}
addEventListener('resize', fit); fit();
</script></body></html>
'''


def main():
    cmp = json.load(open(os.path.join(HERE, "gait_compare.json")))
    perf = json.load(open(os.path.join(HERE, "height_perf.json")))
    out = os.path.join(HERE, "gait_slide.html")
    open(out, "w").write(html(cmp, perf))
    print("wrote", out)
    if "--png" in sys.argv:
        png = os.path.join(HERE, "gait_slide.png")
        subprocess.run(["google-chrome", "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=2",
                        "--window-size=1920,1080", "--virtual-time-budget=10000", f"--screenshot={png}", f"file://{out}"],
                       check=True, capture_output=True)
        print("wrote", png)


if __name__ == "__main__":
    main()
