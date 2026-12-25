"""2차 발표 17쪽 — 사용자가 직접 만든 배치(왼쪽 그림+소제목+회색 설명 / 가운데 굵은 문장 / 오른쪽 '생성된 보행궤적')를 따른 판.

  python3 slides/build_slide17_v2.py      → slides/slide17_v2.html + slides/slide17_v2.png (4000x2250)
행: OpenCat 보행 궤적 / CMA-ES 알고리즘 / 무조코 시뮬레이션 엔진 (사용자 스크린샷 2026-11-23 14:04 기준).
그림: OpenCat 칸 = opencat_vs_es_loop.png (build_opencat_fig.py), CMA-ES 그림·MuJoCo 로고 = 원본 17쪽에서 잘라 씀,
     오른쪽 = build_gait_slide.leg_figure (높이 100·130·160 mm, 측정 속도). 배경 = slide17_bg.png (build_slide17.py 가 만듦).
"""
import json, os, subprocess, sys
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, ROOT)
import build_gait_slide as BG  # noqa: E402

PDF = "/home/parksuho/Downloads/2차 발표.pdf"
FONT = "Pretendard, 'Noto Sans CJK KR', 'Noto Sans KR', sans-serif"
BG.FONT = FONT


def crop_assets():
    """원본 17쪽(2000x1125 좌표)에서 CMA-ES 그림·MuJoCo 로고를 잘라 저장 (4000 px 렌더에서 흰 여백 자동 제거)."""
    tmp = os.path.join(HERE, "_p17v2")
    subprocess.run(["pdftoppm", "-png", "-f", "17", "-l", "17", "-scale-to-x", "4000", "-scale-to-y", "2250", PDF, tmp], check=True)
    src = [f for f in os.listdir(HERE) if f.startswith("_p17v2")][0]
    im = Image.open(os.path.join(HERE, src)).convert("RGB")
    os.remove(os.path.join(HERE, src))
    a = np.asarray(im)
    for name, (x0, y0, x1, y1) in {"slide17_cmaes.png": (40, 380, 500, 690), "slide17_mujoco.png": (40, 850, 505, 985)}.items():
        x0, y0, x1, y1 = (v * 2 for v in (x0, y0, x1, y1))
        reg = a[y0:y1, x0:x1]
        ink = (reg < 235).any(-1)
        ys, xs = np.where(ink)
        box = (x0 + xs.min(), y0 + ys.min(), x0 + xs.max() + 1, y0 + ys.max() + 1)
        im.crop(box).save(os.path.join(HERE, name))
        print(name, "box", box)


def html(perf):
    cmp = json.load(open(os.path.join(HERE, "gait_compare.json")))
    oc, es = cmp["opencat"]["fwd"], cmp["es"]["fwd"]
    v = {k: round(sum(perf[k]["v"]) / 2) for k in ("100", "130", "160")}
    rows = [
        dict(img="opencat_vs_es_loop.png", cls="oc", head="OpenCat 보행 궤적",
             sub="Petoi 4족 로봇용 공개 걸음 (MIT 라이선스)",
             text="공개 걸음 OpenCat을 우리 로봇 관절 방향·영점에 맞게 변환 → 최적화의 시작점으로 사용",
             note=f"그대로 재생하면 전진 {oc['min'] * 100:.0f}–{oc['max'] * 100:.0f} cm/s"),
        dict(img="slide17_cmaes.png", cls="cm", head="CMA-ES 알고리즘",
             sub="비선형 연속 함수 최적화를 위한 확률적 블랙박스 최적화 알고리즘",
             text="재생 속도·진폭·관절별 보정(38개 변수)을 바꾼 후보를 시뮬레이션에서 걸려 보고 → 속도, 회전 성능, 흔들림, 낙상을 종합한 점수가 좋은 후보를 선택",
             note=f"전진 {oc['min'] * 100:.0f}–{oc['max'] * 100:.0f} → {es['min'] * 100:.0f}–{es['max'] * 100:.0f} cm/s (보폭은 줄이고 걸음 주기 1.30 → 0.72 s)"),
        dict(img="slide17_mujoco.png", cls="mj", head="무조코 시뮬레이션 엔진",
             sub="바퀴 잠김·서보 약함 등 6가지 조건, 서보 MG996R 규격 반영",
             text="최적 걸음을 몸통 높이별 역기구학으로 다시 계산해 검증",
             note=f"h 100·130·160 mm → {v['100']}·{v['130']}·{v['160']} cm/s, 낙상 0"),
    ]
    blocks = []
    for r in rows:
        blocks.append(f'''<div class="row {r["cls"]}">
<div class="left"><div class="pic"><img src="{r["img"]}"></div><div class="head">{r["head"]}</div><div class="sub">{r["sub"]}</div></div>
<div class="mid"><div class="txt">{r["text"]}</div><div class="note">{r["note"]}</div></div></div>''')
    fig = BG.leg_figure(perf)
    return f'''<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>보행 궤적 생성과 최적화</title>
<link rel="stylesheet" href="https://cdn.jsdelivr.net/npm/pretendard@1.3.9/dist/web/static/pretendard.css">
<style>
html, body {{ margin: 0; height: 100%; background: #E9EBEF; overflow: hidden; }}
.stage {{ position: absolute; left: 0; top: 0; width: 2000px; height: 1125px; background: #fff url(slide17_bg.png) 0 0 / 2000px 1125px no-repeat;
  transform-origin: 0 0; font-family: {FONT}; color: #111; word-break: keep-all; }}
h1 {{ position: absolute; left: 418px; top: 36px; margin: 0; font-size: 76px; font-weight: 800; letter-spacing: -1.5px; }}
.rows {{ position: absolute; left: 40px; top: 150px; width: 1210px; }}
.row {{ display: grid; grid-template-columns: 470px 1fr; column-gap: 40px; align-items: center; height: 310px; }}
.left {{ display: flex; flex-direction: column; align-items: center; }}
.pic {{ height: 196px; width: 440px; display: flex; align-items: center; justify-content: center; }}
.pic img {{ max-width: 100%; max-height: 100%; }}
.oc .pic {{ height: 206px; }}
.mj .pic {{ height: 150px; }}
.mj .pic img {{ width: 400px; }}
.head {{ margin-top: 8px; font-size: 36px; font-weight: 800; letter-spacing: -0.5px; }}
.sub {{ margin-top: 2px; font-size: 19px; color: #777; text-align: center; max-width: 440px; line-height: 1.35; }}
.txt {{ font-size: 36px; font-weight: 800; line-height: 1.38; letter-spacing: -0.6px; }}
.note {{ margin-top: 14px; font-size: 24px; color: #555; line-height: 1.4; }}
.fig {{ position: absolute; left: 1262px; top: 150px; width: 720px; }}
.fig .t {{ font-size: 44px; font-weight: 500; text-align: center; letter-spacing: -0.5px; }}
.fig svg {{ width: 720px; height: 720px; display: block; margin-top: 18px; }}
</style></head>
<body><div class="stage" id="stage">
<h1>보행 궤적 생성과 최적화</h1>
<div class="rows">{"".join(blocks)}</div>
<div class="fig"><div class="t">생성된 보행궤적</div>{fig}</div>
</div>
<script>
function fit() {{
  const s = Math.min(innerWidth / 2000, innerHeight / 1125), st = document.getElementById('stage');
  st.style.transform = `translate(${{(innerWidth - 2000 * s) / 2}}px, ${{(innerHeight - 1125 * s) / 2}}px) scale(${{s}})`;
}}
addEventListener('resize', fit); fit();
</script></body></html>
'''


def main():
    if not os.path.exists(os.path.join(HERE, "slide17_bg.png")):
        sys.exit("slide17_bg.png 없음: 먼저 python3 slides/build_slide17.py")
    crop_assets()
    perf = json.load(open(os.path.join(HERE, "height_perf.json")))
    out = os.path.join(HERE, "slide17_v2.html")
    open(out, "w").write(html(perf))
    png = os.path.join(HERE, "slide17_v2.png")
    subprocess.run(["google-chrome", "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=2",
                    "--window-size=2000,1125", "--virtual-time-budget=10000", f"--screenshot={png}", f"file://{out}"],
                   check=True, capture_output=True)
    print("wrote", out, png)


if __name__ == "__main__":
    main()
