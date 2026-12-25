"""2차 발표 박수호 파트 (p10–18) 대본 + 예상 질문 → A4 PDF.

  python3 slides/build_script_pdf.py      → slides/발표대본_박수호_p10-18.pdf
대본 = slides/발표대본_p10-18.md ('### N페이지 — 제목' 단위), 썸네일 = 원본 발표 PDF 10–18쪽 (17쪽은 slide17_v2.png).
HTML 을 만들고 Chrome 으로 인쇄 (한글 조판 때문에 reportlab 대신).
"""
import html as H
import os, re, subprocess
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
PDF = "/home/parksuho/Downloads/2차 발표.pdf"
TH = os.path.join(HERE, "script_thumbs")
TEAL = "#0DA7B0"

QA = [
    ("디자인", "그냥 바퀴차로 하지 왜 바퀴 + 다리인가요?",
     "평지는 바퀴가 빠르고(시뮬 41 cm/s), 다리는 높이를 바꾸고 턱을 넘기 위한 것입니다. 턱 넘기는 IR 센서와 상태머신으로 구현할 예정이며 아직 목표 단계입니다."),
    ("다리", "링크 길이 100 mm는 왜 그렇게 정했나요?",
     "로봇 크기를 잡기 위한 초기값입니다. 높이 범위(90–200 mm)가 목표 100–120 mm를 포함합니다. 시뮬에서 무릎 토크가 서보 정지토크의 60–80%로 여유가 작아, "
     "질량 실측 후 링크를 줄이거나 6 V 공급을 검토할 예정입니다. 링크를 10% 줄이면 무릎 토크도 약 10% 줄고 최대 높이는 180 mm가 됩니다."),
    ("다리", "90–200 mm는 어떻게 검증했나요?",
     "다리 URDF에서 바퀴가 고관절 바로 아래 오는 조건(θ2 = −2θ1)으로 고관절을 돌리며, hpp-fcl로 실제 부품 메시 쌍마다 최소 거리를 계산했습니다. "
     "늘 붙어 있는 결합부는 거리 대신 부피 겹침으로 판정했습니다. 간섭 없는 범위 θ1 −63.25°~+60° → h = 2L cos θ1 = 90–200 mm."),
    ("다리", "200 mm는 다리를 다 편 상태인데 쓸 수 있나요?",
     "기구학적 최대입니다. 다 펴면 특이점이라 관절을 움직여도 높이가 거의 안 변합니다. 실제 보행은 170 mm(무릎 앞 배치)·185 mm(강아지형)까지 쓰고, 코드도 198 mm에서 자릅니다."),
    ("다리", "몸통까지 붙인 전체 로봇에서도 90 mm가 되나요?",
     "앞다리 무릎 앞·뒷다리 무릎 뒤 배치는 90–170 mm에서 간섭이 없습니다. 무릎이 전부 뒤인 강아지형은 150 mm 이하에서 앞다리가 몸통 옆판에 닿아, 앞발 궤적을 앞으로 옮겨 100 mm까지 내렸습니다."),
    ("다리", "서보 토크는 충분한가요?",
     "시뮬(MG996R 4.8 V, 정지토크 9.4 kg·cm)에서 넘어지지는 않지만, 무릎 토크 상위 5%가 1 kg 가정에서 5.6–6.7, 1.5 kg 가정에서 7.6 kg·cm로 정지토크의 60–80%입니다. "
     "질량을 빨리 실측하고 6 V 공급(11 kg·cm)을 검토할 예정입니다."),
    ("센서", "18쪽 화면의 MQ2 173 mm는 목표(100–120 mm)와 다른데요?",
     "몸통 위에 두면 센서 높이가 약 h + 73 mm라 다리를 가장 낮춰도 목표를 맞출 수 없습니다. 그래서 위치를 추후 결정으로 두었고, 몸통 앞쪽 아래로 옮길 예정입니다."),
    ("보행", "OpenCat 보행 궤적을 썼는데 왜 최적화했나요?",
     "Petoi Bittle용 걸음이라 크기·무게 배분·다리 비율·서보가 다르고, 우리 로봇은 발이 바퀴라 걷다가 바퀴가 굴러갈 수 있습니다. "
     "그대로는 전진 20–21 cm/s, 회전 0.13–0.38 rad/s, 최대 기울기 7.3°였고, 최적화 후 31–33 cm/s, 0.51–0.72 rad/s, 5.0°입니다. "
     "OpenCat crF 걸음은 몸통 부품과 부딪혀 뺐고, 시험 로봇용 회전 걸음도 지금 로봇(바퀴 간격이 좁음)에서는 넘어져 다시 최적화했습니다."),
    ("보행", "처음부터 최적화하지 왜 OpenCat에서 시작했나요?",
     "네 다리의 순서와 타이밍이 맞춰진 걸음에서 시작하면 재생 속도·진폭·관절 보정 38개 변수만 조정하면 됩니다. 처음부터 찾으면 대부분의 후보가 넘어져 탐색이 오래 걸립니다. "
     "PlaCo로 직접 만든 걸음은 안정적이었지만 초속 4 cm로 느렸습니다."),
    ("보행", "경사하강법은 왜 안 썼나요?",
     "점수를 MuJoCo에서 걸려 보고 계산하는데, 접촉·미끄러짐·넘어짐 때문에 미분할 수 없습니다(넘어짐 ×10, 조건 중 최저 속도, 속도 상한처럼 꺾이는 항). "
     "수치 미분은 기울기 한 번에 시뮬 76번이 필요하고 값이 들쭉날쭉합니다. CMA-ES는 미분 없이 한 세대 24개 후보를 병렬로 평가(세대당 약 0.5초)하고 지역 최소에도 덜 갇힙니다."),
    ("보행", "BipedalWalker를 TD3로 풀지 않았나요? 강화학습은 왜 안 썼나요?",
     "풀어 봐서 먼저 검토했지만 이 로봇에는 맞지 않았습니다. 우노가 관절각 표를 재생하는 개루프 구조이고, MG996R은 각도 피드백이 없으며 자세 센서(IMU)도 없어 정책에 넣을 상태가 없습니다. "
     "RAM 2 KB라 신경망도 어렵습니다. 그래서 한 주기 걸음을 정책으로 두고 보상 최대화를 CMA-ES로 풀었습니다. IMU와 ESP32 같은 보드를 쓰면 턱 넘기·균형 제어에 TD3·PPO를 쓸 수 있습니다."),
    ("보행", "점수는 어떻게 정했나요?",
     "속도(평균과 최악) + 옆으로 새는 정도 + 기울기 + 토크 + 10 × 넘어짐 + 관절 범위·속도 벌점입니다. "
     "기본, 바퀴 잘 굴러감, 바퀴 잠김, 서보 약함, 무게중심 앞·뒤 10 mm의 6가지 조건에서 동시에 평가합니다."),
    ("보행", "궤적 아래쪽이 왜 평평하지 않나요?",
     "몸통 기준으로 그린 궤적입니다. 땅에 닿는 동안 W는 지면 위 28–31 mm(바퀴 반지름)로 실제로 땅에 붙어 있고, 몸통이 −6~+1.5° 기울고 7.5–10.6 mm 오르내려 휘어 보입니다. "
     "한 발이 땅에 닿는 시간이 50–60%인 동적 걸음입니다."),
    ("보행", "낮아질수록 왜 느려지나요?",
     "같은 보폭을 낮은 자세에서 걸으면 관절이 더 빨리 돌아야 합니다. MG996R 4.8 V 속도 5.5–6.2 rad/s에 맞춰 5 rad/s를 넘으면 재생을 늦춥니다. h 100·130·160 mm → 16·19·23 cm/s."),
    ("시뮬", "시뮬레이션 결과를 믿을 수 있나요?",
     "질량(1 kg)과 마찰(0.5)은 가정값이고, L298N 브레이크가 바퀴를 얼마나 잡는지 몰라 범위로 평가했습니다. 서보는 MG996R 규격(속도·토크·PWM 0.44° 계단·데드밴드)을 반영했습니다. "
     "실측 후 조건을 좁혀 다시 최적화합니다."),
    ("시뮬", "아두이노 우노로 충분한가요?",
     "발끝 궤적 표 + 역기구학 방식이 플래시 12.6 kB / 32 kB, RAM 561 B / 2 KB에 들어갑니다. 역기구학 계산 시간은 실기에서 측정할 예정입니다(스케치가 시리얼로 출력)."),
]

CHECK = [
    "오타: 13쪽 “각 푸품들의 배칠르” → “각 부품의 배치를”, 14쪽 “중심대 중심거리” → “중심 간 거리”",
    "외부 이미지 출처 표기: 11쪽 SpotMicro·휠-레그 로봇 사진, 17쪽 CMA-ES 세대별 그림",
    "15쪽 “4등분” 이유 확인 (대본엔 프린터 출력 크기로 적음 — 다르면 원래 문장으로)",
    "전원 설계 질문 대비: 18650 3개 직렬 ≈ 11 V → 서보용 5–6 V 강압 필요, MG996R 정지 전류 개당 약 2.5 A (데이터시트)",
]


def thumbs():
    os.makedirs(TH, exist_ok=True)
    subprocess.run(["pdftoppm", "-png", "-r", "40", "-f", "10", "-l", "18", PDF, os.path.join(TH, "p")], check=True)
    out = {}
    for f in sorted(os.listdir(TH)):
        m = re.match(r"p-(\d+)\.png", f)
        if m:
            out[int(m.group(1))] = os.path.join(TH, f)
    im = Image.open(os.path.join(HERE, "slide17_v2.png"))
    p = os.path.join(TH, "p17_v2.png")
    im.resize((800, 450), Image.LANCZOS).save(p)
    out[17] = p
    return out


def parse_md(path):
    secs, cur = [], None
    for line in open(path, encoding="utf-8"):
        line = line.rstrip("\n")
        m = re.match(r"###\s*(\d+)페이지\s*—\s*(.+)", line)
        if m:
            cur = dict(n=int(m.group(1)), title=m.group(2).strip(), paras=[])
            secs.append(cur)
        elif cur is not None and line.strip():
            cur["paras"].append(line.strip())
    return secs


def para(t):
    t = H.escape(t)
    return re.sub(r"^\(선택\)\s*", '<span class="opt">선택</span> ', t)


def build():
    th = thumbs()
    secs = parse_md(os.path.join(HERE, "발표대본_p10-18.md"))
    body = []
    for s in secs:
        img = f'<img src="file://{th[s["n"]]}">' if s["n"] in th else ""
        ps = "".join(f"<p>{para(p)}</p>" for p in s["paras"])
        body.append(f'<section class="pg"><div class="th">{img}<div class="no">{s["n"]}쪽</div></div>'
                    f'<div class="tx"><h3>{H.escape(s["title"])}</h3>{ps}</div></section>')
    qa = []
    for i, (tag, q, a) in enumerate(QA, 1):
        qa.append(f'<div class="qa"><div class="q"><span class="tag">{tag}</span>Q{i}. {H.escape(q)}</div><div class="a">{H.escape(a)}</div></div>')
    chk = "".join(f"<li>{H.escape(c)}</li>" for c in CHECK)
    return f'''<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>2차 발표 대본 — 박수호 (p10–18)</title>
<link rel="stylesheet" href="https://cdn.jsdelivr.net/npm/pretendard@1.3.9/dist/web/static/pretendard.css">
<style>
@page {{ size: A4; margin: 15mm 15mm 16mm; @bottom-center {{ content: counter(page); font-size: 9pt; color: #888; }} }}
body {{ font-family: Pretendard, 'Noto Sans CJK KR', sans-serif; color: #151515; font-size: 10.6pt; line-height: 1.62; word-break: keep-all; margin: 0; }}
h1 {{ font-size: 20pt; margin: 0 0 2mm; letter-spacing: -0.3pt; }}
.subt {{ color: #666; font-size: 10pt; margin-bottom: 6mm; }}
h2 {{ font-size: 14pt; margin: 0 0 4mm; padding-bottom: 2mm; border-bottom: 2px solid {TEAL}; }}
.pg {{ display: grid; grid-template-columns: 58mm 1fr; column-gap: 6mm; padding: 4mm 0 5mm; border-bottom: 1px solid #E3E6EA; break-inside: avoid; }}
.th img {{ width: 58mm; border: 1px solid #D5D9DE; border-radius: 1.5mm; display: block; }}
.th .no {{ margin-top: 1.5mm; font-size: 9pt; color: #666; text-align: center; }}
h3 {{ font-size: 12pt; margin: 0 0 1.5mm; color: {TEAL}; }}
.tx p {{ margin: 0 0 1.6mm; }}
.opt {{ display: inline-block; font-size: 8.5pt; color: #fff; background: #70798F; border-radius: 1mm; padding: 0 1.5mm; line-height: 1.5; }}
.part2 {{ break-before: page; }}
.qa {{ padding: 2.6mm 0; border-bottom: 1px solid #E3E6EA; break-inside: avoid; }}
.q {{ font-weight: 700; font-size: 11pt; margin-bottom: 0.8mm; }}
.tag {{ display: inline-block; font-size: 8.5pt; font-weight: 600; color: {TEAL}; border: 1px solid {TEAL}; border-radius: 1mm; padding: 0 1.5mm; margin-right: 2mm; line-height: 1.5; vertical-align: 1px; }}
.a {{ color: #333; }}
.chk {{ margin-top: 7mm; padding: 4mm 5mm; background: #F3F5F7; border-radius: 2mm; break-inside: avoid; }}
.chk h2 {{ border: 0; padding: 0; margin-bottom: 2mm; font-size: 12.5pt; }}
.chk ul {{ margin: 0; padding-left: 5mm; }}
.note {{ color: #666; font-size: 9pt; margin-top: 4mm; }}
</style></head><body>
<h1>2차 발표 대본 — 박수호 파트 (10–18쪽)</h1>
<div class="subt">모빌리티기초설계 2 · 4조 가스 누출 감지 모빌리티 · 외형 설계와 보행 시뮬레이션</div>
<h2>1. 발표 대본</h2>
{"".join(body)}
<div class="part2"><h2>2. 예상 질문과 답변</h2>
{"".join(qa)}
<p class="note">수치는 MuJoCo 시뮬레이션 결과입니다. 질량(1 kg)·바닥 마찰(0.5)은 가정값이고, 걸음 최적화 비교(PlaCo·OpenCat·CMA-ES)는 처음 시험 로봇, 가변 높이 수치는 최종 로봇 기준입니다.</p>
<div class="chk"><h2>3. 발표 전 확인</h2><ul>{chk}</ul></div></div>
</body></html>'''


def main():
    out_html = os.path.join(HERE, "_script.html")
    open(out_html, "w", encoding="utf-8").write(build())
    pdf = os.path.join(HERE, "발표대본_박수호_p10-18.pdf")
    subprocess.run(["google-chrome", "--headless=new", "--disable-gpu", "--no-pdf-header-footer", "--virtual-time-budget=10000",
                    f"--print-to-pdf={pdf}", f"file://{out_html}"], check=True, capture_output=True)
    os.remove(out_html)
    print("wrote", pdf)


if __name__ == "__main__":
    main()
