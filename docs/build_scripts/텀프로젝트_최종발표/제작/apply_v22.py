"""초안21 (조원 수정본, 카톡 12-21 10:04) → 초안22: 새로 바뀐 곳의 글꼴, 디자인을 덱에 맞추고 박수호 파트 (20–29쪽) 대본을 다듬음.
- 2쪽 목차: 다섯 항목 같은 간격, 점을 항목 높이에, 01 부제 '아이디어 구상 계기', 05 부제는 시연 순서
- 발표자 이름 상자: 쪽 번호와 같은 서식 (맑은 고딕 11pt 굵게 회색), 자리는 그대로
- 4쪽: 사진을 제목선과 바닥선 안으로, 강조 원 빨강 → 주황, 본문 남색 소제목 + 16pt 글머리 + 주황 화살표 결론, 사진 설명 한 줄
- 35쪽 표지, 36–41쪽 파트 표시: 새 목차 (04 시행착오와 평가, 05 코스 주행 시연) 에 맞춤
- 노트: 20–29쪽 다시 씀, 1·4·5·39쪽 오타만, 바뀐 쪽 [N초] 다시 계산
사용: python3 apply_v22.py 초안21복사.pptx"""
import copy, os, re, subprocess, sys, tempfile
from pptx import Presentation
from pptx.util import Inches, Pt
from pptx.dml.color import RGBColor
from lxml import etree

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안22.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):                         # 사용자가 열어 둔 파일은 덮어쓰지 않음
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
A = "http://schemas.openxmlformats.org/drawingml/2006/main"
NAVY, ORANGE, GRAY, BLACK = RGBColor(0x3D, 0x58, 0x88), RGBColor(0xC5, 0x5A, 0x11), RGBColor(0x7F, 0x7F, 0x7F), RGBColor(0, 0, 0)
p = Presentation(SRC)
S = list(p.slides)
assert len(S) == 42


def title(s): return next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "").strip()


CHECK = {4: "아이디어 구상 계기", 18: "다리 역기구학", 21: "코스 주행 FSM 상태전이도", 29: "② 장애물 통과 :  시연", 40: "프로젝트 평가 요건", 41: "코스 시연"}
for k, t in CHECK.items(): assert title(S[k - 1]).startswith(t), (k, title(S[k - 1]))


def font(run, name="맑은 고딕", size=None, bold=None, color=None):
    f = run.font; f.name = name
    rPr = run._r.get_or_add_rPr()
    for tag in ("ea",):
        el = rPr.find(f"{{{A}}}{tag}")
        if el is None: el = etree.SubElement(rPr, f"{{{A}}}{tag}")
        el.set("typeface", name); [el.attrib.pop(x, None) for x in ("panose", "pitchFamily", "charset")]
    la = rPr.find(f"{{{A}}}latin")
    if la is not None: [la.attrib.pop(x, None) for x in ("panose", "pitchFamily", "charset")]
    if size is not None: f.size = Pt(size)
    if bold is not None: f.bold = bold
    if color is not None: f.color.rgb = color


def put(para, text):
    """첫 run 에 글, 나머지 run 은 지움 (서식 유지)."""
    rs = para.runs; rs[0].text = text
    for r in rs[1:]: r._r.getparent().remove(r._r)


# ---- 발표자 이름 상자: 쪽 번호와 같은 서식 ----
NAMES = {"박다원", "박수호", "이민우"}
n_lab = 0
for s in S:
    for sh in s.shapes:
        if sh.has_text_frame and sh.text_frame.text.strip() in NAMES and sh.top > Inches(7.0):
            for pa in sh.text_frame.paragraphs:
                for r in pa.runs: font(r, size=11, bold=True, color=GRAY)
            sh.name = "부품_발표자"; n_lab += 1

# ---- 2쪽 목차 ----
s2 = S[1]
byname = lambda t: next(sh for sh in s2.shapes if sh.has_text_frame and sh.text_frame.text.strip() == t)
nums = [byname(f"0{i}.") for i in range(1, 6)]
heads = [byname(t) for t in ("프로젝트 소개", "메카트로닉스", "제어", "시행착오와 평가", "코스 주행 시연")]
subs = sorted([sh for sh in s2.shapes if sh.name == "목차_내용"], key=lambda x: x.top)
dots = sorted([sh for sh in s2.shapes if sh.name.startswith("타원")], key=lambda x: x.top)
line = next(sh for sh in s2.shapes if sh.name.startswith("직선 연결선"))
assert len(subs) == 5 and len(dots) == 5
for i in range(5):
    Hy = 0.85 + 1.30 * i
    nums[i].left, nums[i].top, nums[i].height = Inches(4.52), Inches(Hy - 0.14), Inches(0.57)
    heads[i].left, heads[i].top, heads[i].height = Inches(5.46), Inches(Hy), Inches(0.40)
    subs[i].left, subs[i].top, subs[i].height = Inches(5.46), Inches(Hy + 0.51), Inches(0.40)
    dots[i].left, dots[i].top = Inches(3.96), Inches(Hy + 0.12)
line.left, line.top, line.height = Inches(4.005), Inches(0.85 + 0.17), Inches(1.30 * 4)
put(subs[0].text_frame.paragraphs[0], "아이디어 구상 계기, 로봇 소개, 시스템 시연")
put(subs[4].text_frame.paragraphs[0], "벽 따라가기, 문 가스 측정, 장애물 회피, 턱 넘기, 가스 경보")

# ---- 4쪽 ----
s4 = S[3]
pic = next(sh for sh in s4.shapes if sh.shape_type == 13)
ov = next(sh for sh in s4.shapes if sh.name.startswith("Oval"))
rel = ((ov.left - pic.left) / pic.width, (ov.top - pic.top) / pic.height, ov.width / pic.width, ov.height / pic.height)
H4 = Inches(5.10); W4 = int(H4 * pic.width / pic.height)
pic.left, pic.top, pic.width, pic.height = Inches(9.70) - W4 // 2, Inches(1.42), W4, H4
ov.left, ov.top = int(pic.left + rel[0] * pic.width), int(pic.top + rel[1] * pic.height)
ov.width, ov.height = int(rel[2] * pic.width), int(rel[3] * pic.height)
ov.line.color.rgb = ORANGE; ov.line.width = Pt(4.5)
tb = next(sh for sh in s4.shapes if sh.has_text_frame and sh.text_frame.text.startswith("기존"))
txb = tb.text_frame._txBody
paras = txb.findall(f"{{{A}}}p")
bullet_pPr = copy.deepcopy(paras[2].find(f"{{{A}}}pPr"))
plain_pPr = copy.deepcopy(paras[0].find(f"{{{A}}}pPr"))
for el in paras: txb.remove(el)
ITEMS = [("h", "기존 가스경보기의 한계"), ("gap", ""),
         ("b", "천장 근처에 고정 설치됨"),
         ("b", "LPG 와 부탄은 공기보다 약 2 배 무거워 바닥에 가라앉음"),
         ("b", "설치 위치 주변만 감지"), ("gap", ""),
         ("c", "→ 바닥에 고인 가스는 늦게 감지되거나 놓칠 수 있음")]
for kind, text in ITEMS:
    pe = etree.SubElement(txb, f"{{{A}}}p")
    pe.append(copy.deepcopy(bullet_pPr if kind == "b" else plain_pPr))
    if text:
        re_ = etree.SubElement(pe, f"{{{A}}}r"); etree.SubElement(re_, f"{{{A}}}rPr", lang="ko-KR"); etree.SubElement(re_, f"{{{A}}}t").text = text
from pptx.text.text import _Paragraph
for pe, (kind, text) in zip(txb.findall(f"{{{A}}}p"), ITEMS):
    para = _Paragraph(pe, tb.text_frame)
    if not text: continue
    r = para.runs[0]
    if kind == "h": font(r, size=18, bold=True, color=NAVY)
    elif kind == "b": font(r, size=16, bold=False, color=BLACK)
    else: font(r, size=16, bold=True, color=ORANGE)
tb.top = Inches(1.80)
# 사진 설명: 15쪽 사진 설명 상자 서식 그대로
cap_src = next(sh for sh in S[14].shapes if sh.name == "TextBox 131")
cap = copy.deepcopy(cap_src._element)
s4.shapes._spTree.append(cap)
cap_sh = s4.shapes[-1]
cap_sh.name = "사진설명"
cap.xpath(".//p:cNvPr")[0].set("id", str(max(int(x) for x in s4._element.xpath("//p:cNvPr/@id")) + 1))
put(cap_sh.text_frame.paragraphs[0], "테크노관 지하 1층 복도,  주황 원 : 천장 가스경보기")
cap_sh.left, cap_sh.width = pic.left - Inches(0.3), pic.width + Inches(0.6)
cap_sh.top = pic.top + pic.height + Inches(0.06)
for pa in cap_sh.text_frame.paragraphs: pa.alignment = 2   # 가운데

# ---- 35쪽 표지, 파트 표시 ----
s35 = S[34]
for sh in s35.shapes:
    if sh.has_text_frame and sh.text_frame.text.strip() == "시행착오와 시연": put(sh.text_frame.paragraphs[0], "시행착오와 평가")
    if sh.has_text_frame and sh.text_frame.text.startswith("시행착오 네 가지"): put(sh.text_frame.paragraphs[0], "시행착오 네 가지,  평가 요건")
for k in range(36, 42):
    pl = next(sh for sh in S[k - 1].shapes if sh.name == "부품_파트표시")
    rs = pl.text_frame.paragraphs[0].runs
    if k == 41: rs[0].text, rs[1].text = "PART 5  ", "코스 주행 시연"
    else: rs[1].text = "시행착오와 평가"
put(next(sh for sh in S[40].shapes if sh.name == "TextBox 19").text_frame.paragraphs[0], "코스 주행 시연")

# ---- 노트 ----
N = {
 20: "이어서 제어 파트를 맡은 박수호입니다. 먼저 코스 전체 FSM 을 보고, 그 안의 ① 주행과 ② 장애물 통과를 설명하겠습니다. ③ 가스 점검부터는 이민우 학생이 이어 갑니다.",
 21: "제어의 중심인 코스 주행 FSM 입니다. 상태는 색으로 나눈 세 묶음, ① 주행, ② 장애물, ③ 가스 점검입니다. "
     "앱에서 코스 시작을 누르면 2초 멈춰 방향 기준을 잡고, 오른쪽 벽과 20 cm 를 유지하며 갑니다. "
     "벽 거리가 4 cm 이상 늘면 문으로 보고 멈춰 가스를 재고, 40 cm 넘게 늘면 모서리로 보고 우회전합니다. "
     "리밋 스위치가 눌리면 ② 장애물로 가고, 가스 값이 경보 기준을 넘으면 멈추고 휴대폰에 알립니다.",
 22: "같은 FSM 을 표로 정리했습니다. 한 줄이 현재 상태, 전이 조건, 다음 상태, 출력 동작입니다. "
     "그림에 다 못 그린 점은 가스 경보가 어느 상태에서든 들어간다는 것이고, 앱에서 확인을 누르면 직전 상태로 돌아가 하던 동작을 이어 갑니다.",
 23: "① 주행 중 바퀴 주행은 벽 거리를 PID 로 유지합니다. 오른쪽 초음파로 잰 벽 거리와 목표 20 cm 의 차가 오차 e 입니다. "
     "회전 명령 오메가는 오차에 비례하는 항, 오차를 쌓는 적분 항, 그리고 자이로로 잰 벽과의 각도 항을 더한 값입니다. "
     "오메가가 양이면 오른쪽 바퀴를 빠르게 해서 왼쪽으로 돕니다.",
 24: "블록선도로 보면, 비례 항은 오차만큼 바로 꺾고, 적분 항은 오차가 4 cm 안일 때만 쌓아 한쪽으로 남는 오차를 없앱니다. "
     "미분 항은 잡음이 큰 초음파 값을 미분하는 대신, 거리가 변하는 빠르기에 비례하는 벽과의 각을 자이로로 재서 씁니다. "
     "이득을 맞춘 뒤 시뮬레이션에서 벽에서 8 cm 떨어져 출발해도 1.5 m 뒤 평균 오차가 3.4 cm 에서 1.2 cm 로 줄었습니다.",
 25: "① 주행의 다른 방식인 4족 보행도 FSM 으로 동작합니다. 앉은 상태에서 일어나기 명령이 오면 2초 동안 160 mm 높이로 서고, 보행 명령이 오면 걸음 루프를 재생합니다. "
     "정지 명령이 오거나 명령이 0.5초 끊기면 발을 내려 멈추고, 앉기 명령이 오면 2초 동안 앉은 뒤 서보 신호를 끊습니다. "
     "걸음은 OpenCat 걸음을 시작점으로 CMA-ES 로 최적화한 루프 하나이고, 전진, 후진, 회전은 좌우 보폭의 부호만 바꿉니다.",
 26: "왼쪽은 펌웨어 제어 코드를 그대로 넣은 시뮬레이션, 오른쪽은 실제 로봇입니다. "
     "실기는 앞의 FSM 순서대로 일어나서 전진, 후진, 우회전, 좌회전을 하고 앉습니다. "
     "두 영상 모두 같은 걸음 루프로 움직입니다.",
 27: "② 장애물 통과입니다. 리밋 스위치가 눌렸을 때 앞 초음파에도 물체가 잡히면 높은 상자로 보고 돌아가고, 초음파에 안 잡히면 낮은 턱으로 보고 넘습니다. "
     "턱 넘기는 앞바퀴를 턱 면에 붙인 뒤 관절 각도 표 24 단계를 19초 동안 재생하고, 걷는 중에 만나면 바퀴 자세로 바꿔 같은 순서로 넘습니다. "
     "각도 표는 실제 로봇에서 잰 값이고, 같은 표를 시뮬레이션에 넣어 확인했습니다.",
 28: "교실 코스를 같은 펌웨어로 시뮬레이션한 영상입니다. 오른쪽에 지금 상태가 칠해지고, 아래에 관절 각도와 좌우 PWM 이 나옵니다. "
     "상자를 피할 때는 관절은 그대로이고 바퀴 PWM 만 바뀌고, 턱을 넘을 때는 각도 표를 따라 관절이 크게 바뀝니다.",
 29: "왼쪽이 실제 로봇, 오른쪽이 같은 각도 표를 넣은 시뮬레이션입니다. 앞다리를 턱 위에 올리고, 무게를 앞으로 옮긴 뒤 뒷다리를 하나씩 올립니다. "
     "아래 줄이 지금 단계의 관절 각도이고, 주황 숫자가 앞 단계에서 바뀐 관절입니다. 다음 ③ 가스 점검은 이민우 학생이 이어서 설명하겠습니다.",
}
QA = {24: "(질문이 나오면) 벽을 따라갈 때 바퀴 차이 이득을 0.3 에서 0.5 로 올리고, 적분이 쌓이는 속도를 1.0 에서 0.3 으로 낮췄습니다. "
          "0.3 이면 방향이 7° 늦게 따라와 4 m 주기로 ±5 cm 출렁였습니다."}
FIX = {   # 조원이 고친 노트: 오타, 문법만 (내용 그대로), 4쪽은 강조 원 색을 바꿔서 '빨간 원' → '주황 원'
 1: [("Kumoh Gas Hound 소개하겠습니다", "Kumoh Gas Hound 를 소개하겠습니다")],
 4: [("실험실들이  모여있는", "실험실이 모여 있는"), ("오른쪽 은색 가스통이 있고 위쪽에 빨간 원 안로 표시된 것은 천장에 설치된 가스경보기입니다.",
      "오른쪽에 은색 가스통이 있고, 위쪽 주황 원으로 표시한 것이 천장에 설치된 가스경보기입니다."),
     ("LPGdhk 같이", "LPG 와 같이"), ("천장 높이 달려있는 탐지기보다", "천장에 달린 경보기보다")],
 5: [("그래서 제작한 로봇 가스 탐지견을 Gas Hound 입니다.", "그래서 만든 로봇 가스 탐지견, Gas Hound 입니다.")],
 39: [("가장 오래걸린", "가장 오래 걸린")],
}
RATE = 5.6


def vid_len(s):
    m = 0.0
    for r in s.part.rels.values():
        if r.is_external or not str(r.target_part.partname).endswith((".mp4", ".mov", ".m4v")): continue
        with tempfile.NamedTemporaryFile(suffix=".mp4") as f:
            f.write(r.target_part.blob); f.flush()
            m = max(m, float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", f.name])))
    return m


def body_secs(txt, s):
    syl = len(re.findall(r"[가-힣]", txt)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", txt))
    return max(round(syl / RATE), round(vid_len(s) + 0.5), 2)


def split_note(t):
    """노트 → (머리 줄, 본문, 질문 대비)."""
    lines = t.split("\n"); head = []
    while lines and lines[0].startswith("[발표자"): head.append(lines.pop(0))
    if lines and re.match(r"^\[\d+초\]$", lines[0].strip()): lines.pop(0)
    body = "\n".join(lines).strip()
    qa = ""
    if "(질문이 나오면)" in body: i = body.index("(질문이 나오면)"); qa = body[i:].strip(); body = body[:i].strip()
    return head, body, qa


changed = {}
for k in sorted(set(N) | set(FIX) | {2, 36}):
    s = S[k - 1]; head, body, qa = split_note(s.notes_slide.notes_text_frame.text)
    old = body
    if k in N: body = N[k]
    for a, b in FIX.get(k, []):
        assert a in body, (k, a); body = body.replace(a, b)
    if k in QA: qa = QA[k]
    sec = body_secs(body, s)
    s.notes_slide.notes_text_frame.text = "\n".join(head + [f"[{sec}초]", body] + ([qa] if qa else []))
    changed[k] = sec
p.save(DST)
print("저장:", DST)
print("이름 상자", n_lab, "개, 바뀐 노트 초:", changed)
