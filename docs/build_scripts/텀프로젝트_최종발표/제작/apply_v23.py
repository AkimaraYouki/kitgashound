"""초안22 (사용자 저장 12-21 10:36) → 초안23: 대표 FSM 을 강의 (회전문 24쪽) 형식으로.
- 21쪽: 그린 도형을 걷어내고 fig/fsm_textbook.png (make_fsm_textbook.py) + 개수 줄 '상태 9 개, 전이 17 개, 초기 상태 대기' + 입력 줄 (회색)
  상태 9 개 = 제출 펌웨어 enum CourseState, 전이 17 개 = 펌웨어 10 절 표 15 개 + 코스 끝 (END_NO_WALL) + 앱 비상 정지 ('E', 34쪽 Fail safe)
- 22쪽: 상태 전이표를 17 개 전이가 다 들어가게 12 줄로 (동작 끝 → 벽 따라가기 6 개는 한 줄)
- 노트 21, 22쪽 다시 씀, [N초] 다시 계산
사용: python3 apply_v23.py 초안22사본.pptx"""
import copy, os, re, subprocess, sys, tempfile
from pptx import Presentation
from pptx.util import Inches, Pt, Emu
from pptx.dml.color import RGBColor
from lxml import etree

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안23.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
A = "http://schemas.openxmlformats.org/drawingml/2006/main"
NAVY, ORANGE, GRAY = RGBColor(0x3D, 0x58, 0x88), RGBColor(0xC5, 0x5A, 0x11), RGBColor(0x7F, 0x7F, 0x7F)
p = Presentation(SRC)
S = list(p.slides)
assert len(S) == 42


def title(s): return next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "").strip()


assert title(S[20]).startswith("코스 주행 FSM 상태전이도") and title(S[21]).startswith("코스 주행 FSM: 상태전이표"), (title(S[20]), title(S[21]))


def font(run, name="맑은 고딕", size=None, bold=None, color=None):
    f = run.font; f.name = name
    rPr = run._r.get_or_add_rPr()
    el = rPr.find(f"{{{A}}}ea")
    if el is None: el = etree.SubElement(rPr, f"{{{A}}}ea")
    el.set("typeface", name)
    if size is not None: f.size = Pt(size)
    if bold is not None: f.bold = bold
    if color is not None: f.color.rgb = color


def put(para, text):
    rs = para.runs; rs[0].text = text
    for r in rs[1:]: r._r.getparent().remove(r._r)


def next_id(s): return str(max(int(x) for x in s._element.xpath("//p:cNvPr/@id")) + 1)


# ---- 21쪽 ----
s21 = S[20]
KEEP = lambda sh: sh.name == "TextBox 19" or sh.name.startswith("부품_") or sh.name.startswith("꾸밈_")
gone = [sh for sh in s21.shapes if not KEEP(sh)]
for sh in gone: sh._element.getparent().remove(sh._element)
print("21쪽 도형", len(gone), "개 걷어냄")
src = next(sh for sh in S[17].shapes if sh.name == "TextBox 3")          # 18쪽 소제목 (17pt 굵게 남색)


def textbox(s, name, left, top, width, runs, align=None):
    el = copy.deepcopy(src._element); s.shapes._spTree.append(el); el.xpath(".//p:cNvPr")[0].set("id", next_id(s))
    tb = s.shapes[-1]; tb.name = name; tb.left, tb.top, tb.width = left, top, width
    para = tb.text_frame.paragraphs[0]; put(para, runs[0][0])
    first = para.runs[0]
    for txt, size, bold, color in runs[1:]:
        r = copy.deepcopy(first._r); first._r.getparent().append(r)
    for r, (txt, size, bold, color) in zip(para.runs, runs):
        r.text = txt; font(r, size=size, bold=bold, color=color)
    if align is not None: para.alignment = align
    return tb


textbox(s21, "FSM_개수", Inches(0.42), Inches(1.30), Inches(6.2),
        [("상태 ", 17, True, NAVY), ("9", 17, True, ORANGE), (" 개,   전이 ", 17, True, NAVY), ("17", 17, True, ORANGE),
         (" 개,   초기 상태 ", 17, True, NAVY), ("대기", 17, True, ORANGE)])
textbox(s21, "FSM_입력", Inches(6.40), Inches(1.33), Inches(6.50),
        [("입력 :  초음파 R, F, FL,  리밋 스위치,  MQ-2,  앱 명령", 14, False, GRAY)], align=3)  # 3 = 오른쪽
IMW = Inches(11.85)
pic = s21.shapes.add_picture(os.path.join(HERE, "fig", "fsm_textbook.png"), (Inches(13.333) - IMW) // 2, Inches(1.82), width=IMW)
pic.name = "FSM_강의형식"
assert pic.top + pic.height < Inches(6.95), Emu(pic.top + pic.height).inches

# ---- 22쪽 표 ----
s22 = S[21]
tsh = next(sh for sh in s22.shapes if sh.has_table); tbl = tsh.table._tbl
ROWS = [
    ("대기", "앱 '코스 시작'", "벽 따라가기", "2초 정지, 방향 기준 0"),
    ("벽 따라가기", "R 이 4 cm 이상 증가", "문 가스 측정", "30 cm 더 가서 멈춤, 4초 측정"),
    ("벽 따라가기", "R > 40 cm", "오른쪽 회전", "전진 후 90° 회전"),
    ("벽 따라가기", "F < 12 cm, FL < 35 cm", "왼쪽 회전", "정지 후 5번 측정, 90° 회전"),
    ("벽 따라가기", "F < 12 cm, 그 밖", "상자 회피", "후진 → 옆 → 지나감 → 복귀"),
    ("벽 따라가기", "리밋 스위치 눌림, F 비어 있음", "턱 넘기", "다리 동작 재생"),
    ("턱 넘기", "25 cm 안에 턱 없음, 60초 넘음", "우회", "옆으로 비켜 지나간 뒤 복귀"),
    ("문 가스 측정, 회전, 회피, 턱 넘기, 우회", "각 동작 끝", "벽 따라가기", "벽 거리 20 cm 유지 주행"),
    ("오른쪽 회전", "1.2 m 가도 벽 없음", "대기", "정지, 코스 끝"),
    ("모든 상태", "MQ-2 > 문턱", "가스 경보", "정지, 휴대폰 경보"),
    ("가스 경보", "앱에서 확인", "이전 상태", "하던 동작 이어서"),
    ("모든 상태", "앱 비상 정지", "대기", "바퀴 0, 동작 중단"),
]
trs = tbl.tr_lst
tmpl = copy.deepcopy(trs[1])
for tr in trs[1:]: tbl.remove(tr)
H_HEAD, H_ROW, H_TWO = 0.45, 0.385, 0.62
trs[0].set("h", str(int(Inches(H_HEAD))))
for row in ROWS:
    tr = copy.deepcopy(tmpl); tbl.append(tr)
    tr.set("h", str(int(Inches(H_TWO if len(row[0]) > 12 else H_ROW))))
    for tc, txt in zip(tr.findall(f"{{{A}}}tc"), row):
        ps = tc.findall(f".//{{{A}}}p")
        for extra in ps[1:]: extra.getparent().remove(extra)
        rs = ps[0].findall(f"{{{A}}}r")
        rs[0].find(f"{{{A}}}t").text = txt
        for r in rs[1:]: ps[0].remove(r)
tsh.height = Inches(H_HEAD + H_TWO + H_ROW * (len(ROWS) - 1))
assert tsh.top + tsh.height < Inches(6.95), Emu(tsh.top + tsh.height).inches

# ---- 노트 ----
N = {
 21: "제어의 중심인 코스 주행 FSM 을 강의의 회전문 예제처럼 그렸습니다. 원이 상태, 화살표가 전이 조건이고, 상태 9 개, 전이 17 개, 초기 상태는 대기입니다. "
     "앱에서 코스 시작을 누르면 벽 따라가기로 가서 오른쪽 벽과 20 cm 를 유지합니다. 벽 거리가 4 cm 이상 늘면 문으로 보고 가스를 재고, 40 cm 를 넘으면 오른쪽으로 돕니다. "
     "앞이 막히면 왼쪽 회전이나 상자 회피, 리밋 스위치가 눌리면 턱 넘기로 가고, 동작이 끝나면 다시 벽 따라가기로 돌아옵니다.",
 22: "같은 FSM 을 강의 형식의 상태 전이표로 정리했습니다. 한 줄이 현재 상태, 전이 조건, 다음 상태, 출력 동작이고, 동작을 마치고 벽 따라가기로 돌아오는 여섯 전이는 한 줄로 묶었습니다. "
     "가스 경보와 비상 정지는 어느 상태에서든 들어가고, 경보는 앱에서 확인을 누르면 직전 상태로 돌아가 하던 일을 이어 갑니다.",
}
QA = {21: "(질문이 나오면) 상태 9 개는 제출 코드의 CourseState 와 같고, 코드에서는 상태 하나를 몇 개의 세부 단계로 나눠 구현했습니다. "
          "가스 경보와 비상 정지는 모든 상태에서 들어가는 전이라 강의 신호등의 비상 모드처럼 따로 표시했습니다. 코스는 오른쪽으로 돈 뒤 1.2 m 를 가도 벽이 없으면 끝나고 대기로 돌아갑니다."}
RATE = 5.6


def vid_len(s):
    m = 0.0
    for r in s.part.rels.values():
        if r.is_external or not str(r.target_part.partname).endswith((".mp4", ".mov", ".m4v")): continue
        with tempfile.NamedTemporaryFile(suffix=".mp4") as f:
            f.write(r.target_part.blob); f.flush()
            m = max(m, float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", f.name])))
    return m


for k, body in N.items():
    s = S[k - 1]; lines = s.notes_slide.notes_text_frame.text.split("\n")
    head = [l for l in lines if l.startswith("[발표자")]
    syl = len(re.findall(r"[가-힣]", body)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", body))
    sec = max(round(syl / RATE), round(vid_len(s) + 0.5), 2)
    s.notes_slide.notes_text_frame.text = "\n".join(head + [f"[{sec}초]", body] + ([QA[k]] if k in QA else []))
    print(f"{k}쪽 노트 {sec}초")
p.save(DST)
print("저장:", DST)
