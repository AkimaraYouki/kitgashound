"""사용자가 고쳐 저장한 초안8 (12-21 05:30) → 초안9. MQ-2 장만 바꿈, 나머지는 사용자 저장본 그대로.
MQ-2 장: 회로 · ADC 설명 빼고 실물 사진 + 감지 가스 표 + 두 개 쓴 이유."""
import copy, os, sys
from PIL import Image
from pptx import Presentation
from pptx.util import Inches

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = sys.argv[1]                                   # 사용자 저장본 복사본
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안9.pptx")
PH = os.path.join(D, "제작", "img", "mq2_실물.jpg")  # 12-17 실물 사진에서 앞다리 MQ-2 부분만 잘라 냄
p = Presentation(SRC)


def title(s):
    return next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "")


def slide(prefix):
    hit = [s for s in p.slides if title(s).startswith(prefix)]
    assert len(hit) == 1, (prefix, len(hit))
    return hit[0]


def put(sh, lines):
    ps = sh.text_frame.paragraphs
    assert len(ps) >= len(lines), (sh.name, len(ps))
    for k, line in enumerate(lines):
        ps[k].runs[0].text = line
        for r in ps[k].runs[1:]: r.text = ""
    for extra in ps[len(lines):]: extra._p.getparent().remove(extra._p)


def clone(src, s):
    s.shapes._spTree.append(copy.deepcopy(src._element))
    return s.shapes[-1]


s = slide("센서 ③ 가스 MQ-2")
for sh in list(s.shapes):                            # 옛 내용 (회로 그림, 표, ppm 글) 지움
    if sh.name in ("Picture 233", "Table 3", "TextBox 132"):
        sh._element.getparent().remove(sh._element)
left = [sh.name for sh in s.shapes]
assert left == ["TextBox 19", "부품_파트표시", "부품_쪽번호", "꾸밈_제목선", "꾸밈_제목점", "꾸밈_바닥선"], left

w, h = Image.open(PH).size
H = 4.75; W = H * w / h
pic = s.shapes.add_picture(PH, Inches(0.55), Inches(1.55), height=Inches(H))
pic._element.xpath(".//p:cNvPr")[0].set("descr", "mq2_실물.jpg")

board = slide("아두이노 보드")
cap = clone(next(x for x in board.shapes if x.name == "TextBox 131" and x.text_frame.text.startswith("Arduino Mega")), s)
cap.left, cap.top, cap.width, cap.height = Inches(0.55), Inches(1.55 + H + 0.08), Inches(W), Inches(0.34)
put(cap, ["앞다리에 단 MQ-2 (반대쪽 앞다리에 하나 더)"])

tb = clone(next(x for x in slide("로봇 소개").shapes if x.has_table), s)
tb.left, tb.top, tb.width = Inches(6.55), Inches(1.57), Inches(6.42)
rows = [("항목", "내용"),
        ("감지 가스", "LPG, 프로판, 부탄, 메탄 (도시가스), 수소, 연기"),
        ("쓰는 곳", "순찰 중 문 앞에서 가스 누출 점검"),
        ("출력", "아날로그 전압, 메가 A0 와 A1 로 읽음"),
        ("개수", "2 개, 양쪽 앞다리에 하나씩")]
t = tb.table
while len(t.rows) > len(rows):
    tr = t._tbl.tr_lst[-1]; tr.getparent().remove(tr)
t.columns[0].width = Inches(1.45); t.columns[1].width = Inches(4.97)
for i, row in enumerate(rows):
    for j, v in enumerate(row):
        put(t.cell(i, j), [v])
for r in t.rows: r.height = Inches(0.55)
tb.height = Inches(0.55 * len(rows))

gas = slide("③ 가스 감지")
y2 = 1.57 + 0.55 * len(rows) + 0.3
hd = clone(next(x for x in gas.shapes if x.name == "TextBox 186"), s)
hd.left, hd.top, hd.width, hd.height = Inches(6.55), Inches(y2), Inches(6.42), Inches(0.39)
put(hd, ["두 개를 쓴 이유"])
bd = clone(next(x for x in gas.shapes if x.name == "TextBox 187"), s)
bd.left, bd.top, bd.width, bd.height = Inches(6.55), Inches(y2 + 0.45), Inches(6.42), Inches(1.2)
put(bd, ["양쪽에 하나씩 → 오른쪽, 왼쪽 어느 벽을 따라가도 문 쪽 센서가 가까움",
         "두 값 중 큰 값으로 판단 → 한쪽이 늦게 반응하거나 고장 나도 경보를 놓치지 않음"])

s.notes_slide.notes_text_frame.text = (
    "[20초]\n가스 센서는 MQ-2 입니다. LPG, 프로판, 부탄, 도시가스인 메탄, 수소와 연기까지 감지할 수 있어서, "
    "건물을 순찰하며 문 앞에서 가스 누출을 점검하는 데 맞습니다. 양쪽 앞다리에 하나씩 두 개를 달아서, "
    "오른쪽이든 왼쪽이든 따라가는 벽 쪽의 문에 센서 하나가 가깝게 지나갑니다. 그리고 두 값 중 큰 값으로 판단하기 때문에 "
    "한쪽이 늦게 반응하거나 고장 나도 경보를 놓치지 않습니다.")
p.save(DST)
print("저장:", DST)
