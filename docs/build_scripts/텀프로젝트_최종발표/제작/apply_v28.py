"""팀원 (박다원) 초안22 (11:31, 순서 바꿈: 18 제어 표지 → 19 기구학 → 20 조립 GUI → 21 FSM) → 초안28.
팀원 판을 바탕으로 두고 최신본 (초안27) 내용을 얹음. 사용자 결정 (12-21): 구조 받아들임, 역기구학 식 되살림, 가스 문턱 300, 23–29 노트는 팀원 판 + 빠진 문장만.
- 순서에 맞춤: 19, 20쪽 PART 3 제어 + 발표자 박수호 + 쪽 번호, 목차 4 단 (05 를 04 시행착오와 시연 에 합침, 기구학과 조립 GUI 는 03 으로), 18쪽 표지 목록, 노트 머리말 (박다원 1–17, 박수호 18–29)
- 19쪽: 역기구학 그림 (fig/leg_kin.png) 과 순기구학 / 역기구학 이름표 되살림, 아래 글 위치 초안22 대로
- 21, 22쪽: 초안27 의 FSM 그림, 개수 줄, 입력 조건 줄, 전이표, 거리 줄, 노트 그대로
- 30쪽 300, 41쪽 시연 3분, 24쪽 캡션 '벽에 8 cm 더 붙어 출발' (시뮬 corr_close), 4쪽 'LPG, 부탄', 16쪽 센서 ④
- 노트: 19쪽 역기구학 문장, 24쪽 시뮬 결과, 29쪽 이민우 인계
사용: python3 apply_v28.py 팀원초안22.pptx 초안27.pptx 내초안22.pptx"""
import copy, os, re, sys
from pptx import Presentation
from pptx.util import Inches

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
HERE = os.path.dirname(os.path.abspath(__file__))
TEAM, LATEST, OLD22 = sys.argv[1], sys.argv[2], sys.argv[3]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안28.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(TEAM)
L = Presentation(LATEST)
O = Presentation(OLD22)
S = list(p.slides)
assert len(S) == 42
title = lambda s: next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "")
assert title(S[18]).startswith("기구학 제어 : 관절 다리") and title(S[19]).startswith("기구학 제어 : 조립 GUI")
assert title(S[20]) == "코스 주행 FSM 상태전이도" and title(L.slides[20]) == "코스 주행 FSM 상태전이도"
assert title(L.slides[21]) == title(S[21]) == "코스 주행 FSM: 상태전이표"


def shp(s, name):
    r = [sh for sh in s.shapes if sh.name == name]
    assert len(r) == 1, (name, len(r))
    return r[0]


def run_set(sh, old, new):
    rs = [r for pa in sh.text_frame.paragraphs for r in pa.runs if r.text == old]
    assert len(rs) == 1, (sh.name, old, [r.text for pa in sh.text_frame.paragraphs for r in pa.runs])
    rs[0].text = new


def one_run(sh_or_cell, text, para=0):
    pa = sh_or_cell.text_frame.paragraphs[para]
    rs = pa.runs
    rs[0].text = text
    for r in rs[1:]:
        r._r.getparent().remove(r._r)


def next_id(s):
    return max(int(e.get("id")) for e in s._element.iter() if e.tag.endswith("}cNvPr")) + 1


def paste(s, el):
    el = copy.deepcopy(el)
    nid = next_id(s)
    for e in el.iter():
        if e.tag.endswith("}cNvPr"):
            e.set("id", str(nid)); nid += 1
    s.shapes._spTree.append(el)
    return s.shapes[-1]


def sec_of(body):
    syl = len(re.findall(r"[가-힣]", body)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", body))
    return round(syl / 5.6)


def note_edit(s, pairs=(), append=None, retime=True):
    t = s.notes_slide.notes_text_frame.text
    for a, b in pairs:
        assert t.count(a) == 1, (a, t[:200])
        t = t.replace(a, b)
    lines = t.split("\n")
    k = next(i for i, l in enumerate(lines) if re.fullmatch(r"\[\d+초\]", l.strip()))
    if append:
        lines[k + 1] = lines[k + 1].rstrip() + " " + append
    if retime:
        lines[k] = f"[{sec_of(lines[k + 1])}초]"
    s.notes_slide.notes_text_frame.text = "\n".join(lines)


# 발표자 이름표: 팀원 판에서 TextBox N 으로 바뀐 것을 부품_발표자 로, 19, 20쪽은 박수호
for i, s in enumerate(S, 1):
    for sh in s.shapes:
        if (sh.has_text_frame and sh.text_frame.text.strip() in ("박다원", "박수호", "이민우")
                and abs(sh.left - 2171880) < 20000 and abs(sh.top - 6554160) < 20000):
            sh.name = "부품_발표자"
            if i in (19, 20):
                run_set(sh, "박다원", "박수호")
for i in (19, 20):
    lab = shp(S[i - 1], "부품_파트표시")
    run_set(lab, "PART 2  ", "PART 3  ")
    run_set(lab, "메카트로닉스", "제어")
    one_run(shp(S[i - 1], "부품_쪽번호"), str(i))

# 2쪽 목차: 4 단
s2 = S[1]
sh2 = list(s2.shapes)
by = lambda name, txt=None: [x for x in sh2 if x.name == name and (txt is None or (x.has_text_frame and x.text_frame.text.strip() == txt))]
subs = sorted([x for x in sh2 if x.name == "목차_내용"], key=lambda x: x.top)
dots = sorted([x for x in sh2 if x.name.startswith("타원")], key=lambda x: x.top)
E = [(by("직사각형 26", "01.")[0], by("직사각형 28")[0], subs[0], dots[0]),
     (by("직사각형 30", "02.")[0], by("직사각형 31")[0], subs[1], dots[1]),
     (by("직사각형 33", "03.")[0], by("직사각형 34")[0], subs[2], dots[2]),
     (by("직사각형 19", "04.")[0], by("직사각형 20", "시행착오와 평가")[0], subs[3], dots[3])]
E5 = [by("직사각형 19", "05.")[0], by("직사각형 20", "코스 주행 시연")[0], subs[4], dots[4]]
for x in E5:
    x._element.getparent().remove(x._element)
for k, (num, ttl, sub, dot) in enumerate(E):
    T0 = Inches(0.80 + 1.65 * k)
    num.top, ttl.top, sub.top, dot.top = T0, T0 + Inches(0.08), T0 + Inches(0.55), T0 + Inches(0.12)
one_run(E[1][2], "배선도, 부품과 센서, 메가")
one_run(E[2][2], "다리 기구학, 조립 GUI, 코스 주행 FSM, 벽 거리 PID, 4족 보행, 장애물 통과, 가스 경보")
one_run(E[3][1], "시행착오와 시연")
one_run(E[3][2], "시행착오 네 가지, 평가 요건, 코스 시연")
line = by("직선 연결선 12")[0]
line.top = E[0][3].top + E[0][3].height // 2
line.height = (E[3][3].top + E[3][3].height // 2) - line.top

# 18쪽 제어 표지 목록: 맨 위에 기구학, 빈 줄 뺌
tb = shp(S[17], "TextBox 4")
paras = tb.text_frame.paragraphs
assert paras[0].text.strip() == "코스 주행 FSM", [x.text for x in paras]
newp = copy.deepcopy(paras[0]._p)
paras[0]._p.addprevious(newp)
paras = tb.text_frame.paragraphs
one_run(tb, "다리 기구학과 조립 GUI", para=0)
for pa in list(paras):
    if not pa.text.strip():
        pa._p.getparent().remove(pa._p)

# 19쪽 역기구학 그림
s19 = S[18]
old_pic = shp(s19, "순기구학")
o18 = O.slides[17]
ref = shp(o18, "다리_기구학")
pic = s19.shapes.add_picture(os.path.join(HERE, "fig", "leg_kin.png"), ref.left, ref.top, ref.width, ref.height)
pic.name = "다리_기구학"
old_pic._element.getparent().remove(old_pic._element)
for nm in ("기구학_순기구학", "기구학_역기구학"):
    paste(s19, shp(o18, nm)._element)
for nm in ("TextBox 5", "TextBox 6", "스키드_PWM", "TextBox 8"):
    shp(s19, nm).top = shp(o18, nm).top
run_set(shp(s19, "TextBox 3"), "링크 순기구학", "링크")

# 21쪽: 초안27 그림, 개수 줄, 입력 조건 줄
s21, l21 = S[20], L.slides[20]
for sh in list(s21.shapes):
    if not (sh.name in ("TextBox 19", "부품_발표자") or sh.name.startswith("부품_") or sh.name.startswith("꾸밈_")):
        sh._element.getparent().remove(sh._element)
for nm in ("FSM_개수", "FSM_입력"):
    paste(s21, shp(l21, nm)._element)
ref = shp(l21, "FSM_강의형식")
pic = s21.shapes.add_picture(os.path.join(HERE, "fig", "fsm_clean.png"), ref.left, ref.top, ref.width, ref.height)
pic.name = "FSM_강의형식"
s21.notes_slide.notes_text_frame.text = l21.notes_slide.notes_text_frame.text

# 22쪽: 초안27 표와 거리 줄
s22, l22 = S[21], L.slides[21]
for sh in list(s22.shapes):
    if not (sh.name in ("TextBox 19", "부품_발표자") or sh.name.startswith("부품_") or sh.name.startswith("꾸밈_")):
        sh._element.getparent().remove(sh._element)
paste(s22, next(sh for sh in l22.shapes if sh.has_table)._element)
paste(s22, shp(l22, "FSM_거리추정")._element)
s22.notes_slide.notes_text_frame.text = l22.notes_slide.notes_text_frame.text

# 30쪽 300
s30 = S[29]
tb2 = shp(s30, "TextBox 2")
rs = [r for pa in tb2.text_frame.paragraphs for r in pa.runs if "245" in r.text]
assert len(rs) == 1, [r.text for pa in tb2.text_frame.paragraphs for r in pa.runs]
rs[0].text = rs[0].text.replace("245", "300")
r9 = [r for pa in shp(s30, "Rectangle 9").text_frame.paragraphs for r in pa.runs if "245" in r.text]
assert len(r9) == 1; r9[0].text = r9[0].text.replace("245", "300")
cell = next(c for sh in s30.shapes if sh.has_table for r in sh.table.rows for c in r.cells if c.text.startswith("245 이상"))
one_run(cell, "300 이상 (앱에서 설정, 기본 245)")
note_edit(s30, [("245 이상이면 휴대폰으로 경보를 보냅니다.", "300 이상이면 휴대폰으로 경보를 보냅니다.")])
t = s30.notes_slide.notes_text_frame.text
if "(질문이 나오면)" not in t:
    s30.notes_slide.notes_text_frame.text = t + "\n(질문이 나오면) 경보값은 앱 설정 화면에서 바꿔 연결할 때 로봇으로 보내고, 펌웨어 기본값은 245 입니다."

# 41쪽 시연 3분, 24쪽 캡션, 4쪽, 16쪽
run_set(shp(S[40], "TextBox 13"), "1.5", "3")
cap = shp(S[23], "TextBox 7")
run_set(cap, "벽에서 ", "벽에 ")
run_set(cap, "떨어져 출발", "더 붙어 출발")
run_set(shp(S[3], "TextBox 6"), "LPG·부탄은", "LPG, 부탄은")
run_set(shp(S[15], "TextBox 19"), "⑤", "④")

# 노트
n1 = S[0].notes_slide.notes_text_frame
assert n1.text.count("1–19쪽") == 1
n1.text = n1.text.replace("[발표자 1 박다원 : 1–19쪽,", "[발표자 1 박다원 : 1–17쪽,")
n18 = S[17].notes_slide.notes_text_frame
body18 = ("이어서 제어 파트를 맡은 박수호입니다. 다리 기구학과 조립 GUI 를 먼저 보고, 코스 전체 FSM 과 ① 주행, ② 장애물 통과를 설명하겠습니다. "
          "③ 가스 점검부터는 이민우 학생이 이어 갑니다.")
n18.text = "\n".join(["[발표자 2 박수호 : 18–29쪽, 기구학과 조립 GUI, 코스 FSM, ① 주행, ② 장애물 통과]", f"[{sec_of(body18)}초]", body18])
note_edit(S[18], [("순기구학 식을 거꾸로 풀어 몸 높이, 보행 궤적, 턱 넘기 동작을 만듭니다.",
                   "순기구학을 거꾸로 푼 아래 두 줄이 강의의 2 링크 역기구학 공식이고, 이것으로 바퀴 중심 위치에서 두 관절 각을 구해 몸 높이, 보행 궤적, 턱 넘기 동작을 만듭니다.")])
note_edit(S[23], append="이득을 맞춘 뒤 시뮬레이션에서 목표보다 벽에 8 cm 더 붙어 출발해도, 1.5 m 뒤 평균 오차가 3.4 cm 에서 1.2 cm 로 줄었습니다.")
note_edit(S[28], append="다음 ③ 가스 점검은 이민우 학생이 이어서 설명하겠습니다.")

p.save(DST)
print("저장:", DST)
