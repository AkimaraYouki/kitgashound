"""박다원 초안29 (카톡 12:13, 내 초안28 + 박다원 수정 2·4·14·38·41쪽) → 초안30.
사용자 지시 (12-21): 팀원 판에 내 파트 대본 (사용자 초안29 저장본 12:13) 을 넣음.
- 18–29쪽 노트: 사용자 저장본 그대로 (박다원은 이 노트를 초안28 에서 안 바꿈)
- 대본이 가리키는 화면도 저장본대로: 21쪽 FSM 그림, 22쪽 전이표, 27쪽 턱 넘기 그림
- 16쪽: 저장본의 코드와 맞춘 문구와 노트 (박다원은 16쪽을 초안28 에서 안 바꿈)
- 나머지 (목차 등) 는 박다원 판 그대로
사용: python3 apply_v30.py 박다원초안29.pptx 사용자초안29저장본.pptx 초안28.pptx"""
import copy, os, sys
from pptx import Presentation

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
HERE = os.path.dirname(os.path.abspath(__file__))
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안30.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(sys.argv[1])
S = list(p.slides)
M = list(Presentation(sys.argv[2]).slides)
O = list(Presentation(sys.argv[3]).slides)
assert len(S) == len(M) == 42
title = lambda s: next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "")
for k in range(16, 30):
    assert title(S[k - 1]) == title(M[k - 1]), (k, title(S[k - 1]), title(M[k - 1]))


def shp(s, name):
    r = [sh for sh in s.shapes if sh.name == name]
    assert len(r) == 1, (name, len(r))
    return r[0]


def swap_pic(s, name, path):
    old = shp(s, name)
    pic = s.shapes.add_picture(path, old.left, old.top, old.width, old.height)
    old._element.addprevious(pic._element)
    old._element.getparent().remove(old._element)
    pic.name = name


def take_el(k, name):  # 저장본의 도형을 같은 자리에 (그림 연결 없는 도형만)
    new = copy.deepcopy(shp(M[k - 1], name)._element)
    assert b"r:embed" not in __import__("lxml.etree", fromlist=["etree"]).tostring(new)
    old = shp(S[k - 1], name)._element
    old.addprevious(new)
    old.getparent().remove(old)


# 덮어쓰기 전에 박다원이 이 쪽들을 초안28 에서 안 바꿨는지 확인
for k in list(range(18, 30)) + [16]:
    assert S[k - 1].notes_slide.notes_text_frame.text == O[k - 1].notes_slide.notes_text_frame.text, f"{k}쪽 노트를 박다원이 고침"
assert [pa.text for pa in shp(S[15], "TextBox 187").text_frame.paragraphs] == \
       [pa.text for pa in shp(O[15], "TextBox 187").text_frame.paragraphs], "16쪽 글을 박다원이 고침"

for k in list(range(18, 30)) + [16]:
    S[k - 1].notes_slide.notes_text_frame.text = M[k - 1].notes_slide.notes_text_frame.text
swap_pic(S[20], "FSM_강의형식", os.path.join(HERE, "fig", "fsm_clean.png"))
swap_pic(S[26], "Picture 207", os.path.join(HERE, "fig", "lec_fsm_climb2.png"))
take_el(22, "Table 2")
take_el(22, "FSM_거리추정")
take_el(16, "TextBox 187")

p.save(DST)
print("저장:", DST)
