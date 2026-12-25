"""초안31 → 초안32: 28쪽 '② 장애물 통과 : 상자 회피와 턱 넘기 (시뮬레이션)' 뺌 (사용자 12-21).
- 뒤쪽 쪽 번호 글상자 (부품_쪽번호) 하나씩 당김, 42쪽 → 41쪽
- 노트 머리말: 박수호 18–28쪽, 이민우 29–41쪽
- 옛 33쪽 (새 32쪽) '18쪽 역기구학' → 19쪽 (순서 바꾼 뒤 기구학은 19쪽)
- 21쪽 노트 질문 대비: 빠진 28쪽의 상태 전이 확인 내용을 한 줄로
사용: python3 apply_v32.py 초안31.pptx"""
import os, re, sys
from pptx import Presentation

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안32.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(sys.argv[1])
assert len(p.slides) == 42
title = lambda s: next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "")
assert title(p.slides[27]) == "② 장애물 통과 : 상자 회피와 턱 넘기 (시뮬레이션)", title(p.slides[27])


def note_replace(s, a, b):
    t = s.notes_slide.notes_text_frame.text
    assert t.count(a) == 1, (a, t[:200])
    s.notes_slide.notes_text_frame.text = t.replace(a, b)


# 21쪽 질문 대비 한 줄 (빼기 전에)
s21 = p.slides[20]
assert title(s21) == "코스 주행 FSM 상태전이도"
t = s21.notes_slide.notes_text_frame.text
s21.notes_slide.notes_text_frame.text = t.rstrip("\n") + ("\n(질문이 나오면) 펌웨어를 그대로 넣은 시뮬레이션에서 교실 코스를 돌며 지금 상태를 화면에 띄워, "
                                                          "상자 회피와 턱 넘기가 이 그림의 전이대로 넘어가는 것을 확인했습니다.")

# 28쪽 빼기
lst = p.slides._sldIdLst
sld = lst[27]
p.part.drop_rel(sld.rId)
lst.remove(sld)
S = list(p.slides)
assert len(S) == 41 and title(S[27]) == "② 장애물 통과 :  시연 & 시뮬레이션"

# 쪽 번호
for i, s in enumerate(S, 1):
    for sh in s.shapes:
        if sh.name == "부품_쪽번호" and sh.has_text_frame:
            old = sh.text_frame.text.strip()
            new = f"{i:02d}" if old.startswith("0") else str(i)
            if old != new:
                rs = [r for pa in sh.text_frame.paragraphs for r in pa.runs]
                rs[0].text = new
                for r in rs[1:]:
                    r._r.getparent().remove(r._r)
for i, s in enumerate(S, 1):
    for sh in s.shapes:
        if sh.name == "부품_쪽번호":
            assert sh.text_frame.text.strip().lstrip("0") == str(i), (i, sh.text_frame.text)

# 노트 머리말
note_replace(S[17], "[발표자 2 박수호 : 18–29쪽,", "[발표자 2 박수호 : 18–28쪽,")
note_replace(S[28], "[발표자 3 이민우 : 30–42쪽,", "[발표자 3 이민우 : 29–41쪽,")

# 새 32쪽 역기구학 쪽
s32 = S[31]
assert title(s32).startswith("Arduino 구현 :  걸음 표")
rs = [r for sh in s32.shapes if sh.name == "TextBox 131" for pa in sh.text_frame.paragraphs for r in pa.runs if r.text == "18"]
assert len(rs) == 1
rs[0].text = "19"
note_replace(s32, "18쪽 역기구학", "19쪽 역기구학")

p.save(DST)
print("저장:", DST)
