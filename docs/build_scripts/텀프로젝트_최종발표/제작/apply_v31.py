"""초안30 (사용자 12:36 저장본) → 초안31: 27쪽 대본과 그림을 한 칸씩 맞춤.
- 그림: 다가감 상자에 '눌려 있으면 바로 밀기' (fig/lec_fsm_climb2.png, make_fsm_climb.py)
- 대본: 그림 왼쪽부터 들어옴 → 다가감 → 밀기 → 살짝 후진 → 각도 표 재생 → 성공, 그다음 실패 세 가지 (다가감 1.4 초, 기울기 50°, 60 초)
- 질문 대비: 다가감이 따로 있는 이유 (걷다가 바퀴 자세로 바꾸는 사이 스위치가 떨어짐)
사용: python3 apply_v31.py 초안30저장본.pptx 27쪽본문.txt"""
import os, re, sys
from pptx import Presentation

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
HERE = os.path.dirname(os.path.abspath(__file__))
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안31.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(sys.argv[1])
body = open(sys.argv[2], encoding="utf-8").read().strip()
s = p.slides[26]
assert next(sh.text_frame.text for sh in s.shapes if sh.name == "TextBox 19").startswith("② 장애물 통과 :  세부 FSM")

old = [sh for sh in s.shapes if sh.name == "Picture 207"]
assert len(old) == 1
old = old[0]
pic = s.shapes.add_picture(os.path.join(HERE, "fig", "lec_fsm_climb2.png"), old.left, old.top, old.width, old.height)
old._element.addprevious(pic._element)
old._element.getparent().remove(old._element)
pic.name = "Picture 207"

lines = s.notes_slide.notes_text_frame.text.split("\n")
k = next(i for i, l in enumerate(lines) if re.fullmatch(r"\[\d+초\]", l.strip()))
qa = [l for l in lines[k + 1:] if l.startswith("(질문이 나오면)")]
assert len(qa) == 3 and qa[2].startswith("(질문이 나오면) 스위치가 눌린 채로"), qa
qa[2] = ("(질문이 나오면) 다가감을 따로 둔 것은 걷다가 턱을 만나면 같은 높이에서 바퀴 자세로 바꾸는데, 그 사이 정강이가 턱 면에서 떨어지면 "
         "스위치를 다시 눌러야 하기 때문입니다. 스위치는 하나를 A2, A3 두 핀에 같이 연결했습니다.")
syl = len(re.findall(r"[가-힣]", body)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", body))
s.notes_slide.notes_text_frame.text = "\n".join(lines[:k] + [f"[{round(syl / 5.6)}초]", body] + qa)

p.save(DST)
print("저장:", DST)
