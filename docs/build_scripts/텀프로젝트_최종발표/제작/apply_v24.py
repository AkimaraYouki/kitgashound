"""초안23 → 초안24: 21쪽 FSM 그림을 강의 21–22 차시 27쪽 형식 (상태 상자 = 이름 + 출력, 조건 상자, 임의 상태에서) 으로.
그림 fig/fsm_lecture_box.png (make_fsm_lecture_box.py), 내용은 초안23 과 같음 (상태 9 개, 전이 17 개). 21쪽 노트만 그림 읽는 법에 맞춤.
사용: python3 apply_v24.py 초안23사본.pptx"""
import os, re, sys
from pptx import Presentation

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안24.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(SRC)
s21 = p.slides[20]
old = next(sh for sh in s21.shapes if sh.name == "FSM_강의형식")
new = s21.shapes.add_picture(os.path.join(HERE, "fig", "fsm_lecture_box.png"), old.left, old.top, old.width, old.height)
old._element.addprevious(new._element); old._element.getparent().remove(old._element)
new.name = "FSM_강의형식"
BODY = ("제어의 중심인 코스 주행 FSM 을 강의의 장애물 회피 FSM 과 같은 형식으로 그렸습니다. 상자 하나가 상태이고 안에 출력 동작을, 화살표 위에는 전이 조건을 적었습니다. "
        "상태 9 개, 전이 17 개이고 초기 상태는 대기입니다. 앱에서 코스 시작을 누르면 벽 따라가기로 가서 오른쪽 벽과 20 cm 를 유지하고, "
        "벽 거리나 앞 초음파, 리밋 스위치 조건에 따라 오른쪽의 다섯 동작으로 갔다가, 끝나면 다시 벽 따라가기로 돌아옵니다.")
lines = s21.notes_slide.notes_text_frame.text.split("\n")
head = [l for l in lines if l.startswith("[발표자")]
qa = [l for l in lines if l.startswith("(질문이 나오면)")]
syl = len(re.findall(r"[가-힣]", BODY)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", BODY))
sec = round(syl / 5.6)
s21.notes_slide.notes_text_frame.text = "\n".join(head + [f"[{sec}초]", BODY] + qa)
p.save(DST)
print("21쪽 노트", sec, "초 / 저장:", DST)
