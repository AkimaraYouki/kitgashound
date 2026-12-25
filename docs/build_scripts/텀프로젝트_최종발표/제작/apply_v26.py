"""초안25 → 초안26: 21, 22쪽 FSM 을 펌웨어 수치 (PWM, 초) 로 정확하게, 가독성 위주 배치.
- 21쪽 그림 fig/fsm_clean.png (make_fsm_clean.py): 긴 고리선 없앰, 조건 상자 한 줄 정렬, 복귀 = 회색 점선, 속도 추정 / 제자리 회전 기준 칸
- 22쪽 표: 조건과 출력에 PWM, 초, 거리 (12pt), 표 아래 회색 한 줄 = 거리 추정 방법 (엔코더 없음)
- 21, 22쪽 노트: 1.2 m = PWM 45 % 로 5.5 초 (추정식 v = 0.613 PWM − 0.057 m/s)
사용: python3 apply_v26.py 초안25사본.pptx"""
import copy, os, re, sys
from pptx import Presentation
from pptx.util import Inches, Pt
from pptx.enum.text import PP_ALIGN

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안26.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(SRC)
S = list(p.slides)
assert len(S) == 42
s21, s22 = S[20], S[21]

# 21쪽 그림
old = next(sh for sh in s21.shapes if sh.name == "FSM_강의형식")
new = s21.shapes.add_picture(os.path.join(HERE, "fig", "fsm_clean.png"), old.left, old.top, old.width)
old._element.addprevious(new._element); old._element.getparent().remove(old._element)
new.name = "FSM_강의형식"

# 22쪽 표
ROWS = [("대기", "앱 '코스 시작'", "벽 따라가기", "2 초 정지, 자이로 방향 0 으로 맞춤"),
        ("벽 따라가기", "R 4 cm 이상 증가, 8 cm 지속", "문 가스 측정", "PWM 45 % 로 문 시작에서 30 cm 가서 정지, 4 초 측정"),
        ("벽 따라가기", "R ≥ 40 cm 가 0.27 초 지속", "오른쪽 회전", "PWM 45 % 로 20 cm 전진, 제자리 90°, 벽 없으면 2.3 초마다 90° 두 번 더"),
        ("벽 따라가기", "F < 12 cm, FL < 35 cm", "왼쪽 회전", "정지해 0.33 초 동안 5번 측정, 제자리 90°"),
        ("벽 따라가기", "F < 12 cm, FL ≥ 35 cm", "상자 회피", "PWM 50 % 후진 → 옆 → 지나감 → 복귀, 90° 네 번"),
        ("벽 따라가기", "리밋 스위치 눌림, F > 20 cm", "턱 넘기", "PWM 40 % 로 25 cm 안 접근, 각도 표 24 단계 19 초"),
        ("턱 넘기", "25 cm 안 턱 없음, 60 초 넘음, 50° 넘게 기울어짐", "우회", "PWM 50 % 로 옆 60 cm, 1.5 m 지나 복귀, 90° 네 번"),
        ("문 가스 측정, 회전, 회피, 턱 넘기, 우회", "각 동작 끝", "벽 따라가기", "PWM 65 %, 벽 거리 20 cm PID"),
        ("오른쪽 회전", "PWM 45 % 5.5 초 (1.2 m) 더 가도 벽 없음", "대기", "바퀴 정지, 코스 끝"),
        ("모든 상태", "MQ-2 > 300", "가스 경보", "바퀴 정지, 휴대폰 경보"),
        ("가스 경보", "앱에서 확인", "이전 상태", "하던 동작 이어서"),
        ("모든 상태", "앱 비상 정지", "대기", "바퀴 0, 동작 중단")]
TWO = {2, 6, 7}
tbl_sh = next(sh for sh in s22.shapes if sh.has_table)
tbl = tbl_sh.table
assert len(tbl.rows) == 13 and [c.text for c in tbl.rows[0].cells] == ["현재 상태", "전이 조건", "다음 상태", "출력 동작"]
for i, vals in enumerate(ROWS):
    row = tbl.rows[i + 1]
    row.height = Inches(0.54 if i in TWO else 0.33)
    for c, v in zip(row.cells, vals):
        pa = c.text_frame.paragraphs[0]
        rs = pa.runs
        rs[0].text = v
        for r in rs[1:]:
            r._r.getparent().remove(r._r)
        rs[0].font.size = Pt(12)
tbl.rows[0].height = Inches(0.42)
for c in tbl.rows[0].cells:
    for r in c.text_frame.paragraphs[0].runs:
        r.font.size = Pt(13)
tbl_sh.height = sum(r.height for r in tbl.rows)
bottom = tbl_sh.top + tbl_sh.height
assert bottom < Inches(6.62), bottom / 914400

# 표 아래 회색 한 줄 (21쪽 입력 줄 서식 복제)
src = next(sh for sh in s21.shapes if sh.name == "FSM_입력")
el = copy.deepcopy(src._element)
s22.shapes._spTree.append(el)
note = s22.shapes[-1]
note.name = "FSM_거리추정"
note.left, note.top, note.width, note.height = tbl_sh.left, bottom + Inches(0.06), Inches(11.5), Inches(0.32)
pa = note.text_frame.paragraphs[0]
pa.alignment = PP_ALIGN.LEFT
rs = pa.runs
rs[0].text = "거리 = PWM 으로 추정한 속도 × 시간, 엔코더 없음 :   PWM 45 %  22 cm/s,   50 %  25 cm/s,   65 %  34 cm/s"
for r in rs[1:]:
    r._r.getparent().remove(r._r)
rs[0].font.size = Pt(12)
for extra in pa._p.getparent().findall(pa._p.tag)[1:]:
    extra.getparent().remove(extra)

# 노트


def set_note(s, body, qa):
    lines = s.notes_slide.notes_text_frame.text.split("\n")
    head = [l for l in lines if l.startswith("[발표자")]
    syl = len(re.findall(r"[가-힣]", body)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", body))
    sec = round(syl / 5.6)
    s.notes_slide.notes_text_frame.text = "\n".join(head + [f"[{sec}초]", body] + ["(질문이 나오면) " + q for q in qa])
    return sec


N21 = ("제어의 중심인 코스 주행 FSM 입니다. 강의의 장애물 회피 FSM 형식으로 상자가 상태와 출력, 화살표 위가 전이 조건이고, 상태 9 개, 전이 17 개입니다. "
       "앱에서 코스 시작을 누르면 벽 따라가기로 가서 PWM 65 % 로 오른쪽 벽과 20 cm 를 유지합니다. "
       "오른쪽 거리가 40 cm 이상으로 0.27 초 이어지면 오른쪽 회전, 앞이 12 cm 안이면 왼쪽 대각 거리로 왼쪽 회전과 상자 회피를 나누고, "
       "리밋 스위치가 눌리면 턱 넘기로 갑니다. 동작이 끝나면 점선처럼 벽 따라가기로 돌아옵니다.")
Q21 = ["바퀴 엔코더가 없어서 거리는 펌웨어의 추정식 속도 = 0.613 × PWM − 0.057 m/s 에 시간을 곱해 15 Hz 마다 더한 값입니다. "
       "PWM 45 % 면 초당 22 cm 라서 코스 끝 1.2 m 는 PWM 45 % 로 5.5 초 가는 것과 같습니다.",
       "오른쪽 회전 뒤 벽이 없으면 2.3 초, 곧 0.5 m 마다 오른쪽으로 90° 를 두 번 더 돌아 벽 끝을 감아 보고, 그래도 5.5 초 동안 벽이 없으면 코스 끝으로 보고 대기로 갑니다.",
       "상태 9 개는 제출 코드의 CourseState 와 같고, 코드에서는 상태 하나를 몇 개의 세부 단계로 나눠 구현했습니다. "
       "가스 경보와 비상 정지는 모든 상태에서 들어가는 전이라 강의 신호등의 비상 모드처럼 따로 표시했습니다."]
N22 = ("같은 FSM 을 상태 전이표로 정리하고, 조건과 출력에 코드의 수치를 그대로 적었습니다. "
       "거리는 엔코더 없이 PWM 으로 추정한 속도에 시간을 곱해 재고, PWM 45 % 면 초당 22 cm 라 1.2 m 는 5.5 초입니다. "
       "가스 경보와 비상 정지는 어느 상태에서든 들어가고, 경보는 앱에서 확인을 누르면 하던 동작을 이어 갑니다.")
Q22 = ["턱 넘기를 못 하는 경우는 25 cm 안에서 턱 면이 안 닿거나, 60 초를 넘기거나, 몸이 50° 넘게 기울 때이고, 이때 우회로 옆 60 cm, 앞 1.5 m 를 돌아 지나갑니다.",
       "경보 문턱은 앱 설정에서 바꿔 연결할 때 로봇으로 보내고, 펌웨어 기본값은 245, 시연 설정은 300 입니다."]
print("21쪽", set_note(s21, N21, Q21), "초 / 22쪽", set_note(s22, N22, Q22), "초")
p.save(DST)
print("저장:", DST)
