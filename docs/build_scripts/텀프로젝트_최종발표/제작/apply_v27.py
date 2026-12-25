"""초안26 (사용자 11:12 저장본, 21쪽 '입력 조건 :' 수정 포함) → 초안27: 속도 기준을 자로 잰 값으로.
- 21쪽 그림 다시 (make_fsm_clean.py 오른쪽 칸: 자로 잰 주행 속도 PWM 50 % 25, 65 % 34 cm/s, 두 점 직선 45 % 22 cm/s)
- 22쪽 표 아래 회색 줄, 21쪽 질문 대비, 22쪽 노트: '추정식' → 자로 잰 속도
사용: python3 apply_v27.py 사용자초안26사본.pptx"""
import os, re, sys
from pptx import Presentation

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안27.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(SRC)
S = list(p.slides)
assert len(S) == 42
s21, s22 = S[20], S[21]

old = next(sh for sh in s21.shapes if sh.name == "FSM_강의형식")
new = s21.shapes.add_picture(os.path.join(HERE, "fig", "fsm_clean.png"), old.left, old.top, old.width)
old._element.addprevious(new._element); old._element.getparent().remove(old._element)
new.name = "FSM_강의형식"

fn = next(sh for sh in s22.shapes if sh.name == "FSM_거리추정")
rs = fn.text_frame.paragraphs[0].runs
assert len(rs) == 1 and rs[0].text.startswith("거리 = PWM 으로 추정한 속도"), [r.text for r in rs]
rs[0].text = "거리 = 속도 × 시간, 엔코더 없음 :   자로 잰 속도 PWM 50 %  25 cm/s,  65 %  34 cm/s,  두 점 직선으로 45 %  22 cm/s"


def fix_note(s, pairs):
    t = s.notes_slide.notes_text_frame.text
    for a, b in pairs:
        assert t.count(a) == 1, a
        t = t.replace(a, b)
    lines = t.split("\n")
    k = next(i for i, l in enumerate(lines) if re.fullmatch(r"\[\d+초\]", l))
    body = lines[k + 1]
    syl = len(re.findall(r"[가-힣]", body)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", body))
    lines[k] = f"[{round(syl / 5.6)}초]"
    s.notes_slide.notes_text_frame.text = "\n".join(lines)
    return lines[k]


print("21쪽", fix_note(s21, [(
    "바퀴 엔코더가 없어서 거리는 펌웨어의 추정식 속도 = 0.613 × PWM − 0.057 m/s 에 시간을 곱해 15 Hz 마다 더한 값입니다.",
    "바퀴 엔코더가 없어서 PWM 50 % 와 65 % 로 달린 거리를 자로 재고 시간으로 나눠 25 cm/s, 34 cm/s 를 얻었고, "
    "두 점을 이은 직선 속도 = 0.613 × PWM − 0.057 m/s 에 시간을 곱해 15 Hz 마다 더한 값이 거리입니다.")]))
print("22쪽", fix_note(s22, [(
    "거리는 엔코더 없이 PWM 으로 추정한 속도에 시간을 곱해 재고,",
    "거리는 엔코더 대신 자로 잰 속도에 시간을 곱해 재고,")]))
p.save(DST)
print("저장:", DST)
