"""초안28 (사용자 11:42 저장본) → 초안29: 턱 감지 전이 조건과 25 cm 를 펌웨어 값과 강의 표기 (경과, 지속, 임의 상태에서) 대로.
- 27쪽: 턱 넘기 세부 FSM 그림 fig/lec_fsm_climb2.png (make_fsm_climb.py), 노트
- 21쪽: fig/fsm_clean.png 다시 (턱 넘기 상자, 조건 '스위치 눌림 40 ms 지속'), 노트 한 문장
- 22쪽: 전이표 턱 넘기 두 줄, 노트 질문 대비
- 16쪽: '초음파 O, 스위치 O → 우회' 는 코드와 다름 (앞 12 cm 안이면 상자 회피, 우회는 턱 넘기 실패 때) → 고침, 노트
사용: python3 apply_v29.py 초안28사본.pptx"""
import copy, os, re, sys
from pptx import Presentation

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안29.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(SRC)
S = list(p.slides)
title = lambda s: next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "")
assert title(S[26]).startswith("② 장애물 통과 :  세부 FSM"), title(S[26])
assert title(S[20]) == "코스 주행 FSM 상태전이도" and title(S[21]) == "코스 주행 FSM: 상태전이표"
assert title(S[15]).startswith("센서 ④ 리밋 스위치")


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


def para_set(pa, text):
    rs = pa.runs
    rs[0].text = text
    for r in rs[1:]:
        r._r.getparent().remove(r._r)


def sec_of(body):
    syl = len(re.findall(r"[가-힣]", body)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", body))
    return round(syl / 5.6)


def retime(text):  # [N초] 다시: 머리말, (질문이 나오면) 줄 빼고 본문 전체
    lines = text.split("\n")
    k = next(i for i, l in enumerate(lines) if re.fullmatch(r"\[\d+초\]", l.strip()))
    body = "\n".join(l for l in lines[k + 1:] if not l.startswith("(질문이 나오면)"))
    lines[k] = f"[{sec_of(body)}초]"
    return "\n".join(lines)


def note_replace(s, pairs):
    t = s.notes_slide.notes_text_frame.text
    for a, b in pairs:
        assert t.count(a) == 1, (a, t[:300])
        t = t.replace(a, b)
    s.notes_slide.notes_text_frame.text = retime(t)


# 27쪽
s27 = S[26]
swap_pic(s27, "Picture 207", os.path.join(HERE, "fig", "lec_fsm_climb2.png"))
n27 = s27.notes_slide.notes_text_frame.text
head = n27.split("\n")[0] if n27.startswith("[발표자") else None
body27 = ("② 장애물 통과의 턱 넘기 세부 FSM 입니다. 벽 따라가기 중 앞 초음파 20 cm 안에 반사가 없는데 정강이 리밋 스위치가 40 ms 넘게 눌리면, "
          "초음파 빔 아래의 낮은 턱으로 보고 들어옵니다. PWM 30 % 로 0.6초 밀어 앞바퀴를 턱 면에 붙이고, 20 mm 물러난 뒤 관절 각도 표 24 단계를 19초 동안 재생합니다. "
          "스위치가 떨어져 있으면 PWM 40 % 로 다시 다가가는데, 1.4초, 약 25 cm 를 가도 안 눌리거나 IMU 기울기가 50° 를 넘으면 실패로 보고 우회합니다. "
          "각도 표는 실제 로봇에서 잰 값입니다.")
qa27 = ["(질문이 나오면) 바퀴 엔코더가 없어 거리는 개방루프 추정입니다. 자로 잰 속도식으로 PWM 40 % 는 초당 18.9 cm 이고, 출발 가속까지 넣어 50 Hz 로 더하면 "
        "25 cm 는 약 1.4초, 20 mm 후진은 약 0.4초이며, 후진은 0.8초가 지나면 거리와 상관없이 끝냅니다.",
        "(질문이 나오면) 반사 없음은 그 측정에서 2 m 안의 반사가 돌아오지 않았다는 뜻입니다. 초음파 값만으로는 턱 넘기에 들어가지 않고 스위치 접촉이 있어야 들어갑니다.",
        "(질문이 나오면) 스위치가 눌린 채로 들어오므로 보통 다가감은 바로 밀기로 넘어가고, 걷다가 턱을 만나 바퀴 자세로 바꾸는 사이 스위치가 떨어졌을 때 다시 붙이는 단계입니다. "
        "스위치는 하나를 A2, A3 두 핀에 같이 연결했습니다."]
s27.notes_slide.notes_text_frame.text = "\n".join(([head] if head else []) + [f"[{sec_of(body27)}초]", body27] + qa27)

# 21쪽
s21 = S[20]
swap_pic(s21, "FSM_강의형식", os.path.join(HERE, "fig", "fsm_clean.png"))
note_replace(s21, [("리밋 스위치가 눌리면 턱 넘기로 갑니다.", "앞 20 cm 안에 반사가 없는데 리밋 스위치가 눌리면 턱 넘기로 갑니다.")])

# 22쪽
s22 = S[21]
tb = next(sh for sh in s22.shapes if sh.has_table).table
r6, r7 = tb.rows[6].cells, tb.rows[7].cells
assert r6[2].text == "턱 넘기" and r7[0].text == "턱 넘기" and r7[2].text == "우회"
para_set(r6[1].text_frame.paragraphs[0], "리밋 스위치 눌림 40 ms 지속, F > 20 cm 또는 반사 없음")
para_set(r6[3].text_frame.paragraphs[0], "PWM 30 % 로 0.6 초 밀고 20 mm 후진, 각도 표 24 단계 19 초")
para_set(r7[1].text_frame.paragraphs[0], "다가감 1.4 초, 약 25 cm 에도 스위치 안 눌림, IMU 기울기 > 50°, 시작 후 60 초 경과")
note_replace(s22, [("턱 넘기를 못 하는 경우는 25 cm 안에서 턱 면이 안 닿거나, 60 초를 넘기거나, 몸이 50° 넘게 기울 때이고",
                    "턱 넘기를 못 하는 경우는 다시 다가가며 1.4 초, 약 25 cm 를 가도 스위치가 안 눌리거나, 시작 후 60 초가 지나거나, IMU 기울기가 50° 를 넘을 때이고")])

# 16쪽
s16 = S[15]
tb16 = shp(s16, "TextBox 187").text_frame
ps = tb16.paragraphs
assert [r.text for r in ps[1].runs] == ['초음파 ', 'X, ', '스위치 ', 'O → ', '턱 넘기']
assert [r.text for r in ps[2].runs] == ['초음파 ', 'O, ', '스위치 ', 'O → ', '우회']
ps[1].runs[0].text = "앞 초음파 20 cm 안 반사 "
p4 = copy.deepcopy(ps[2]._p)
ps[2]._p.addnext(p4)
rs = ps[2].runs
rs[0].text, rs[1].text, rs[2].text, rs[3].text, rs[4].text = "앞 초음파 12 cm 안 ", "O ", "", "→ ", "상자 회피"
rs = tb16.paragraphs[3].runs
rs[0].text, rs[1].text, rs[2].text, rs[3].text, rs[4].text = "턱 넘기 ", "실패", "", " → ", "우회"
note_replace(s16, [("초음파에도 잡히고 스위치도 눌리면 넘을 수 없는 장애물로 보고 우회합니다.",
                    "앞 초음파 12 cm 안에 잡히면 스위치와 상관없이 상자로 보고 돌아가고, 턱을 넘다가 실패하면 우회합니다.")])

p.save(DST)
print("저장:", DST)
