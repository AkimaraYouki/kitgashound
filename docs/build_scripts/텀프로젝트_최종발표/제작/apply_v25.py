"""초안24 → 초안25: 남은 작은 것.
- 18쪽 회색 줄 'PID계산' → 'PID 계산' (띄어쓰기)
- 30쪽 경보값: 사용자가 설명 줄을 300 으로 고침 → 같은 쪽 상자 '245 이상' 도 300, 노트도 300 (펌웨어, 앱 기본값은 245, 앱 설정 화면 슬라이더로 바꿔 연결할 때 보냄)
- 31쪽 '5 Hz 로 업데이' → '업데이트'
- 41쪽 '시연 1.5분' → '시연 3분' (발표 12 분 + 시연 3 분)
사용: python3 apply_v25.py 초안24사본.pptx"""
import os, re, sys
from pptx import Presentation

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안25.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(SRC)
S = list(p.slides)


def run_fix(k, name, old, new):
    sh = next(x for x in S[k - 1].shapes if x.name == name)
    rs = [r for pa in sh.text_frame.paragraphs for r in pa.runs if r.text == old]
    assert len(rs) == 1, (k, name, old, [r.text for pa in sh.text_frame.paragraphs for r in pa.runs])
    rs[0].text = new


run_fix(18, "TextBox 8", "계산", " 계산")
run_fix(30, "Rectangle 9", "245 ", "300 ")
run_fix(31, "TextBox 131", "로 업데이", "로 업데이트")
run_fix(41, "TextBox 13", "1.5", "3")
s = S[29]; t = s.notes_slide.notes_text_frame.text
a, b = "245 이상이면 휴대폰으로 경보를 보냅니다.", "300 이상이면 휴대폰으로 경보를 보냅니다."
assert t.count(a) == 1; t = t.replace(a, b)
if "(질문이 나오면)" not in t: t += "\n(질문이 나오면) 경보값은 앱 설정 화면에서 바꿔 연결할 때 로봇으로 보내고, 펌웨어 기본값은 245 입니다."
s.notes_slide.notes_text_frame.text = t
p.save(DST)
print("저장:", DST)
