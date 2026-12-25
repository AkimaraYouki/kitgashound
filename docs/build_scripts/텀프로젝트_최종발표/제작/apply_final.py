"""초안32 → 최종본: 윈도우 (맑은 고딕) 에서 글이 넘치는 곳만 고침. 내용은 그대로.
맑은 고딕은 한글 1.0 em, 띄어쓰기 0.35 em 으로 리눅스 대체 글꼴 (Noto 0.92, 0.22) 보다 넓어서 줄이 더 접힘.
- 22쪽 표: 열 폭 재분배 (현재 상태, 다음 상태 → 전이 조건, 출력 동작), 칸 좌우 여백 축소 → 각주와 겹치지 않게
- 36쪽 '−95 ~ +85 µs': 32 → 28 pt, 상자 3.0 in (µs 가 다음 줄로 떨어짐)
- 37쪽 본문 상자: 오른쪽 여백선 (12.95 in) 까지 넓힘 ('1 / 개' 줄바꿈)
사용: python3 apply_final.py 초안32.pptx [출력.pptx]"""
import os, sys
from pptx import Presentation
from pptx.util import Inches, Pt, Emu

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
DST = sys.argv[2] if len(sys.argv) > 2 else os.path.join(D, "모빌리티기초설계2_최종발표_최종본.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(sys.argv[1])
S = list(p.slides)
assert len(S) == 41
get = lambda k, name: next(sh for sh in S[k - 1].shapes if sh.name == name)

# 22쪽 표
t = get(22, "Table 2").table
old = [c.width for c in t.columns]
W = [Inches(x) for x in (1.80, 3.45, 1.70, 5.10)]
assert abs(sum(old) - sum(W)) < Inches(0.02), (sum(old), sum(W))
W[-1] += sum(old) - sum(W)
for c, w in zip(t.columns, W):
    c.width = w
for r in t.rows:
    for c in r.cells:
        c.margin_left = c.margin_right = Emu(64000)

# 36쪽
tb = get(36, "TextBox 133")
assert tb.text_frame.text == "−95 ~ +85 µs"
tb.width = Inches(3.0)
for pa in tb.text_frame.paragraphs:
    for r in pa.runs:
        r.font.size = Pt(28)

# 37쪽
tb = get(37, "TextBox 131")
assert tb.text_frame.text.startswith("서보 8개, 초음파 5개")
tb.width = Inches(12.95) - tb.left

p.save(DST)
print("저장:", DST)
