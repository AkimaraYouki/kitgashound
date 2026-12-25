"""초안19 (내 빌드, 사용자 안 열어 봄) → 초안20: 18쪽 영상을 역기구학 + 앞다리, 뒷다리 작업영역판 (make_ik_ws_anim.py, 20 s) 으로 바꾸고 18쪽 대본을 그에 맞춤.
영상 파일, 첫 장 그림은 18쪽만 쓰는 부품이라 내용만 바꾸고 (자리, 크기, 비율 1200×1160 그대로), 자동 재생 길이 11200 → 영상 길이.
사용: python3 apply_v20.py 초안19복사.pptx"""
import os, re, subprocess, sys
from pptx import Presentation

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안20.pptx")
MED = os.path.join(D, "제작", "media")
VID, POSTER = os.path.join(MED, "다리_역기구학_작업영역.mp4"), os.path.join(MED, "다리_역기구학_작업영역_첫장.png")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):                         # 사용자가 열어 둔 파일은 덮어쓰지 않음
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
dur = float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", VID]))

p = Presentation(SRC)
s = p.slides[17]
assert s.shapes.title is None or True
assert next(sh for sh in s.shapes if sh.name == "TextBox 19").text_frame.text.startswith("다리 역기구학"), "18쪽이 아님"
mv = [sh for sh in s.shapes if sh.shape_type == 16]
assert len(mv) == 1
for r in s.part.rels.values():
    pn = "" if r.is_external else str(r.target_part.partname)
    if pn == "/ppt/media/media23.mp4": r.target_part._blob = open(VID, "rb").read()
    if pn == "/ppt/media/image24.png": r.target_part._blob = open(POSTER, "rb").read()
NS = "{http://schemas.openxmlformats.org/presentationml/2006/main}"
n = 0
for c in s._element.iter(NS + "cmd"):
    if c.get("cmd", "").startswith("playFrom"):
        c.find(NS + "cBhvr").find(NS + "cTn").set("dur", str(int(round(dur * 1000)))); n += 1
assert n == 1, n

# ---- 18쪽 대본 ----
TXT = ("다리는 고관절과 무릎 두 관절로 바퀴 중심 위치를 정하는 평면 2 링크이고, 링크는 둘 다 100 mm 입니다. "
       "오른쪽은 관절 각으로 바퀴 위치를 구하는 순기구학 식이고, 이를 거꾸로 풀어 몸 높이 조절, 보행 궤적, 턱 넘기 동작을 만듭니다. "
       "영상은 먼저 몸 높이를 160 mm 에서 92 mm 로 낮췄다 올리고 발을 앞뒤로 옮깁니다. "
       "이어서 다리를 옆에서 본 평면에 앞다리와 뒷다리의 작업영역, 즉 바퀴 중심이 갈 수 있는 곳을 칠합니다. "
       "표시한 회전 중심이 고관절이고, 바퀴 중심은 여기서 90 에서 198 mm 사이에 있습니다. "
       "뒷다리는 고관절을 앞으로 돌린 채 무릎을 깊이 접으면 정강이가 몸통에 닿아서 앞쪽으로 갈수록 영역이 좁아집니다. "
       "바퀴는 조향 장치 없이 좌우 PWM 차로 도는 스키드 조향이고, 회전 명령 오메가는 뒤에 나올 PID 가 계산합니다.")
QA_ADD = (" 작업영역은 펌웨어 관절 범위, 곧 고관절 ±90° 와 바퀴 중심 거리 90 ~ 198 mm 에서 시뮬레이션 모델로 몸통에 닿는 자세를 뺀 것입니다. "
          "앞다리는 −69° 에서 +90°, 뒷다리는 −90° 에서 +69° 입니다.")
RATE = 5.6                                          # 음절 / 초 (발표 속도, apply_v17 과 같음)
syl = len(re.findall(r"[가-힣]", TXT)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", TXT))
sec = max(round(syl / RATE), round(dur + 0.5))
old = s.notes_slide.notes_text_frame.text
assert "(질문이 나오면)" in old and old.startswith("[")
qa = old[old.index("(질문이 나오면)"):].rstrip()
if "작업영역은" not in qa: qa += QA_ADD
s.notes_slide.notes_text_frame.text = f"[{sec}초]\n{TXT}\n{qa}"
p.save(DST)
print("저장:", DST, f"영상 {dur:.1f} s, 18쪽 대본 {sec} 초 (전 {re.search(r'\[(\d+)초\]', old).group(1)} 초)")
