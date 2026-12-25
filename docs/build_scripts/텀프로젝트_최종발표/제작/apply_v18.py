"""사용자가 저장한 초안17 (12-21 07:26) → 초안18: 목차와 흐름 정리, 중복 제거.
- 순서: 로봇 소개를 시스템 시연 앞으로 (목차 01 순서), 휴대폰 앱을 ③ 가스 바로 뒤로.
- 번호: 21쪽 상태전이도 범례 (① 주행, ② 장애물, ③ 가스 점검) 에 맞춰 벽 거리 PID 와 4족 보행을 ① 주행 아래로, 가스 제목은 범례 그대로.
- 목차 (2쪽) 와 파트 표지 (7, 20, 35쪽) 를 실제 순서로, 평가 요건 쪽 파트 표시를 PART 4 로.
- 중복: MQ-2 두 개 이유 (15쪽에만, 가스 FSM 쪽은 "가스 값 처리"), 턱 넘기 각도 손 측정 (시행착오 ④ 에만), switch 와 15 Hz (구현 쪽에만), 노트에서 같은 숫자 되풀이.
사용: python3 apply_v18.py 사용자저장본복사.pptx"""
import copy, os, re, sys
from pptx import Presentation

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안18.pptx")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):                         # 사용자가 열어 둔 파일은 덮어쓰지 않음
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(SRC)
S = list(p.slides)                                # 원래 순서 (1 부터 = S[k - 1])
assert len(S) == 43


def title(s):
    return next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "").strip()


def shp(s, name, text_start=None):
    hit = [sh for sh in s.shapes if sh.name == name and (text_start is None or sh.text_frame.text.strip().startswith(text_start))]
    assert len(hit) == 1, (name, text_start, len(hit))
    return hit[0]


def put(sh, lines):
    """문단마다 첫 run 에 글을 넣고 나머지 run 은 비움 (서식 유지). 문단 수가 모자라면 마지막 문단을 복사."""
    ps = sh.text_frame.paragraphs
    while len(ps) < len(lines):
        ps[-1]._p.addnext(copy.deepcopy(ps[-1]._p)); ps = sh.text_frame.paragraphs
    for k, line in enumerate(lines):
        ps[k].runs[0].text = line
        for r in ps[k].runs[1:]: r.text = ""
    for extra in ps[len(lines):]: extra._p.getparent().remove(extra._p)


# 쪽 확인 (원래 번호 기준)
CHECK = {4: "로봇 아이디어", 5: "시스템 시연", 6: "로봇 소개", 13: "센서 ②", 15: "센서 ③", 16: "센서 ④", 18: "다리 역기구학", 21: "코스 주행 FSM 상태전이도",
         22: "코스 주행 FSM: 상태전이표", 23: "코스 주행 :  벽 거리 유지 제어 (PID)", 24: "코스 주행 :  벽 거리 유지 제어 (PID) 루프", 25: "① 사족 보행 :  세부",
         26: "① 사족 보행 :  시연", 27: "② 장애물 통과 :  세부", 30: "③ 가스", 31: "코스 주행 FSM: Arduino", 32: "걸음 표", 33: "휴대폰 앱", 34: "Fail safe",
         37: "시행착오 ②", 39: "시행착오 ④", 40: "프로젝트 평가", 41: "코스 시연"}
for k, pre in CHECK.items(): assert title(S[k - 1]).startswith(pre), (k, title(S[k - 1]))

# ---- 제목 (① 주행 아래로, 범례와 같은 말, 구현 쪽 앞말 통일)
put(shp(S[22], "TextBox 19"), ["① 주행 :  벽 거리 유지 제어 (PID)"])
put(shp(S[23], "TextBox 19"), ["① 주행 :  벽 거리 PID 루프"])
put(shp(S[24], "TextBox 19"), ["① 주행 :  4족 보행 세부 FSM"])
put(shp(S[25], "TextBox 19"), ["① 주행 :  4족 보행 시연 & 시뮬레이션"])
put(shp(S[29], "TextBox 19"), ["③ 가스 점검 & 알림 :  세부 FSM"])
put(shp(S[30], "TextBox 19"), ["Arduino 구현 :  코스 FSM (switch-case)"])
put(shp(S[31], "TextBox 19"), ["Arduino 구현 :  걸음 표 (이산화)"])

# ---- 목차 (2쪽) 를 실제 순서로
toc = [sh for sh in S[1].shapes if sh.name == "목차_내용"]
assert len(toc) == 4
by = {sh.text_frame.text.split(",")[0].strip(): sh for sh in toc}
put(by["다리 역기구학"], ["배선도, 부품과 센서, 메가, 다리 역기구학, 조립 GUI"])
put(by["코스 주행 FSM"], ["코스 주행 FSM, 벽 거리 PID, 4족 보행, 장애물 통과, 가스 경보"])
put(by["시행착오 네 가지"], ["시행착오 네 가지, 평가 요건, 코스 시연"])

# ---- 파트 표지
put(shp(S[6], "TextBox 4"), [" 배선과 부품", " 센서", " Arduino 보드", " 다리 역기구학", " 조립 GUI"])
c20 = shp(S[19], "TextBox 4")
ps = c20.text_frame.paragraphs
tmpl = next(pp for pp in ps if pp.runs)._p
for pp in list(ps): pp._p.getparent().remove(pp._p)
for line in ["코스 주행 FSM,  벽 거리 PID", "① 주행 : 바퀴 주행과 4족 보행", "② 장애물 통과,  ③ 가스 점검과 경보", "Arduino 구현,  휴대폰 앱,  Fail safe"]:
    el = copy.deepcopy(tmpl); c20.text_frame._txBody.append(el)
    pp = c20.text_frame.paragraphs[-1]
    pp.runs[0].text = line
    for r in pp.runs[1:]: r.text = ""
put(shp(S[34], "TextBox 4"), ["시행착오 네 가지,  평가 요건,  코스 시연"])
lab = shp(S[39], "부품_파트표시").text_frame.paragraphs[0].runs
assert lab[0].text.startswith("PART 1")
lab[0].text, lab[1].text = "PART 4  ", "시행착오와 시연"

# ---- 중복 정리
b186, b187 = shp(S[29], "TextBox 186"), shp(S[29], "TextBox 187")
assert "두 개 쓴 이유" in b186.text_frame.text
put(b186, ["가스 값 처리"])
put(b187, ["센서마다 4번 읽어 평균 → 순간 변동이 완만해져 믿을 만함 (강의: 센서 오차와 센서 퓨전)",
           "두 센서 중 큰 값을 경보 문턱과 비교"])
b141 = shp(S[24], "TextBox 141")                                     # 25쪽: 보행 명령 네 가지는 셋째 줄 (보폭 부호) 에 다 있음
first = b141.text_frame.paragraphs[0]
assert first.text.startswith("보행 명령"), first.text
first._p.getparent().remove(first._p)
put(shp(S[26], "TextBox 5"), ["실기 : 관절 각도 직접 측정"])            # 27쪽: ① ② 가 섹션 번호와 겹침
put(shp(S[26], "TextBox 3"), ["시뮬레이션 : 같은 각도 표로 검증"])
put(shp(S[32], "TextBox 19"), ["③ 가스 점검 & 알림 :  휴대폰 앱"])      # 앱은 ③ 가스 바로 뒤로 옮김
rs = shp(S[0], "TextBox 5").text_frame.paragraphs[0].runs              # 표지 "바퀴-다리4족" 띄어쓰기
assert [r.text for r in rs] == ["바퀴", "-", "다리", "4", "족"]
rs[2].text = "다리 "
if not any(sh.name == "부품_파트표시" for sh in S[27].shapes):          # 28쪽에만 파트 표시가 없음
    el = copy.deepcopy(shp(S[26], "부품_파트표시")._element)
    nid = max(int(x) for x in S[27]._element.xpath(".//p:cNvPr/@id")) + 1
    el.xpath(".//p:cNvPr")[0].set("id", str(nid))
    S[27].shapes._spTree.append(el)
b37 = shp(S[36], "TextBox 131")
last = b37.text_frame.paragraphs[-1]
assert "턱 넘기 각도는 실기에서 다시 손으로" in last.text, last.text      # 시행착오 ④ 와 같은 말
last._p.getparent().remove(last._p)

# ---- 대본 (원래 쪽 번호 기준)
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "notes_v17.py"), encoding="utf-8").read())   # N = {...}
N.update({
 1: "안녕하십니까. 4조 발표를 시작하겠습니다. 바퀴-다리 4족 자율주행 가스 탐지 로봇, Kumoh Gas Hound 입니다.",
 5: "이 영상은 로봇이 실제 복도 코스를 도는 모습입니다. 벽을 따라 달리다 문 앞에서 멈춰 가스를 재고, 가스가 감지되면 휴대폰으로 경보를 보냅니다. "
    "이어서 상자를 돌아가고, 마지막으로 턱을 다리로 넘습니다.",
 6: "저희 로봇 Gas Hound 입니다. 유니트리 Go2-W 에서 영감을 받았고, 몸체와 다리를 모두 Onshape 로 직접 설계했습니다. "
    "무게는 1.57 kg 이고, 평지는 바퀴로 달리고 4족 보행으로도 걸으며, 60 에서 80 mm 높이의 턱을 넘습니다.",
 7: "다음은 메카트로닉스입니다. 배선과 부품, 센서, 아두이노 보드, 다리 역기구학 순서로 보겠습니다.",
 10: "초음파를 다섯 개 쓴 이유입니다. 센서 하나는 약 15° 범위만 봐서, 정면 하나로는 비스듬히 다가오는 문틀이나 모서리를 놓칩니다. "
     "그래서 앞에 정면과 좌우 45° 대각 센서 세 개를 두어 장애물을 보고, 옆 두 개로 벽 거리를 재서 벽을 따라가고 문을 찾습니다.",
 11: "다음은 몸통 가운데의 IMU 입니다.",
 12: "위에서 보면 몸통 안에 메가와 PCA9685, L298N 두 개가 있고, 가운데에 IMU 가 있습니다.",
 13: "IMU 는 자이로와 가속도를 함께 재는 MPU6050 입니다. 자이로를 적분한 방향은 벽과의 각도와 90° 회전에 쓰고, "
     "가속도와 합쳐 구한 기울기는 턱을 넘은 뒤 판 끝을 찾고, 바퀴로 달릴 때 몸을 수평으로 맞추는 데 씁니다.",
 14: "다음은 앞다리 쪽에 단 가스 센서 MQ-2 와 리밋 스위치입니다.",
 20: "이제 제어 파트입니다. 먼저 코스 전체 상태 기계를 보고, 그 안의 ① 주행, ② 장애물 통과, ③ 가스 점검을 차례로 설명하겠습니다.",
 21: "제어의 중심인 코스 주행 상태 기계입니다. 상태는 ① 주행, ② 장애물, ③ 가스 점검 세 묶음입니다. "
     "앱의 코스 시작 명령이 블루투스로 오면 2초 멈춰 방향 기준을 잡고, 오른쪽 벽과 20 cm 를 유지하며 갑니다. "
     "옆 거리가 4 cm 이상 늘면 문으로 보고 가스를 재고, 40 cm 넘게 열리면 모서리로 보고 우회전합니다. "
     "앞이 막히거나 정강이 스위치가 눌리면 장애물 처리로 가고, 가스가 문턱을 넘으면 어느 상태에서든 멈춥니다.",
 22: "같은 내용을 표로 정리했습니다. 한 줄이 현재 상태, 전이 조건, 다음 상태, 출력 동작이고, "
     "가스 경보는 어느 상태에서든 들어가며 앱에서 확인을 누르면 직전 상태로 돌아가 하던 동작을 이어 갑니다.",
 23: "① 주행 중 바퀴 주행은 벽 거리를 PID 로 유지합니다. 오른쪽 초음파로 잰 벽 거리와 목표 20 cm 의 차가 오차 e 이고, "
     "자이로로 잰 로봇 방향과 벽 방향의 차가 로봇이 벽과 이루는 각입니다. "
     "회전 명령 오메가는 오차의 비례 항과 적분 항, 그리고 이 각도 항을 더한 값이고, 양이면 오른쪽 바퀴를 빠르게 해서 왼쪽으로 돕니다.",
 25: "① 주행의 다른 방식인 4족 보행도 상태 기계로 동작합니다. 앉은 상태에서 일어나기 명령이 오면 2초 동안 몸을 160 mm 높이로 세우고, "
     "보행 명령이 오면 걸음 루프를 재생합니다. 명령이 0.5초 끊기면 발을 내려 멈추고, 앉기 명령이 오면 2초 동안 앉은 뒤 서보 신호를 끊습니다. "
     "걸음은 OpenCat 걸음을 시작점으로 CMA-ES 로 최적화한 루프 하나이고, 명령에 따라 좌우 보폭의 부호만 바꿉니다.",
 27: "② 장애물 통과입니다. 앞이 막히면 상자 회피로 돌아가고, 정강이 스위치로 턱을 감지하면 턱 넘기로 갑니다. "
     "턱 넘기는 앞바퀴를 턱 면에 붙인 뒤 관절 각도 표 24 단계를 19초 동안 재생하고, 걷는 중에 만나면 바퀴 자세로 바꿔 같은 순서로 넘습니다. "
     "각도 표는 실제 로봇에서 잰 값이고, 같은 표를 시뮬레이션에 넣어 확인했습니다.",
 30: "③ 가스 점검과 알림입니다. 문을 감지하면 30 cm 더 가서 멈추고 4초 동안 MQ-2 아날로그 값을 잽니다. "
     "깨끗한 공기에서는 12 에서 35 정도이고, 245 이상이면 휴대폰으로 경보를 보냅니다. "
     "값은 강의에서 배운 것처럼 센서마다 네 번 읽어 평균해 순간 흔들림을 줄이고, 두 센서 중 큰 값을 문턱과 비교합니다.",
 31: "지금까지 본 상태 기계는 아두이노에서 switch 문 하나로 구현했습니다. switch 앞에서 모든 상태에 공통으로 가스를 확인하고, "
     "각 case 는 좌우 바퀴 출력을 정한 뒤 조건이 맞으면 다음 상태로 넘깁니다. delay 없이 시간을 나눠 IMU 는 200 Hz, 초음파와 FSM 판단은 15 Hz 로 돌립니다.",
 32: "4족 보행의 걸음 루프는 한 주기를 36 프레임으로 나눈 발끝 위치 표로 코드에 들어 있습니다. "
     "제어 주기마다 위상을 진행시켜 프레임 사이를 보간하고, 보폭 배율을 곱한 뒤 18쪽 역기구학으로 관절 각도를 구해 서보에 보냅니다.",
 33: "경보를 받는 휴대폰 앱입니다. 블루투스로 상태를 1초에 다섯 번 받아 자세, 초음파 거리, 기울기, 가스 값을 보여 줍니다. "
     "가스가 문턱을 넘으면 알림과 소리, 진동이 나오고, 확인을 누르면 순찰을 이어 갑니다.",
 34: "제어의 마지막은 안전 장치입니다. 앱의 비상 정지는 바퀴와 동작을 바로 끊고, 명령이 끊기면 그 자리에 멈춥니다. "
     "턱을 넘다 50° 보다 크게 기울거나 지나갈 틈이 로봇보다 좁으면 멈춥니다. I2C 선이 잘못돼 통신이 막혀도 25 ms 뒤 포기해서 보드 전체가 멈추지 않습니다.",
 35: "이제 시행착오와 평가 요건 정리, 코스 시연입니다.",
 37: "두 번째는 서보마다 성질이 달랐던 점입니다. 혼 톱니 한 칸이 14.4° 라 관절마다 펄스를 마이너스 95 에서 플러스 85 µs 까지 보정했고, "
     "속도도 달라서 모든 관절이 초당 90° 로 천천히 따라가게 했습니다. 오른쪽은 조립 GUI 에서 관절별 보정값을 고르는 모습입니다.",
 39: "네 번째는 앞에서 본 턱 넘기 각도 표를 손으로 만든 이유입니다. 시뮬레이션 계산과 AI 로 동작 순서를 만들어 봤지만, "
     "실제 로봇에서는 서보가 무게에 처져 맞지 않았습니다. 그래서 로봇을 단계마다 직접 움직여 관절 각도를 재고, 24 단계 표에 손으로 적어 넣었습니다.",
 40: "정리하면, 과제의 필수 조건은 오감 센서를 쓰고 특정 과제를 수행하는 것입니다. 저희는 후각인 가스 센서 두 개로 코스를 돌며 문마다 가스를 재는 순찰을 과제로 정했고, "
     "가점 조건에 맞춰 촉각인 리밋 스위치를 달았습니다. 벽 따라 가스 측정, 휴대폰 경보, 장애물 회피와 턱 넘기, 4족 보행까지 네 가지를 수행합니다.",
})

# ---- 순서 바꾸기: 로봇 소개 ↔ 시스템 시연, 휴대폰 앱을 ③ 가스 바로 뒤로
ORDER = list(range(1, 44))
ORDER[4], ORDER[5] = 6, 5
ORDER.remove(33); ORDER.insert(ORDER.index(30) + 1, 33)
lst = p.slides._sldIdLst
ids = list(lst)
for el in ids: lst.remove(el)
for k in ORDER: lst.append(ids[k - 1])

# ---- 쪽 번호 다시 매김, 발표자 표시와 시간
SPK = {1: "[발표자 1 박다원 : 1–19쪽, 프로젝트 소개와 메카트로닉스]",
       20: "[발표자 2 박수호 : 20–29쪽, 코스 FSM 과 ① 주행, ② 장애물 통과]",
       30: "[발표자 3 이민우 : 30–42쪽, ③ 가스, 앱, Arduino 구현, Fail safe, 시행착오, 시연]"}
VID = {5: 13.1, 16: 2.7, 18: 11.2, 25: 18.3, 26: 17.7, 28: 20.6, 29: 25.9, 37: 4.3}      # 원래 쪽 번호
RATE = 5.6
total, per, who = 0, {}, None
for pos, k in enumerate(ORDER, 1):
    s = S[k - 1]
    for sh in s.shapes:
        if sh.name == "부품_쪽번호":
            r = sh.text_frame.paragraphs[0].runs
            r[0].text = f"{pos:02d}"
            for x in r[1:]: x.text = ""
    if k == 43: continue                                              # 사용자 "뺀거" 쪽은 그대로
    old = s.notes_slide.notes_text_frame.text
    qa = old[old.index("(질문이 나오면)"):] if "(질문이 나오면)" in old else ""
    txt = N[k]
    syl = len(re.findall(r"[가-힣]", txt)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", txt))
    sec = max(round(syl / RATE), round(VID.get(k, 0) + 0.5), 2)
    if pos in SPK: who = SPK[pos]
    per[who] = per.get(who, 0) + sec; total += sec
    head = (SPK[pos] + "\n") if pos in SPK else ""
    s.notes_slide.notes_text_frame.text = f"{head}[{sec}초]\n{txt}" + (f"\n{qa}" if qa else "")
p.save(DST)
print("저장:", DST)
for w, v in per.items(): print(f"  {w}  {v // 60}분 {v % 60}초")
print(f"  합계 {total // 60}분 {total % 60}초")
