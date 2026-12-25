"""사용자 초안7 (카톡) → 초안8.
- 수치: 앱 설정값으로 통일 (벽 20 cm, 문 4 cm 증가, 모서리 40 cm, 정면 장애물 15 cm, 가스 문턱 245), 턱 60–80 mm
- IMU: 걷기 수평 유지 문구 → 바퀴 주행 (12-21 펌웨어), 자이로 영점 1 초
- 메가 용량: 지금 펌웨어 플래시 124.6 KB, 전역 RAM 5.8 KB
- PID 두 장: '① 사족 보행' 아래 → 코스 주행 표 바로 뒤로, 좌표계 장을 먼저
- MQ-2 장 채움 (분압 회로 + ADC 식 + 표), 노트 정리, 이름 Gas Hound 로 통일, 쪽번호 다시 매김
"""
import copy, os, re
from lxml import etree
from pptx import Presentation
from pptx.util import Emu, Inches

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = "/home/parksuho/.claude/jobs/9d937131/tmp/v7/src7.pptx"
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안8.pptx")
FIG = os.path.join(D, "제작", "fig")
A = "{http://schemas.openxmlformats.org/drawingml/2006/main}"
p = Presentation(SRC)
S = list(p.slides)                         # 원래 순서 (1 부터 = S[n-1])
log = []


def shapes(container):
    for sh in container.shapes:
        if sh.shape_type == 6:                # 그룹
            yield from shapes(sh)
        else:
            yield sh


def paras(sl):
    for sh in shapes(sl):
        if sh.has_text_frame:
            yield from sh.text_frame.paragraphs
        if getattr(sh, "has_table", False) and sh.has_table:
            for row in sh.table.rows:
                for c in row.cells:
                    yield from c.text_frame.paragraphs


def rep(n, old, new, count=1):
    """슬라이드 n 글자 바꾸기. 런 하나 안이면 서식 그대로, 여러 런에 걸치면 첫 런에 몰아 씀."""
    sl, done = S[n - 1], 0
    for para in paras(sl):
        for r in para.runs:
            if old in r.text:
                r.text = r.text.replace(old, new); done += 1
        full = "".join(r.text for r in para.runs)
        if old in full and para.runs:
            para.runs[0].text = full.replace(old, new)
            for r in para.runs[1:]: r.text = ""
            done += 1
    assert done >= count, (n, old)
    log.append(f"{n}: {old!r} → {new!r}")


def notes(n, old, new):
    tf = S[n - 1].notes_slide.notes_text_frame
    full = tf.text
    assert old in full, (n, old[:40])
    tf.text = full.replace(old, new)
    log.append(f"{n} 노트: {old[:30]!r} → {new[:30]!r}")


def set_notes(n, text):
    S[n - 1].notes_slide.notes_text_frame.text = text
    log.append(f"{n} 노트 새로 씀")


def swap_fig(n, alt, path):
    """alt 가 같은 그림의 이미지 파트를 새 PNG 로 (크기 같게 다시 그린 것)."""
    for sh in shapes(S[n - 1]):
        cnv = sh._element.xpath(".//p:cNvPr")
        if cnv and cnv[0].get("descr") == alt:
            rid = sh._element.xpath(".//a:blip/@r:embed")[0]
            S[n - 1].part.related_part(rid)._blob = open(path, "rb").read()
            log.append(f"{n}: 그림 {alt} 바꿈"); return
    raise AssertionError((n, alt))


def title_set(n, text):
    sh = next(x for x in S[n - 1].shapes if x.name == "TextBox 19")
    para = sh.text_frame.paragraphs[0]
    para.runs[0].text = text
    for r in para.runs[1:]: r.text = ""
    for extra in sh.text_frame.paragraphs[1:]: extra._p.getparent().remove(extra._p)
    log.append(f"{n}: 제목 → {text}")


# ---------------------------------------------------------------- 이름 · 로봇 소개
notes(1, "Kumoh Gas-Hound", "Kumoh Gas Hound")
notes(5, "GasHound", "Gas Hound")
rep(6, "GasHound", "Gas Hound")
rep(6, "75 mm ~ 90 mm", "60 mm ~ 80 mm")
notes(6, "GasHound", "Gas Hound")
notes(6, "ONSHAPE", "Onshape")
notes(6, "무게는 1.57 kg에 높이 cm로, ", "무게는 1.57 kg이고, ")
notes(6, "75에서 최대 90 mm의 턱을 넘는 기능이  있습니다", "60에서 80 mm 높이의 턱을 넘을 수 있습니다")

# ---------------------------------------------------------------- 배선도 · 부품 노트
tf8 = S[7].notes_slide.notes_text_frame
t8 = re.sub(r"\s*\*+\s*주요 센서 몇가지 소개하겠슴다\s*\*+\s*$", " 이 가운데 주요 센서 몇 가지를 소개하겠습니다.", tf8.text)
assert t8 != tf8.text; tf8.text = t8; log.append("8 노트: 끝 문장 정리")
set_notes(9, "[25초]\n옆에서 본 부품 배치입니다. 먼저 장애물을 감지하는 초음파 센서로, 몸통 앞에 세 개, 양옆에 하나씩 있습니다. "
             "다리마다 고관절과 무릎에 MG996R 서보가, 끝에 TT 기어모터와 바퀴가 달려 있고, 앞다리 쪽에 가스 센서 MQ-2 두 개와 턱을 감지하는 리밋 스위치가 있습니다.")
set_notes(11, "[5초]\n다음은 몸통 가운데에 있는 자이로와 가속도 센서, MPU6050 입니다. I2C 로 메가에 연결됩니다.")
set_notes(12, "[15초]\n위에서 본 모습입니다. 몸통 안에는 아두이노 메가, 서보와 바퀴 신호를 내는 PCA9685, 바퀴 드라이버 L298N 두 개가 있고, "
              "가운데에 방향과 기울기를 재는 MPU6050 이 있습니다.")
set_notes(14, "[5초]\n마지막으로 앞다리 쪽에 단 가스 센서 MQ-2 두 개입니다. 메가의 아날로그 핀 A0 와 A1 에 연결됩니다.")

# ---------------------------------------------------------------- 초음파 (앱 설정값)
rep(10, "40 cm 안", "15 cm 안")
rep(10, "벽 19 cm", "벽 20 cm")
rep(10, "5 cm 깊어지면", "4 cm 깊어지면")
rep(10, "55 cm 넘으면", "40 cm 넘으면")
notes(10, "40 cm에서", "15 cm에서")
notes(10, "벽과 19 cm를", "벽과 20 cm를")
notes(10, "거리가 5 cm 이상", "거리가 4 cm 이상")
swap_fig(10, "us5.png", os.path.join(FIG, "us5.png"))

# ---------------------------------------------------------------- IMU (걷기엔 수평 유지 안 씀, 12-21)
rep(13, "걷기 중 몸 수평 유지", "바퀴 주행 중 몸 수평 유지")
rep(13, "켜고 1초 뒤부터 2초 동안 멈춰 있는 값으로", "켜고 처음 1초 동안 멈춰 있는 값으로")
notes(13, "걷는 중에는 몸이 수평이 되도록 다리 길이를 보정합니다.", "바퀴로 달릴 때는 몸이 수평이 되도록 다리 길이를 보정하고, 걸을 때는 방향만 씁니다.")

# ---------------------------------------------------------------- 메가 용량 (지금 펌웨어)
rep(16, "134.7 KB", "124.6 KB")
rep(16, "6.2 KB (전역)", "5.8 KB (전역)")
notes(16, "플래시 134 KB, RAM 6.2 KB", "플래시 125 KB, RAM 5.8 KB")

# ---------------------------------------------------------------- 코스 FSM (앱 설정값)
rep(20, "8 cm 이상 증가", "4 cm 이상 증가")
rep(20, "벽거리", "벽 거리")
rep(20, "벽 거리 > 55 cm", "벽 거리 > 40 cm")
notes(20, "오른쪽 벽과 19 cm를", "오른쪽 벽과 20 cm를")
notes(20, "오른쪽 거리가 5 cm 이상 갑자기 늘면 문으로 보고 멈춰서 가스를 재고, 55 cm 넘게",
      "오른쪽 거리가 4 cm 이상 갑자기 늘면 문으로 보고 30 cm 더 가서 멈춰 가스를 재고, 40 cm 넘게")
rep(21, "R 이 5 cm 이상 증가", "R 이 4 cm 이상 증가")
rep(21, "R > 55 cm", "R > 40 cm")

# ---------------------------------------------------------------- PID 두 장: 코스 주행 아래로
title_set(23, "코스 주행 :  벽 거리 유지 제어 (PID) 루프")
title_set(24, "코스 주행 :  벽 거리 유지 제어 (PID)")
swap_fig(23, "lec_pid_loop.png", os.path.join(FIG, "lec_pid_loop.png"))
swap_fig(24, "pid_frame.png", os.path.join(FIG, "pid_frame.png"))
swap_fig(24, "pid_eqs.png", os.path.join(FIG, "pid_eqs.png"))
notes(24, "목표가 19 cm 이고", "목표가 20 cm 이고")

# ---------------------------------------------------------------- 턱 넘기: 걷다가 만났을 때 (12-21)
notes(26, "끝나면 바퀴 주행 자세로 돌아가 벽 따라가기를 이어 갑니다.",
      "끝나면 바퀴 주행 자세로 돌아가 벽 따라가기를 이어 갑니다. 걷는 중에 턱을 만나면 걷던 높이 그대로 바퀴 자세로 바꿔 같은 순서로 넘고, 다 넘으면 다시 걷습니다.")

# ---------------------------------------------------------------- 가스 (앱 설정값)
rep(29, "300 이상이면", "245 이상이면")
rep(29, "R 5 cm 이상 증가", "R 4 cm 이상 증가")
rep(29, "300 이상 (앱에서 설정)", "245 이상 (앱에서 설정)")
rep(29, "300 이상", "245 이상")
notes(29, "300 이상이면", "245 이상이면")

# ---------------------------------------------------------------- Fail safe · 숨김 장
rep(33, "명령이 끊김 (걷기 0.5초, 바퀴 명령 시간 초과)", "수동 명령이 0.5초 끊김 (걷기, 바퀴)")
rep(39, "다중 지형용4족", "다중 지형용 4족")

# ---------------------------------------------------------------- MQ-2 장 (15)
s15 = S[14]
title_set(15, "센서 ③ 가스 MQ-2")
pic = s15.shapes.add_picture(os.path.join(FIG, "mq2_divider.png"), Inches(0.35), Inches(1.5), width=Inches(6.75))
pic._element.xpath(".//p:cNvPr")[0].set("descr", "mq2_divider.png")
tbl_src = next(x for x in S[5].shapes if x.has_table)           # 로봇 소개 표 (항목 | 값) 서식 그대로
el = copy.deepcopy(tbl_src._element)
s15.shapes._spTree.append(el)
tb = s15.shapes[-1]
tb.left, tb.top, tb.width = Inches(7.32), Inches(1.57), Inches(5.67)
rows = [("항목", "내용"),
        ("감지 가스", "LPG, 프로판, 메탄, 수소, 연기"),
        ("원리", "감지막 저항 R_S 가 가스에 따라 작아짐 → AO 전압 상승"),
        ("연결", "두 개, 메가 A0 와 A1 (ADC 0–1023)"),
        ("깨끗한 공기", "12–35 (실측)"),
        ("경보 문턱", "245 이상 (앱에서 설정)")]
t = tb.table
while len(t.rows) > len(rows):
    tr = t._tbl.tr_lst[-1]; tr.getparent().remove(tr)
t.columns[0].width = Inches(1.55); t.columns[1].width = Inches(4.12)
for i, (a, b) in enumerate(rows):
    for j, v in enumerate((a, b)):
        tfc = t.cell(i, j).text_frame
        tfc.paragraphs[0].runs[0].text = v
        for r in tfc.paragraphs[0].runs[1:]: r.text = ""
        for extra in tfc.paragraphs[1:]: extra._p.getparent().remove(extra._p)
for r in t.rows: r.height = Inches(0.52)
tb.height = Inches(0.52 * len(rows))
txt_src = next(x for x in S[9].shapes if x.name == "TextBox 132")   # 초음파 장 아래 두 줄 글 서식
el2 = copy.deepcopy(txt_src._element)
s15.shapes._spTree.append(el2)
tx = s15.shapes[-1]
tx.left, tx.top, tx.width, tx.height = Inches(7.32), Inches(1.57 + 0.52 * len(rows) + 0.25), Inches(5.67), Inches(1.1)
lines = ["ppm 으로 바꾸지 않고 원시 ADC 값으로 판단",
         "모듈 부하가 1 kΩ 라 깨끗한 공기 값이 0 근처 → ppm 환산은 ADC 1–2 흔들림에도 몇 배씩 튐 (가스 없이 1,113 ppm 표시)"]
ps = tx.text_frame.paragraphs
for k, line in enumerate(lines):
    ps[k].runs[0].text = line
    for r in ps[k].runs[1:]: r.text = ""
for extra in ps[len(lines):]: extra._p.getparent().remove(extra._p)
set_notes(15, "[25초]\n가스 센서 MQ-2 입니다. 안의 감지막은 가스가 많을수록 저항이 작아지고, 모듈의 부하 저항과 나눠 걸린 전압이 아날로그 출력으로 나옵니다. "
              "그래서 가스가 많을수록 메가가 읽는 ADC 값이 커집니다. 처음에는 이 값을 ppm 으로 바꿨는데, 깨끗한 공기 값이 0 근처라 작은 흔들림에도 "
              "가스가 없는데 천 ppm 넘게 나왔습니다. 그래서 ppm 으로 바꾸지 않고 원시 ADC 값으로 판단하고, 깨끗한 공기 12에서 35, 경보 문턱은 245 로 정했습니다.")
log.append("15: MQ-2 그림 · 표 · 글 넣음")

# ---------------------------------------------------------------- 순서: PID (24 → 23) 를 21 뒤로
lst = p.slides._sldIdLst
ids = list(lst)
order = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 24, 23] + list(range(22, 23)) + list(range(25, len(ids) + 1))
assert sorted(order) == list(range(1, len(ids) + 1)), order
for el_ in ids: lst.remove(el_)
for n in order: lst.append(ids[n - 1])
NEW = [S[n - 1] for n in order]


def hidden(sl):
    return sl._element.get("show") == "0"


# ---------------------------------------------------------------- 쪽번호: 보이는 장 순서대로
vis = [sl for sl in NEW if not hidden(sl)]
pg = {id(sl): k for k, sl in enumerate(vis, 1)}
for sl in vis:
    for sh in sl.shapes:
        if sh.name == "부품_쪽번호" and sh.has_text_frame:
            para = sh.text_frame.paragraphs[0]
            para.runs[0].text = f"{pg[id(sl)]:02d}"
            for r in para.runs[1:]: r.text = ""
leg = S[16]                                       # 관절 다리 설계 (역기구학)
for para in paras(S[30]):                         # 걸음 표 장의 'N장 역기구학'
    for r in para.runs:
        if "9장 역기구학" in r.text:
            r.text = r.text.replace("9장 역기구학", f"{pg[id(leg)]}쪽 역기구학"); log.append(f"31: 9장 → {pg[id(leg)]}쪽")

p.save(DST)
print("\n".join(log))
print("저장:", DST, "보이는 장", len(vis), "숨김", [n for n in order if hidden(S[n - 1])])
