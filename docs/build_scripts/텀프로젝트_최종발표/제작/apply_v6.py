"""사용자가 고친 초안5 → 초안6.
- 표지: 국립금오공과대학교 → Kumoh Gas-Hound
- 로봇 소개: Unitree Go2-W 에서 영감, 모든 부분 직접 설계
- 다리 구조와 기구학: 왼쪽 그림 → 다리 높이 범위 영상 (자동 재생, 반복)
- PID 두 장: 식 하나 (ω = K_P e + K_I ∫e dt + K_D (ψ_w − ψ)), 블록선도 병렬 PID
- 그림 다시 그린 것 (가운뎃점 정리) 은 같은 미디어 파트에 덮어씀
- 글자: 가운뎃점 · 와 줄표 — 정리, 괄호 안 · 숫자와 단위 사이 띄어쓰기 정리
"""
import copy, json, os, re
from PIL import Image
from lxml import etree
from pptx import Presentation
from pptx.util import Emu, Pt

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = os.path.join(D, "박수호_텀프로젝트_최종발표_초안5.pptx")
DST = os.path.join(D, "박수호_텀프로젝트_최종발표_초안6.pptx")
FIG, MED = os.path.join(D, "제작", "fig"), os.path.join(D, "제작", "media")
A = "{http://schemas.openxmlformats.org/drawingml/2006/main}"
P_ = "{http://schemas.openxmlformats.org/presentationml/2006/main}"
NAVY, ORANGE = "3D5888", "C55A11"
p = Presentation(SRC)
S = list(p.slides)


def title(s):
    return next((x.text_frame.text for x in s.shapes if x.name == "TextBox 19" and x.has_text_frame), "")


def find(prefix):
    return next(s for s in S if title(s).replace(" — ", ": ").startswith(prefix.replace(" — ", ": ")))


def pics(s):
    return [x for x in s.shapes if x._element.xpath(".//a:blip")]


def set_notes(s, old, new):
    tf = s.notes_slide.notes_text_frame
    for para in tf.paragraphs:
        for r in para.runs:
            if old in r.text:
                r.text = r.text.replace(old, new); return True
    full = tf.text
    assert old in full, (title(s), old[:30])
    tf.text = full.replace(old, new)
    return True


def autoplay(s, mv, dur_ms):
    """슬라이드 열리면 바로 재생, 끝없이 반복 (소리 없음)."""
    spid = mv.shape_id
    t = s._element.find(P_ + "timing")
    if t is not None: t.getparent().remove(t)
    T = f'''<p:timing xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main"><p:tnLst><p:par><p:cTn id="1" dur="indefinite" restart="never" nodeType="tmRoot"><p:childTnLst>
<p:seq concurrent="1" nextAc="seek"><p:cTn id="2" dur="indefinite" nodeType="mainSeq"><p:childTnLst>
<p:par><p:cTn id="3" fill="hold"><p:stCondLst><p:cond delay="indefinite"/><p:cond evt="onBegin" delay="0"><p:tn val="2"/></p:cond></p:stCondLst><p:childTnLst>
<p:par><p:cTn id="4" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>
<p:par><p:cTn id="5" presetID="1" presetClass="mediacall" presetSubtype="0" fill="hold" nodeType="afterEffect"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>
<p:cmd type="call" cmd="playFrom(0.0)"><p:cBhvr><p:cTn id="6" dur="{dur_ms}" fill="hold"/><p:tgtEl><p:spTgt spid="{spid}"/></p:tgtEl></p:cBhvr></p:cmd>
</p:childTnLst></p:cTn></p:par></p:childTnLst></p:cTn></p:par></p:childTnLst></p:cTn></p:par>
</p:childTnLst></p:cTn><p:prevCondLst><p:cond evt="onPrev" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:prevCondLst><p:nextCondLst><p:cond evt="onNext" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:nextCondLst></p:seq>
<p:video><p:cMediaNode vol="80000" mute="1"><p:cTn id="7" repeatCount="indefinite" fill="hold" display="0"><p:stCondLst><p:cond delay="indefinite"/></p:stCondLst></p:cTn><p:tgtEl><p:spTgt spid="{spid}"/></p:tgtEl></p:cMediaNode></p:video>
</p:childTnLst></p:cTn></p:par></p:tnLst></p:timing>'''
    el = etree.fromstring(T)
    ext = s._element.find(P_ + "extLst")
    (ext.addprevious(el) if ext is not None else s._element.append(el))


def run_fmt(r, size=None, bold=None, color=None):
    if size: r.font.size = Pt(size)
    if bold is not None: r.font.bold = bold
    if color: r.font.color.rgb = __import__("pptx.dml.color", fromlist=["RGBColor"]).RGBColor.from_string(color)
    rp = r._r.get_or_add_rPr()
    for tag, face in (("latin", "맑은 고딕"), ("ea", "맑은 고딕")):
        e = rp.find(A + tag)
        if e is None:
            e = etree.SubElement(rp, A + tag)
        e.set("typeface", face)


def set_para(para, text):
    rs = para.runs
    rs[0].text = text
    for r in rs[1:]: r._r.getparent().remove(r._r)


# ---------------------------------------------------------------- 그림 다시 그린 것: 같은 미디어 파트에 덮어씀
M = json.load(open("/home/parksuho/.claude/jobs/9d937131/tmp/fig_media_map.json"))
parts = {str(pt.partname).lstrip("/"): pt for pt in p.part.package.iter_parts()}
for f in ["parts_side.png", "parts_top.png", "wiring_cirkit.png", "lec_fsm_course.png", "pid_frame.png", "lec_pid_loop.png"]:
    pn = M["제작/fig/" + f]; pt = parts[pn]
    new = open(os.path.join(FIG, f), "rb").read()
    import io
    a, b = Image.open(io.BytesIO(pt._blob)).size, Image.open(io.BytesIO(new)).size
    assert abs(a[0] / a[1] - b[0] / b[1]) < 0.01, (f, a, b)
    pt._blob = new
for f, key in [("보행_관절_슬로.mp4", "제작/media/보행_관절_슬로.mp4"), ("보행_관절_슬로_첫장.png", "제작/media/보행_관절_슬로_첫장.png")]:
    parts[M[key]]._blob = open(os.path.join(MED, f), "rb").read()

# ---------------------------------------------------------------- 1 장 표지
cov = S[0]
tb = next(x for x in cov.shapes if x.name == "TextBox 3")
set_para(tb.text_frame.paragraphs[0], "Kumoh Gas-Hound")
run_fmt(tb.text_frame.paragraphs[0].runs[0], size=24, bold=True, color=ORANGE)
tb.width = Emu(5200000)
set_notes(cov, "바퀴-다리 4족 자율 가스 순찰 및 경보 로봇입니다.", "바퀴-다리 4족 자율 가스 순찰 및 경보 로봇, Kumoh Gas-Hound 입니다.")

# ---------------------------------------------------------------- 로봇 소개: 영감과 직접 설계
rb = find("로봇 소개")
tbl = next(x for x in rb.shapes if x.has_table)
CELL = {"4 개 , MG996R 8개, TT 모터4": "4개, MG996R 8개, TT 모터 4개",
        "초음파, mpu6050, MQ2 리밋 스위치": "초음파, MPU6050, MQ-2, 리밋 스위치",
        "바퀴 주행 및 4족 보행": "바퀴 주행과 4족 보행"}
for row in tbl.table.rows:
    for c in row.cells:
        k = " ".join(c.text.split())
        if k in CELL: set_para(c.text_frame.paragraphs[0], CELL[k])
src_box = next(x for x in find("문 가스 측정").shapes if x.name == "Rectangle 9")
box = copy.deepcopy(src_box._element)
rb.shapes._spTree.append(box)
bx = rb.shapes[-1]
bx.left, bx.top, bx.width, bx.height = tbl.left, Emu(tbl.top + tbl.height + 230000), tbl.width, Emu(860000)
bx.name = "설계_영감"
tf = bx.text_frame
while len(tf.paragraphs) > 2: tf.paragraphs[-1]._p.getparent().remove(tf.paragraphs[-1]._p)
set_para(tf.paragraphs[0], "Unitree Go2-W (Go2 휠 버전) 에서 영감")
set_para(tf.paragraphs[1], "로봇의 모든 부분을 직접 설계")
run_fmt(tf.paragraphs[0].runs[0], size=14, bold=True, color=NAVY)
run_fmt(tf.paragraphs[1].runs[0], size=14, bold=True, color=ORANGE)
assert bx.top + bx.height < 6450000
set_notes(rb, "완성한 로봇입니다.", "완성한 로봇입니다. 유니트리의 Go2 휠 버전인 Go2-W 에서 영감을 받았고, 몸체와 다리를 포함해 로봇의 모든 부분을 직접 설계했습니다.")
set_notes(rb, "리밋 스위치 두 개", "리밋 스위치 하나")
set_notes(rb, "[24초]", "[30초]")

# ---------------------------------------------------------------- 다리 구조와 기구학: 영상
lg = find("다리 구조와 기구학")
old = min(pics(lg), key=lambda x: x.left)
vw, vh = 1200, 1160
h = 4650000; w = int(h * vw / vh)
x0, y0 = 560000, 1330000
old._element.getparent().remove(old._element)
mv = lg.shapes.add_movie(os.path.join(MED, "다리_높이_범위.mp4"), Emu(x0), Emu(y0), Emu(w), Emu(h),
                         poster_frame_image=os.path.join(MED, "다리_높이_범위_첫장.png"), mime_type="video/mp4")
mv.name = "다리_높이_영상"
autoplay(lg, mv, 14100)
set_notes(lg, "이 식으로 몸통 높이를 정하고,", "왼쪽 영상은 몸통 높이를 바꿀 때 고관절과 무릎 각이 어떻게 바뀌는지 보여 줍니다. 이 식으로 몸통 높이를 정하고,")
set_notes(lg, "[24초]", "[28초]")

# ---------------------------------------------------------------- PID 좌표계: 식 하나
fr = find("벽 거리 유지 제어 (PID) — 로봇 좌표계")
eq_old = max(pics(fr), key=lambda x: x.left)
eq_old._element.getparent().remove(eq_old._element)
iw, ih = Image.open(os.path.join(FIG, "pid_eqs.png")).size
w = 6000000; h = int(w * ih / iw)
eq = fr.shapes.add_picture(os.path.join(FIG, "pid_eqs.png"), Emu(5700000), Emu(1330000 + (4950000 - h) // 2), Emu(w), Emu(h))
eq.name = "PID_식"
nt = fr.notes_slide.notes_text_frame
nt.text = ("[24초]\n벽 따라가기에서 쓰는 기호와 식입니다. 로봇 앞이 x_r, 왼쪽이 y_r 이고 반시계 회전을 양으로 잡습니다. "
           "오른쪽 초음파로 잰 벽 거리가 d_R, 목표가 19 cm 이고, 둘의 차가 오차 e 입니다. "
           "프사이 w 는 벽 방향, 프사이는 자이로로 잰 로봇 방향이고, 둘의 차가 로봇이 벽과 이루는 각입니다. "
           "회전 명령 오메가는 오차의 비례 항과 적분 항, 그리고 이 각도 항을 더해 만듭니다. "
           "오메가가 양이면 오른쪽 바퀴를 빠르게, 왼쪽 바퀴를 느리게 해서 왼쪽으로 돕니다.")

# ---------------------------------------------------------------- PID 제어 루프: 노트
lp = find("벽 거리 유지 제어 (PID) — 제어 루프")
nt = lp.notes_slide.notes_text_frame
nt.text = ("[33초]\n벽 거리 유지는 PID 제어입니다. 오차 e 는 목표 거리에서 오른쪽 초음파로 잰 벽 거리를 뺀 값입니다. "
           "비례 항은 오차만큼 바로 꺾고, 적분 항은 오차가 4 cm 안으로 줄었을 때만 쌓아서 한쪽으로 남는 오차를 없앱니다. "
           "미분 항은 오차가 변하는 빠르기인데, 로봇이 벽과 이루는 각이 곧 거리가 변하는 빠르기에 비례합니다. "
           "그래서 잡음이 큰 초음파 값을 미분하는 대신 자이로로 잰 각을 씁니다. "
           "세 항을 더한 회전 명령은 왼쪽과 오른쪽 바퀴 속도 차로 나갑니다.")

# ---------------------------------------------------------------- 4족 보행 노트
set_notes(find("4족 보행 FSM"), "왼쪽 움짤은", "왼쪽 영상은")

# ---------------------------------------------------------------- 파트 표지 목차 줄
TOPICS = {"01": "프로젝트 소개,  로봇 아이디어,  로봇 소개,  시스템 시연",
          "02": "다리 구조와 기구학,  내부 부품,  초음파,  MPU6050,  메가를 쓴 이유,  배선도,  조립 GUI",
          "03": "코스 주행 FSM,  벽 거리 PID 제어,  문 가스 측정과 휴대폰 경보,  턱 넘기,  4족 보행,  Fail safe",
          "04": "시행착오 네 가지,  코스 시연"}
for s in S:
    nums = [x.text_frame.text.strip() for x in s.shapes if x.has_text_frame and x.text_frame.text.strip() in TOPICS]
    if not nums: continue
    t4 = next((x for x in s.shapes if x.name == "TextBox 4" and x.has_text_frame), None)
    if t4 is not None: set_para(t4.text_frame.paragraphs[0], TOPICS[nums[0]])

# ---------------------------------------------------------------- 가운뎃점 · 줄표 정리
REP = [(" — ", ": "), ("시행착오 · 시연", "시행착오와 시연"), ("(주행 · 걷기 자세)", "(주행 자세, 걷기 자세)"),
       ("다리 · 바퀴 · 바깥 센서", "다리, 바퀴, 바깥 센서"), ("몸통 안 보드 · 센서", "몸통 안 보드와 센서"),
       ("FL · FR", "FL, FR"), ("문틀 · 모서리", "문틀이나 모서리"), ("모서리 · 상자에서", "모서리와 상자에서"),
       ("센서 · 통신에", "센서와 통신에"), ("조립 GUI · 블루투스 순찰 · 턱 넘기 각도 표", "조립 GUI, 블루투스 순찰, 턱 넘기 각도 표"),
       ("(높이 · 기울기)", "(높이, 기울기)"), ("IMU 200 Hz · 다리 50 Hz · 초음파 / FSM 15 Hz", "IMU 200 Hz, 다리 50 Hz, 초음파와 FSM 15 Hz"),
       ("상자 회피 · 턱 넘기", "상자 회피와 턱 넘기"), ("정지 · 경보", "정지 후 경보"), ("앱 알림 · 진동", "앱 알림과 진동"),
       ("상태 · 3D 자세 · 초음파 · IMU · 가스 그래프를", "상태, 3D 자세, 초음파, IMU, 가스 그래프를"),
       ("알림 · 소리 · 진동, 확인을", "알림, 소리, 진동으로 알리고 확인을"), ("(실기 · 시뮬레이션)", "(실기와 시뮬레이션)"),
       ("전진 · 후진 · 좌회전 · 우회전", "전진, 후진, 좌회전, 우회전"), ("고관절 · 무릎 각", "고관절과 무릎 각"),
       ("영점 · 속도가", "영점과 속도가"), ("메가 · PCA9685", "메가와 PCA9685"),
       ("(× 10) · 이동 시간 ms · 바퀴 PWM", "(× 10), 이동 시간 ms, 바퀴 PWM"), ("순찰 · 경보 로봇", "순찰 경보 로봇"),
       ("박수호 · 이민우 · 박다원", "박수호, 이민우, 박다원"), (" · ", ", "), ("·", ", ")]


def para_replace(para, old, new):
    for _ in range(50):
        rs = para.runs
        text = "".join(r.text for r in rs)
        i = text.find(old)
        if i < 0: return
        j, pos, first = i + len(old), 0, True
        for r in rs:
            t = r.text; a, b = pos, pos + len(t); pos = b
            if b <= i or a >= j: continue
            s0, s1 = max(i, a) - a, min(j, b) - a
            r.text = t[:s0] + (new if first else "") + t[s1:]
            first = False


CNT = r"(?:개|족|배|번|장(?!애)|단계|가지|조(?!립|향)|월|분(?!기|석)|초(?!음)|축|명(?!령)|쪽|%)"
DEL = [r"\(( +)", r"( +)\)", r"( +),", r"\d( +)" + CNT]


def para_tidy(para):
    rs = para.runs
    text = "".join(r.text for r in rs)
    dels = set()
    for pat in DEL:
        for m in re.finditer(pat, text): dels.update(range(m.start(1), m.end(1)))
    if not dels: return
    pos = 0
    for r in rs:
        t = r.text
        keep = "".join(ch for k, ch in enumerate(t) if pos + k not in dels)
        pos += len(t)
        if keep != t: r.text = keep


def frames(shapes):
    for x in shapes:
        if x.shape_type == 6:  # group
            yield from frames(x.shapes)
        elif x.has_text_frame:
            yield x.text_frame
        elif getattr(x, "has_table", False) and x.has_table:
            for row in x.table.rows:
                for c in row.cells: yield c.text_frame


for s in S:
    for tf in frames(s.shapes):
        for para in tf.paragraphs:
            for a, b in REP: para_replace(para, a, b)
            para_tidy(para)

left = [(k, x) for k, s in enumerate(S, 1) for tf in frames(s.shapes) for x in [tf.text] if "·" in x or "—" in x]
assert not left, left
p.save(DST)
print("saved", len(p.slides), "→", DST)
