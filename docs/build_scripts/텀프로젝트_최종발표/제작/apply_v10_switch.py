"""사용자가 고쳐 저장한 초안9 (12-21 05:39) → 초안10.
MQ-2 장 제목에 ': 후각', 그 뒤에 새 장 '센서 ④ 리밋 스위치 : 촉각' (클로즈업 시뮬 영상 + 표 + 두 줄). 나머지는 사용자 저장본 그대로.
사용: python3 apply_v10_switch.py 사용자저장본복사.pptx"""
import copy, os, sys
from lxml import etree
from pptx import Presentation
from pptx.util import Inches

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안10.pptx")
MED = os.path.join(D, "제작", "media")
VID, POSTER, DUR = os.path.join(MED, "리밋스위치_촉각.mp4"), os.path.join(MED, "리밋스위치_촉각_첫장.jpg"), 15767
P_ = "{http://schemas.openxmlformats.org/presentationml/2006/main}"

_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):                         # 사용자가 열어 둔 파일은 덮어쓰지 않음
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(SRC)


def title(s):
    return next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "")


def slide(prefix):
    hit = [s for s in p.slides if title(s).startswith(prefix)]
    assert len(hit) == 1, (prefix, len(hit))
    return hit[0]


def put(sh, lines):
    ps = sh.text_frame.paragraphs
    assert len(ps) >= len(lines), (sh.name, len(ps))
    for k, line in enumerate(lines):
        ps[k].runs[0].text = line
        for r in ps[k].runs[1:]: r.text = ""
    for extra in ps[len(lines):]: extra._p.getparent().remove(extra._p)


def autoplay(s, mv, dur_ms):
    """슬라이드 열리면 바로 재생, 끝없이 반복 (소리 없음). apply_v6.py 와 같음."""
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


# ---- MQ-2 장 제목: 후각
mq = slide("센서 ③ 가스 MQ-2")
rs = next(sh for sh in mq.shapes if sh.name == "TextBox 19").text_frame.paragraphs[0].runs
assert rs[-1].text == "MQ-2", [r.text for r in rs]
rs[-1].text = "MQ-2 : 후각"

# ---- 새 장: MQ-2 장의 틀 (제목, PART 표시, 쪽번호, 꾸밈 선, 설명 글, 표, 소제목, 본문) 을 복사
ns = p.slides.add_slide(mq.slide_layout)
for ph in list(ns.placeholders): ph._element.getparent().remove(ph._element)
KEEP = ["TextBox 19", "부품_파트표시", "부품_쪽번호", "꾸밈_제목선", "꾸밈_제목점", "꾸밈_바닥선", "TextBox 131", "Table 3", "TextBox 186", "TextBox 187"]
src = {sh.name: sh for sh in mq.shapes}
assert all(k in src for k in KEEP), [k for k in KEEP if k not in src]
for k in KEEP:
    el = copy.deepcopy(src[k]._element)
    assert not el.xpath(".//@r:embed | .//@r:id | .//@r:link"), k       # 다른 파트를 가리키는 도형은 복사 X
    ns.shapes._spTree.append(el)
tr = mq._element.find(P_ + "transition")
if tr is not None: ns._element.insert(list(ns._element).index(ns._element.find(P_ + "clrMapOvr")) + 1, copy.deepcopy(tr))
sh = {x.name: x for x in ns.shapes}

ti = sh["TextBox 19"].text_frame.paragraphs[0].runs
ti[0].text = "센서 ④ 리밋 스위치 : 촉각"
for r in ti[1:]: r.text = ""

X0, Y0, VW = 0.45, 1.62, 6.55
VH = VW * 9 / 16
mv = ns.shapes.add_movie(VID, Inches(X0), Inches(Y0), Inches(VW), Inches(VH), poster_frame_image=POSTER, mime_type="video/mp4")
mv.name = "리밋스위치_영상"
autoplay(ns, mv, DUR)
cap = sh["TextBox 131"]
cap.left, cap.top, cap.width, cap.height = Inches(X0), Inches(Y0 + VH + 0.08), Inches(VW), Inches(0.36)
put(cap, ["시뮬레이션 : 왼쪽 앞 정강이 스위치가 75 mm 턱 면에 닿는 순간"])

RX, RW = 7.30, 5.62
tb = sh["Table 3"]
rows = [("항목", "내용"),
        ("위치", "왼쪽 앞 정강이에 1 개"),
        ("연결", "선을 두 갈래로 나눠 메가 A2, A3"),
        ("하는 일", "턱 면에 닿으면 눌림 → 턱 넘기 시작")]
t = tb.table
while len(t.rows) > len(rows):
    e = t._tbl.tr_lst[-1]; e.getparent().remove(e)
t.columns[0].width = Inches(1.25); t.columns[1].width = Inches(RW - 1.25)
for i, row in enumerate(rows):
    for j, v in enumerate(row):
        put(t.cell(i, j), [v])
for r in t.rows: r.height = Inches(0.55)
tb.left, tb.top, tb.width, tb.height = Inches(RX), Inches(Y0 + 0.02), Inches(RW), Inches(0.55 * len(rows))

y2 = Y0 + 0.02 + 0.55 * len(rows) + 0.35
hd = sh["TextBox 186"]
hd.left, hd.top, hd.width, hd.height = Inches(RX), Inches(y2), Inches(RW), Inches(0.39)
put(hd, ["초음파로는 못 보는 낮은 턱"])
bd = sh["TextBox 187"]
bd.left, bd.top, bd.width, bd.height = Inches(RX), Inches(y2 + 0.45), Inches(RW), Inches(1.0)
put(bd, ["턱에 가까워지면 앞 초음파 빔 아래로 들어가 반사가 사라짐 → 닿아서 확인",
         "초음파 X, 스위치 O → 턱 넘기    초음파 O, 스위치 O → 우회"])

ns.notes_slide.notes_text_frame.text = (
    "[20초]\n촉각에 해당하는 리밋 스위치입니다. 왼쪽 앞 정강이에 하나 달았고, 선을 두 갈래로 나눠 메가 A2 와 A3 에 같이 연결했습니다. "
    "높이 75 mm 정도의 낮은 턱은 멀리서는 앞 초음파에 잡히지만, 가까워지면 빔 아래로 들어가 반사가 사라집니다. "
    "영상처럼 초음파 거리가 줄다가 반사가 없어지고, 정강이 스위치가 턱 면에 닿아 눌리는 순간 턱 넘기를 시작합니다. "
    "초음파에도 잡히고 스위치도 눌리면 넘을 수 없는 장애물로 보고 우회합니다.")

# ---- 새 장을 MQ-2 장 바로 뒤로
lst = p.slides._sldIdLst
ids = list(lst)
new_id = ids[-1]
lst.remove(new_id)
lst.insert(list(p.slides).index(mq) + 1, new_id)
assert list(p.slides)[list(p.slides).index(mq) + 1] is ns

# ---- 쪽번호 다시 매김 (보이는 순서) + '걸음 표' 장의 'N쪽 역기구학'
vis = [x for x in p.slides if x._element.get("show") != "0"]
pg = {id(x): k for k, x in enumerate(vis, 1)}
for x in vis:
    for s_ in x.shapes:
        if s_.name == "부품_쪽번호" and s_.has_text_frame:
            put(s_, [f"{pg[id(x)]:02d}"])
leg = slide("관절 다리 설계")
hit = 0
for s_ in slide("걸음 표를 코드에").shapes:
    if s_.has_text_frame:
        for para in s_.text_frame.paragraphs:
            r_ = para.runs
            if len(r_) > 1 and r_[1].text.startswith("쪽 역기구학") and r_[0].text.isdigit():
                r_[0].text = str(pg[id(leg)]); hit += 1
assert hit == 1, hit
print("새 장 =", pg[id(ns)], "쪽,  관절 다리 설계 =", pg[id(leg)], "쪽,  전체", len(p.slides), "장")
p.save(DST)
print("저장:", DST)
