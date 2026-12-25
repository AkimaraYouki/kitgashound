"""사용자가 고쳐 저장한 초안10 (12-21 06:03) → 초안11.
5쪽 시스템 시연 영상 (복도, 7 배속), 6쪽 로봇 누끼 사진 (사용자 제공), 16쪽 스위치 영상 3 초 판, 25쪽 OpenCat + CMA-ES,
29쪽 관절 각도 표 붙인 나란히 영상, 37쪽 관절 GUI 영상. 나머지는 사용자 저장본 그대로.
사용: python3 apply_v11.py 사용자저장본복사.pptx"""
import copy, os, sys
from lxml import etree
from PIL import Image
from pptx import Presentation
from pptx.util import Inches

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안11.pptx")
MED, IMG = os.path.join(D, "제작", "media"), os.path.join(D, "제작", "img")
P_ = "{http://schemas.openxmlformats.org/presentationml/2006/main}"
RNS = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"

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
    while len(ps) < len(lines):
        ps[-1]._p.addnext(copy.deepcopy(ps[-1]._p)); ps = sh.text_frame.paragraphs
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


def video(s, name, x, y, w, h, poster, dur_ms, shape_name):
    mv = s.shapes.add_movie(os.path.join(MED, name), Inches(x), Inches(y), Inches(w), Inches(h),
                            poster_frame_image=os.path.join(MED, poster), mime_type="video/mp4")
    mv.name = shape_name
    autoplay(s, mv, dur_ms)
    return mv


def drop_videos(s):
    """슬라이드의 영상 도형을 지우고, 아무도 안 쓰는 그림 · 영상 관계도 정리 (옛 영상이 파일에 남지 않게)."""
    for sh in list(s.shapes):
        if sh._element.xpath(".//a:videoFile"): sh._element.getparent().remove(sh._element)
    used = set(s._element.xpath("//@*[namespace-uri()='%s']" % RNS))
    for rid, rel in list(s.part.rels.items()):
        if rid not in used and rel.reltype.rsplit("/", 1)[-1] in ("image", "video", "media"):
            s.part.drop_rel(rid)


def vsize(name):
    import subprocess
    out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=width,height", "-of", "csv=p=0",
                          os.path.join(MED, name)], capture_output=True, text=True).stdout.strip()
    w, h = map(int, out.split(",")); return w / h


cap_src = next(sh for sh in slide("② 장애물 통과 :  시연").shapes if sh.name == "TextBox 131")   # 영상 설명 글 서식


def caption(s, text, x, y, w):
    el = copy.deepcopy(cap_src._element); s.shapes._spTree.append(el); c = s.shapes[-1]
    c.left, c.top, c.width, c.height = Inches(x), Inches(y), Inches(w), Inches(0.35)
    put(c, [text]); return c


# ---- 5쪽 시스템 시연
s5 = slide("시스템 시연")
rs = next(sh for sh in s5.shapes if sh.name == "TextBox 19").text_frame.paragraphs[0].runs
rs[0].text = "시스템 시연"
for r in rs[1:]: r.text = ""
ar = vsize("시스템시연_복도.mp4"); h5 = 5.15; w5 = h5 * ar
video(s5, "시스템시연_복도.mp4", (13.333 - w5) / 2, 1.42, w5, h5, "시스템시연_복도_첫장.jpg", 13134, "시스템시연_영상")
caption(s5, "복도 코스 실기 : 벽 따라 주행 → 문 앞 가스 측정 → 휴대폰 경보 → 상자 우회 → 턱 넘기", (13.333 - w5) / 2, 1.42 + h5 + 0.06, w5)
s5.notes_slide.notes_text_frame.text = (
    "[20초]\nGas Hound 로봇 시연 영상입니다. 복도 코스를 7배속으로 줄였고, 휴대폰 화면만 2배속입니다. "
    "벽을 따라 달리다 문 앞에서 멈춰 가스를 재고, 가스가 감지되면 휴대폰으로 경보를 보냅니다. "
    "이어서 상자를 돌아 지나가고, 마지막으로 종이 묶음 턱을 다리로 넘습니다.")

# ---- 6쪽 로봇 사진 (사용자가 직접 딴 누끼)
s6 = slide("로봇 소개")
PH = os.path.join(IMG, "로봇_누끼_사용자.png")
iw, ih = Image.open(PH).size
h6 = 4.95; w6 = h6 * iw / ih
pic = s6.shapes.add_picture(PH, Inches(0.55), Inches(1.45), height=Inches(h6))
pic.name = "로봇_사진"
pic._element.xpath(".//p:cNvPr")[0].set("descr", "Gas Hound 실물")

# ---- 16쪽 스위치 영상: 3 초 클로즈업
s16 = slide("센서 ④ 리밋 스위치")
old = next(sh for sh in s16.shapes if sh._element.xpath(".//a:videoFile"))
g = (old.left, old.top, old.width, old.height)
drop_videos(s16)
mv = s16.shapes.add_movie(os.path.join(MED, "리밋스위치_촉각_짧게.mp4"), *g, poster_frame_image=os.path.join(MED, "리밋스위치_촉각_짧게_poster.jpg"),
                          mime_type="video/mp4")
mv.name = "리밋스위치_영상"; autoplay(s16, mv, 2667)

# ---- 25쪽 OpenCat + CMA-ES
s25 = slide("① 사족 보행 :  세부 FSM")
bx = next(sh for sh in s25.shapes if sh.name == "TextBox 141")
p0 = bx.text_frame.paragraphs[0]
newp = copy.deepcopy(p0._p); p0._p.addnext(newp)
from pptx.text.text import _Paragraph
np_ = _Paragraph(newp, p0._parent)
rr = np_.runs
rr[0].text, rr[1].text, rr[2].text = "걸음 궤적", ": ", "OpenCat 걸음에서 시작해 시뮬레이션에서 CMA-ES 로 최적화"
for r in rr[3:]: r.text = ""
nt = s25.notes_slide.notes_text_frame
old_n = "루프는 시뮬레이션에서 실제 무게 1.57 kg으로 최적화한 걸음새 하나이고"
assert old_n in nt.text
nt.text = nt.text.replace(old_n, "루프는 오픈소스 OpenCat 의 걸음을 시작점으로 가져와, 시뮬레이션에서 실제 무게 1.57 kg 에 맞춰 "
                                 "CMA-ES 알고리즘으로 최적화한 걸음새 하나이고")

# ---- 29쪽 관절 각도 표 붙인 나란히 영상
s29 = slide("② 장애물 통과 :  시연")
drop_videos(s29)
ar = vsize("턱넘기_실기_시뮬_표.mp4"); h29 = 5.12; w29 = h29 * ar
x29 = (13.333 - w29) / 2
video(s29, "턱넘기_실기_시뮬_표.mp4", x29, 1.40, w29, h29, "턱넘기_실기_시뮬_표_첫장.jpg", 25900, "턱넘기_표_영상")
c29 = next(sh for sh in s29.shapes if sh.name == "TextBox 131")
c29.left, c29.top, c29.width = Inches(x29), Inches(1.40 + h29 + 0.05), Inches(w29)
put(c29, ["왼쪽 실기, 오른쪽 시뮬레이션 : 같은 관절 각도 표 24 단계, 주황 열이 지금 재생 중인 단계"])
nt = s29.notes_slide.notes_text_frame
nt.text = nt.text.rstrip() + (" 아래는 실제로 넣은 관절 각도 표입니다. 주황 열이 지금 재생 중인 단계이고, 단계마다 움직이는 다리의 관절 값만 바뀌는 것을 볼 수 있습니다.")

# ---- 37쪽 관절 GUI 영상
s37 = slide("시행착오 ② 관절마다")
for nm in ("TextBox 132", "TextBox 133"):
    t_ = next(sh for sh in s37.shapes if sh.name == nm); t_.width = Inches(2.95)
ar = vsize("관절GUI_보정.mp4"); w37 = 4.85; h37 = w37 / ar
video(s37, "관절GUI_보정.mp4", 12.85 - w37, 4.62, w37, h37, "관절GUI_보정_첫장.png", 4334, "관절GUI_영상")
nt = s37.notes_slide.notes_text_frame
nt.text = nt.text.rstrip() + " 오른쪽 아래는 조립 GUI 에서 관절을 하나씩 고르는 모습으로, 관절마다 다른 보정값이 저장되어 있습니다."

p.save(DST)
print("저장:", DST, f" 5쪽 영상 {w5:.2f}x{h5:.2f}, 29쪽 {w29:.2f}x{h29:.2f}, 37쪽 {w37:.2f}x{h37:.2f}, 6쪽 사진 {w6:.2f}x{h6:.2f}")
