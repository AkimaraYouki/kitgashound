"""사용자가 저장한 초안16 (12-21 07:00) → 초안17.
25쪽 4족 FSM 에 일어나기 / 앉기 (펌웨어 자세 바꾸기 FSM 의 R_UP, R_SIT) 를 넣은 2 줄 그림,
26쪽 실기 영상 (배경 흐림, 일어나기 → 전진 → 후진 → 우회전 → 좌회전 → 앉기 태그), 시뮬과 함께 자동 재생,
29쪽 관절 각도 표를 지금 단계 한 줄 + 진행 막대로 줄인 영상 (단계 이름 뺌),
대본 전체를 12 분 안으로 줄이고 발표자 3 명 (1–19 박다원, 20–29 박수호, 30–42 이민우) 표시.
사용: python3 apply_v17.py 사용자저장본복사.pptx"""
import copy, os, re, subprocess, sys
from lxml import etree
from pptx import Presentation
from pptx.util import Inches

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안17.pptx")
MK = os.path.join(D, "제작")
MED, FIG = os.path.join(MK, "media"), os.path.join(MK, "fig")
P_ = "{http://schemas.openxmlformats.org/presentationml/2006/main}"
RNS = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"

_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):                         # 사용자가 열어 둔 파일은 덮어쓰지 않음
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(SRC)
S = list(p.slides)


def title(s):
    return next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "")


def slide(prefix):
    hit = [s for s in p.slides if title(s).startswith(prefix)]
    assert len(hit) == 1, (prefix, len(hit))
    return hit[0]


def shp(s, name):
    hit = [sh for sh in s.shapes if sh.name == name]
    assert len(hit) == 1, (name, len(hit))
    return hit[0]


def put(sh, lines):
    ps = sh.text_frame.paragraphs
    while len(ps) < len(lines):
        ps[-1]._p.addnext(copy.deepcopy(ps[-1]._p)); ps = sh.text_frame.paragraphs
    for k, line in enumerate(lines):
        ps[k].runs[0].text = line
        for r in ps[k].runs[1:]: r.text = ""
    for extra in ps[len(lines):]: extra._p.getparent().remove(extra._p)


def autoplay(s, mvs):
    """슬라이드가 열리면 영상 여러 개를 같이 재생, 끝없이 반복 (소리 없음). mvs = [(영상 도형, 길이 ms)]."""
    t = s._element.find(P_ + "timing")
    if t is not None: t.getparent().remove(t)
    calls, nodes, cid = "", "", 5
    for k, (mv, dur) in enumerate(mvs):
        kind = "afterEffect" if k == 0 else "withEffect"
        calls += (f'<p:par><p:cTn id="{cid}" presetID="1" presetClass="mediacall" presetSubtype="0" fill="hold" nodeType="{kind}"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>'
                  f'<p:cmd type="call" cmd="playFrom(0.0)"><p:cBhvr><p:cTn id="{cid + 1}" dur="{dur}" fill="hold"/><p:tgtEl><p:spTgt spid="{mv.shape_id}"/></p:tgtEl></p:cBhvr></p:cmd>'
                  f'</p:childTnLst></p:cTn></p:par>')
        cid += 2
    for mv, _ in mvs:
        nodes += (f'<p:video><p:cMediaNode vol="80000" mute="1"><p:cTn id="{cid}" repeatCount="indefinite" fill="hold" display="0"><p:stCondLst><p:cond delay="indefinite"/></p:stCondLst></p:cTn>'
                  f'<p:tgtEl><p:spTgt spid="{mv.shape_id}"/></p:tgtEl></p:cMediaNode></p:video>')
        cid += 1
    T = f'''<p:timing xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main"><p:tnLst><p:par><p:cTn id="1" dur="indefinite" restart="never" nodeType="tmRoot"><p:childTnLst>
<p:seq concurrent="1" nextAc="seek"><p:cTn id="2" dur="indefinite" nodeType="mainSeq"><p:childTnLst>
<p:par><p:cTn id="3" fill="hold"><p:stCondLst><p:cond delay="indefinite"/><p:cond evt="onBegin" delay="0"><p:tn val="2"/></p:cond></p:stCondLst><p:childTnLst>
<p:par><p:cTn id="4" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>{calls}</p:childTnLst></p:cTn></p:par></p:childTnLst></p:cTn></p:par>
</p:childTnLst></p:cTn><p:prevCondLst><p:cond evt="onPrev" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:prevCondLst><p:nextCondLst><p:cond evt="onNext" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:nextCondLst></p:seq>
{nodes}</p:childTnLst></p:cTn></p:par></p:tnLst></p:timing>'''
    el = etree.fromstring(T)
    ext = s._element.find(P_ + "extLst")
    (ext.addprevious(el) if ext is not None else s._element.append(el))


def drop_shape(sh):
    sh._element.getparent().remove(sh._element)


def drop_unused_media(s):
    used = set(s._element.xpath("//@*[namespace-uri()='%s']" % RNS))
    for rid, rel in list(s.part.rels.items()):
        if rid not in used and rel.reltype.rsplit("/", 1)[-1] in ("image", "video", "media"):
            s.part.drop_rel(rid)


def probe(path, what):
    return subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", what, "-of", "csv=p=0", path],
                          capture_output=True, text=True).stdout.strip()


def vdur_ms(name):
    return int(float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", os.path.join(MED, name)],
                                    capture_output=True, text=True).stdout.strip()) * 1000)


def vaspect(name):
    w, h = map(int, probe(os.path.join(MED, name), "stream=width,height").split(",")); return w / h


# ---- 25쪽: 일어나기 / 앉기를 넣은 4족 FSM
s25 = slide("① 사족 보행 :  세부 FSM")
old = shp(s25, "Picture 224")
drop_shape(old)
FW = 10.2
from PIL import Image
iw, ih = Image.open(os.path.join(FIG, "lec_fsm_walk2.png")).size
pic = s25.shapes.add_picture(os.path.join(FIG, "lec_fsm_walk2.png"), Inches((13.333 - FW) / 2), Inches(1.85), width=Inches(FW))
pic.name = "보행_FSM_그림"
pic._element.xpath(".//p:cNvPr")[0].set("descr", "4족 동작 FSM: 앉음, 일어나기, 서기, 걷기, 멈추기, 앉기")
fig_bottom = 1.85 + FW * ih / iw
gait = next(sh for sh in s25.shapes if sh._element.xpath(".//a:videoFile"))
ar = gait.width / gait.height
gh = 6.94 - (fig_bottom + 0.09)
gait.left, gait.top, gait.height, gait.width = Inches(0.63), Inches(fig_bottom + 0.09), Inches(gh), Inches(gh * ar)
bx = shp(s25, "TextBox 141")
bx.left, bx.top, bx.width, bx.height = Inches(0.63 + gh * ar + 0.35), Inches(fig_bottom + 0.15), Inches(12.8 - (0.63 + gh * ar + 0.35)), Inches(gh - 0.1)
ps = bx.text_frame.paragraphs
assert ps[3].text.startswith("명령이 ") and "0.5" in ps[3].text, ps[3].text      # 0.5 초 멈춤은 그림 안 전이 조건으로 옮김
ps[3]._p.getparent().remove(ps[3]._p)
s25_drop = drop_unused_media(s25)

# ---- 26쪽: 실기 영상 (배경 흐림, 태그), 시뮬과 같이 자동 재생
s26 = slide("① 사족 보행 :  시연")
ph = shp(s26, "Rectangle 131")
g = (ph.left, ph.top, ph.width, ph.height)
drop_shape(ph)
REAL = "4족보행_실기.mp4"
assert abs(vaspect(REAL) - g[2] / g[3]) < 0.01
real = s26.shapes.add_movie(os.path.join(MED, REAL), *g, poster_frame_image=os.path.join(MED, "4족보행_실기_첫장.jpg"), mime_type="video/mp4")
real.name = "4족보행_실기_영상"
sim = next(sh for sh in s26.shapes if sh._element.xpath(".//a:videoFile") and sh.shape_id != real.shape_id)
sim_rid = sim._element.xpath(".//a:videoFile/@r:link")[0]
sim_ms = 17700
autoplay(s26, [(sim, sim_ms), (real, vdur_ms(REAL))])
put(shp(s26, "TextBox 132"), ["시뮬레이션 : 전진, 후진, 우회전, 좌회전 2초씩"])
put(shp(s26, "TextBox 133"), ["실기 : 일어나기, 전진, 후진, 우회전, 좌회전, 앉기"])
put(shp(s26, "TextBox 134"), ["두 영상 모두 같은 펌웨어 걸음 루프로 구동"])

# ---- 29쪽: 지금 단계 한 줄 + 진행 막대 영상
s29 = slide("② 장애물 통과 :  시연")
for sh in list(s29.shapes):
    if sh._element.xpath(".//a:videoFile"): drop_shape(sh)
drop_unused_media(s29)
NEW29 = "턱넘기_실기_시뮬_단계.mp4"
w29 = 12.2; h29 = w29 / vaspect(NEW29); x29 = (13.333 - w29) / 2; y29 = 1.42
mv29 = s29.shapes.add_movie(os.path.join(MED, NEW29), Inches(x29), Inches(y29), Inches(w29), Inches(h29),
                            poster_frame_image=os.path.join(MED, "턱넘기_실기_시뮬_단계_첫장.jpg"), mime_type="video/mp4")
mv29.name = "턱넘기_단계_영상"
autoplay(s29, [(mv29, vdur_ms(NEW29))])
cap = shp(s29, "TextBox 131")
cap.left, cap.top, cap.width = Inches(x29), Inches(y29 + h29 + 0.08), Inches(w29)
put(cap, ["왼쪽 실기, 오른쪽 시뮬레이션 : 같은 관절 각도 표 24 단계, 주황 숫자는 앞 단계에서 바뀐 관절"])

# ---- 대본 (12 분 안, 발표자 3 명)
SPK = {1: "[발표자 1 박다원 : 1–19쪽, 프로젝트 소개와 메카트로닉스]",
       20: "[발표자 2 박수호 : 20–29쪽, 제어]",
       30: "[발표자 3 이민우 : 30–42쪽, 제어 구현과 시행착오, 시연]"}
VID = {5: 13.1, 16: 2.7, 18: 11.2, 25: 18.3, 26: 17.7, 28: 20.6, 29: 25.9, 37: 4.3}
N = {
 1: "안녕하십니까. 4조 발표를 시작하겠습니다. 바퀴-다리 4족 자율 가스 순찰 및 경보 로봇, Kumoh Gas Hound 입니다.",
 2: "프로젝트 소개, 메카트로닉스, 제어, 시행착오와 시연 순서로 말씀드리겠습니다.",
 3: "먼저 프로젝트 소개입니다.",
 4: "처음 아이디어 스케치입니다. 로봇이 정해진 길을 따라가다 방문 앞마다 멈춰 가스를 재고, 가스가 나오면 몇 번 방인지 휴대폰으로 알립니다. "
    "실내에는 문턱 같은 턱이 있어서, 평지는 바퀴로 빠르게 가고 턱은 다리로 넘는 바퀴-다리 구조를 골랐습니다.",
 5: "실제 시연 영상입니다. 벽을 따라 달리다 문 앞에서 멈춰 가스를 재고, 가스가 감지되면 휴대폰으로 경보를 보냅니다. "
    "이어서 상자를 돌아가고, 마지막으로 턱을 다리로 넘습니다.",
 6: "Gas Hound 는 유니트리 Go2-W 에서 영감을 받았고, 몸체와 다리를 모두 Onshape 로 직접 설계했습니다. "
    "무게는 1.57 kg 이고, 평지는 바퀴로 달리고 4족 보행으로도 걸으며, 60 에서 80 mm 높이의 턱을 넘습니다.",
 7: "다음은 메카트로닉스입니다. 센서와 모터, 다리 구동 원리를 설명하겠습니다.",
 8: "실제 배선도입니다. 서보 8 개와 바퀴 드라이버 두 개는 PCA9685 로 제어하고, 초음파는 디지털 핀, 가스 센서는 아날로그 핀, "
    "IMU 는 I2C 로 연결했습니다. 주요 센서를 차례로 보겠습니다.",
 9: "옆에서 본 배치입니다. 몸통 앞에 초음파 세 개, 양옆에 하나씩 있고, 다리마다 서보 두 개와 바퀴 모터 하나가 있습니다. "
    "앞다리 쪽에는 가스 센서 두 개와 리밋 스위치가 있습니다.",
 10: "초음파를 다섯 개 쓴 이유입니다. 앞 세 개는 장애물용으로, 정면은 15 cm 에서 속도를 줄이고 12 cm 에서 멈춥니다. "
     "좌우 45° 대각 센서는 모서리가 13 cm 보다 가까우면 반대로 꺾고, 옆 두 개는 벽과 20 cm 를 유지하며 거리가 4 cm 이상 깊어지면 문으로 판단합니다.",
 11: "다음은 몸통 가운데에 있는 IMU, MPU6050 입니다.",
 12: "위에서 본 모습입니다. 몸통 안에 메가와 PCA9685, L298N 두 개가 있고, 가운데에 MPU6050 이 있습니다.",
 13: "MPU6050 은 자이로와 가속도 센서입니다. 자이로를 적분한 방향은 벽과의 각도와 90° 회전에 쓰고, "
     "가속도와 합쳐 구한 기울기는 턱을 넘은 뒤 판 끝을 찾고, 바퀴로 달릴 때 몸을 수평으로 맞추는 데 씁니다.",
 14: "마지막은 앞다리 쪽의 가스 센서 MQ-2 두 개입니다.",
 15: "MQ-2 는 LPG, 프로판, 메탄, 수소와 연기를 감지해서 건물 가스 순찰에 맞습니다. 양쪽 앞다리에 하나씩 달아 어느 쪽 벽을 따라가든 "
     "문 가까이에 센서 하나가 지나가고, 두 값 중 큰 값으로 판단해 한쪽이 늦게 반응해도 경보를 놓치지 않습니다.",
 16: "촉각에 해당하는 리밋 스위치입니다. 낮은 턱은 가까워지면 초음파 빔 아래로 들어가 반사가 사라집니다. "
     "영상처럼 초음파 거리가 줄다가 사라지고 정강이 스위치가 눌리면 턱 넘기를 시작합니다. 초음파에도 잡히고 스위치도 눌리면 넘을 수 없는 장애물로 보고 우회합니다.",
 17: "처음엔 우노를 썼지만 플래시를 98% 써서 기능을 더 넣을 수 없었고, 지금 코드를 우노로 컴파일하면 플래시가 317% 로 넘칩니다. "
     "또 USB 와 블루투스를 함께 쓰려면 하드웨어 시리얼이 두 개 이상 필요해서, 시리얼 네 개, 핀 70 개인 메가로 바꿨습니다.",
 18: "다리는 고관절과 무릎 두 관절로 바퀴 중심 위치를 정하는 평면 2 링크이고, 링크는 둘 다 100 mm 입니다. "
     "오른쪽은 관절 각으로 바퀴 위치를 구하는 순기구학 식이고, 이를 거꾸로 풀어 몸 높이 조절, 보행 궤적, 턱 넘기 동작을 만듭니다. "
     "바퀴는 조향 장치 없이 좌우 PWM 차로 도는 스키드 조향이고, 회전 명령 오메가는 뒤에 나올 PID 가 계산합니다.",
 19: "조립할 때 쓴 PC 프로그램입니다. USB 로 메가에 관절 각도를 하나씩 보내 확인했고, 모든 관절의 0° 를 다리를 편 자세로 정해 "
     "시뮬레이션과 기준을 맞췄습니다. 관절마다 맞춘 보정값은 메가의 EEPROM 에 저장합니다.",
 20: "이제 제어 파트입니다. 코스 주행 상태 기계와 벽 거리 PID, 세부 동작 순서로 설명하겠습니다.",
 21: "제어의 중심인 코스 주행 상태 기계입니다. 앱의 코스 시작 명령이 블루투스로 오면 2초 멈춰 방향 기준을 잡고, 오른쪽 벽과 20 cm 를 유지하며 갑니다. "
     "옆 거리가 4 cm 이상 늘면 문으로 보고 멈춰 가스를 재고, 40 cm 넘게 열리면 모서리로 보고 우회전합니다. "
     "앞이 막히면 회전할지 피할지 판단하고, 정강이 스위치가 눌리면 턱 넘기로 갑니다. 가스가 문턱을 넘으면 어느 상태에서든 멈춥니다.",
 22: "같은 내용을 표로 정리했습니다. 펌웨어는 상태마다 switch 문으로 나뉘고, 15 Hz 마다 전이 조건을 확인합니다. "
     "가스 경보는 앱에서 확인을 누르면 직전 상태로 돌아가 하던 동작을 이어 갑니다.",
 23: "벽 거리는 PID 로 유지합니다. 오른쪽 초음파로 잰 벽 거리와 목표 20 cm 의 차가 오차 e 이고, 자이로로 잰 로봇 방향과 벽 방향의 차가 로봇이 벽과 이루는 각입니다. "
     "회전 명령 오메가는 오차의 비례 항과 적분 항, 그리고 이 각도 항을 더한 값이고, 양이면 오른쪽 바퀴를 빠르게 해서 왼쪽으로 돕니다.",
 24: "블록선도로 그리면 이렇습니다. 비례 항은 오차만큼 바로 꺾고, 적분 항은 오차가 4 cm 안일 때만 쌓아서 한쪽으로 남는 오차를 없앱니다. "
     "미분 항은 잡음이 큰 초음파 값을 미분하는 대신, 거리가 변하는 빠르기에 비례하는 벽과의 각을 자이로로 재서 씁니다.",
 25: "4족 보행도 상태 기계로 동작합니다. 앉은 상태에서 일어나기 명령이 오면 2초 동안 몸을 160 mm 높이로 세우고, 보행 명령이 오면 걸음 루프를 재생합니다. "
     "명령이 0.5초 끊기면 발을 내려 멈추고, 앉기 명령이 오면 2초 동안 앉은 뒤 서보 신호를 끊습니다. "
     "걸음은 OpenCat 걸음을 시작점으로 CMA-ES 로 최적화한 루프 하나이고, 명령에 따라 좌우 보폭의 부호만 바꿉니다.",
 26: "왼쪽은 펌웨어 제어 코드를 그대로 넣은 시뮬레이션이고, 오른쪽은 실제 로봇입니다. "
     "실기는 앞의 상태 순서 그대로 일어나서 전진과 후진, 우회전과 좌회전을 하고 앉습니다.",
 27: "다음은 턱 넘기입니다. 정강이 스위치로 턱을 감지하면 앞바퀴를 턱 면에 붙이고, 관절 각도 표 24 단계를 19초 동안 재생합니다. "
     "걷는 중에 만나면 바퀴 자세로 바꿔 같은 순서로 넘습니다. 각도 표는 실제 로봇을 단계마다 움직여 재서 만들었고, "
     "같은 표를 시뮬레이션에 넣어 넘어지지 않는지 확인했습니다.",
 28: "교실 코스를 같은 펌웨어로 시뮬레이션한 영상입니다. 오른쪽에 지금 상태가 칠해지고, 아래에 관절 각도와 좌우 PWM 이 나옵니다. "
     "상자를 피할 때는 관절은 그대로이고 바퀴 PWM 만 바뀌고, 턱을 넘을 때는 각도 표를 따라 관절이 크게 바뀝니다.",
 29: "왼쪽이 실제 로봇, 오른쪽이 같은 각도 표를 넣은 시뮬레이션이고, 시점을 맞춰 놓았습니다. 앞다리를 턱 위에 올리고, "
     "무게를 앞으로 옮긴 뒤 뒷다리를 하나씩 올립니다. 아래 줄이 지금 단계의 관절 각도이고, 주황 숫자가 앞 단계에서 바뀐 관절입니다.",
 30: "세 번째 세부 동작, 가스 측정입니다. 문을 감지하면 30 cm 더 가서 멈추고 4초 동안 MQ-2 아날로그 값을 잽니다. "
     "깨끗한 공기에서는 12 에서 35 정도이고, 245 이상이면 휴대폰으로 경보를 보냅니다. "
     "강의에서 배운 것처럼 여러 번 읽어 평균하면 순간 흔들림이 줄어서, 센서마다 네 번 읽어 평균하고 두 센서 중 큰 값으로 판단합니다.",
 31: "펌웨어에서 코스 FSM 은 switch 문 하나입니다. switch 앞에서 모든 상태에 공통으로 가스를 확인하고, 각 case 는 좌우 바퀴 출력을 정한 뒤 "
     "조건이 맞으면 다음 상태로 넘깁니다. delay 없이 시간을 나눠 IMU 는 200 Hz, 초음파와 FSM 판단은 15 Hz 로 돌립니다.",
 32: "걸음은 한 주기를 36 프레임으로 나눈 발끝 위치 표로 들어 있습니다. 제어 주기마다 위상을 진행시켜 프레임 사이를 보간하고, "
     "보폭 배율로 방향을 만든 뒤 역기구학으로 관절 각도를 구해 서보에 보냅니다.",
 33: "휴대폰 앱입니다. 블루투스로 상태를 1초에 다섯 번 받아 자세, 초음파 거리, 기울기, 가스 값을 보여 줍니다. "
     "가스가 문턱을 넘으면 알림과 소리, 진동이 나오고, 확인을 누르면 순찰을 이어 갑니다.",
 34: "안전 장치입니다. 앱의 비상 정지는 바퀴와 동작을 바로 끊고, 명령이 끊기면 그 자리에 멈춥니다. "
     "턱을 넘다 50° 보다 크게 기울거나 지나갈 틈이 로봇보다 좁으면 멈춥니다. I2C 선이 잘못돼 통신이 막혀도 25 ms 뒤 포기해서 보드 전체가 멈추지 않습니다.",
 35: "마지막으로 시행착오와 코스 시연입니다.",
 36: "가장 오래 걸린 문제입니다. 서보 드라이버로 1500 µs 를 줬는데 아두이노 핀으로 줄 때와 각도가 달랐습니다. "
     "출력을 메가로 재 보니 주기가 20,000 이 아니라 17,213 µs 였고, 잰 주기로 펄스를 다시 계산하게 고쳤습니다.",
 37: "두 번째는 서보마다 성질이 달랐던 점입니다. 혼 톱니 한 칸이 14.4° 라 관절마다 펄스를 마이너스 95 에서 플러스 85 µs 까지 보정했고, "
     "속도도 달라서 모든 관절이 초당 90° 로 천천히 따라가게 했습니다. 오른쪽은 조립 GUI 에서 관절을 하나씩 고르는 모습입니다.",
 38: "세 번째는 배선입니다. 센서와 서보 선이 전부 몸통 안 보드로 모여 너무 복잡해서, 뒷커버를 떼고 사용했습니다.",
 39: "네 번째는 턱 넘기 동작입니다. 시뮬레이션 계산과 AI 로 동작 순서를 만들어 봤지만 실제 로봇에서는 서보가 무게에 처져 맞지 않았습니다. "
     "그래서 로봇을 단계마다 직접 움직여 관절 각도를 재고, 24 단계 표에 손으로 적어 넣었습니다.",
 40: "과제의 필수 조건은 오감 센서를 쓰고 특정 과제를 수행하는 것입니다. 저희는 후각인 가스 센서 두 개로 코스를 돌며 문마다 가스를 재는 순찰을 과제로 정했고, "
     "가점 조건에 맞춰 촉각인 리밋 스위치를 달았습니다. 벽 따라 가스 측정, 휴대폰 경보, 장애물 회피와 턱 넘기, 4족 보행까지 네 가지를 수행합니다.",
 41: "이제 실제 코스 시연을 보여 드리겠습니다. 앱에서 코스 시작을 누르면 벽을 따라가며 문마다 가스를 재고, "
     "장애물과 턱을 지나 가스가 있는 곳에서 멈춰 경보를 보냅니다.",
 42: "이상으로 발표를 마치겠습니다. 감사합니다.",
}
# 글자 확인: 쪽 번호와 제목이 사용자 저장본과 같은지 (노트가 엉뚱한 쪽에 붙지 않게)
CHECK = {4: "로봇 아이디어", 5: "시스템 시연", 6: "로봇 소개", 10: "센서 ① 초음파", 13: "센서 ②", 15: "센서 ③", 16: "센서 ④", 17: "아두이노 보드",
         18: "다리 역기구학", 19: "조립 GUI", 21: "코스 주행 FSM 상태전이도", 22: "코스 주행 FSM: 상태전이표", 25: "① 사족 보행 :  세부", 26: "① 사족 보행 :  시연",
         27: "② 장애물 통과 :  세부", 29: "② 장애물 통과 :  시연", 30: "③ 가스", 31: "코스 주행 FSM: Arduino", 32: "걸음 표", 33: "휴대폰 앱", 34: "Fail safe",
         36: "시행착오 ①", 37: "시행착오 ②", 38: "시행착오 ③", 39: "시행착오 ④", 40: "프로젝트 평가", 41: "코스 시연"}
assert len(S) == 43
for k, pre in CHECK.items(): assert title(S[k - 1]).strip().startswith(pre), (k, title(S[k - 1]))
RATE = 5.6                                          # 음절 / 초 (발표 속도)


def secs(k, txt):
    syl = len(re.findall(r"[가-힣]", txt)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", txt))
    return max(round(syl / RATE), round(VID.get(k, 0) + 0.5), 2)


total, per = 0, {}
who = None
for k in range(1, 43):
    s = S[k - 1]; old = s.notes_slide.notes_text_frame.text
    qa = old[old.index("(질문이 나오면)"):] if "(질문이 나오면)" in old else ""
    sec = secs(k, N[k]); total += sec
    if k in SPK: who = SPK[k]
    per[who] = per.get(who, 0) + sec
    head = (SPK[k] + "\n") if k in SPK else ""
    s.notes_slide.notes_text_frame.text = f"{head}[{sec}초]\n{N[k]}" + (f"\n{qa}" if qa else "")
p.save(DST)
print("저장:", DST)
for w, v in per.items(): print(f"  {w}  {v // 60}분 {v % 60}초")
print(f"  합계 {total // 60}분 {total % 60}초")
