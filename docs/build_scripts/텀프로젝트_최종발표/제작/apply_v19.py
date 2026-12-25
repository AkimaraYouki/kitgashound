"""사용자가 저장한 초안18 (12-21 07:43, 열려 있어서 사본에서) → 초안19: 표지 로봇 그림을 사용자가 준 렌더 (투명 배경) 로 교체.
그림은 투명 여백을 잘라 `img/표지_로봇_렌더.png` 로 두고, 원래 그림 상자의 가운데에 맞춰 같은 겹침 순서로 넣음.
사용: python3 apply_v19.py 사용자저장본복사.pptx"""
import os, sys
from PIL import Image
from pptx import Presentation
from pptx.util import Inches, Emu

D = os.path.expanduser("~/Desktop/텀프로젝트_최종발표")
SRC = sys.argv[1]
DST = os.path.join(D, "모빌리티기초설계2_최종발표_초안19.pptx")
IMG = os.path.join(D, "제작", "img", "표지_로봇_렌더.png")
_lock = os.path.join(os.path.dirname(DST), ".~lock." + os.path.basename(DST) + "#")
if os.path.exists(_lock):                         # 사용자가 열어 둔 파일은 덮어쓰지 않음
    sys.exit(f"멈춤: {os.path.basename(DST)} 가 열려 있음 (잠금 파일). 닫은 뒤 다시 실행")
p = Presentation(SRC)
s1 = p.slides[0]
old = [sh for sh in s1.shapes if sh.shape_type == 13]
assert len(old) == 1, [sh.name for sh in old]
old = old[0]
cx, cy = old.left + old.width / 2, old.top + old.height / 2
iw, ih = Image.open(IMG).size
H = Inches(5.0); Wd = int(H * iw / ih)
pic = s1.shapes.add_picture(IMG, int(cx - Wd / 2), int(cy - H / 2), Wd, H)
pic.name = "표지_로봇"
pic._element.xpath(".//p:cNvPr")[0].set("descr", "Kumoh Gas Hound 렌더")
old._element.addprevious(pic._element)            # 원래 그림 자리 (겹침 순서) 그대로
old._element.getparent().remove(old._element)
used = set(s1._element.xpath("//@*[namespace-uri()='http://schemas.openxmlformats.org/officeDocument/2006/relationships']"))
for rid, rel in list(s1.part.rels.items()):
    if rid not in used and rel.reltype.endswith("/image"): s1.part.drop_rel(rid)
p.save(DST)
print("저장:", DST, f"그림 {Emu(pic.left).inches:.2f},{Emu(pic.top).inches:.2f} {Emu(pic.width).inches:.2f}x{Emu(pic.height).inches:.2f}")
