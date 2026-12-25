"""박수호 대본 큰 글씨 PDF: 쪽마다 한 장, 슬라이드 그림 + 말할 문장 (한 문장 한 줄) + 질문 대비.
대본은 script_suho_v32.py (노트를 말하기 좋게 다듬은 판), 그림은 덱에서 렌더.
사용: python3 make_script_big.py 덱.pptx 초안N 작업폴더"""
import base64, glob, html, os, re, subprocess, sys
from pptx import Presentation
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from script_suho_v32 import SCRIPT

deck, label, work = sys.argv[1:4]
A, B = min(SCRIPT), max(SCRIPT)
OUT = os.path.expanduser(f"~/Desktop/텀프로젝트_최종발표/박수호_대본_{label}_큰글씨.pdf")
SOFFICE = "/home/parksuho/.claude/skills/synced/9209dccb-3ec1-4786-9c07-8779ab301558_62f11cdc-622b-4b9f-aba1-6a742d3db39b/pptx/scripts/office/soffice.py"
sec = lambda s: round((len(re.findall(r"[가-힣]", s)) + 1.5 * len(re.findall(r"[0-9A-Za-z]+", s))) / 5.6)

p = Presentation(deck)
titles = {k: (next((sh.text_frame.text for sh in p.slides[k - 1].shapes if sh.has_text_frame and sh.name == "TextBox 19"), "").strip()
              or "제어 파트 표지").replace("\n", " ") for k in range(A, B + 1)}
lst = p.slides._sldIdLst
for i, el in enumerate(list(lst), 1):
    if not A <= i <= B:
        lst.remove(el)
sub = os.path.join(work, "big_sub.pptx")
p.save(sub)
for f in glob.glob(os.path.join(work, "big_sub*.png")) + [os.path.join(work, "big_sub.pdf")]:
    if os.path.exists(f):
        os.remove(f)
subprocess.run(["python3", SOFFICE, "--headless", "--convert-to", "pdf", "--outdir", work, sub], check=True, capture_output=True, timeout=300)
subprocess.run(["pdftoppm", "-r", "80", "-png", os.path.join(work, "big_sub.pdf"), os.path.join(work, "big_sub")], check=True)
imgs = sorted(glob.glob(os.path.join(work, "big_sub-*.png")))
assert len(imgs) == B - A + 1, imgs

tot = sum(sec(" ".join(SCRIPT[k][0])) for k in SCRIPT)
pages = []
for i, k in enumerate(range(A, B + 1)):
    body, qa = SCRIPT[k]
    s = sec(" ".join(body))
    img = base64.b64encode(open(imgs[i], "rb").read()).decode()
    head = (f'<div class="top"><img src="data:image/png;base64,{img}"><div class="hd"><div class="no">{k}<small>쪽</small></div>'
            f'<div class="tt">{html.escape(titles[k])}</div><div class="sc">약 {s}초</div></div></div>')
    if k == A:
        head = f'<div class="cv">박수호 발표 대본 {A}–{B}쪽 ({label}), 말하는 시간 약 {tot // 60}분 {tot % 60}초</div>' + head
    txt = "".join(f"<p>{html.escape(b)}</p>" for b in body)
    q = ("<div class='qa'><h3>질문이 나오면</h3>" + "".join(f"<p>{html.escape(x)}</p>" for x in qa) + "</div>") if qa else ""
    pages.append(f'<section>{head}<div class="body">{txt}</div>{q}</section>')

doc = f"""<html><head><meta charset="utf-8"><style>
@page {{ size: A4; margin: 14mm 15mm 14mm 15mm; }}
body {{ font-family: 'Noto Sans CJK KR', 'Noto Sans CJK JP', sans-serif; color: #1f1f1f; margin: 0; }}
section {{ page-break-after: always; }}
section:last-child {{ page-break-after: auto; }}
.cv {{ font-size: 11pt; color: #7f7f7f; margin-bottom: 4mm; }}
.top {{ display: flex; gap: 6mm; align-items: flex-start; padding-bottom: 4mm; border-bottom: 2px solid #3D5888; margin-bottom: 6mm; }}
.top img {{ width: 92mm; border: 1px solid #c8c8c8; }}
.hd {{ flex: 1; }}
.no {{ font-size: 40pt; font-weight: 700; color: #3D5888; line-height: 1; }}
.no small {{ font-size: 16pt; margin-left: 1mm; }}
.tt {{ font-size: 14pt; font-weight: 700; color: #3D5888; margin-top: 3mm; line-height: 1.35; }}
.sc {{ font-size: 14pt; color: #C55A11; font-weight: 700; margin-top: 3mm; }}
.body p {{ font-size: 20pt; line-height: 1.6; margin: 0 0 4.5mm; }}
.qa {{ margin-top: 7mm; padding-top: 3mm; border-top: 1px dashed #b0b0b0; }}
.qa h3 {{ font-size: 11.5pt; color: #7f7f7f; margin: 0 0 2mm; }}
.qa p {{ font-size: 11.5pt; line-height: 1.55; color: #555; margin: 0 0 2mm; }}
</style></head><body>{''.join(pages)}</body></html>"""
hp = os.path.join(work, "script_big.html")
open(hp, "w", encoding="utf-8").write(doc)
subprocess.run(["google-chrome", "--headless", "--disable-gpu", "--no-sandbox", f"--print-to-pdf={OUT}", "--no-pdf-header-footer", hp],
               check=True, capture_output=True, timeout=120)
print(OUT, f"{tot // 60}분 {tot % 60}초")
