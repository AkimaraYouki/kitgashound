"""박수호 20–29쪽 대본 PDF: 쪽마다 슬라이드 그림 + 대본 + 질문 대비.
사용: python3 make_script_pdf.py 덱.pptx 초안N 작업폴더
작업폴더에 20–29쪽만 남긴 pptx 를 렌더해 그림으로 쓰고, ~/Desktop/텀프로젝트_최종발표/박수호_대본_초안N.pdf 로 저장 (chrome --print-to-pdf)."""
import base64, glob, html, os, re, subprocess, sys
from pptx import Presentation

deck, label, work = sys.argv[1], sys.argv[2], sys.argv[3]
SOFFICE = "/home/parksuho/.claude/skills/synced/9209dccb-3ec1-4786-9c07-8779ab301558_62f11cdc-622b-4b9f-aba1-6a742d3db39b/pptx/scripts/office/soffice.py"
OUT = os.path.expanduser(f"~/Desktop/텀프로젝트_최종발표/박수호_대본_{label}.pdf")
A, B = 20, 29
sub = os.path.join(work, "my_sub.pptx")
p = Presentation(deck)
lst = p.slides._sldIdLst
for k, el in enumerate(list(lst), 1):
    if not A <= k <= B:
        lst.remove(el)
p.save(sub)
for f in glob.glob(os.path.join(work, "my_sub*.png")) + [os.path.join(work, "my_sub.pdf")]:
    if os.path.exists(f):
        os.remove(f)
subprocess.run(["python3", SOFFICE, "--headless", "--convert-to", "pdf", "--outdir", work, sub], check=True,
               capture_output=True, timeout=300)
subprocess.run(["pdftoppm", "-r", "60", "-png", os.path.join(work, "my_sub.pdf"), os.path.join(work, "my_sub")], check=True)
imgs = sorted(glob.glob(os.path.join(work, "my_sub-*.png")))
assert len(imgs) == B - A + 1, imgs

full = Presentation(deck)
rows, tot = [], 0
for i, k in enumerate(range(A, B + 1)):
    s = full.slides[k - 1]
    t = next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "").strip() or "제어 파트 구분"
    lines = [l for l in s.notes_slide.notes_text_frame.text.split("\n") if l.strip() and not l.startswith("[발표자")]
    sec = int(re.search(r"\[(\d+)초\]", lines[0]).group(1))
    tot += sec
    body = [l for l in lines[1:] if not l.startswith("(질문이 나오면)")]
    qa = [l.replace("(질문이 나오면) ", "") for l in lines[1:] if l.startswith("(질문이 나오면)")]
    img = base64.b64encode(open(imgs[i], "rb").read()).decode()
    rows.append(f'<div class="s"><img src="data:image/png;base64,{img}"><div><h2>{k}쪽  {html.escape(t)} <span>{sec}초</span></h2>'
                + "".join(f"<p>{html.escape(b)}</p>" for b in body)
                + "".join(f'<p class="q">질문 대비: {html.escape(q)}</p>' for q in qa) + "</div></div>")
doc = f"""<html><head><meta charset="utf-8"><style>
body{{font-family:'Noto Sans CJK KR','Noto Sans CJK JP',sans-serif;margin:14mm;color:#262626}}
h1{{color:#3D5888;font-size:20pt;margin:0 0 4mm}} .m{{color:#7F7F7F;font-size:10pt;margin-bottom:6mm}}
.s{{display:flex;gap:6mm;margin-bottom:6mm;page-break-inside:avoid;border-top:1px solid #ddd;padding-top:4mm}}
.s img{{width:72mm;height:auto;border:1px solid #ccc}} h2{{font-size:12.5pt;color:#3D5888;margin:0 0 2mm}}
h2 span{{color:#C55A11;font-size:11pt}} p{{font-size:12.5pt;line-height:1.6;margin:0 0 2mm}} .q{{font-size:10pt;color:#7F7F7F}}
</style></head><body><h1>박수호 발표 대본  {A}–{B}쪽</h1>
<div class="m">{label} 기준, 합계 {tot // 60}분 {tot % 60}초 (초당 5.6 음절). {B}쪽 끝에서 이민우로 넘김.</div>{''.join(rows)}</body></html>"""
hp = os.path.join(work, "script.html")
open(hp, "w", encoding="utf-8").write(doc)
subprocess.run(["google-chrome", "--headless", "--disable-gpu", "--no-sandbox", f"--print-to-pdf={OUT}",
                "--no-pdf-header-footer", hp], check=True, capture_output=True, timeout=120)
print(OUT, f"{tot // 60}분 {tot % 60}초")
