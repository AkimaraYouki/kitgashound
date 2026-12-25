"""발표자_배분.md 만들기: 덱의 노트 [N초] 를 발표자별로 더해 쪽마다 표로.
사용: python3 gen_speakers.py 덱.pptx 초안이름   (예: python3 gen_speakers.py ../모빌리티기초설계2_최종발표_초안20.pptx 초안20)"""
import os, re, sys
from pptx import Presentation

SRC, NAME = sys.argv[1], sys.argv[2]
OUT = os.path.expanduser("~/Desktop/텀프로젝트_최종발표/발표자_배분.md")
SPK = {1: ("박다원", "1–19쪽 : 1. 프로젝트 소개, 2. 메카트로닉스"),
       20: ("박수호", "20–29쪽 : 3. 제어 앞부분 (코스 FSM, ① 주행 = 벽 거리 PID 와 4족 보행, ② 장애물 통과)"),
       30: ("이민우", "30–42쪽 : 3. 제어 뒷부분 (③ 가스 점검과 앱, Arduino 구현, Fail safe), 4. 시행착오, 평가 요건, 코스 시연")}
LAST = 42                                           # 43쪽 '뺀거' 는 발표하지 않음

p = Presentation(SRC)
out = [f"# 발표자 배분 ({NAME} 기준)", "",
       "발표 12 분 + 코스 시연 3 분. 시간은 노트 글자 수를 초당 5.6 음절로 나눈 값이고, 영상이 있는 쪽은 영상 길이 이상으로 잡았습니다.",
       "실제로는 쉬는 시간과 화면 전환으로 15–20 % 늘어나서 합계 약 12 분이 됩니다.", ""]
cur, rows, tot = None, {}, {}
for i, s in enumerate(p.slides, 1):
    if i > LAST: break
    if i in SPK: cur = i
    sec = int(re.search(r"\[(\d+)초\]", s.notes_slide.notes_text_frame.text).group(1))
    t = next((sh.text_frame.text for sh in s.shapes if sh.has_text_frame and sh.name == "TextBox 19"), "").strip() or "(구분 쪽)"
    rows.setdefault(cur, []).append(f"| {i} | {t} | {sec} |"); tot[cur] = tot.get(cur, 0) + sec
for k, (name, rng) in SPK.items():
    out += [f"## {name} : {tot[k] // 60}분 {tot[k] % 60}초", "", rng, "", "| 쪽 | 제목 | 초 |", "|---|---|---|"] + rows[k] + [""]
T = sum(tot.values()); out.append(f"합계 {T // 60}분 {T % 60}초 (43쪽 '뺀거' 는 발표하지 않음).")
open(OUT, "w", encoding="utf-8").write("\n".join(out) + "\n")
for k, (name, _) in SPK.items(): print(f"  {name} {tot[k] // 60}분 {tot[k] % 60}초")
print(f"  합계 {T // 60}분 {T % 60}초 → {OUT}")
