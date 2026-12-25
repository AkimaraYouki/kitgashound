"""배선도 (Cirkit Designer 처럼 부품 그림 + 색 전선). 핀은 제출 펌웨어 quad_patrol.ino 기준.
  python3 make_wiring.py → fig/wiring_cirkit.png

  펌웨어에서 확인한 핀
  - 초음파 F / FL / FR / L / R : TRIG 47 / 51 / 43 / 35 / 39, ECHO 49 / 53 / 45 / 37 / 41  (US_TRIG, US_ECHO)
  - MQ-2 AO → A0, A1 (MQ_PIN)
  - 리밋 스위치 입력 A2, A3 (SW_PIN, INPUT_PULLUP, 눌림 = LOW)
      실제로는 스위치 1 개 (왼쪽 앞 정강이) 의 COM 선을 두 갈래로 나눠 A2 · A3 둘 다에 연결, NO → GND
  - I2C SDA 20, SCL 21 : PCA9685 0x40, MPU6050 0x68
  - PCA9685 ch0–7 서보 (chn[i] = i : 0 fhl 1 fkl 2 fhr 3 fkr 4 thl 5 tkl 6 thr 7 tkr)
  - PCA9685 → L298N : W_EN {8, 13}, W_IN1 {9, 12}, W_IN2 {10, 11}  (0 = 왼쪽 바퀴, 1 = 오른쪽 바퀴)
  - HC-06 Serial3 9600 : TX3 14, RX3 15
  - 보정 점퍼 PCA ch15 → D8 (CAL_CH, CAL_PIN, cal 명령 때만)
  전원 (사용자 설명, 펌웨어에는 없음)
  - 18650 3 개 직렬. 2 개째에서 탭 7.2 V → 서보 V+ · 메가, 3 개 끝 11.1 V → L298N, GND 공통
"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import FancyBboxPatch, Circle, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fig", "wiring_cirkit.png")
for nm in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
    if nm in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams["font.family"] = nm
        break
NAVY, ORANGE = "#3D5888", "#C55A11"
C = dict(vcc="#E53935", gnd="#212121", b72="#F4511E", b111="#8E0000", sda="#2E7D32", scl="#E6A100", tx="#7B1FA2",
         rx="#1565C0", trig="#EF6C00", echo="#0097A7", ao="#8E24AA", sw="#00897B", en="#D81B60", inn="#6D4C41",
         cal="#FF8F00")
W, H = 160, 90
fig = plt.figure(figsize=(16, 9))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")
ax.add_patch(Rectangle((0, 0), W, H, color="#FAFBFC", zorder=0))
for x in range(0, W + 1, 2):
    ax.plot([x, x], [0, H], color="#E8EBEF", lw=0.5, zorder=0)
for y in range(0, H + 1, 2):
    ax.plot([0, W], [y, y], color="#E8EBEF", lw=0.5, zorder=0)

P = {}
PL = 6.0  # 핀 이름 글자 크기


def board(x, y, w, h, color, r=0.8, holes=True, z=2):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}",
                                fc=color, ec="#00000060", lw=1.2, zorder=z))
    if holes:
        for hx, hy in ((x + 1.1, y + 1.1), (x + w - 1.1, y + 1.1), (x + 1.1, y + h - 1.1), (x + w - 1.1, y + h - 1.1)):
            ax.add_patch(Circle((hx, hy), 0.45, fc="#FAFBFC", ec="#00000040", lw=0.6, zorder=z + 0.1))


def txt(x, y, s, size=PL, color="white", ha="center", va="center", bold=False, rot=0, z=9):
    ax.text(x, y, s, fontsize=size, color=color, ha=ha, va=va, fontweight="bold" if bold else "normal",
            rotation=rot, zorder=z)


def pin(key, x, y, label=None, side=None, used=True, lc="white", size=PL):
    ax.add_patch(Rectangle((x - 0.42, y - 0.42), 0.84, 0.84, fc="#2B2B2B", ec="#111", lw=0.4, zorder=4))
    ax.add_patch(Circle((x, y), 0.22, fc="#E0B84A" if used else "#7A6A35", zorder=4.5))
    if key:
        P[key] = (x, y)
    if label:
        dx, dy, ha, va, rot = {"below": (0, -0.75, "center", "top", 90), "above": (0, 0.75, "center", "bottom", 90),
                               "left": (-0.75, 0, "right", "center", 0), "right": (0.75, 0, "left", "center", 0)}[side]
        txt(x + dx, y + dy, label, size=size, color=lc, ha=ha, va=va, rot=rot)


def wire(pts, color, lw=2.0, z=7, dots=True, ls="-"):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color="#FFFFFF", lw=lw + 1.6, solid_joinstyle="round", solid_capstyle="round", zorder=z - 0.1)
    ax.plot(xs, ys, color=color, lw=lw, solid_joinstyle="round", solid_capstyle="round", zorder=z, ls=ls)
    if dots:
        for p in (pts[0], pts[-1]):
            ax.add_patch(Circle(p, 0.36, fc=color, ec="white", lw=0.6, zorder=z + 0.2))


def ribbon(pts, z=7):
    """서보선 3 가닥 (갈색 GND, 빨강 V+, 주황 신호). 직각 경로라 점을 (d, d) 만큼 밀면 나란해짐."""
    for d, col in ((-0.24, "#6D4C41"), (0.0, "#E53935"), (0.24, "#FB8C00")):
        wire([(x + d, y + d) for x, y in pts], col, lw=1.1, z=z, dots=False)


def dot(p, color):
    ax.add_patch(Circle(p, 0.5, fc=color, ec="white", lw=0.8, zorder=8.5))


def title(x, y, s, ha="center", size=10.5):
    txt(x, y, s, size=size, color=NAVY, ha=ha, bold=True)


def sub(x, y, s, ha="center", size=8.0):
    txt(x, y, s, size=size, color=ORANGE, ha=ha)


# ================================================================ Arduino Mega 2560
MX0, MY0, MX1, MY1 = 48, 27, 104, 59
board(MX0, MY0, MX1 - MX0, MY1 - MY0, "#00838F", r=1.2)
ax.add_patch(Rectangle((MX0 - 2.2, 48.5), 6.5, 6, fc="#BDBDBD", ec="#757575", lw=1, zorder=3))
txt(MX0 + 1.0, 51.5, "USB", size=6.5, color="#424242")
ax.add_patch(Rectangle((MX0 - 1.6, 31.5), 6, 4.6, fc="#263238", ec="#000", lw=1, zorder=3))
txt(MX0 + 1.4, 33.8, "DC", size=6.5)
ax.add_patch(Rectangle((66, 37.5), 9, 9, fc="#263238", ec="#000", lw=0.8, zorder=3))
txt(70.5, 42, "ATmega\n2560", size=6.5)
txt(79, 46.0, "Arduino", size=17, bold=True, ha="left")
txt(79, 41.6, "MEGA 2560", size=12.5, bold=True, ha="left")
top = ["SCL", "SDA", "AREF", "GND", "13", "12", "11", "10", "9", "8", None, "7", "6", "5", "4", "3", "2", "1", "0", None,
       "14", "15", "16", "17", "18", "19", "20", "21"]
x = 55.0
for lab in top:
    if lab is None:
        x += 0.9
        continue
    pin("D" + lab, x, 57.6, lab, "below", used=lab in ("8", "14", "15", "20", "21"), size=5.6)
    x += 1.45
txt(P["D14"][0] + 0.7, 52.4, "TX3 RX3", size=5.6, color="#B2EBF2")
txt(P["D20"][0] + 0.7, 52.4, "SDA SCL", size=5.6, color="#B2EBF2")
for r in range(16):
    y = 54.9 - r * 1.55
    pin(f"D{22 + 2 * r}", 100.2, y, str(22 + 2 * r), "left", used=False, size=5.4)
    pin(f"D{23 + 2 * r}", 101.8, y, None, used=35 <= 23 + 2 * r <= 53)
pin(None, 100.2, 56.5, "5V", "left", used=False, size=5.4); pin(None, 101.8, 56.5, None, used=False)
pin(None, 100.2, 29.9, "GND", "left", used=False, size=5.4); pin(None, 101.8, 29.9, None, used=False)
bot = ["IOREF", "RESET", "3.3V", "5V", "GND", "GND", "VIN", None, "A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", None,
       "A8", "A9", "A10", "A11", "A12", "A13", "A14", "A15"]
x = 57.0
for lab in bot:
    if lab is None:
        x += 1.2
        continue
    key = "B" + lab
    if key in P:
        key += "2"
    pin(key, x, 28.4, lab, "above", used=lab in ("5V", "GND", "VIN", "A0", "A1", "A2", "A3") and key != "BGND2", size=5.6)
    x += 1.45
txt(61.5, 35.0, "POWER", size=6, color="#B2EBF2")
txt(80.0, 35.0, "ANALOG IN", size=6, color="#B2EBF2")
txt(94.0, 43.0, "DIGITAL\n22–53\n(오른 열 = 홀수)", size=5.8, color="#B2EBF2")

# ================================================================ 5V · GND 줄 (브레드보드 전원 줄): 왼쪽 세로, 아래 가로, 오른쪽 세로
STRIP = "#F3EEDF"
ax.add_patch(Rectangle((19.6, 20.0), 90.2, 3.4, fc=STRIP, ec="#CFC6AE", lw=0.8, zorder=1.5))
ax.add_patch(Rectangle((19.6, 20.0), 2.8, 69.0, fc=STRIP, ec="#CFC6AE", lw=0.8, zorder=1.5))
ax.add_patch(Rectangle((106.6, 20.0), 3.2, 42.4, fc=STRIP, ec="#CFC6AE", lw=0.8, zorder=1.5))
V5, VG = 21.0, 22.5  # 아래 가로 줄 y
L5, LG = 20.3, 21.7  # 왼쪽 세로 줄 x
R5, RG = 109.0, 107.4  # 오른쪽 세로 줄 x
ax.plot([L5, L5, R5, R5], [88.6, V5, V5, 61.8], color=C["vcc"], lw=1.3, zorder=1.7)
ax.plot([LG, LG, RG, RG], [88.6, VG, VG, 61.8], color="#1E5BB8", lw=1.3, zorder=1.7)
txt(L5, 89.4, "+", size=8, color=C["vcc"], bold=True); txt(LG, 89.4, "−", size=8, color="#1E5BB8", bold=True)
wire([P["B5V"], (P["B5V"][0], V5)], C["vcc"])
wire([P["BGND"], (P["BGND"][0], VG)], C["gnd"])

# ================================================================ HC-SR04 × 5 (오른쪽)
order = [("L", "왼 L", 35, 37), ("R", "오른 R", 39, 41), ("FR", "앞오른 FR", 43, 45), ("F", "앞 F", 47, 49), ("FL", "앞왼 FL", 51, 53)]
XV = {("L", "t"): 102.7, ("L", "e"): 103.3, ("R", "t"): 103.9, ("R", "e"): 104.5, ("FR", "t"): 105.1, ("FR", "e"): 105.7,
      ("F", "t"): 103.9, ("F", "e"): 104.5, ("FL", "t"): 103.3, ("FL", "e"): 102.7}
for i, (k, name, tg, ec) in enumerate(order):
    y0 = 55.0 - i * 7.5
    board(115, y0, 20, 6.4, "#1565C0", holes=False, r=0.5)
    for cx in (123.0, 130.6):
        ax.add_patch(Circle((cx, y0 + 3.2), 2.65, fc="#CFD8DC", ec="#78909C", lw=1.2, zorder=3))
        ax.add_patch(Circle((cx, y0 + 3.2), 1.9, fc="#90A4AE", ec="#607D8B", lw=0.6, zorder=3.1))
        for gy in (-0.9, 0, 0.9):
            ax.plot([cx - 1.4, cx + 1.4], [y0 + 3.2 + gy] * 2, color="#78909C", lw=0.4, zorder=3.2)
    txt(126.8, y0 + 0.5, "HC-SR04", size=5.2, color="#BBDEFB")
    for j, (lab, s) in enumerate([("VCC", "v"), ("Trig", "t"), ("Echo", "e"), ("GND", "g")]):
        pin(f"US{k}_{s}", 116.0, y0 + 5.4 - j * 1.45, lab, "right", size=5.4)
    title(136.4, y0 + 4.3, name, ha="left", size=9.5)
    sub(136.4, y0 + 2.1, f"TRIG {tg} · ECHO {ec}", ha="left", size=7.5)
    for s, pn, col in (("t", tg, "trig"), ("e", ec, "echo")):
        hp, mp, xv = P[f"D{pn}"], P[f"US{k}_{s}"], XV[(k, s)]
        wire([hp, (xv, hp[1]), (xv, mp[1]), mp], C[col], lw=1.6)
    wire([P[f"US{k}_v"], (R5, P[f"US{k}_v"][1])], C["vcc"], lw=1.4)
    wire([P[f"US{k}_g"], (RG, P[f"US{k}_g"][1])], C["gnd"], lw=1.4)
title(125.0, 62.9, "초음파 HC-SR04 × 5")

# ================================================================ PCA9685 (세로)
PX0, PY0, PW, PH = 33.0, 64.6, 13.0, 24.6
board(PX0, PY0, PW, PH, "#1E3A8A", r=0.7)
ax.add_patch(Rectangle((36.2, 78.5), 4.6, 4.6, fc="#111", zorder=3))
txt(38.5, 80.8, "PCA\n9685", size=6)
txt(38.5, 75.8, "16-Ch\nPWM", size=5.8, color="#C5CAE9")
txt(38.0, 86.6, "0x40", size=7, color="#C5CAE9", bold=True)
for j, lab in enumerate(["GND", "VCC", "SDA", "SCL", "OE"]):  # 아래 변 제어 헤더
    pin(f"PCA_{lab}", 34.2 + j * 1.4, PY0 + 0.9, lab, "above", used=lab != "OE", size=5.4)
ax.add_patch(Rectangle((PX0 - 0.3, 69.4), 2.2, 3.8, fc="#1976D2", ec="#0D47A1", zorder=3))  # 서보 전원 단자대
pin("PCA_TB+", PX0 + 0.6, 72.4, None); pin("PCA_TB-", PX0 + 0.6, 70.3, None)
txt(PX0 + 2.3, 72.4, "V+", size=5.6, ha="left"); txt(PX0 + 2.3, 70.3, "−", size=6.5, ha="left")
for ch in range(16):
    y = 87.6 - ch * 1.45
    for dx, s in ((-2.6, "G"), (-1.6, "V"), (-0.6, "P")):
        pin(f"CH{ch}" if s == "P" else None, PX0 + PW + dx, y, None, used=ch < 14 or ch == 15)
    txt(PX0 + PW - 3.5, y, str(ch), size=5.2, ha="right")

# ================================================================ 서보 MG996R × 8 (2 줄)
names = ["앞왼 고관절", "앞왼 무릎", "앞오른 고관절", "앞오른 무릎", "뒤왼 고관절", "뒤왼 무릎", "뒤오른 고관절", "뒤오른 무릎"]
XD = [55.6, 54.85, 54.1, 53.35, 52.6, 51.85, 51.1, 50.35]
LANE = [81.4, 80.65, 79.9, 79.15, 71.6, 70.85, 70.1, 69.35]
for i in range(8):
    col, row = i % 4, i // 4
    sx, sy = 58.0 + col * 10.6, (82.6 if row == 0 else 72.8)
    ax.add_patch(Rectangle((sx - 0.8, sy + 1.5), 10.0, 1.9, fc="#1C1C1C", ec="#000", lw=0.6, zorder=2))
    board(sx, sy, 8.4, 4.9, "#1C1C1C", r=0.4, holes=False)
    ax.add_patch(Circle((sx + 6.2, sy + 2.45), 1.45, fc="#F5F5F5", ec="#9E9E9E", lw=0.8, zorder=3))
    ax.add_patch(Circle((sx + 6.2, sy + 2.45), 0.45, fc="#BDBDBD", zorder=3.1))
    txt(sx + 2.6, sy + 3.4, "MG996R", size=5.0, color="#BDBDBD")
    txt(sx + 2.6, sy + 1.6, f"ch{i}", size=7.0, color="#FFCC80", bold=True)
    txt(sx + 4.2, sy + 5.7 if row == 0 else sy - 2.75, names[i], size=7.2, color=NAVY)
    p = P[f"CH{i}"]
    ent = sx + 1.4
    ribbon([p, (XD[i], p[1]), (XD[i], LANE[i]), (ent, LANE[i]), (ent, sy)])
title(79.0, 89.1, "서보 MG996R × 8  ·  PCA9685 (0x40) ch0–7", size=10)

# ================================================================ L298N + TT 모터 × 4 (오른쪽 위)
LX0, LY0 = 104.0, 67.5
board(LX0, LY0, 15.5, 17.5, "#C62828", r=0.7)
ax.add_patch(Rectangle((LX0 + 5.2, LY0 + 7.0), 6.4, 6.4, fc="#111", ec="#000", zorder=3))
for k in range(6):
    ax.plot([LX0 + 5.7 + k * 1.08] * 2, [LY0 + 13.6, LY0 + 16.3], color="#9E9E9E", lw=1.8, zorder=3)
txt(LX0 + 8.4, LY0 + 10.2, "L298N", size=7.5, bold=True)
ins = [("ENA", 8, "en"), ("IN1", 9, "inn"), ("IN2", 10, "inn"), ("IN3", 12, "inn"), ("IN4", 11, "inn"), ("ENB", 13, "en")]
for j, (lab, ch, _) in enumerate(ins):
    pin(f"L_{lab}", LX0 + 1.0, LY0 + 10.6 - j * 1.45, lab, "right", size=5.4)
for j, lab in enumerate(["12V", "GND", "5V"]):
    pin(f"L_{lab}", LX0 + 4.0 + j * 2.2, LY0 + 0.9, None, used=lab != "5V")
    txt(LX0 + 4.0 + j * 2.2, LY0 + 2.2, lab, size=5.2)
for lab, yy in (("OUT1", 83.0), ("OUT2", 81.5), ("OUT3", 76.0), ("OUT4", 74.5)):
    pin(f"L_{lab}", LX0 + 14.5, yy, lab, "left", size=5.2)
title(LX0 + 7.8, 86.3, "L298N 바퀴 드라이버", size=10)
for k, (lab, ch, cc) in enumerate(ins):
    p0, pl = P[f"CH{ch}"], P[f"L_{lab}"]
    xa = 49.5 - (ch - 8) * 0.5
    ylane = 68.2 - (ch - 8) * 0.44
    xt = 100.9 + k * 0.45
    wire([p0, (xa, p0[1]), (xa, ylane), (xt, ylane), (xt, pl[1]), pl], C[cc], lw=1.5)
sub(75.5, 65.6, "PCA ch8 · 9 · 10 → ENA · IN1 · IN2 (왼 바퀴)     ch13 · 12 · 11 → ENB · IN3 · IN4 (오른 바퀴)", size=7.2)
mot = [("왼 앞", 125.5, 79.0), ("왼 뒤", 142.5, 79.0), ("오른 앞", 125.5, 68.6), ("오른 뒤", 142.5, 68.6)]
for j, (nm, mx, my) in enumerate(mot):
    board(mx, my, 9.0, 5.0, "#FBC02D", r=0.5, holes=False)
    ax.add_patch(Rectangle((mx + 9.0, my + 1.6), 1.6, 1.8, fc="#ECEFF1", ec="#90A4AE", zorder=2))
    txt(mx + 4.8, my + 2.5, "TT", size=7.5, color="#5D4037", bold=True)
    txt(mx + 4.8, my - 0.95, nm, size=7.2, color=NAVY)
    pin(f"M{j}a", mx + 0.35, my + 3.6, None); pin(f"M{j}b", mx + 0.35, my + 1.4, None)
o = {k: P[f"L_OUT{k}"] for k in (1, 2, 3, 4)}
m = {k: P[k] for k in ("M0a", "M0b", "M1a", "M1b", "M2a", "M2b", "M3a", "M3b")}
R_, B_ = "#E53935", "#212121"
wire([o[1], (122.6, o[1][1]), (122.6, m["M0a"][1]), m["M0a"]], R_, lw=1.6)
wire([(122.6, o[1][1]), (122.6, 87.4), (140.2, 87.4), (140.2, m["M1a"][1]), m["M1a"]], R_, lw=1.4)
wire([o[2], (123.4, o[2][1]), (123.4, m["M0b"][1]), m["M0b"]], B_, lw=1.6)
wire([(123.4, m["M0b"][1]), (123.4, 77.6), (141.0, 77.6), (141.0, m["M1b"][1]), m["M1b"]], B_, lw=1.4)
wire([o[3], (123.4, o[3][1]), (123.4, m["M2a"][1]), m["M2a"]], R_, lw=1.6)
wire([(123.4, 75.4), (140.2, 75.4), (140.2, m["M3a"][1]), m["M3a"]], R_, lw=1.4)
wire([o[4], (122.6, o[4][1]), (122.6, m["M2b"][1]), m["M2b"]], B_, lw=1.6)
wire([(122.6, m["M2b"][1]), (122.6, 67.2), (141.0, 67.2), (141.0, m["M3b"][1]), m["M3b"]], B_, lw=1.4)
for pnt, c in (((122.6, o[1][1]), R_), ((123.4, m["M0b"][1]), B_), ((123.4, 75.4), R_), ((122.6, m["M2b"][1]), B_)):
    dot(pnt, c)
title(141.5, 88.9, "TT 모터 × 4 (왼 2 · 오른 2 병렬)", size=10)

# ================================================================ MPU6050 (왼쪽 위), HC-06
board(3, 77.0, 14, 9.6, "#1565C0", r=0.5)
ax.add_patch(Rectangle((6.5, 79.8), 4.0, 4.0, fc="#111", zorder=3))
txt(8.5, 78.4, "GY-521", size=5.2, color="#BBDEFB")
for j, lab in enumerate(["VCC", "GND", "SCL", "SDA", "XDA", "XCL", "AD0", "INT"]):
    pin(f"MPU_{lab}", 16.1, 85.6 - j * 1.17, lab, "left", used=lab in ("VCC", "GND", "SCL", "SDA"), size=5.0)
title(10.0, 88.4, "MPU6050 (0x68)")
board(3, 63.0, 14, 9.6, "#0D47A1", r=0.5)
ax.add_patch(Rectangle((4.4, 65.3), 6.0, 4.6, fc="#1E88E5", ec="#90CAF9", lw=0.6, zorder=3))
txt(7.4, 67.6, "BT", size=6.5)
for j, lab in enumerate(["VCC", "GND", "TXD", "RXD"]):
    pin(f"BT_{lab}", 16.1, 71.0 - j * 1.5, lab, "left", size=5.4)
title(10.0, 74.3, "HC-06 (Serial3 9600)")
for key, col in (("MPU_VCC", "vcc"), ("MPU_GND", "gnd"), ("BT_VCC", "vcc"), ("BT_GND", "gnd")):
    pp = P[key]
    wire([pp, ((L5 if col == "vcc" else LG), pp[1])], C[col], lw=1.4)
sda_y, scl_y, tx_y, rx_y, cal_y = 62.6, 63.4, 61.8, 61.0, 60.2
wire([P["MPU_SDA"], (24.8, P["MPU_SDA"][1]), (24.8, sda_y), (P["D20"][0], sda_y), P["D20"]], C["sda"], lw=1.9)
wire([P["MPU_SCL"], (25.6, P["MPU_SCL"][1]), (25.6, scl_y), (P["D21"][0], scl_y), P["D21"]], C["scl"], lw=1.9)
wire([P["PCA_SDA"], (P["PCA_SDA"][0], sda_y)], C["sda"], lw=1.9); dot((P["PCA_SDA"][0], sda_y), C["sda"])
wire([P["PCA_SCL"], (P["PCA_SCL"][0], scl_y)], C["scl"], lw=1.9); dot((P["PCA_SCL"][0], scl_y), C["scl"])
wire([P["BT_TXD"], (24.0, P["BT_TXD"][1]), (24.0, tx_y), (P["D15"][0], tx_y), P["D15"]], C["rx"], lw=1.9)
wire([P["BT_RXD"], (23.2, P["BT_RXD"][1]), (23.2, rx_y), (P["D14"][0], rx_y), P["D14"]], C["tx"], lw=1.9)
wire([P["PCA_VCC"], (P["PCA_VCC"][0], V5)], C["vcc"], lw=1.4); dot((P["PCA_VCC"][0], V5), C["vcc"])
wire([P["PCA_GND"], (P["PCA_GND"][0], VG)], C["gnd"], lw=1.4); dot((P["PCA_GND"][0], VG), C["gnd"])
c15 = P["CH15"]
wire([c15, (46.6, c15[1]), (46.6, cal_y), (P["D8"][0], cal_y), P["D8"]], C["cal"], lw=1.5, ls=(0, (3, 2)))
sub(P["D8"][0] - 0.6, 59.45, "보정 점퍼 ch15 → D8 (cal 때만)", ha="right", size=6.8)

# ================================================================ MQ-2 × 2 (왼쪽 가운데), 리밋 스위치 1 개 (왼쪽 아래)
for i in range(2):
    qx, qy = 3.0, 46.5 - i * 14.0
    board(qx, qy, 14, 10.0, "#1565C0", r=0.5)
    ax.add_patch(Circle((qx + 6.3, qy + 5.0), 3.5, fc="#B0BEC5", ec="#607D8B", lw=1.2, zorder=3))
    ax.add_patch(Circle((qx + 6.3, qy + 5.0), 2.6, fc="#ECEFF1", ec="#90A4AE", lw=0.6, zorder=3.1, hatch="////"))
    txt(qx + 6.3, qy + 5.0, "MQ-2", size=6.5, color="#37474F", bold=True)
    for j, lab in enumerate(["VCC", "GND", "DO", "AO"]):
        pin(f"MQ{i}_{lab}", 16.1, qy + 8.2 - j * 1.6, lab, "left", used=lab != "DO", size=5.4)
    title(10.0, qy + 11.3, f"MQ-2 {i + 1}번 (가스) → A{i}", size=9.5)
    wire([P[f"MQ{i}_VCC"], (L5, P[f"MQ{i}_VCC"][1])], C["vcc"], lw=1.4)
    wire([P[f"MQ{i}_GND"], (LG, P[f"MQ{i}_GND"][1])], C["gnd"], lw=1.4)
XA = {0: 24.8, 1: 24.0}
YA = {0: 26.6, 1: 25.8, 2: 25.0, 3: 24.2}
for i in range(2):
    ao = P[f"MQ{i}_AO"]
    wire([ao, (XA[i], ao[1]), (XA[i], YA[i]), (P[f"BA{i}"][0], YA[i]), P[f"BA{i}"]], C["ao"], lw=1.8)
sx0, sy0 = 3.5, 6.5
board(sx0, sy0, 11.5, 6.0, "#263238", r=0.4, holes=False)
ax.plot([sx0 + 1.0, sx0 + 10.6], [sy0 + 6.0, sy0 + 7.6], color="#B0BEC5", lw=2.4, zorder=3)
ax.add_patch(Circle((sx0 + 10.7, sy0 + 7.6), 0.75, fc="#B0BEC5", zorder=3))
txt(sx0 + 4.4, sy0 + 3.0, "리밋\n스위치", size=6.2, color="#ECEFF1")
for j, lab in enumerate(["COM", "NO", "NC"]):
    pin(f"SW_{lab}", sx0 + 10.6, sy0 + 4.6 - j * 1.6, lab, "left", used=lab != "NC", size=5.2)
title(sx0 + 6.0, sy0 + 9.9, "리밋 스위치 1 개 (왼쪽 앞 정강이)", size=9.5)
sub(sx0 + 6.0, sy0 - 1.7, "COM 선을 두 갈래로 → A2 · A3 둘 다", size=7.8)
sub(sx0 + 6.0, sy0 - 3.5, "NO → GND, 내부 풀업 (눌림 = LOW)", size=7.8)
com = P["SW_COM"]
XS = 23.2
wire([com, (XS, com[1]), (XS, YA[2]), (P["BA2"][0], YA[2]), P["BA2"]], C["sw"], lw=1.8)
wire([(XS, YA[3]), (P["BA3"][0], YA[3]), P["BA3"]], C["sw"], lw=1.8)
dot((XS, YA[3]), C["sw"])
txt(XS + 0.8, YA[3] - 0.9, "두 갈래", size=6.8, color=ORANGE, ha="left")
no = P["SW_NO"]
wire([no, (18.6, no[1]), (18.6, 18.4), (LG, 18.4), (LG, VG)], C["gnd"], lw=1.6)

# ================================================================ 전원: 18650 3 개 직렬, 2 개째 탭 7.2 V, 끝 11.1 V
bx, by = 45.0, 3.0
board(bx, by, 37.5, 9.0, "#37474F", r=0.6, holes=False)
for k in range(3):
    cx = bx + 1.0 + k * 11.6
    ax.add_patch(FancyBboxPatch((cx, by + 1.5), 10.2, 6.0, boxstyle="round,pad=0,rounding_size=1.2",
                                fc="#2E7D32", ec="#0B3D0B", lw=0.8, zorder=3))
    ax.add_patch(Rectangle((cx + 10.2, by + 3.6), 0.6, 1.8, fc="#B0BEC5", zorder=3))
    txt(cx + 5.1, by + 4.5, f"18650 {k + 1}", size=7.2, bold=True)
pin("BAT-", bx + 0.7, by + 7.6, None)
pin("BAT72", bx + 23.6, by + 8.2, None)
pin("BAT111", bx + 36.8, by + 7.6, None)
txt(bx + 0.7, by + 0.6 + 0.0, "", size=1)
txt(bx + 1.9, by + 8.25, "−", size=9, bold=True, ha="left")
txt(bx + 23.6, by + 0.75, "2 개 탭", size=6.2, color="#FFCCBC")
txt(bx + 35.6, by + 8.25, "+", size=9, bold=True, ha="right")
b72, b111, bm = P["BAT72"], P["BAT111"], P["BAT-"]
# 7.2 V (1–2 번 셀) → 서보 V+ 단자 (PCA), 메가 VIN
wire([b72, (b72[0], 18.4), (29.6, 18.4), (29.6, P["PCA_TB+"][1]), P["PCA_TB+"]], C["b72"], lw=2.6)
wire([(P["BVIN"][0], 18.4), P["BVIN"]], C["b72"], lw=2.6); dot((P["BVIN"][0], 18.4), C["b72"])
# 11.1 V (3 개 전부) → L298N 12V
wire([b111, (84.5, b111[1]), (84.5, 16.2), (157.0, 16.2), (157.0, 64.2), (P["L_12V"][0], 64.2), P["L_12V"]], C["b111"], lw=2.6)
# − : GND 줄, L298N GND, 서보 − 단자 (GND 줄로)
wire([bm, (27.0, bm[1]), (27.0, VG)], C["gnd"], lw=2.4); dot((27.0, VG), C["gnd"])
wire([(bm[0], bm[1]), (bm[0], 1.4), (158.2, 1.4), (158.2, 65.0), (P["L_GND"][0], 65.0), P["L_GND"]], C["gnd"], lw=2.4)
dot(bm, C["gnd"])
wire([P["PCA_TB-"], (30.6, P["PCA_TB-"][1]), (30.6, VG)], C["gnd"], lw=2.2); dot((30.6, VG), C["gnd"])
title(bx + 18.7, 14.0, "18650 × 3 직렬")
sub(120.0, 19.4, "2 개째에서 나눠 7.2 V → 서보 V+ · 메가 VIN,   3 개 전부 11.1 V → L298N,   GND 공통", size=7.6)

# ================================================================ 범례
lx, ly = 112.0, 11.4
txt(lx, ly + 2.6, "선 색", size=8.5, color=NAVY, ha="left", bold=True)
leg = [("vcc", "5V"), ("gnd", "GND"), ("b72", "7.2 V (셀 2 개)"), ("b111", "11.1 V (셀 3 개)"), ("sda", "SDA"),
       ("scl", "SCL"), ("trig", "Trig"), ("echo", "Echo"), ("ao", "MQ-2 AO"), ("sw", "리밋 스위치"),
       ("tx", "TX3 → RXD"), ("rx", "TXD → RX3"), ("en", "EN"), ("inn", "IN"), ("cal", "보정 점퍼")]
for k, (c, s) in enumerate(leg):
    xx, yy = lx + (k % 5) * 9.0, ly - (k // 5) * 2.5
    ax.plot([xx, xx + 2.3], [yy, yy], color=C[c], lw=3.2, solid_capstyle="round", zorder=7,
            ls=(0, (2, 1.4)) if c == "cal" else "-")
    txt(xx + 2.9, yy, s, size=7.0, color=NAVY, ha="left")
xx, yy = lx + 45.0 - 9.0 + 0.0, ly + 2.6
for d, col in ((-0.24, "#6D4C41"), (0.0, "#E53935"), (0.24, "#FB8C00")):
    ax.plot([xx, xx + 2.3], [yy + d, yy + d], color=col, lw=1.3, zorder=7)
txt(xx + 2.9, yy, "서보선 (GND · V+ · 신호)", size=7.0, color=NAVY, ha="left")

fig.savefig(OUT, dpi=240)
print(OUT)
