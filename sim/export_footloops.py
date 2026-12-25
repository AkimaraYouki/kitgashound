"""발끝 루프 → 아두이노 헤더 (PROGMEM int16, 0.1 mm 단위) — 가변 높이 보행 + 서보 속도 자동 감속.

  QUAD_ROBOT=robot_dynamic2 python3 export_footloops.py --knees out    (gaits_teleop.json, h 90–170)
  QUAD_ROBOT=robot_dynamic2 python3 export_footloops.py --knees dog    (gaits.json, h 160–185, 강아지형)
표: FOOT_<CMD>[프레임][다리 4][y,z], 다리 FL FR BL BR, 고관절 기준 (y 앞, z 위). FOOT_HNOM[명령] = 표의 지지 높이.
SPEED_PCT[명령][높이칸] = 걸음 재생 속도 % (관절 속도가 QD_MAX 를 안 넘게). 높이칸 = H0 + i·HSTEP mm.
아두이노: 위상 += SPEED/100 (프레임 단위), 발끝 보간 → z -= (h - HNOM) → 2 링크 IK (footloop.py 와 같은 식).
"""
import argparse, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402
import footloop as fl  # noqa: E402
import teleop as T  # noqa: E402

CMDS = [("fwd", "FWD"), ("bwd", "BWD"), ("left", "LEFT"), ("right", "RIGHT")]
HSTEP = 0.005


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--knees", choices=list(T.KNEE_MODES), default="out")
    ap.add_argument("--out", default=os.path.join(HERE, "arduino", "footloop_test", "foot_tables.h"))
    a = ap.parse_args()
    km = T.KNEE_MODES[a.knees]
    F = fl.load(os.path.join(sim.OUT, km["gaits"]))
    hs = np.arange(km["h_min"], km["h_max"] + 1e-9, HSTEP)
    L = [f"// 자동 생성: export_footloops.py --knees {a.knees} ({time.strftime('%Y-%m-%d %H:%M')}) from {km['gaits']}",
         f"// {km['note']}",
         "// 발끝 [0.1 mm], 고관절 기준 (y 앞 +, z 위 +), 다리 FL FR BL BR.  관절 = IK(y, z - (h - HNOM)).",
         "#pragma once", "#include <avr/pgmspace.h>", f"#define FOOT_RATE_HZ {F.rate}",
         f"#define KNEE_SIGNS {{{', '.join(str(k) for k in km['knees'])}}}   // +1 무릎 뒤, -1 무릎 앞",
         f"#define H_MIN_M {km['h_min']:.3f}f", f"#define H_MAX_M {km['h_max']:.3f}f",
         f"#define SPEED_H0_MM {km['h_min']*1000:.0f}", f"#define SPEED_HSTEP_MM {HSTEP*1000:.0f}",
         f"#define SPEED_NH {len(hs)}", f"#define QD_MAX {T.TUNE['qd_max']:.1f}f   // rad/s", ""]
    lens, hnom, spd = [], [], []
    for c, name in CMDS:
        A = np.round(F.loops[c] * 10000).astype(int)
        assert np.abs(A).max() < 32767
        lens.append(len(A))
        hnom.append(int(round(F.h_nom[c] * 10000)))
        spd.append([int(round(100 * F.speed_scale(c, h, km["knees"], T.TUNE["qd_max"]))) for h in hs])
        L.append(f"const int16_t FOOT_{name}[{len(A)}][4][2] PROGMEM = {{")
        for fr in A:
            L.append("  {" + ", ".join(f"{{{y}, {z}}}" for y, z in fr) + "},")
        L += ["};", ""]
    L.append("const int16_t (*const FOOT_TABLES[4])[4][2] = {FOOT_FWD, FOOT_BWD, FOOT_LEFT, FOOT_RIGHT};")
    L.append("const uint16_t FOOT_LEN[4] = {" + ", ".join(map(str, lens)) + "};")
    L.append("const int16_t FOOT_HNOM[4] = {" + ", ".join(map(str, hnom)) + "};   // 0.1 mm")
    L.append("const uint8_t SPEED_PCT[4][SPEED_NH] PROGMEM = {")
    for row in spd:
        L.append("  {" + ", ".join(map(str, row)) + "},")
    L.append("};")
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    open(a.out, "w").write("\n".join(L) + "\n")
    print(f"wrote {a.out}  knees {a.knees}  프레임 {lens}  표 {sum(lens) * 16 / 1024:.2f} KB + 속도표 {4 * len(hs)} B")
    for (c, _), row in zip(CMDS, spd):
        print(f"  {c:5s} 속도 % (h {km['h_min']*1000:.0f}→{km['h_max']*1000:.0f}): {row}")


if __name__ == "__main__":
    main()
