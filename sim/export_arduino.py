"""out/gaits.json → arduino/quad_gait/gait_tables.h  (PROGMEM, 관절각 centideg int16, 명령별 길이)

  python3 export_arduino.py [gaits.json]

GAIT_ZERO_CDEG = 관절별 서보 장착 중심 (네 명령 전체 사용 범위의 가운데, 5° 단위).
스케치에서 펄스 = 중심 펄스 + 부호 × (각 − GAIT_ZERO) × us/deg  →  'H' 를 보내면 모든 서보가 중심 펄스 = 이 자세.
서보 혼은 이 자세에서 끼운다 (OpenCat 보정 방식과 같음).
"""
import json, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "out", "gaits.json")
DST = os.path.join(HERE, "arduino", "quad_gait", "gait_tables.h")
CMDS = [("fwd", "FWD"), ("bwd", "BWD"), ("left", "LEFT"), ("right", "RIGHT")]
SERVO_HALF_RANGE_DEG = 85.0   # MG996R 180° 에서 여유 5°


def main():
    g = json.load(open(sys.argv[1] if len(sys.argv) > 1 else SRC))
    J = g["joint_order"]
    allq = np.degrees(np.vstack([np.array(g["commands"][c]["q"]) for c, _ in CMDS]))
    lo, hi = allq.min(0), allq.max(0)
    zero = np.round((lo + hi) / 2 / 5) * 5
    span = np.maximum(hi - zero, zero - lo)
    bad = [f"{j} ±{s:.0f}°" for j, s in zip(J, span) if s > SERVO_HALF_RANGE_DEG]
    L = ["// 자동 생성: export_arduino.py  (" + time.strftime("%Y-%m-%d %H:%M") + ")",
         "// 관절각 [centideg], URDF 기준 (0 = 다리 일직선 수직), 축 +x(오른쪽) 기준 오른손 회전 (+ 면 발이 앞으로).",
         "// 열 순서: " + " ".join(J),
         "// params: " + json.dumps(g.get("params", {}), ensure_ascii=False),
         "#pragma once",
         "#include <avr/pgmspace.h>",
         f"#define GAIT_RATE_HZ {g['rate']}",
         f"#define GAIT_JOINTS {len(J)}",
         "// 서보 장착 중심 (H 자세). 사용 범위: " + " ".join(f"{j}[{a:+.0f},{b:+.0f}]" for j, a, b in zip(J, lo, hi)),
         "const int16_t GAIT_ZERO_CDEG[GAIT_JOINTS] = {" + ", ".join(str(int(z * 100)) for z in zero) + "};",
         ""]
    lens = []
    for c, name in CMDS:
        r = g["commands"][c]
        lens.append(len(r["q"]))
        L.append(f"// {c}: {r.get('source', '')} {len(r['q'])} 프레임")
        L.append(f"const int16_t GAIT_{name}[{len(r['q'])}][GAIT_JOINTS] PROGMEM = {{")
        for q in r["q"]:
            L.append("  {" + ", ".join(str(int(round(v * 18000.0 / np.pi))) for v in q) + "},")
        L.append("};")
        L.append("")
    L.append("const int16_t (*const GAIT_TABLES[4])[GAIT_JOINTS] = {GAIT_FWD, GAIT_BWD, GAIT_LEFT, GAIT_RIGHT};")
    L.append("const uint16_t GAIT_LEN[4] = {" + ", ".join(map(str, lens)) + "};")
    os.makedirs(os.path.dirname(DST), exist_ok=True)
    open(DST, "w").write("\n".join(L) + "\n")
    kb = sum(lens) * len(J) * 2 / 1024
    print(f"wrote {DST}  (프레임 {lens}, {kb:.1f} KB flash)")
    print("서보 장착 중심 deg:", dict(zip(J, zero.tolist())))
    if bad:
        print("경고: 서보 180° 범위 초과 →", bad)


if __name__ == "__main__":
    main()
