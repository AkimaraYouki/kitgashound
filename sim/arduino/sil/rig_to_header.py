"""리깅 JSON → 메가 펌웨어 표 (12-19). 미션 자동 턱 넘기가 이 표를 재생 (servo_zero_assembly.ino rigTick).
  python3 arduino/sil/rig_to_header.py [리깅.json] [출력.h]
  기본: firmware/servo_zero_assembly/rigs/rig_1219_0317_높이.json → firmware/servo_zero_assembly/qc_rig_climb.h"""
import json, os, sys
src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../firmware/servo_zero_assembly/rigs/rig_1219_0317_높이.json")
out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../firmware/servo_zero_assembly/qc_rig_climb.h")
keys = json.load(open(src, encoding="utf-8"))["keys"]
L = ["// qc_rig_climb.h — 자동 생성 (arduino/sil/rig_to_header.py), 손으로 고치지 말 것",
     f"// 원본: {os.path.basename(src)} ({len(keys)} 단계, {sum(k['t'] for k in keys):.1f} s)",
     "// 각 = URDF 도구 각 ×10 (q 명령과 같은 fhl fkl fhr fkr thl tkl thr tkr), ms = 이 단계로 가는 시간, wl wr = 바퀴 PWM −255…255 (0 = 풀림)",
     "#pragma once", "struct RigKey { int16_t q[8]; uint16_t ms; int16_t wl, wr; };", "const RigKey RIG_CLIMB[] PROGMEM = {"]
for i, k in enumerate(keys):
    q = ", ".join(str(int(round(v * 10))) for v in k["q"])
    L.append(f"  {{{{{q}}}, {int(round(k['t'] * 1000))}, {int(k.get('wl', 0))}, {int(k.get('wr', 0))}}},   // {i + 1} {k.get('name', '')}")
L += ["};", f"const uint8_t RIG_CLIMB_N = {len(keys)};", ""]
open(out, "w", encoding="utf-8").write("\n".join(L))
print(out, len(keys), "단계")
