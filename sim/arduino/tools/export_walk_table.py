"""walkdrive.WalkDrive (걷는 높이 160 mm 보정) → ESP32 펌웨어용 C 헤더 qc_walk_table.h + 비교용 기준 궤적 (json).
  QUAD_ROBOT=robot_dynamic2 python3 arduino/tools/export_walk_table.py
걸음새(gaits_dog.json)나 높이 보정을 바꾸면 다시 돌릴 것."""
import json, os, sys
os.environ.setdefault("QUAD_ROBOT", "robot_dynamic2")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
import numpy as np
import walkdrive as WDR

W = WDR.WalkDrive(WDR.calibrated(dict(WDR.WD, h=0.16, rate=1.0)))
T, F = W.T, W.F
A = F.loops["fwd"]
N = len(A)
f = lambda v: f"{float(v):.7g}f"                                  # noqa: E731
L = ["// 자동 생성: arduino/tools/export_walk_table.py (walkdrive.WalkDrive, 걷는 높이 160 mm 보정). 손으로 고치지 말 것.",
     "#pragma once", "namespace qc {",
     f"constexpr int WK_N = {N};",
     f"constexpr float WK_H = {f(T['h'])}, WK_HNOM = {f(F.h_nom['fwd'])}, WK_PHASE_RATE = {f(F.rate * W.scale)};   // 프레임/s",
     f"constexpr float WK_SF = {f(W.sF)}, WK_CF = {f(W.cF)};",
     f"constexpr float WK_U_FULL = {f(T['u_full'])}, WK_S_RATE = {f(T['s_rate'])}, WK_A_RATE = {f(T['a_rate'])}, WK_S_STOP = {f(T['s_stop'])};",
     f"constexpr float WK_V_FULL = {f(T['v_full'])}, WK_W_FULL = {f(T['w_full'])}, WK_TB_L = {f(T['turn_back_l'])}, WK_TB_R = {f(T['turn_back_r'])};",
     "constexpr float WK_ZG[4] = {" + ", ".join(f(v) for v in W.zg) + "};",
     "constexpr float WK_YM[4] = {" + ", ".join(f(v) for v in W.ym) + "};",
     "constexpr float WK_YM_EFF[4] = {" + ", ".join(f(v) for v in W.ym_eff) + "};",
     "// 프레임별 발끝 [다리][y, z] (고관절 기준, m)",
     f"constexpr float WK_FOOT[{N}][4][2] = {{"]
for k in range(N):
    L.append("  {" + ", ".join("{" + f(A[k, i, 0]) + ", " + f(A[k, i, 1]) + "}" for i in range(4)) + "},")
L.append("};")
L.append(f"constexpr unsigned char WK_AIR[{N}] = {{" + ", ".join(str(int(sum(int(W.air[k, i]) << i for i in range(4)))) for k in range(N)) + "};   // 비트 i = 다리 i 공중")
L.append("}  // namespace qc")
out = os.path.join(ROOT, "..", "firmware", "servo_zero_assembly", "qc_walk_table.h")
open(out, "w").write("\n".join(L) + "\n")
# 기준 궤적: 정해진 명령 순서 → 50 Hz 관절각 (C++ 와 비교)
W2 = WDR.WalkDrive(WDR.calibrated(dict(WDR.WD, h=0.16, rate=1.0)))
seq, ref = [], []
for k in range(600):
    t = k * 0.02
    cmd = (0.0, 0.0) if t < 0.5 else ((0.65, 0.65) if t < 4.0 else ((0.3, -0.3) if t < 7.0 else ((0.5, 0.2) if t < 10.0 else (0.0, 0.0))))
    W2.command(*cmd)
    q = W2.step(0.02)
    seq.append(cmd)
    ref.append(dict(q=[float(v) for v in q], v=list(map(float, W2.velocity())), ir=[bool(W2.ir_ok(0)), bool(W2.ir_ok(1))], moving=bool(W2.moving)))
json.dump(dict(seq=seq, ref=ref), open(os.path.join(ROOT, "arduino", "tools", "walk_ref.json"), "w"))
print("→", out, N, "프레임")
