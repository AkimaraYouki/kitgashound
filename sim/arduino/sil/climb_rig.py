"""턱 넘기 키프레임 만들기 (12-19): 직접 정한 순서 그대로 발 위치 (고관절 기준 앞뒤 y · 아래 h, m) → URDF 각 → rigs/*.json.
  순서: 몸 올리고 앞발 하나씩 턱 위로 → 앞으로 가며 몸을 턱 쪽으로 기울여 뒷바퀴를 턱에 붙임 → 뒷다리 하나씩 들어 옮김 → 160 mm 로.
  cd ~/arduino_quad && python3 arduino/sil/climb_rig.py [출력.json]   →  rig_play.py 로 물리 재생, rig_gui.py 로 열어 고치기"""
import json, math, os, sys

L_LINK, KNEE_SAFE = 0.100, 127.0
SIDE = [-1, -1, 1, 1, -1, -1, 1, 1]                 # URDF 각 = side × 펌웨어 관절각 (rig_gui.JOINTS)
LIM = [(-90, 90), (-180, 0), (-90, 90), (-45, 135), (-90, 90), (-180, 0), (-90, 90), (0, 180)]
LEGS = ("FL", "FR", "BL", "BR")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../firmware/servo_zero_assembly/rigs/climb75.json")


def ik(y, h):
    d = math.hypot(y, h)
    if d > 2 * L_LINK * 0.99: raise ValueError(f"닿지 않음 y {y} h {h}")
    qk = math.degrees(2 * math.acos(d / (2 * L_LINK)))
    if qk > KNEE_SAFE: raise ValueError(f"무릎 {qk:.0f}° > {KNEE_SAFE}° (y {y} h {h})")
    return math.degrees(math.atan2(y, h)) - qk / 2, qk


def angles(feet):
    q = []
    for leg in range(4):
        qh, qk = ik(*feet[LEGS[leg]])
        for k, v in ((0, qh), (1, qk)):
            a = SIDE[2 * leg + k] * v; lo, hi = LIM[2 * leg + k]
            if not lo - 0.01 <= a <= hi + 0.01: raise ValueError(f"{LEGS[leg]} {'고관절' if k == 0 else '무릎'} {a:.0f}° 제한 밖")
            q.append(round(a, 1))
    return q


# ------------------------------------------------------------ 키프레임 (이름, 걸리는 s, 발 바꿈 {다리: (y, h)}, 바퀴 왼, 오른)
FR_UP = 0.092                                         # 접은 다리 길이 (무릎 125°)
SEQ = [
    ("시작 160", 0.5, {L: (0.0, 0.160) for L in LEGS}, 0, 0),
    ("몸 180 앞발 조금 앞", 1.0, {"FL": (0.02, 0.18), "FR": (0.02, 0.18), "BL": (0.0, 0.18), "BR": (0.0, 0.18)}, 0, 0),
    ("앞왼 접어 올림", 0.6, {"FL": (0.0, FR_UP)}, 0, 0),
    ("앞왼 앞으로", 0.5, {"FL": (0.06, 0.090)}, 0, 0),
    ("앞왼 턱 위", 0.4, {"FL": (0.11, 0.090)}, 0, 0),
    ("앞왼 내려놓기", 0.5, {"FL": (0.11, 0.112)}, 0, 0),
    ("앞오른 접어 올림", 0.6, {"FR": (0.0, FR_UP)}, 0, 0),
    ("앞오른 앞으로", 0.5, {"FR": (0.06, 0.090)}, 0, 0),
    ("앞오른 턱 위", 0.4, {"FR": (0.11, 0.090)}, 0, 0),
    ("앞오른 내려놓기", 0.5, {"FR": (0.11, 0.112)}, 0, 0),
    ("앞으로 가며 기울임", 1.4, {"FL": (-0.125, 0.12), "FR": (-0.125, 0.12), "BL": (-0.05, 0.19), "BR": (-0.05, 0.19)}, 150, 150),
    ("뒷바퀴 턱에 붙이기", 0.6, {}, 120, 120),
    ("멈춤", 0.4, {}, 0, 0),
    ("뒷왼 들기", 0.6, {"BL": (-0.055, 0.100)}, 0, 0),
    ("뒷왼 넘기", 0.5, {"BL": (0.0, 0.095)}, 0, 0),
    ("뒷왼 턱 위", 0.3, {"BL": (0.025, 0.098)}, 0, 0),
    ("뒷왼 내려놓기", 0.5, {"BL": (0.025, 0.120)}, 0, 0),
    ("뒷오른 들기", 0.6, {"BR": (-0.055, 0.100)}, 0, 0),
    ("뒷오른 넘기", 0.5, {"BR": (0.0, 0.095)}, 0, 0),
    ("뒷오른 턱 위", 0.3, {"BR": (0.025, 0.098)}, 0, 0),
    ("뒷오른 내려놓기", 0.5, {"BR": (0.025, 0.120)}, 0, 0),
    ("160 으로", 1.0, {L: (0.0, 0.160) for L in LEGS}, 0, 0),
    ("앞으로 조금", 0.6, {}, 120, 120),
    ("멈춤 끝", 0.3, {}, 0, 0),
]


def build(seq=SEQ):
    feet, keys = {}, []
    for name, t, ch, wl, wr in seq:
        feet.update(ch)
        keys.append(dict(name=name, t=t, q=angles(feet), wl=wl, wr=wr, feet={k: [round(v * 1000) for v in feet[k]] for k in LEGS}))
    return keys


def fk_check():
    """MuJoCo 모델로 발 위치가 맞는지 (고관절 축 → 바퀴 축, 몸 좌표)"""
    sys.path.insert(0, os.path.expanduser("~/arduino_quad")); os.environ.setdefault("QUAD_ROBOT", "robot_dynamic4")
    import numpy as np, mujoco, sim
    m, _ = sim.build_model({}); d = mujoco.MjData(m); d.qpos[3] = 1
    adr = [m.jnt_qposadr[m.joint(f"{L}_{k}").id] for L in LEGS for k in ("hip", "knee")]
    worst = 0
    for y, h in ((0, 0.16), (0.11, 0.09), (-0.125, 0.12), (-0.05, 0.19), (0.025, 0.12)):
        q = angles({L: (y, h) for L in LEGS})
        for i in range(8): d.qpos[adr[i]] = math.radians(SIDE[i] * q[i])
        mujoco.mj_kinematics(m, d)
        for L in LEGS:
            hp = d.xanchor[m.joint(f"{L}_hip").id]; w = d.xpos[m.body(f"{L}_wheel_link").id]
            worst = max(worst, abs((w[1] - hp[1]) - y), abs((hp[2] - w[2]) - h))
    return worst


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else OUT
    print(f"역기구학 ↔ MuJoCo 발 위치 최대 차 {fk_check() * 1000:.2f} mm")
    keys = build()
    os.makedirs(os.path.dirname(out), exist_ok=True)
    json.dump(dict(joints=["fhl", "fkl", "fhr", "fkr", "thl", "tkl", "thr", "tkr"], box=dict(h=75, gap=30), keys=keys),
              open(out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"{len(keys)} 개 키프레임 → {out}")
