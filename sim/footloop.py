"""발끝 궤적 루프 + 2 링크 IK — 같은 걸음새를 다리 높이 h 를 바꿔 가며 재생 (아두이노에서도 같은 계산).

관절 규약 (arduino_quad): 고관절·무릎 축 +x, + 회전 = 발이 앞(+y). 무릎은 뒤로 꺾임(무릎각 > 0).
발끝 = 바퀴축 중심, 고관절 기준 (y 앞, z 위).  허벅지 = 정강이 = L = 100 mm.
  FK:  y = L sin(qh) + L sin(qh+qk),  z = -L cos(qh) - L cos(qh+qk)
  IK:  d = |(y,z)|,  qk = 2·acos(d / 2L),  qh = atan2(y, -z) - qk/2     (무릎 뒤로 꺾인 해)
걸음새 표(관절각) → FK 로 발끝 루프 → 높이 바꿀 땐 발끝을 Δh 만큼 아래로 → IK.
"""
import json, math
import numpy as np

L = 0.100
D_MAX = 2 * L - 0.002          # 다리 거의 폈을 때 특이점 피함


def fk(qh, qk):
    return L * np.sin(qh) + L * np.sin(qh + qk), -L * np.cos(qh) - L * np.cos(qh + qk)


def ik(y, z, knee=+1):
    """knee=+1: 무릎이 뒤로 꺾임(무릎각 > 0), -1: 앞으로 꺾임. 같은 발끝, 다른 해."""
    d = math.hypot(y, z)
    if d > D_MAX:                      # 닿지 않으면 같은 방향으로 끝까지
        y, z, d = y * D_MAX / d, z * D_MAX / d, D_MAX
    qk = knee * 2 * math.acos(d / (2 * L))
    qh = math.atan2(y, -z) - qk / 2
    return qh, qk


# 다리별 무릎 방향 (FL FR BL BR). 2026-11-22: 전부 뒤(+1)면 앞다리 무릎서보가 몸통 옆판에 닿음(h ≤ 140 mm)
KNEES_ALL_BACK = (+1, +1, +1, +1)
KNEES_OUT = (-1, -1, +1, +1)          # 앞다리 무릎 앞으로, 뒷다리 무릎 뒤로 = 무릎이 몸통 바깥쪽


def stance(h, knees=KNEES_ALL_BACK):
    """발이 고관절 바로 아래 h 에 있는 자세 (8 관절)."""
    out = []
    for k in knees:
        out += list(ik(0.0, -h, k))
    return out


class FootLoops:
    """gaits.json 각 명령의 관절 표 → 다리별 발끝 (N, 4, 2) 루프."""

    def __init__(self, gaits):
        self.rate = gaits["rate"]
        self.loops, self.h_nom, self.ymean = {}, {}, {}
        for cmd, r in gaits["commands"].items():
            Q = np.array(r["q"])                       # (N, 8)
            Y, Z = fk(Q[:, 0::2], Q[:, 1::2])          # (N, 4)
            self.loops[cmd] = np.stack([Y, Z], -1)
            self.h_nom[cmd] = float(np.mean(-Z.min(0)))   # 다리별 가장 낮은 발 = 지지 높이
            self.ymean[cmd] = Y.mean(0)

    def foot(self, cmd, phase):
        """위상(프레임 단위, 소수 가능) → 발끝 (4, 2), 프레임 사이는 선형 보간."""
        A = self.loops[cmd]
        N = len(A)
        f = math.floor(phase)
        a = phase - f
        return (1 - a) * A[int(f) % N] + a * A[(int(f) + 1) % N]

    remap = None    # 강아지형 낮은 높이: {cmd: {"h": [..], "s": [..], "c": [..]}} 앞다리 발끝 y 를 c 만큼 앞으로·s 배 보폭

    def front_sc(self, cmd, h):
        """높이 h 에서 앞다리 (보폭 배율 s, 앞 이동 c[m]). 표 사이는 보수적으로 (s 작은 쪽, c 큰 쪽)."""
        if not self.remap or cmd not in self.remap:
            return 1.0, 0.0
        R = self.remap[cmd]
        hs = R["h"]
        i = int(np.clip(np.searchsorted(hs, h) - 1, 0, len(hs) - 2))
        return min(R["s"][i], R["s"][i + 1]), max(R["c"][i], R["c"][i + 1])

    def joints(self, cmd, n, h, knees=KNEES_ALL_BACK):
        """명령 cmd 의 위상 n (프레임, 소수 가능) 을 높이 h 로 (8 관절, 라디안)."""
        F = self.foot(cmd, n)
        dz = h - self.h_nom[cmd]
        s, c = self.front_sc(cmd, h)
        out = []
        for leg, ((y, z), k) in enumerate(zip(F, knees)):
            if leg < 2 and (s < 1.0 or c > 0.0):
                ym = self.ymean[cmd][leg]
                y = ym + c + s * (y - ym)
            out += list(ik(float(y), float(z) - dz, k))
        return out

    def n_frames(self, cmd):
        return len(self.loops[cmd])

    def qd_req(self, cmd, h, knees=KNEES_ALL_BACK):
        """원래 속도로 재생할 때 필요한 최대 관절 속도 [rad/s] (높이 2 mm 단위로 캐시)."""
        key = (cmd, round(h * 500), tuple(knees), self.front_sc(cmd, h))
        if not hasattr(self, "_qd"):
            self._qd = {}
        if key not in self._qd:
            Q = np.array([self.joints(cmd, k, h, knees) for k in range(self.n_frames(cmd))])
            self._qd[key] = float(np.abs(np.diff(np.vstack([Q, Q[:1]]), axis=0)).max() * self.rate)
        return self._qd[key]

    def speed_scale(self, cmd, h, knees=KNEES_ALL_BACK, qd_max=5.0):
        """서보 속도 한계 qd_max 를 넘지 않게 걸음 재생 속도 배율 (≤ 1). MG996R 4.8 V = 5.5–6.2 rad/s."""
        return min(1.0, qd_max / self.qd_req(cmd, h, knees))


def load(path):
    return FootLoops(json.load(open(path)))
