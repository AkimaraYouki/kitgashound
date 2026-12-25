"""가상 센서 — Onshape 에서 지정한 센서 프레임(URDF dummy link)에 붙임. 각 프레임의 +z = 센서가 보는 방향.

  HC-SR04 ×5 : trig·echo 프레임 가운데에서 15° 원뿔(광선 9 개), 가장 가까운 반사 거리. 2–400 cm 밖이면 None (pulseIn 타임아웃).
  IR ×2      : ir_left / ir_right (앞다리 정강이), 프레임 +z 광선. 임계 거리보다 가까우면 LOW(감지) = FC-51 류 모듈.
  IMU        : imu 프레임 기준 가속도(정지 시 +9.81 위)·자이로·자세. 프레임 x 가 로봇 뒤쪽을 향함 (Onshape 지정 그대로).
  MQ2 ×2 점  : mq2_left / mq2_right 위치의 가스 농도 모델 + 1 차 응답 지연. ← 분포·지연은 가정값.
광선은 몸통(base_link, 볼록 껍질이라 센서 구멍이 막힘)만 빼고 다리·바퀴·환경은 맞음. 바닥 평면은 초음파에선 기본 제외(TUNE).
"""
import math
import numpy as np
import mujoco

# ============================== TUNE (단위·근거) ==============================
TUNE = dict(
    us_cone_deg=15.0,    # deg  HC-SR04 측정각 (데이터시트 15°) → 반각 7.5°
    us_min=0.02,         # m    데이터시트 2 cm
    us_max=4.00,         # m    데이터시트 400 cm
    sound=343.0,         # m/s  20 °C 음속 → 에코 펄스 µs = 2 d / 343 (아두이노 cm = µs / 58)
    us_floor=False,      # 바닥 평면을 장애물로 볼지. 스치듯 맞는 바닥은 표면에 따라 잡히기도 함 → 따로 시험
    ir_max=0.30,         # m    FC-51 류 감지 최대 (가변저항 2–30 cm)
    ir_thresh=0.060,     # m    이보다 가까우면 LOW. sensor_test.py 의 IR 시험으로 정함
    mq2_tau=3.0,         # s    MQ2 응답 지연 (1 차) — 가정
    gas_sigma=0.6,       # m    가스 수평 퍼짐 (가우시안 σ) — 가정
    gas_layer=0.25,      # m    높이 감쇠 길이 (LPG 처럼 바닥에 깔림) — 가정
)
US = ["front", "frontleft", "frontright", "left", "right"]
IR = ["ir_left", "ir_right"]
MQ2 = ["mq2_left", "mq2_right"]
G_ENV, G_ROBOT, G_FLOOR, G_BASE = 0, 1, 4, 5


def _perp(z):
    a = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    x = np.cross(z, a)
    x /= np.linalg.norm(x)
    return x, np.cross(z, x)


class VirtualSensors:
    def __init__(self, m, tune=None, gas_sources=()):
        self.m, self.T = m, dict(TUNE, **(tune or {}))
        self.gas = list(gas_sources)          # [(x, y, z, ppm0), ...]
        bid = lambda n: m.body(n).id          # noqa: E731
        self.base = bid("base_link")
        self.us = {k: (bid(f"trig_{k}"), bid(f"echo_{k}")) for k in US}
        self.ir = {k: bid(k) for k in IR}
        self.mq = {k: bid(k) for k in MQ2}
        self.imu = bid("imu")
        floor = m.geom("floor").id
        for g in range(m.ngeom):              # 광선 판정용 묶음 (충돌에는 영향 없음)
            b = m.geom_bodyid[g]
            m.geom_group[g] = G_FLOOR if g == floor else (G_BASE if b == self.base else (G_ENV if b == 0 or m.body_mocapid[b] >= 0 else G_ROBOT))
        self.mask_us = np.array([1, 1, 0, 0, int(self.T["us_floor"]), 0], np.uint8)
        self.mask_ir = np.array([1, 1, 0, 0, 1, 0], np.uint8)
        self.mq_state = {k: 0.0 for k in MQ2}
        self.gid = np.zeros(1, np.int32)
        a = math.radians(self.T["us_cone_deg"] / 2)
        self.cone = [(0.0, 0.0)] + [(a, 2 * math.pi * i / 8) for i in range(8)]

    # ---------- 광선 ----------
    def ray(self, d, p, v, mask, exclude=-1, static=1):
        dist = mujoco.mj_ray(self.m, d, p, v / np.linalg.norm(v), mask, static, exclude, self.gid)
        return (dist if dist >= 0 else None), int(self.gid[0])

    def us_pose(self, d, k):
        t, e = self.us[k]
        R = d.xmat[t].reshape(3, 3)
        return (d.xpos[t] + d.xpos[e]) / 2, R[:, 0], R[:, 1], R[:, 2]

    def ultrasonic(self, d, k):
        """→ (거리 m 또는 None, 에코 µs 또는 None, 맞은 geom)."""
        o, x, y, z = self.us_pose(d, k)
        best, gbest = None, -1
        for a, ph in self.cone:
            v = math.cos(a) * z + math.sin(a) * (math.cos(ph) * x + math.sin(ph) * y)
            r, g = self.ray(d, o, v, self.mask_us)
            if r is not None and (best is None or r < best):
                best, gbest = r, g
        if best is None or best < self.T["us_min"] or best > self.T["us_max"]:
            return None, None, gbest
        return best, 2 * best / self.T["sound"] * 1e6, gbest

    def ir_read(self, d, k):
        """→ (거리 m 또는 None, LOW 감지 여부, 맞은 geom). 자기 정강이만 빼고 바퀴·바닥·환경은 맞음."""
        b = self.ir[k]
        R = d.xmat[b].reshape(3, 3)
        r, g = self.ray(d, d.xpos[b], R[:, 2], self.mask_ir, exclude=int(self.m.body_parentid[b]))
        if r is not None and r > self.T["ir_max"]:
            r = None
        return r, (r is not None and r < self.T["ir_thresh"]), g

    def imu_read(self, d):
        """imu 프레임 기준 (가속도 m/s², 자이로 rad/s, 몸통 roll·pitch·yaw deg). 가속도는 정지 시 +z 9.81."""
        mujoco.mj_rnePostConstraint(self.m, d)
        acc, vel = np.zeros(6), np.zeros(6)
        mujoco.mj_objectAcceleration(self.m, d, mujoco.mjtObj.mjOBJ_BODY, self.imu, acc, 1)
        mujoco.mj_objectVelocity(self.m, d, mujoco.mjtObj.mjOBJ_BODY, self.imu, vel, 1)
        R = d.xmat[self.base].reshape(3, 3)          # 몸통: x 오른쪽, y 앞, z 위
        pitch = math.degrees(math.asin(np.clip(R[2, 1], -1, 1)))      # 코 들림 +
        roll = math.degrees(math.atan2(-R[2, 0], R[2, 2]))            # 오른쪽 아래로 +
        yaw = math.degrees(math.atan2(R[1, 1], R[0, 1]))              # 앞축 방향 (월드 x 기준)
        return acc[3:].copy(), vel[:3].copy(), (roll, pitch, yaw)

    def gas_ppm(self, p):
        T = self.T
        c = 0.0
        for sx, sy, sz, ppm0 in self.gas:
            r2 = (p[0] - sx) ** 2 + (p[1] - sy) ** 2
            c += ppm0 * math.exp(-r2 / (2 * T["gas_sigma"] ** 2)) * math.exp(-max(p[2] - sz, 0.0) / T["gas_layer"])
        return c

    def mq2(self, d, dt):
        """→ {이름: 지연 반영 ppm}. dt 마다 한 번 부름."""
        out = {}
        for k, b in self.mq.items():
            target = self.gas_ppm(d.xpos[b])
            self.mq_state[k] += (target - self.mq_state[k]) * min(1.0, dt / self.T["mq2_tau"])
            out[k] = self.mq_state[k]
        return out

    def read_all(self, d, dt):
        us = {k: self.ultrasonic(d, k) for k in US}
        ir = {k: self.ir_read(d, k) for k in IR}
        return dict(us=us, ir=ir, imu=self.imu_read(d), mq2=self.mq2(d, dt))
