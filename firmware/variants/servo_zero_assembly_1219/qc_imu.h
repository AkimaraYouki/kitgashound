#line 1 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/qc_imu.h"
// qc_imu.h — 자세 추정 (mission.ImuAhrs 와 같은 식): 자이로 3 축을 쿼터니언으로 적분 + 가속도 '위' 방향으로 롤·피치 보정
// (Mahony, 지자기 없음). 방향 = 몸 앞쪽(+y) 의 수평 방향. z 자이로 바이어스: 출발 전 보정 + 서 있을 때 갱신.
// 걸을 땐 몸이 흔들려 z 각속도만 적분하면 틀어지므로 (11-25) 바퀴·걷기 모두 이 방식.
#pragma once
#include "qc_base.h"

namespace qc {

struct Ahrs {
  float q[4] = {1, 0, 0, 0};                           // 몸 → 세계 (w, x, y, z)
  float yaw = 0, bias = 0, t = 0, still = 0;
  float up[3] = {0, 0, 1};                             // 세계 '위' 를 몸 좌표로 (수평 유지·턱 넘기에 씀)
  float pitchDeg = 0, tiltDeg = 0;                     // 코 들림 +, 기울기
  float calibSkip = 1.0f, calibT = 2.0f, stillT = 0.3f, alpha = 0.02f, kp = 1.0f;
  float calSum = 0; int calN = 0; bool ok = false;

  void reset(float skip, float calib) { *this = Ahrs(); calibSkip = skip; calibT = calib; }
  static void mat(const float *q, float R[9]) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0] = 1 - 2 * (y * y + z * z); R[1] = 2 * (x * y - w * z); R[2] = 2 * (x * z + w * y);
    R[3] = 2 * (x * y + w * z); R[4] = 1 - 2 * (x * x + z * z); R[5] = 2 * (y * z - w * x);
    R[6] = 2 * (x * z - w * y); R[7] = 2 * (y * z + w * x); R[8] = 1 - 2 * (x * x + y * y);
  }
  void derive() {
    float R[9]; mat(q, R);
    up[0] = R[6]; up[1] = R[7]; up[2] = R[8];
    yaw = atan2f(-R[1], R[4]);
    pitchDeg = asinf(clampf(up[1], -1, 1)) / DEG;
    tiltDeg = acosf(clampf(up[2], -1, 1)) / DEG;
  }
  // w: 자이로 [rad/s] 몸 좌표, a: 가속도 [g 또는 아무 단위] 몸 좌표 (중력 반대 = 위), still: 서 있음 (바퀴 0·걸음 멈춤)
  void update(const float w_in[3], const float a[3], float dt, bool stillNow) {
    t += dt;
    float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float u[3] = {0, 0, 1};
    bool accOk = an > 1e-6f;
    if (accOk) for (int i = 0; i < 3; i++) u[i] = a[i] / an;
    if ((!ok || t <= calibT) && accOk) {                // 처음·보정 중: 롤·피치는 가속도에서 바로, 방향 0
      // (보정 중에도 '위' 를 갱신해야 함: 멈춰 두면 수평 유지가 고정된 기울기를 계속 고쳐 다리가 발산 — SIL 11-30)
      float ax[3] = {u[1], -u[0], 0};                    // up × z
      float s = sqrtf(ax[0] * ax[0] + ax[1] * ax[1]), c = u[2];
      if (s > 1e-9f) { float ang = atan2f(s, c), h = 0.5f * ang, sh = sinf(h) / s; q[0] = cosf(h); q[1] = ax[0] * sh; q[2] = ax[1] * sh; q[3] = 0; }
      else { q[0] = 1; q[1] = q[2] = q[3] = 0; }
      ok = true; derive();
    }
    if (t <= calibT) {                                  // 출발 전: 처음 calibSkip 는 버리고 (자세 잡으며 몸이 실제로 돎) 평균
      if (t > calibSkip) { calSum += w_in[2]; calN++; bias = calSum / calN; }
      return;
    }
    still = stillNow ? still + dt : 0;
    if (still > stillT) bias += alpha * (w_in[2] - bias);
    float w[3] = {w_in[0], w_in[1], w_in[2] - bias};
    float R[9]; mat(q, R);
    float v[3] = {R[6], R[7], R[8]};                    // 추정 자세의 '위' (몸 좌표)
    bool gate = an > 0.5f * 1.0f && an < 1.5f * 1.0f;   // 가속도 [g] 일 때 (SIL 은 단위 벡터 → 1)
    if (accOk && (gate || an > 2.0f)) {                 // 큰 가속 중엔 보정 안 함 (단위가 g 가 아니면 늘 보정)
      w[0] += kp * (u[1] * v[2] - u[2] * v[1]);
      w[1] += kp * (u[2] * v[0] - u[0] * v[2]);
      w[2] += kp * (u[0] * v[1] - u[1] * v[0]);
    }
    float wn = sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (wn > 1e-12f) {                                  // q ← q ⊗ exp(½ w dt) (mju_quatIntegrate 와 같음)
      float ang = wn * dt, h = 0.5f * ang, s = sinf(h) / wn;
      float d[4] = {cosf(h), w[0] * s, w[1] * s, w[2] * s};
      float r[4] = {q[0] * d[0] - q[1] * d[1] - q[2] * d[2] - q[3] * d[3],
                    q[0] * d[1] + q[1] * d[0] + q[2] * d[3] - q[3] * d[2],
                    q[0] * d[2] - q[1] * d[3] + q[2] * d[0] + q[3] * d[1],
                    q[0] * d[3] + q[1] * d[2] - q[2] * d[1] + q[3] * d[0]};
      float n = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);
      for (int i = 0; i < 4; i++) q[i] = r[i] / n;
    }
    derive();
  }
  bool calibrated() const { return t > calibT; }
};

}  // namespace qc
