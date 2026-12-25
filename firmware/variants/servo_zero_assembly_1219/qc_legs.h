#line 1 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/qc_legs.h"
// qc_legs.h — 네 다리 발 위치 명령 = 수평 유지 + 스윙 (climb.Legs 와 같은 식) + 무게중심 여유 (climb.com_margin / pre_shift)
#pragma once
#include "qc_base.h"

namespace qc {

// climb.CT 다리 관련 값
constexpr float K_LEVEL = 0.40f, LEVEL_DB = 0.0005f, V_LEN = 0.25f, V_Y = 0.06f, V_H = 0.04f, V_LEN_CLIMB = 0.08f;
constexpr float A_Y = 0.25f, A_H = 0.15f, A_SWING = 0.40f, V_SWING = 0.10f;

struct Legs {
  float y[4], yt[4], o[4], L[4], Lt[4], swL[4], dz[4], vy[4], hV;
  bool sw[4];
  float hLow, hLowTgt, hEff, k, vLen;
  bool levelOn;
  void init(float h) {
    for (int i = 0; i < 4; i++) { y[i] = yt[i] = o[i] = swL[i] = dz[i] = vy[i] = 0; L[i] = Lt[i] = h; sw[i] = false; }
    hV = 0; hLow = hLowTgt = hEff = h; k = K_LEVEL; vLen = V_LEN; levelOn = true;
  }
  void climbMode(bool on) { k = on ? 0.0f : K_LEVEL; vLen = on ? V_LEN_CLIMB : V_LEN; }   // 턱 넘을 땐 수평 유지 안 함 (level_climb=False)
  void sense(const float up[3]) { for (int i = 0; i < 4; i++) dz[i] = PX[i] * up[0] + PY[i] * up[1]; }
  float omin() const { float m = 1; for (int i = 0; i < 4; i++) if (!sw[i] && o[i] < m) m = o[i]; return m; }
  void lift(int i) { float m0 = omin(); sw[i] = true; swL[i] = L[i]; float d = omin() - m0; hLow += d; hLowTgt += d; }
  void join(int i) {
    sw[i] = true; float m = omin();
    o[i] = L[i] - hLow + m;
    if (o[i] < m) hLow -= m - o[i];
    sw[i] = false;
  }
  void update(float dt) {
    int ns = 0; for (int i = 0; i < 4; i++) ns += !sw[i];
    if (levelOn && ns >= 3) for (int i = 0; i < 4; i++) if (!sw[i] && fabsf(dz[i]) > LEVEL_DB) o[i] -= k * dz[i];
    float m = omin(), span = H_MAX - H_MIN, cap = 1;
    for (int i = 0; i < 4; i++) if (!sw[i]) { if (o[i] > m + span) o[i] = m + span; float c = reachLen(y[i]) - (o[i] - m); if (c < cap) cap = c; }
    hEff = minf(hLowTgt, maxf(cap - 0.003f, H_MIN));
    hLow = smooth(hLow, hV, hEff, V_H, A_H, dt);
    for (int i = 0; i < 4; i++) {
      float t = sw[i] ? swL[i] : hLow + o[i] - m;
      float hi = minf(H_MAX, reachLen(y[i]));
      t = clampf(t, H_MIN - 0.03f, hi);
      if (!sw[i]) o[i] = t - hLow + m;
      Lt[i] = t;
      L[i] = toward(L[i], t, vLen * dt);
      y[i] = smooth(y[i], vy[i], yt[i], sw[i] ? V_SWING : V_Y, sw[i] ? A_SWING : A_Y, dt);
    }
  }
  bool settled() const {
    for (int i = 0; i < 4; i++) if (fabsf(y[i] - yt[i]) > 1e-4f || fabsf(L[i] - Lt[i]) > 5e-4f) return false;
    return fabsf(hLow - hEff) < 1e-4f;
  }
  void setY(float v) { for (int i = 0; i < 4; i++) yt[i] = v; }
  void setYs(const float v[4]) { for (int i = 0; i < 4; i++) yt[i] = v[i]; }
  // climb.set_legs: 발 위치 그대로 다리 상태로 (걸음새 ↔ 다리 자세 바꿀 때 발 안 움직임)
  void setLegs(const float yy[4], const float LL[4]) {
    float m = 1; for (int i = 0; i < 4; i++) m = minf(m, LL[i]);
    for (int i = 0; i < 4; i++) { y[i] = yt[i] = yy[i]; L[i] = Lt[i] = LL[i]; o[i] = LL[i] - m; vy[i] = 0; sw[i] = false; }
    hLow = hLowTgt = hEff = m; hV = 0;
  }
  // 관절 목표 8 개 (FL FR BL BR × 고관절·무릎, footloop.ik 무릎 뒤로)
  void q(float out[8]) const {
    for (int i = 0; i < 4; i++) {
      float yy = y[i], zz = -L[i], d = sqrtf(yy * yy + zz * zz);
      if (d < D_SAFE - 0.004f) { float s = (D_SAFE - 0.004f) / d; yy *= s; zz *= s; }
      ik(yy, zz, out[2 * i], out[2 * i + 1]);
    }
  }
};

// 다리 is 를 들어 yland 로 옮길 때 나머지 셋 삼각형 안 무게중심 여유 [m] (들 때·옮긴 뒤 중 작은 값)
// Lp · tq (12-18): 몸이 피치 θ (코 들림 +) 로 기울면 바닥에 비치는 발 = y + L·tanθ, 무게중심 = cy + COM_ZH·tanθ (고관절 면 아래 COM_ZH)
constexpr float COM_ZH = 0.035f;
constexpr float SHIFT_LO = -0.120f, SHIFT_LO_F = -0.160f;   // 앞다리는 턱 위에서 짧아 더 뒤로 (12-18)                    // 발 뒤로 옮기기 한계 (원래 -0.105, 12-18 뒤가 무거운 실기)
inline float comMargin(const float y[4], int is, float yland, float comAdj, const float *Lp = nullptr, float tq = 0) {
  float worst = 1;
  for (int pass = 0; pass < 2; pass++) {
    float sum = 0, px[3], py[3]; int n = 0;
    for (int j = 0; j < 4; j++) sum += (j == is) ? (pass ? yland : y[j]) : y[j];
    float cy = COM_Y0 + comAdj + COM_K * sum + COM_ZH * tq;
    for (int j = 0; j < 4; j++) if (j != is) { px[n] = WHEEL_X[j]; py[n] = HIP_Y[j] + y[j] + (Lp ? Lp[j] * tq : 0); n++; }
    float area = (px[1] - px[0]) * (py[2] - py[0]) - (py[1] - py[0]) * (px[2] - px[0]), sg = area >= 0 ? 1.0f : -1.0f;
    for (int a = 0; a < 3; a++) {
      int b = (a + 1) % 3;
      float ex = px[b] - px[a], ey = py[b] - py[a];
      float dist = (ex * (cy - py[a]) - ey * (0 - px[a])) / sqrtf(ex * ex + ey * ey) * sg;
      if (dist < worst) worst = dist;
    }
  }
  return worst;
}
// 발 전체를 D 만큼 옮겨 여유 ≥ need 인 가장 작은 |D| (안 되면 여유가 가장 큰 D). 반환 여유
inline float preShift(const float y[4], int is, float swing, float need, float comAdj, float &Dout, const float *Lp = nullptr, float tq = 0) {
  float best = 0, bestM = -1, yy[4];
  for (int k = 0; k <= 40; k++) for (int s = -1; s <= 1; s += 2) {
    if (k == 0 && s > 0) continue;
    float D = s * k * 0.002f, lo = 1, hi = -1;
    bool bad = false;
    for (int j = 0; j < 4; j++) { yy[j] = y[j] + D; if (yy[j] < (j < 2 ? SHIFT_LO_F : SHIFT_LO)) bad = true; lo = minf(lo, yy[j]); hi = maxf(hi, yy[j]); }
    if (bad || hi > 0.10f || yy[is] + swing > 0.11f) continue;
    float m = comMargin(yy, is, yy[is] + swing, comAdj, Lp, tq);
    if (m >= need) { Dout = D; return m; }
    if (m > bestM) { best = D; bestM = m; }
  }
  Dout = best; return bestM;
}

}  // namespace qc
