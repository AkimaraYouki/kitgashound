#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/fsm_walk.h"
// fsm_walk.h — 4족 보행: 명령에 따라 정해진 걸음 루프가 구동됩니다.
//
//   상태      동작                                              전이 조건                        다음 상태
//   정지      네 발 땅, 걷기 자세 160 mm                          D 명령 (좌 · 우 보폭 ≠ 0)         걷기
//   걷기      36 프레임 걸음 루프 (walk_table.h) 를 좌 · 우 보폭    D,S 또는 명령이 0.5 s 끊김        멈추기
//             배율로 재생 (바퀴는 잠금)
//   멈추기    보폭 → 0, 그다음 발 들기 → 0                         발이 다 내려옴 (moving = false)   정지
//
//   명령 → 좌 · 우 보폭:  전진 F (+, +)   후진 B (−, −)   우회전 R (+, −)   좌회전 L (−, +)
//   보폭은 공중 다리만 바꿔 땅의 발이 미끄러지지 않음. 걷는 높이 130–160 mm 는 높이 표 (WK_HT) 로 보간.
#pragma once
#include "base.h"
#include "walk_table.h"

namespace qc {

constexpr float WK_H_RATE = 0.03f, WK_CF_RATE = 0.15f;   // m/s  걷는 높이 · 앞발 옮김 변화 한계
inline float htAt(int row, float h) {                   // 걷기 높이 표 보간 (밖은 끝값)
  if (h <= pgmF(&WK_HT[HT_H][0])) return pgmF(&WK_HT[row][0]);
  for (int k = 1; k < WK_HT_N; k++) {
    float h1 = pgmF(&WK_HT[HT_H][k]);
    if (h <= h1) { float h0 = pgmF(&WK_HT[HT_H][k - 1]), w = (h - h0) / (h1 - h0); return (1 - w) * pgmF(&WK_HT[row][k - 1]) + w * pgmF(&WK_HT[row][k]); }
  }
  return pgmF(&WK_HT[row][WK_HT_N - 1]);
}
inline float clampWalkH(float h) { return clampf(h, pgmF(&WK_HT[HT_H][0]), pgmF(&WK_HT[HT_H][WK_HT_N - 1])); }

#ifndef QC_WK_LV_K
#define QC_WK_LV_K 1.5f
#endif
#ifndef QC_WK_LV_TAU
#define QC_WK_LV_TAU 0.25f
#endif
constexpr float WK_LV_K = QC_WK_LV_K, WK_LV_TAU = QC_WK_LV_TAU, WK_LV_MAX = 0.020f;   // 걸으며 수평 유지 (SIL: 1.5 가 가장 나음, 8 이상은 더 흔들림): 1/s · s · m
#ifndef QC_WK_LIFT_K
#define QC_WK_LIFT_K 2.0f
#endif
constexpr float WK_LIFT_K = QC_WK_LIFT_K;   // 부드러운 표는 발을 덜 들어 2.0 (발 드는 높이 19–27 mm, 전 표 ×1.5 와 비슷)
struct Walk {
  float phase = 0, s[4] = {0, 0, 0, 0}, tgt[2] = {0, 0}, a = 0;
  float h = WK_H, hT = WK_H, cf[2] = {WK_CF, WK_CF};
  float off[4] = {0, 0, 0, 0}, yoff[4] = {0, 0, 0, 0};
  float lv[4] = {0, 0, 0, 0}, upF[2] = {0, 0};          // 수평 유지 다리 길이 더함 (+ = 길게), 거른 기울기
  bool moving = false;

  void reset() { float k = hT; *this = Walk(); hT = k; }   // 높이 설정은 남김
  void command(float uL, float uR) {                   // 미션·수동 PWM 꼴 (0.65 = 보폭 100 %)
    float sl = uL / WK_U_FULL, sr = uR / WK_U_FULL;
    float tau = (sr - sl) / 2, phi = (sr + sl) / 2;
    if (fabsf(tau) > fabsf(phi)) {                      // 제자리 회전 쪽: 트롯 회전은 몸이 앞으로 → 뒤로 섞어 상쇄
      phi -= htAt(tau > 0 ? HT_TBL : HT_TBR, h) * (fabsf(tau) - fabsf(phi));
      sl = phi - tau; sr = phi + tau;
    }
    float mx = maxf(fabsf(sl), fabsf(sr));
    if (mx > 1.0f) { sl /= mx; sr /= mx; }
    tgt[0] = sl; tgt[1] = sr;
  }
  bool isAir(int i) const {
    int f = ((int)floorf(phase)) % WK_N; if (f < 0) f += WK_N;
    return ((WK_AIR[f] >> i) & 1) || ((WK_AIR[(f + 1) % WK_N] >> i) & 1);
  }
  void setHeight(float hh) { hT = clampWalkH(hh); }
  // 걸으며 수평 유지: 거른 IMU 기울기로 다리 길이를 천천히 (qc_legs 바퀴 주행과 같은 부호: 높은 쪽 다리를 짧게), 평균 높이는 그대로
  void level(const float up[3], float dt, float k = WK_LV_K) {
    float w = minf(1.0f, dt / WK_LV_TAU);
    upF[0] += w * (up[0] - upF[0]); upF[1] += w * (up[1] - upF[1]);
    if (k <= 0 || !moving) return;
    float m = 0;
    for (int i = 0; i < 4; i++) { lv[i] = clampf(lv[i] - k * dt * (PX[i] * upF[0] + PY[i] * upF[1]), -WK_LV_MAX, WK_LV_MAX); m += lv[i]; }
    for (int i = 0; i < 4; i++) lv[i] -= m / 4;
  }
  float ymEff(int i) const { return WK_YM[i] + (i < 2 ? cf[i] : 0.0f); }      // 지금 서 있을 발 앞뒤
  float ymEffT(int i) const { return WK_YM[i] + (i < 2 ? htAt(HT_CF, hT) : 0.0f); }   // 목표 높이에서 서 있을 발 앞뒤
  void step(float dt, float q[8]) {
    bool go = maxf(fabsf(tgt[0]), fabsf(tgt[1])) > WK_S_STOP;
    h += clampf(hT - h, -WK_H_RATE * dt, WK_H_RATE * dt);
    float cfT = htAt(HT_CF, h);
    for (int i = 0; i < 2; i++) if (isAir(i) && a > 0.5f) cf[i] += clampf(cfT - cf[i], -WK_CF_RATE * dt, WK_CF_RATE * dt);
    for (int i = 0; i < 4; i++) {
      float tg = (i == 0 || i == 2) ? tgt[0] : tgt[1];
      if (!go) tg = 0;
      if ((isAir(i) && a > 0.3f) || (a < 0.05f && !go && fabsf(tg) < 1e-6f))
        s[i] += clampf(tg - s[i], -WK_S_RATE * dt, WK_S_RATE * dt);
    }
    float smax = 0; for (int i = 0; i < 4; i++) smax = maxf(smax, fabsf(s[i]));
    float aT = (go || smax > 0.02f) ? 1.0f : 0.0f;
    a += clampf(aT - a, -WK_A_RATE * dt, WK_A_RATE * dt);
    moving = a > 0;
    if (moving) { phase += dt * htAt(HT_RATE, h); phase = fmodf(phase, (float)WK_N); }
    joints(q);
  }
  void joints(float q[8]) const {
    float f = floorf(phase), w = phase - f;
    int k0 = ((int)f) % WK_N, k1 = (k0 + 1) % WK_N;
    float dz = h - WK_HNOM, sf = htAt(HT_SF, h);
    for (int i = 0; i < 4; i++) {
      float fy = (1 - w) * pgmF(&WK_FOOT[k0][i][0]) + w * pgmF(&WK_FOOT[k1][i][0]);
      float fz = (1 - w) * pgmF(&WK_FOOT[k0][i][1]) + w * pgmF(&WK_FOOT[k1][i][1]);
      float sc = s[i] * (i < 2 ? sf : 1.0f);
      float y = ymEff(i) + yoff[i] + sc * (fy - WK_YM[i]);
      float up = fz - WK_ZG[i]; if (up > 0) up *= WK_LIFT_K;   // 발 든 구간만 더 높이 (실기: 발이 쓸림)
      float z = WK_ZG[i] + a * up - dz - off[i] - a * lv[i];
      ik(y, z, q[2 * i], q[2 * i + 1]);
    }
  }
  void stanceFeet(float y[4], float L[4]) const {      // 멈춰 섰을 때 발 (턱 넘기 다리 자세로 넘길 때)
    float dz = h - WK_HNOM;
    for (int i = 0; i < 4; i++) { y[i] = ymEff(i) + yoff[i]; L[i] = -(WK_ZG[i] - dz - off[i]); }
  }
  void setStance(const float y[4], const float L[4]) {  // 다리 자세 그대로에서 걷기 시작
    h = hT; cf[0] = cf[1] = htAt(HT_CF, h);           // 다리 자세에서 넘어올 땐 목표 높이로 서 있음
    float dz = h - WK_HNOM;
    for (int i = 0; i < 4; i++) { yoff[i] = y[i] - ymEff(i); off[i] = L[i] + WK_ZG[i] - dz; s[i] = 0; }
    a = 0;
  }
  bool irOk(int side) const {                          // 그 IR 을 믿을 수 있는 걸음 위상 (정강이가 바닥을 안 비춤)
    if (a < 0.05f) return true;
    float smin = s[0]; for (int i = 1; i < 4; i++) smin = minf(smin, s[i]);
    if (a < 0.9f || smin < 0.2f) return false;
    float f = fmodf(phase / WK_N, 1.0f);
    return side == 0 ? (f >= 10.0f / 12 || f < 4.0f / 12) : (f >= 4.0f / 12 && f < 10.0f / 12);
  }
  void velocity(float &v, float &w) const {
    float sl = (s[0] + s[2]) / 2, sr = (s[1] + s[3]) / 2;
    v = htAt(HT_V, h) * a * (sl + sr) / 2; w = htAt(HT_W, h) * a * (sr - sl) / 2;
  }
};

}  // namespace qc
