// qc_follow.h — 추종 모드 (12-19): ObjectFollowing 스케치 (우노, 리프트 로봇) 에서 물체 따라가기만 옮김.
//   앞 초음파로 앞 물체와 20 cm 유지 (19–21 cm 들어오면 멈춤, 17–23 cm 벗어나면 다시 움직임), 가까우면 후진.
//   45° 대각 초음파 (FL · FR) 를 앞으로 투영 (× cos 45°) 해서 앞보다 가까운 쪽으로 꺾음. 앞을 놓치면 본 쪽으로 제자리 돌며 1.2 s 찾고 멈춤.
//   리프트 · ToF · 빛 따라가기는 안 옮김. 거리 단위 m, 바퀴 −1…1.
#pragma once
#include "qc_base.h"

namespace qc {

struct FTune {
  float target = 0.20f, emergency = 0.05f, valid_max = 0.50f, valid_min = 0.02f;
  float enter_lo = 0.19f, enter_hi = 0.21f, exit_lo = 0.17f, exit_hi = 0.23f;
  float d_alpha = 0.85f, v_alpha = 0.35f, s_alpha = 0.50f;
  float kp = 2.93f, ki = 0.0244f, kd = 0.0366f, ks = 1.22f;   // 원본 PWM (0–4095) · cm 단위 → 바퀴 비율 · m (KP 120 → 120 × 100 / 4095)
  float u_min = 0.37f, u_max = 0.85f, u_rev = 0.39f;          // 원본 MIN_PWM 1500 · MAX 3500 · REVERSE 1600
  float arc_base = 0.073f, arc_max = 0.159f, steer_base = 0.54f, run_min = 0.42f, pivot = 0.59f;   // ARC_BASE 300 · ARC_MAX 650 · STEER_BASE_MIN 2200 · MOTOR_RUN_MIN 1700 · PIVOT 2400
  float side_front_margin = 0.07f, side_approach = 0.03f, side_compare = 0.045f;
  float search_t = 1.2f;
};
enum FState : uint8_t { F_TRACK, F_HOLD, F_BACK, F_SEARCH, F_LOST };
inline const char *fName(FState s) { static const char n[][7] QC_PROGMEM = {"TRACK", "HOLD", "BACK", "SEARCH", "LOST"}; return pstr(n[s]); }

struct Follow {
  FTune T;
  FState st = F_LOST;
  bool filt = false, velOk = false, hold = false, searching = false, locked = false;
  float center = 0, cPrev = 0, cVel = 0, integ = 0, steerS = 0, searchT0 = 0;
  int prevDir = 0, turn = 0, cand = 0, candN = 0; uint8_t miss = 0, hit = 0;
  float u[2] = {0, 0};

  void reset() { FTune k = T; *this = Follow(); T = k; }
  bool ok(float d) const { return !isNone(d) && d >= T.valid_min && d <= T.valid_max; }
  void resetPid() { integ = 0; prevDir = 0; }
  void resetDist() { filt = false; velOk = false; cVel = 0; resetPid(); }
  int decide(float F, float FL, float FR, float &err) {     // 원본 decideTurn: −1 왼쪽, +1 오른쪽 (원본 부호 그대로)
    err = 0;
    bool l = ok(FL), r = ok(FR); float front = filt ? center : F; bool c = ok(front);
    float lp = l ? FL * 0.70710678f : 0, rp = r ? FR * 0.70710678f : 0; int want = 0;
    if (c) {
      bool lc = l && lp <= front + T.side_front_margin, rc = r && rp <= front + T.side_front_margin;
      if (lc && rc) { err = lp - rp; if (fabsf(err) > T.side_compare) want = err < 0 ? -1 : 1; }
      else if (lc && lp < front - T.side_approach) want = -1;
      else if (rc && rp < front - T.side_approach) want = 1;
    } else {
      if (l && r) { err = lp - rp; if (fabsf(err) > T.side_compare) want = err < 0 ? -1 : 1; }
      else if (l) want = -1; else if (r) want = 1;
    }
    if (want != cand) { cand = want; candN = 1; } else if (candN < 2) candN++;
    if (candN >= 2) turn = cand;
    return turn;
  }
  float steerVal(int side, float err, bool both) {
    float want = 0;
    if (side) want = side * clampf(T.arc_base + T.ks * (both ? fabsf(err) : 0.09f), T.arc_base, T.arc_max);
    steerS = T.s_alpha * want + (1 - T.s_alpha) * steerS;
    if (!side && fabsf(steerS) < 0.0025f) steerS = 0;
    return steerS;
  }
  // 원본 arc: steer > 0 = 오른쪽 (왼 바퀴 빠름 · 오른 바퀴 느림 아님: 원본 a = base − steer 가 왼쪽) → 원본 그대로 왼 = base − s, 오른 = base + s
  //   원본 pivot(+1) = 왼 −, 오른 + (왼쪽으로 돎) 이고 decide +1 은 오른쪽 센서가 가까울 때 → 원본 로봇은 STEERING_DIR 로 맞춤. 여기선 가까운 쪽으로 돌게 부호를 정함.
  void arc(float base, float s, float o[2]) {
    if (fabsf(s) < 0.0025f) { o[0] = o[1] = base; return; }
    base = maxf(base, T.steer_base);
    float a = maxf(0.0f, base + s), b = maxf(0.0f, base - s);   // s > 0 → 오른쪽으로 (왼 바퀴 빠르게)
    o[0] = a < 0.003f ? 0 : clampf(a, T.run_min, 1.0f); o[1] = b < 0.003f ? 0 : clampf(b, T.run_min, 1.0f);
  }
  // 15 Hz. F 앞, FL · FR 45° 대각 [m] (NONE = 반사 없음)
  void step(float t, float dt, float F, float FL, float FR) {
    float o[2] = {0, 0};
    if (!ok(F)) {
      miss = miss < 255 ? miss + 1 : miss; hit = 0; resetDist(); hold = false;
      float e; int side = decide(F, FL, FR, e);
      if (miss < 2 || locked || !side || (ok(FL) && FL <= T.emergency) || (ok(FR) && FR <= T.emergency)) {
        if (!side) searching = false;
        st = locked ? F_LOST : F_SEARCH; u[0] = u[1] = 0; return;
      }
      if (!searching) { searching = true; searchT0 = t; st = F_SEARCH; u[0] = u[1] = 0; return; }
      if (t - searchT0 >= T.search_t) { locked = true; st = F_LOST; u[0] = u[1] = 0; return; }
      st = F_SEARCH;
      o[0] = side * T.pivot; o[1] = -side * T.pivot;      // 가까운 쪽 (side +1 = 오른쪽) 으로 제자리 회전
      u[0] = o[0]; u[1] = o[1]; return;
    }
    miss = 0; if (hit < 3) hit++;
    if (searching || locked) {
      if (hit < 2) { u[0] = u[1] = 0; return; }
      searching = false; locked = false; resetDist(); turn = cand = candN = 0; steerS = 0; hold = false;
    }
    if (F <= T.emergency) { hold = false; resetPid(); st = F_BACK; u[0] = u[1] = -T.u_rev; return; }
    if (!filt) { center = F; filt = true; } else center = T.d_alpha * F + (1 - T.d_alpha) * center;
    if (velOk) cVel = T.v_alpha * (center - cPrev) / dt + (1 - T.v_alpha) * cVel; else { cVel = 0; velOk = true; }
    cPrev = center;
    float err = center - T.target;
    if (hold) { if (center < T.exit_lo || center > T.exit_hi || F < T.exit_lo) { hold = false; resetPid(); } }
    else if (center >= T.enter_lo && center <= T.enter_hi) { hold = true; resetPid(); }
    float se; int side = decide(F, FL, FR, se);
    float s = steerVal(side, se, ok(FL) && ok(FR));
    if (hold) { resetPid(); st = F_HOLD; u[0] = u[1] = 0; return; }
    int dir = err > 0 ? 1 : -1;
    if (dir != prevDir) { integ = 0; prevDir = dir; }
    float nI = clampf(integ + err * dt, -0.40f, 0.40f);
    float dem = maxf(0.0f, dir * (T.kp * err + T.ki * 100 * nI + T.kd * 100 * cVel) / 100 * 100);
    if (dem < T.u_max - T.u_min) integ = nI;
    float p = clampf(T.u_min + dem, T.u_min, T.u_max);
    if (dir < 0) { st = F_BACK; o[0] = o[1] = -p; }
    else { st = F_TRACK; arc(p, s, o); }
    u[0] = o[0]; u[1] = o[1];
  }
};

}  // namespace qc
