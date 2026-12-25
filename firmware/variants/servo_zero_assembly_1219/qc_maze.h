#line 1 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/qc_maze.h"
// qc_maze.h — 미로 모드 (maze_nav.MazeController 와 같은 식): 0.5 m 칸 단위 오른손 법칙, 지도 없음.
//   칸 가운데에서 좌·앞·우 (최근 4 번 중앙값) → 오른쪽 > 앞 > 왼쪽 > 뒤 → 회전 중심 맞춰 전진 → 돌기 → 한 칸 이동 (앞벽 절대 기준·기둥 보정).
#pragma once
#include "qc_base.h"

namespace qc {

struct ZTune {
  float rate_hz = 15, cell = 0.50f, v_fwd = 0.65f, v_turn = 0.80f, turn_min = 0.50f, icr_y = -0.059f;
  float turn_slow = 25 * DEG, turn_tol = 3 * DEG, turn_tmax = 6.0f, wall = 0.33f, front_stop = 0.135f, lead = 0.03f;
  float d_ref = 0.1775f, k_yaw = 4.0f, k_c = 12.0f, k_align = 1.0f, align_emax = 0.04f, b_max = 10 * DEG;
  float decide_wait = 0.6f, stuck_t = 1.5f, backup_t = 0.4f, backup_pwm = 0.6f, k_steer = 0.30f, steer_max = 0.35f;
  float safe = 0.09f, settle = 0.25f, v_est = 0.30f, wall_on = 0.30f, wall_off = 0.36f, post_travel = 0.273f;
  float post_lo = 0.15f, post_hi = 0.42f, mq2_alarm = 150.0f, out_open = 0.80f, front_ref_max = 2.6f;
  // 12-19 미로 칸 폭 (앱 C,Z,mm): 칸에 따라 바뀌는 거리값을 칸 0.50 m 기본값과 같은 관계로 다시 계산 (0.50 이면 위 값 그대로)
  //   옆 센서는 몸 중심에서 옆 0.0725 m, 앞 센서는 앞 0.115 m, 옆 센서가 몸 중심보다 뒤 0.023 m
  void setCell(float c) {
    cell = c; d_ref = c / 2 - 0.0725f; front_stop = c / 2 - 0.115f; post_travel = c / 2 + 0.023f;
    wall_on = d_ref + 0.245f * c; wall_off = d_ref + 0.365f * c; wall = d_ref + 0.305f * c;
    post_lo = 0.30f * c; post_hi = 0.84f * c; out_open = 1.6f * c;
  }
  void walkPreset() {                                  // 12-19 걸어서 미로: 제자리 회전 중심 = 몸 가운데, 회전 · 진행이 느림
    // SIL: 칸 0.7 m 이상이면 4/4 접촉 0, 0.5 m 칸은 걷는 발이 회전 때 벽을 스침 (회전 느리게 해도 2–8 번)
    icr_y = 0; turn_tmax = 15; stuck_t = 3.0f; v_est = 0.15f; settle = 0.5f;
  }
};
enum ZState : uint8_t { Z_SETTLE, Z_DECIDE, Z_PRE, Z_TURN, Z_MOVE_START, Z_MOVE, Z_BACKUP, Z_DONE };
inline const char *zName(ZState s) { static const char n[][11] QC_PROGMEM = {"SETTLE", "DECIDE", "PRE", "TURN", "MOVE_START", "MOVE", "BACKUP", "DONE"}; return pstr(n[s]); }
constexpr float WAIT = -2e9f;                          // 판단 보류 (측정 실패가 겹침)

struct Maze {
  ZTune T;
  ZState st = Z_SETTLE, next = Z_DECIDE; float tSt = 0, tNow = 0;
  float yaw = 0, yawGrid = 0, b = 0, travel = 0, fPrev = NONE, vEst = 0.30f; int cells = 0;
  float hist[6][3]; int histN = 0;
  int turnSign = 1; float pendingTurn = 0, preTravel = 0, afterTurnTravel = 0;
  bool progressing = false; float progT = 0, progTravel = 0, fTarget = NONE;
  bool blockF = false, probe = false;
  bool gasHold = false, gasLatch = false;                // 12-19 가스: 멈췄다가 앱 확인 (R) 으로 이어감, 80 % 아래로 내려가야 다시 경보                   // probe: 앞에 칸 벽이 아닌 무언가 (낮은 턱 의심) → 스위치 닿을 때까지 다가감                                  // 12-19 턱 넘기 실패 → 다음 판단에서 앞 = 막힘 (초음파는 낮은 턱을 못 봄)
  bool sideKnown = false, candOk = false, postDone = false; int sideL = -1, sideR = -1, candL = -1, candR = -1, sideN = 0;   // -1 모름, 0 없음, 1 벽
  float u[2] = {0, 0};

  void reset(const ZTune &t) { ZTune k = t; this->~Maze(); new (this) Maze(); T = k; vEst = T.v_est; }   // 12-19: 임시 객체 없이
  float yawT() const { return wrapf(yawGrid + b); }
  void go(ZState s) { st = s; tSt = tNow; }
  static bool open(float d, float th) { return isNone(d) || d > th; }
  float med(int i, bool final) const {                 // 최근 4 번 중 유효 2 개 이상 → 중앙값(위쪽), 4 번 다 실패 → NONE(열림), 그 밖 → 보류
    int n0 = histN < 4 ? 0 : histN - 4; float v[4]; int n = 0;
    for (int k = n0; k < histN; k++) if (!isNone(hist[k][i])) v[n++] = hist[k][i];
    if (n >= 2) { for (int a = 1; a < n; a++) { float x = v[a]; int j = a - 1; while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; } v[j + 1] = x; } return v[n / 2]; }
    if (histN - n0 >= 4 && n == 0) return NONE;
    if (final) return n ? v[0] : NONE;
    return WAIT;
  }
  void beginTurn() {
    yawGrid = wrapf(yawGrid + pendingTurn); turnSign = pendingTurn > 0 ? 1 : -1;
    afterTurnTravel = fabsf(T.icr_y); go(Z_TURN);
  }
  void startMove(float F, float travel0) {
    travel = travel0; fPrev = F; fTarget = NONE;
    if (!isNone(F) && F < T.front_ref_max) { int n = (int)lroundf((F - T.front_stop) / T.cell); if (n >= 1) fTarget = T.front_stop + (n - 1) * T.cell; }
    sideKnown = false; candOk = false; sideN = 0; postDone = false;
    progT = tNow; progTravel = 0; progressing = false; go(Z_MOVE);
  }
  // 12-19 미로 자동 턱 (리밋 스위치): 칸 이동 중 턱을 넘으면 넘은 거리만큼 더하고 그 칸 이동을 이어감, 못 넘으면 앞을 막힘으로 다시 판단
  void climbDone(float t, bool ok, float dist, float F) {   // F: 지금 앞 거리 → 앞 벽 기준으로 칸 가운데까지 새로 (넘은 거리는 부정확, 12-19 SIL)
    tNow = t; fPrev = NONE; progT = t;
    probe = false;
    if (ok) { ev(t, QC_F("CLIMB_DONE"), dist); startMove(F, 0); }
    else { ev(t, QC_F("CLIMB_FAIL"), dist); blockF = true; next = Z_DECIDE; go(Z_SETTLE); }
  }
  bool resume(float t) {                               // 12-19 앱 확인: 멈춘 상태 그대로 이어감 (시간 판정은 새로)
    if (!gasHold) return false;
    gasHold = false; tNow = t; tSt = t; progT = t; fPrev = NONE; ev(t, QC_F("RESUME")); return true;
  }
  void post(float L, float R) {                        // 옆벽 있음↔없음이 2 번 이어 바뀌면 칸 경계 → 이동 거리 보정 (한 번만)
    auto state = [&](float dv, int prev) { if (!isNone(dv) && dv < T.wall_on) return 1; if (isNone(dv) || dv > T.wall_off) return 0; return prev; };
    int cl = state(L, sideKnown ? sideL : -1), cr = state(R, sideKnown ? sideR : -1);
    if (!sideKnown) { sideL = cl; sideR = cr; sideKnown = true; return; }   // 처음 한 번은 그대로 기준
    if (cl != sideL || cr != sideR) {
      if (candOk && cl == candL && cr == candR) sideN++; else { candL = cl; candR = cr; candOk = true; sideN = 1; }
      if (sideN >= 2) {
        if (!postDone && travel >= T.post_lo && travel <= T.post_hi) { ev(tNow, QC_F("POST"), travel); travel = T.post_travel; postDone = true; }
        sideL = cl; sideR = cr; candOk = false; sideN = 0;
      }
    } else { candOk = false; sideN = 0; }
  }
  void spin(float err, float o[2]) {
    float mag = fabsf(err) > T.turn_slow ? T.v_turn : maxf(T.turn_min, T.v_turn * fabsf(err) / T.turn_slow);
    float uu = err > 0 ? mag : -mag; o[0] = -uu; o[1] = uu;
  }
  // 15 Hz
  void step(float t, float dt, float F, float FL, float FR, float L, float R, float yawNow, float mq2) {
    tNow = t; yaw = yawNow;
    if (histN == 6) { for (int k = 0; k < 5; k++) for (int i = 0; i < 3; i++) hist[k][i] = hist[k + 1][i]; histN = 5; }
    hist[histN][0] = F; hist[histN][1] = L; hist[histN][2] = R; histN++;
    float o[2] = {0, 0};
    if (!gasHold && mq2 < 0.8f * T.mq2_alarm) gasLatch = false;
    if (st != Z_DONE && !gasHold && !gasLatch && mq2 > T.mq2_alarm) { ev(t, QC_F("GAS"), mq2); out.put(QC_F("GAS_ALERT,t=%.1f,maze_cells=%d,gas=%.0f"), t, cells, mq2); gasHold = gasLatch = true; }
    if (gasHold) { u[0] = u[1] = 0; return; }
    switch (st) {
      case Z_DONE: break;
      case Z_SETTLE: if (t - tSt >= T.settle) go(next); break;
      case Z_DECIDE: {
        bool final = t - tSt > T.decide_wait;
        float f = med(0, final), l = med(1, final), r = med(2, final);
        if (f == WAIT || l == WAIT || r == WAIT) break;
        // 12-19 앞이 내 칸 경계 벽 (≈ front_stop) 보다 6 cm 넘게 멀고 다음 벽보다 가까움 = 미로 벽 아님 → 낮은 턱 의심 (초음파는 5 cm 판을 21 cm 까지 봄)
        bool sus = !blockF && !isNone(f) && f > T.front_stop + 0.06f && f < T.wall;
        bool oL = open(l, T.wall), oF = (open(f, T.wall) || sus) && !blockF, oR = open(r, T.wall);
        blockF = false;
        if (open(l, T.out_open) && open(f, T.out_open) && open(r, T.out_open) && cells > 0) { ev(t, QC_F("OUT")); out.put(QC_F("MAZE_OUT,t=%.1f,cells=%d"), t, cells); go(Z_DONE); break; }
        float tr = oR ? -HALF_PI_F : (oF ? 0.0f : (oL ? HALF_PI_F : PI_F));
        ev(t, QC_F("DECIDE"), tr / DEG);
        if (tr == 0.0f) { startMove(sus ? NONE : f, 0); probe = sus; if (sus) ev(t, QC_F("PROBE"), f); }
        else { pendingTurn = tr; preTravel = 0; fPrev = f; if (fabsf(T.icr_y) > 0.005f) go(Z_PRE); else beginTurn(); }
        break;
      }
      case Z_PRE: {                                    // 회전 중심을 칸 가운데로: −icr_y 만큼 전진
        if (!isNone(F) && !isNone(fPrev) && fPrev - F >= 0 && fPrev - F < 0.08f) preTravel += fPrev - F;
        else if (isNone(F) || isNone(fPrev)) preTravel += vEst * dt;
        fPrev = F;
        if (preTravel >= fabsf(T.icr_y) - 0.01f) { beginTurn(); break; }
        float w = T.k_yaw * wrapf(yawT() - yaw), d = clampf(T.k_steer * w, -T.steer_max, T.steer_max);
        o[0] = 0.5f - d; o[1] = 0.5f + d;
        break;
      }
      case Z_TURN: {
        float err = wrapf(yawT() - yaw);
        if (fabsf(err) > 170 * DEG) err = turnSign * fabsf(err);
        if (fabsf(err) < T.turn_tol || err * turnSign < 0 || t - tSt > T.turn_tmax) { next = Z_MOVE_START; go(Z_SETTLE); }
        else spin(err, o);
        break;
      }
      case Z_MOVE_START: startMove(med(0, true), afterTurnTravel); afterTurnTravel = 0; break;
      case Z_MOVE: {
        if (isNone(F)) { travel += vEst * dt; fPrev = NONE; }
        else {
          if (!isNone(fPrev)) {
            float dF = fPrev - F;
            if (dF >= 0 && dF < 0.08f) { travel += dF; vEst = 0.8f * vEst + 0.2f * dF / dt; progressing = dF > 0.003f; }
            else if (dF >= 0.08f) travel += vEst * dt;
          }
          fPrev = F;
        }
        post(L, R);
        if (travel - progTravel > 0.02f) { progT = t; progTravel = travel; }
        else if (t - progT > T.stuck_t) { ev(t, QC_F("STUCK"), travel); go(Z_BACKUP); o[0] = o[1] = -T.backup_pwm; break; }
        bool done = !isNone(fTarget) ? ((!isNone(F) && F <= fTarget + T.lead) || travel >= T.cell + 0.20f)
                                     : (travel >= T.cell - T.lead || (!probe && !isNone(F) && F <= T.front_stop + T.lead));
        if (probe && !isNone(F) && F < 0.08f) { ev(t, QC_F("PROBE_TALL"), F); probe = false; blockF = true; next = Z_DECIDE; go(Z_SETTLE); break; }   // 높은 것: 멈추고 앞 = 막힘
        if (done) { cells++; probe = false; next = Z_DECIDE; go(Z_SETTLE); break; }
        bool wL = !open(L, T.wall), wR = !open(R, T.wall);
        float e = wL && wR ? (L - R) / 2 : (wR ? T.d_ref - R : (wL ? L - T.d_ref : 0));
        if (wL && wR && sideKnown && sideL == 1 && sideR == 1 && fabsf(e) < T.align_emax && progressing) b = clampf(b + T.k_align * e * dt, -T.b_max, T.b_max);
        progressing = false;
        float w = T.k_yaw * wrapf(yawT() - yaw) + T.k_c * e;
        if (!isNone(FL) && FL < T.safe) w -= 1.0f;
        if (!isNone(FR) && FR < T.safe) w += 1.0f;
        float d = clampf(T.k_steer * w, -T.steer_max, T.steer_max);
        o[0] = T.v_fwd - d; o[1] = T.v_fwd + d;
        break;
      }
      case Z_BACKUP:
        if (t - tSt >= T.backup_t) { progT = t; progTravel = travel; fPrev = NONE; go(Z_MOVE); }
        else o[0] = o[1] = -T.backup_pwm;
        break;
    }
    u[0] = o[0]; u[1] = o[1];
  }
};

}  // namespace qc
