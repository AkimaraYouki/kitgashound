#line 1 "/home/parksuho/arduino_quad/arduino/mission_esp32/qc_climb.h"
// qc_climb.h — 턱 넘기 상태머신 (climb.Climber 바퀴 섞는 판, level_climb=False · stair_mode=undo · smooth)
//   CREEP 좌우 따로 턱 면까지 → PUSH → SHIFT_B 발 앞으로·몸 올림 → SWING 앞왼·앞오 (IR 로 턱 높이, 넘어지려면 짚고 다시)
//   → DRIVE 뒷바퀴를 턱 면까지 → PUSH2 → SHIFT_F 발 뒤로 → SWING 뒤왼·뒤오 → DRIVE_OFF → SLOW_STOP → CENTER → DONE.
//   못 넘으면 UNDO(물러남) / ABORT → FAIL.
#pragma once
#include "qc_legs.h"
#include "qc_imu.h"

namespace qc {

// climb.CT 와 같은 값 (IR 은 시뮬 단위: 실기는 펌웨어 쪽 보정으로 같은 눈금에 맞춤)
constexpr float H_MAX_NOLEVEL = 0.085f;
constexpr float CREEP_PWM = 0.40f, IR_TOUCH = 1.0f, CREEP_MAX = 0.25f, PUSH_PWM = 0.30f, PUSH_T = 0.6f;
constexpr float SHIFT_FRONT = 0.03f, SHIFT_REAR = -0.10f, H_CLIMB = 0.17f, H_MID = 0.095f, OFF_D = 0.20f;
constexpr float K_LEVEL_CLIMB = 0.12f;
constexpr float CLIMB_TMAX = 60.0f, TREAD_DH = 0.004f, UNDO_PWM = 0.40f, UNDO_EXTRA = 0.15f, UNDO_ALL = 0.32f;
constexpr float SWING_FWD = 0.065f, SWING_FWD_REAR = 0.055f, V_LIFT = 0.08f, V_LOWER = 0.03f;
constexpr float TD_DZ = 0.003f, TD_BACK = 0.004f, CLR_REAR = 0.015f, H_FLAT = 0.006f;
constexpr float DRIVE_PWM = 0.45f, DRIVE_EXTRA = 0.03f, SETTLE_SW = 0.3f, MARGIN = 0.018f, MARGIN_MIN = 0.010f;
constexpr float A_LIFT = 0.40f, SW_OVERLAP = 0.006f, SW_OVERLAP_REAR = 0.010f, V_FAST = 0.08f, FAST_MARGIN = 0.015f;
constexpr float V_BACK = 0.10f, A_BACK = 3.0f, PWM_SLEW = 2.5f, STOP_T = 0.8f;
constexpr float TIP_DZ = 0.005f, TIP_COM_STEP = 0.008f;
constexpr float IR_SAT = 10.0f, IR_CUT = 1.0f, IR_K = 1.30f, IR_B = 0.0205f, IR_CLR = 0.015f;
// 12-03: 접촉 리밋 스위치는 다리를 들자마자 면에서 떨어져 높이 재기가 안 됨 → 끔 (climb.py ir_probe 와 같음)
constexpr bool IR_PROBE = false;   // 정강이 리밋 스위치 (12-02): 턱 = 1.30·l + 20.5 mm
constexpr float C_K_YAW = 4.0f, C_K_STEER = 0.30f, C_STEER_MAX = 0.35f;

enum CState : uint8_t { C_IDLE, C_CREEP, C_PUSH, C_SHIFT_B, C_SWING, C_DRIVE, C_PUSH2, C_SHIFT_F, C_STAIR, C_UNDO, C_DRIVE_OFF, C_SLOW_STOP, C_CENTER, C_ABORT, C_DONE, C_FAIL };
inline const char *cName(CState s) {
  static const char *n[] = {"IDLE", "CREEP", "PUSH", "SHIFT_B", "SWING", "DRIVE", "PUSH2", "SHIFT_F", "STAIR", "UNDO", "DRIVE_OFF", "SLOW_STOP", "CENTER", "ABORT", "DONE", "FAIL"};
  return n[s];
}
enum SwPh : uint8_t { SW_NONE, SW_PRE, SW_LIFT, SW_FWD, SW_FAST, SW_LOWER, SW_BACK, SW_SETTLE, SW_CATCH };

struct Climber {
  Legs *lg = nullptr; Ahrs *imu = nullptr;
  CState st = C_IDLE; float tNow = 0, tSt = 0, tStart = 0, odo = 0, mark = 0, u[2] = {0, 0};
  bool creepStop[2]; int q[2], qn = 0, qi = 0; bool qRear = false;
  SwPh ph = SW_NONE; int si = 0; float yLand, Llift, L0, dz0, t0, preT, preD, Hf[2];
  float swY0, swV, Lfast, Lback, Htouch, dzStart, dzMin, Hir, ir0, irNow; bool touchedF, tipped, irAbort;
  float Hlvl = 0, odoFront, driveD, undoD, dhT, failVal = 0, Hoff, comAdj = 0;
  const char *why = nullptr;

  void attach(Legs *l, Ahrs *i) { lg = l; imu = i; }
  void go(CState s) {
    if (s == C_DONE || s == C_FAIL) lg->climbMode(false); else if (s == C_UNDO || s == C_ABORT) lg->k = K_LEVEL_CLIMB;
    st = s; tSt = tNow; mark = odo;
  }
  void start(float t) {
    tNow = t; comAdj = 0; Hir = NONE; irAbort = false; tStart = t; lg->climbMode(true);
    creepStop[0] = creepStop[1] = false; odo = 0; why = nullptr; dhT = -1; ph = SW_NONE; Hf[0] = Hf[1] = 0; u[0] = u[1] = 0; Hlvl = 0;
    go(C_CREEP);
  }
  bool done() const { return st == C_DONE || st == C_FAIL; }
  void drv(float v, float yawErr, float out[2]) { float d = clampf(C_K_STEER * C_K_YAW * yawErr, -C_STEER_MAX, C_STEER_MAX); out[0] = v - d; out[1] = v + d; }
  float hdiff() {                                      // 앞바퀴가 뒷바퀴보다 높은 만큼 (피치 × 앞뒤 바퀴 거리)
    float wb = 0.17f + (lg->y[0] + lg->y[1] - lg->y[2] - lg->y[3]) * 0.5f;
    float s = clampf(imu->up[1], -0.99f, 0.99f);
    return wb * s / sqrtf(1 - s * s) + (lg->L[2] + lg->L[3] - lg->L[0] - lg->L[1]) * 0.5f;
  }
  void fail(const char *w, float v, CState next) { why = w; failVal = v; go(next); }
  void toUndo(const char *w, float v, float d) { undoD = d; fail(w, v, C_UNDO); }
  void toAbort() { for (int i = 0; i < 4; i++) if (lg->sw[i]) lg->join(i); lg->setY(0); lg->hLowTgt = RIDE_H; ph = SW_NONE; qn = 0; go(C_ABORT); }
  bool treadShort() {
    float dH = hdiff() - Hlvl;
    if (dH > TREAD_DH && tNow - tSt > 0.3f) { if (dhT < 0) dhT = tNow; } else dhT = -1;
    if (dhT >= 0 && tNow - dhT > 0.15f) { dhT = -1; toUndo("TREAD_SHORT", dH, odo - odoFront + UNDO_EXTRA); return true; }
    return false;
  }
  void beginSwing(int i, bool rear) {
    si = i; L0 = lg->L[i];
    float y0 = lg->y[i]; yLand = y0 + (rear ? SWING_FWD_REAR : SWING_FWD); swY0 = y0;
    Llift = rear ? maxf(minf(lg->L[0], lg->L[1]) - CLR_REAR, liftLen(yLand)) : maxf(liftLen(y0), liftLen(yLand));
    lg->lift(i); ph = SW_LIFT; swV = 0; dzStart = NONE; tipped = false; ir0 = irNow;
  }
  float expectL() {                                    // 착지 높이를 알면 닿을 다리 길이 (몸이 θ 들리면 Δy·sinθ 보정), 모르면 NONE
    float H;
    if (si == 0 && !isNone(Hir)) H = Hir; else if (si == 1 && Hf[0] > H_FLAT) H = Hf[0]; else if (si >= 2 && Hlvl > H_FLAT) H = Hlvl; else return NONE;
    float s = clampf(imu->up[1], -0.99f, 0.99f);
    return L0 - (H - (yLand - swY0) * s) / sqrtf(1 - s * s);
  }
  void joinLeg(float H) {
    int i = si;
    if (i < 2) Hf[i] = H;
    lg->swL[i] = lg->L[i]; lg->join(i);
    if (i == 0) lg->hLowTgt = lg->hLow; else if (i == 1 && H > H_FLAT) lg->hLowTgt = H_MID;
    lg->levelOn = true; ph = SW_SETTLE; t0 = tNow;
  }
  void touch(bool touched) {
    Htouch = touched ? L0 - lg->L[si] : 0; touchedF = touched;
    if (touched) { Lback = lg->L[si] - TD_BACK; ph = SW_BACK; swV = 0; } else joinLeg(0);
  }
  bool swingStep(float dt) {                           // true = 이 다리 끝
    int i = si;
    if (ph == SW_LIFT || ph == SW_FWD || ph == SW_FAST) {   // 드는 모서리가 가라앉음 = 무게중심이 밖 → 바로 내려 짚음
      if (isNone(dzStart)) dzStart = lg->dz[i];
      if (lg->dz[i] - dzStart < -TIP_DZ) { ph = SW_CATCH; swV = 0; tipped = true; dzMin = lg->dz[i]; lg->yt[i] = lg->y[i]; return false; }
    }
    if (ph == SW_CATCH) {
      float bottom = minf(L0 + 0.010f, reachLen(lg->y[i]));
      lg->swL[i] = smooth(lg->swL[i], swV, bottom, 0.15f, 1.5f, dt);
      dzMin = minf(dzMin, lg->dz[i]);
      if (lg->dz[i] - dzMin > TD_DZ || lg->L[i] >= bottom - 0.001f) { lg->yt[i] = lg->y[i]; joinLeg(0); }
      return false;
    }
    if (IR_PROBE && i == 0 && !qRear && isNone(Hir) && (ph == SW_LIFT || ph == SW_FWD) && ir0 >= IR_SAT) {   // 왼 IR 이 턱 면을 벗어남 = 턱 높이
      float l = L0 - lg->L[0];
      if (l > 0.003f && irNow < IR_CUT) {
        Hir = IR_K * l + IR_B;
        ev(tNow, QC_F("IR_HEIGHT"), Hir);
        if (Hir > H_MAX_NOLEVEL) { irAbort = true; lg->yt[0] = swY0; ph = SW_LOWER; dz0 = lg->dz[0]; t0 = tNow - 0.15f; swV = 0; lg->levelOn = false; return false; }
        Llift = maxf(Llift, L0 - Hir - IR_CLR);
      }
    }
    if (ph == SW_LIFT || ph == SW_FWD) lg->swL[i] = smooth(lg->swL[i], swV, Llift, V_LIFT, A_LIFT, dt);
    if (ph == SW_LIFT) { if (fabsf(lg->L[i] - Llift) < (qRear ? SW_OVERLAP_REAR : SW_OVERLAP)) { ph = SW_FWD; lg->yt[i] = yLand; } }
    else if (ph == SW_FWD) {
      if (fabsf(lg->y[i] - yLand) < 1e-3f && fabsf(lg->L[i] - Llift) < 1e-3f) {
        ph = SW_LOWER; dz0 = lg->dz[i]; t0 = tNow; swV = 0; lg->levelOn = false;
        float Le = expectL();
        if (!isNone(Le) && Le - FAST_MARGIN > lg->swL[i] + 0.002f) { ph = SW_FAST; Lfast = Le - FAST_MARGIN; }
      }
    } else if (ph == SW_FAST) {
      lg->swL[i] = smooth(lg->swL[i], swV, Lfast, V_FAST, A_LIFT, dt);
      if (tNow - t0 > 0.1f && lg->dz[i] - dz0 > TD_DZ) touch(true);
      else if (fabsf(lg->L[i] - Lfast) < 1e-3f && swV == 0) { ph = SW_LOWER; dz0 = lg->dz[i]; t0 = tNow - 0.15f; }
    } else if (ph == SW_LOWER) {
      if (tNow - t0 < 0.1f) { dz0 = lg->dz[i]; return false; }
      float bottom = minf(L0 + 0.004f, reachLen(lg->y[i]));
      lg->swL[i] = smooth(lg->swL[i], swV, bottom, V_LOWER, A_LIFT, dt);
      bool touched = lg->dz[i] - dz0 > TD_DZ;
      bool floor = lg->L[i] >= bottom - 0.001f || tNow - t0 > (bottom - Llift) / V_LOWER + 2.0f;
      if (touched || floor) {
        touch(touched);
        if (i < 2 && !touched && !tipped && !irAbort) { fail("TOO_HIGH_FRONT", 0, C_ABORT); toAbort(); }
      }
    } else if (ph == SW_BACK) {
      lg->swL[i] = smooth(lg->swL[i], swV, Lback, V_BACK, A_BACK, dt);
      if (fabsf(lg->L[i] - Lback) < 5e-4f && swV == 0) joinLeg(Htouch);
    } else if (ph == SW_SETTLE) return tNow - t0 > SETTLE_SW;
    return false;
  }
  // 50 Hz. ir: 정강이 IR (왼·오), yawErr: 목표 방향 − 지금 방향
  void step(float t, float dt, const float ir[2], float yawErr) {
    tNow = t;
    float um = (u[0] + u[1]) * 0.5f, out[2] = {0, 0};
    irNow = ir[0];
    if (fabsf(um) > 0.05f && (u[0] > 0) == (u[1] > 0)) odo += (V_A * um + (um > 0 ? V_B : -V_B)) * dt;
    lg->sense(imu->up);
    if (st != C_DONE && st != C_FAIL && st != C_ABORT && st != C_UNDO && st != C_IDLE && tNow - tStart > CLIMB_TMAX) { fail("TIMEOUT", CLIMB_TMAX, C_ABORT); toAbort(); }
    switch (st) {
      case C_CREEP:
        for (int k = 0; k < 2; k++) if (ir[k] >= IR_TOUCH) creepStop[k] = true;
        if (creepStop[0] && creepStop[1]) go(C_PUSH);
        else if (odo - mark > CREEP_MAX) fail("NO_FACE", 0, C_FAIL);
        else { out[0] = creepStop[0] ? 0 : CREEP_PWM; out[1] = creepStop[1] ? 0 : CREEP_PWM; }
        break;
      case C_PUSH:
        out[0] = out[1] = PUSH_PWM;
        if (tNow - tSt > PUSH_T) { lg->setY(SHIFT_FRONT); lg->hLowTgt = H_CLIMB; go(C_SHIFT_B); }
        break;
      case C_SHIFT_B:
        if (lg->settled() && tNow - tSt > 0.5f) { q[0] = 0; q[1] = 1; qn = 2; qi = 0; qRear = false; ph = SW_NONE; go(C_SWING); }
        break;
      case C_SWING:
        if (ph == SW_NONE) {
          int i = q[qi]; float D;
          float m = preShift(lg->yt, i, qRear ? SWING_FWD_REAR : SWING_FWD, MARGIN, comAdj, D);
          if (m < MARGIN_MIN) { qn = 0; toUndo("COM_MARGIN", m, odo + UNDO_EXTRA); break; }
          for (int j = 0; j < 4; j++) lg->yt[j] += D;
          preT = tNow; preD = D; ph = SW_PRE;
        } else if (ph == SW_PRE) {
          if (lg->settled() && tNow - preT > (fabsf(preD) > 1e-4f ? 0.15f : 0)) beginSwing(q[qi], qRear);
        } else if (swingStep(dt)) {
          ph = SW_NONE;
          if (irAbort) { fail("TOO_HIGH_IR", Hir, C_ABORT); toAbort(); break; }
          if (tipped) { comAdj -= TIP_COM_STEP; ev(tNow, QC_F("TIP_CATCH"), comAdj); break; }
          if (++qi < qn) break;
          if (!qRear) {
            if (maxf(Hf[0], Hf[1]) < H_FLAT) { fail("TOO_HIGH_FLOOR", 0, C_ABORT); toAbort(); break; }
            float yf = (lg->y[0] + lg->y[1]) * 0.5f, yr = (lg->y[2] + lg->y[3]) * 0.5f;
            float frontC = -WHEEL_R + SWING_FWD;
            driveD = -(frontC - (0.17f + yf - yr) + WHEEL_R) + DRIVE_EXTRA;
            go(C_DRIVE);
          } else go(C_DRIVE_OFF);
        }
        break;
      case C_DRIVE:
        if (tNow - tSt < 0.05f) {
          Hlvl = hdiff(); odoFront = odo;
          if (Hlvl > H_MAX_NOLEVEL) { toUndo("TOO_HIGH_PITCH", Hlvl, odo + UNDO_EXTRA); break; }
        }
        drv(DRIVE_PWM, yawErr, out);
        if (treadShort()) { out[0] = out[1] = 0; break; }
        if (odo - mark >= driveD) go(C_PUSH2);
        break;
      case C_PUSH2:
        out[0] = out[1] = PUSH_PWM;
        if (treadShort()) { out[0] = out[1] = 0; break; }
        if (tNow - tSt > PUSH_T) { lg->setY(SHIFT_REAR); go(C_SHIFT_F); }
        break;
      case C_SHIFT_F:
        if (lg->settled() && tNow - tSt > 0.5f) { q[0] = 2; q[1] = 3; qn = 2; qi = 0; qRear = true; ph = SW_NONE; go(C_SWING); }
        break;
      case C_STAIR:
        toUndo("STAIR_AHEAD", 0, UNDO_ALL);
        break;
      case C_UNDO:
        drv(-UNDO_PWM, yawErr, out);
        if (mark - odo >= undoD) { lg->setY(0); lg->hLowTgt = RIDE_H; out[0] = out[1] = 0; go(C_ABORT); }
        break;
      case C_DRIVE_OFF: {
        if (tNow - tSt < 0.05f) Hoff = hdiff();
        drv(DRIVE_PWM, yawErr, out);
        float dH = hdiff() - Hoff;
        if (dH > TREAD_DH && tNow - tSt > 0.3f) { if (dhT < 0) dhT = tNow; } else dhT = -1;
        if (dhT >= 0 && tNow - dhT > 0.15f) { dhT = -1; out[0] = out[1] = 0; go(C_STAIR); }
        else if (odo - mark >= OFF_D) go(C_SLOW_STOP);
        break;
      }
      case C_SLOW_STOP:
        drv(DRIVE_PWM * maxf(0.0f, 1 - (tNow - tSt) / STOP_T), yawErr, out);
        if (tNow - tSt > STOP_T + 0.4f) { lg->setY(0); lg->hLowTgt = RIDE_H; go(C_CENTER); }
        break;
      case C_CENTER:
        if (lg->settled() && tNow - tSt > 0.5f) {
          float spread = fabsf(hdiff()) + 0.17f * fabsf(imu->up[0]);
          if (spread > maxf(0.012f, 0.5f * Hlvl)) fail("REAR_NOT_UP", spread, C_FAIL);
          else go(why ? C_FAIL : C_DONE);
        }
        break;
      case C_ABORT:
        if (tNow - tSt < 0.6f) out[0] = out[1] = -0.4f;
        if (lg->settled() && tNow - tSt > 1.0f) go(C_FAIL);
        break;
      default: break;
    }
    lg->update(dt);
    u[0] = toward(u[0], out[0], PWM_SLEW * dt); u[1] = toward(u[1], out[1], PWM_SLEW * dt);
  }
};

}  // namespace qc
