#line 1 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/qc_climb.h"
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
constexpr float TREAD_SHORT_DH = 0.012f;               // 앞바퀴 못 얹힘 판정: 미는 동안 4 mm · 0.15 s 는 실기 서보 처짐에 걸림 (12-18 실기 7 mm) → 12 mm · 0.3 s
constexpr float CREEP_PWM = 0.40f, IR_TOUCH = 1.0f, CREEP_MAX = 0.25f, PUSH_PWM = 0.30f, PUSH_T = 0.6f;
constexpr float SHIFT_FRONT = -0.02f, SHIFT_REAR = -0.08f, H_CLIMB = 0.17f, H_MID = 0.095f, OFF_D = 0.10f;   // OFF_D 0.20 → 0.10 (12-18 실기 턱 블록 끝에서 앞바퀴 떨어짐)
constexpr float K_LEVEL_CLIMB = 0.12f;
constexpr float CLIMB_TMAX = 60.0f, TREAD_DH = 0.004f, UNDO_PWM = 0.40f, UNDO_EXTRA = 0.15f, UNDO_ALL = 0.32f;
// 12-19 자동 턱: 턱 면에 붙인 뒤 autoBackD 만큼 후진하고 넘기 (리깅 표는 앞바퀴가 턱에서 0–30 mm 일 때 확정), 수동 K 명령은 안 함
//   거리는 앱 C,K,mm (기본 20, 0 = 후진 안 함). 바퀴 세기로 어림한 거리, 시간 상한 = 0.4 s + 20 s/m × 거리
constexpr float BACKOFF_PWM = 0.30f, BACKOFF_D = 0.015f, BACKOFF_TMAX = 0.4f, REAR_BACK_D = 0.020f;   // REAR_BACK_D: 뒷다리 들기 전에도 살짝 후진 (12-19)   // 12-18: 턱 면에 닿은 채 다리를 들면 바퀴가 면에 끌림 → 살짝 후진 뒤 다리를 쭉 뻗어 놓음
constexpr float REAR_EXT = 0.10f, FRONT_PULL = -0.06f, REAR_LIFT_PWM = 0.35f, LEAN_L = 0.010f, REAR_UP_CLR = 0.012f, REAR_PUSH = 0.025f, WHEEL_GAP = 2 * WHEEL_R + 0.012f;   // REAR_PUSH: 첫 뒷다리 올린 뒤 그 다리를 펴는 길이   // LEAN_L: 뒷다리 들기 전 같은 쪽 앞다리를 늘여 몸을 반대쪽으로 기울임 (12-19 실기 뒷왼 들 때 롤 −30°)   // REAR_LIFT_PWM: 뒷다리 들 때 그쪽 바퀴 앞으로 (12-18 실기: 턱 면 마찰로 안 들림)                      // 12-18: 뒷다리 들기 전 뒷다리를 끝까지 폄 (몸 반듯 · 무게중심 앞으로 비침)
constexpr float P_FRONT_Y = 0.040f, P_REAR_Y = -0.030f, P_NOSE = 0.030f, P_COM_FWD = 0.0f, P_FDROP = 0.020f, P_SWING_REAR = 0.080f;   // 12-19 사용자 순서 (수동): 앞발 앞에 두고 코 숙임 → 전진해 뒷바퀴 붙임 → 뒷다리 하나 → 무게중심 앞으로 → 나머지
constexpr float FRONT_Y_REAR = -0.140f, FRONT_Y_REAR2 = -0.140f;   // 12-19 사용자 사진: 먼저 드는 뒷다리 쪽 앞발은 앞(뒷바퀴를 턱 안쪽 깊이), 반대 앞발은 뒤(마지막 뒷다리 들 때 대각선 받침)   // 12-19 사용자 사진: 뒷다리 단계에선 앞발을 고관절 가까이(앞쪽)에 둬야 뒷바퀴를 턱 안쪽 깊이 놓을 자리가 생김
constexpr float SWING_FWD = 0.085f, SWING_FWD_REAR = 0.055f, V_LIFT = 0.08f, V_LOWER = 0.03f;
constexpr float V_LIFT_REAR = 0.14f, A_LIFT_REAR = 0.9f;   // 12-18: 뒷다리는 빨리 들어 한 발로 버티는 시간을 줄임 (뒤 대각선으로 넘어짐)
constexpr float TD_DZ = 0.003f, TD_BACK = 0.004f, CLR_REAR = 0.015f, H_FLAT = 0.006f;
constexpr float DRIVE_PWM = 0.45f, DRIVE_EXTRA = 0.03f, SETTLE_SW = 0.3f, MARGIN = 0.018f, MARGIN_MIN = 0.010f;
constexpr float A_LIFT = 0.40f, SW_OVERLAP = 0.006f, SW_OVERLAP_REAR = 0.010f, V_FAST = 0.08f, FAST_MARGIN = 0.015f;
constexpr float V_BACK = 0.10f, A_BACK = 3.0f, PWM_SLEW = 2.5f, STOP_T = 0.8f;
constexpr float TIP_DZ = 0.005f, TIP_COM_STEP = 0.008f;
constexpr float IR_SAT = 10.0f, IR_CUT = 1.0f, IR_K = 1.30f, IR_B = 0.0205f, IR_CLR = 0.015f;
// 12-03: 접촉 리밋 스위치는 다리를 들자마자 면에서 떨어져 높이 재기가 안 됨 → 끔 (climb.py ir_probe 와 같음)
constexpr bool IR_PROBE = false;   // 정강이 리밋 스위치 (12-02): 턱 = 1.30·l + 20.5 mm
constexpr float C_K_YAW = 4.0f, C_K_STEER = 0.30f, C_STEER_MAX = 0.35f;

enum CState : uint8_t { C_IDLE, C_CREEP, C_PUSH, C_SHIFT_B, C_SWING, C_DRIVE, C_PUSH2, C_SHIFT_F, C_STAIR, C_UNDO, C_DRIVE_OFF, C_SLOW_STOP, C_CENTER, C_ABORT, C_DONE, C_FAIL, C_BACKOFF, C_REFOOT, C_BACK0 };   // C_BACKOFF 는 끝에 (번호 안 바뀌게)
inline const char *cName(CState s) {
  static const char n[][10] QC_PROGMEM = {"IDLE", "CREEP", "PUSH", "SHIFT_B", "SWING", "DRIVE", "PUSH2", "SHIFT_F", "STAIR", "UNDO", "DRIVE_OFF", "SLOW_STOP", "CENTER", "ABORT", "DONE", "FAIL", "BACKOFF", "REFOOT", "BACK0"};
  return pstr(n[s]);
}
enum SwPh : uint8_t { SW_NONE, SW_PRE, SW_LIFT, SW_FWD, SW_FAST, SW_LOWER, SW_BACK, SW_SETTLE, SW_CATCH };

struct Climber {
  Legs *lg = nullptr; Ahrs *imu = nullptr;
  CState st = C_IDLE; float tNow = 0, tSt = 0, tStart = 0, odo = 0, mark = 0, u[2] = {0, 0};
  bool creepStop[2]; int q[2], qn = 0, qi = 0; bool qRear = false;
  SwPh ph = SW_NONE; int si = 0; float yLand, Llift, L0, dz0, t0, preT, preD, Hf[2];
  float swY0, swV, Lfast, Lback, Htouch, dzStart, dzMin, Hir, ir0, irNow; bool touchedF, tipped, irAbort;
  float backD = 0; bool backRear = false;                                      // 앞다리 들기 전 실제로 물러난 거리
  bool brake = false;                                   // 바퀴 네 개 잠금 (지금은 안 씀)
  float autoBackD = 0.020f;                             // 자동 턱 감지 후 후진 거리 [m] (Robot 이 앱 설정 C,K 로 채움, start 가 안 지움)
  float spd = 1.0f;                                     // 턱 넘기 바퀴 세기 배율 (K,높이,% 로 지정, 12-18)
  int8_t leanI = -1, pushI = -1; float pushD = 0; bool pseq = false;                                   // 기울이려고 늘인 앞다리 (−1 = 없음)
  float spinT = 0.4f, tSpin = NONE;                     // 뒷다리 들 때 바퀴 앞으로 돌리는 시간 s (12-18 실기 0.4 s 성공), 시작 시각
  float driveT = -1;                                    // 앞다리 올린 뒤 앞으로 가는 시간 s (K,높이,%,ms), 0 = 안 감 (밀기도 안 함), 음수 = 거리 기준 (앱)
  float Hlvl = 0, odoFront, driveD, undoD, dhT, failVal = 0, Hoff, comAdj = 0;
  const char *why = nullptr;
  bool raw = false;                                    // 수동 턱 넘기 (K): 안전장치 (되돌아 나오기 · 중단 판정) 전부 끔, 12-18 사용자 실기 시험용

  void attach(Legs *l, Ahrs *i) { lg = l; imu = i; }
  void go(CState s) {
    if (s == C_DONE || s == C_FAIL) lg->climbMode(false); else if (s == C_UNDO || s == C_ABORT) lg->k = K_LEVEL_CLIMB;
    st = s; tSt = tNow; mark = odo;
  }
  void start(float t) {
    tNow = t; comAdj = 0; Hir = NONE; irAbort = false; tStart = t; lg->climbMode(true); raw = false;
    creepStop[0] = creepStop[1] = false; odo = 0; why = nullptr; backD = 0; backRear = false; brake = false; spd = 1.0f; spinT = 0.4f; tSpin = NONE; driveT = -1; leanI = -1; pushI = -1; pseq = false; dhT = -1; ph = SW_NONE; Hf[0] = Hf[1] = 0; u[0] = u[1] = 0; Hlvl = 0;
    go(C_CREEP);
  }
  void startManual(float t, float H) {                 // 수동 턱 넘기 (12-18): 앞바퀴를 턱 면 가까이 대 놓고 시작, 높이는 앱이 알려 줌 (스위치 없이)
    start(t); Hir = H; creepStop[0] = creepStop[1] = true; raw = true;
    for (int i = 0; i < 4; i++) lg->o[i] = 0;          // 12-19: 앞 시도의 다리 길이 보정이 남아 시작부터 기울던 것 → 네 다리 같게
    go(C_PUSH);
  }
  bool done() const { return st == C_DONE || st == C_FAIL; }
  void posture() {                                      // 사용자 순서 자세: 앞발 고관절 앞, 뒷발 살짝 뒤, 뒷다리 = 앞다리 + 턱 + P_NOSE (코 숙임, 닿는 한계면 전체가 낮아짐)
    float y[4] = {P_FRONT_Y, P_FRONT_Y, P_REAR_Y, P_REAR_Y}; lg->setYs(y);
    float oa = (lg->o[0] + lg->o[1]) * 0.5f; lg->o[0] = lg->o[1] = oa;
    float H = isNone(Hir) ? Hlvl : Hir, dL = (lg->L[0] + lg->L[1]) * 0.5f + H + P_NOSE - (lg->L[2] + lg->L[3]) * 0.5f;
    if (dL > 0) { lg->o[2] += dL; lg->o[3] += dL; }
  }
  // 12-19 실기: 발을 앞뒤로 옮길 땐 바퀴가 같이 돌아야 함 (브레이크면 바퀴가 끌려 발이 안 펴짐) → 이 단계들은 바퀴 풀어 둠
  bool coast() const { return st == C_SHIFT_B || st == C_SHIFT_F || st == C_CENTER || (st == C_SWING && ph == SW_PRE); }   // 무게중심 옮길 땐 바퀴 잡음
  void drv(float v, float yawErr, float out[2]) { float d = clampf(C_K_STEER * C_K_YAW * yawErr, -C_STEER_MAX, C_STEER_MAX); out[0] = v - d; out[1] = v + d; }
  float hdiff() {                                      // 앞바퀴가 뒷바퀴보다 높은 만큼 (피치 × 앞뒤 바퀴 거리)
    float wb = 0.17f + (lg->y[0] + lg->y[1] - lg->y[2] - lg->y[3]) * 0.5f;
    float s = clampf(imu->up[1], -0.99f, 0.99f);
    return wb * s / sqrtf(1 - s * s) + (lg->L[2] + lg->L[3] - lg->L[0] - lg->L[1]) * 0.5f;
  }
  float hdiffC() const {                               // hdiff 와 같음 (디버그 출력용 const)
    float wb = 0.17f + (lg->y[0] + lg->y[1] - lg->y[2] - lg->y[3]) * 0.5f, s = clampf(imu->up[1], -0.99f, 0.99f);
    return wb * s / sqrtf(1 - s * s) + (lg->L[2] + lg->L[3] - lg->L[0] - lg->L[1]) * 0.5f;
  }
  void fail(const char *w, float v, CState next) { why = w; failVal = v; go(next); }
  void toUndo(const char *w, float v, float d) { undoD = d; fail(w, v, C_UNDO); }
  void toAbort() { for (int i = 0; i < 4; i++) if (lg->sw[i]) lg->join(i); lg->setY(0); lg->hLowTgt = RIDE_H; ph = SW_NONE; qn = 0; go(C_ABORT); }
  bool treadShort() {
    if (raw) return false;
    float dH = hdiff() - Hlvl;
    if (dH > TREAD_SHORT_DH && tNow - tSt > 0.3f) { if (dhT < 0) dhT = tNow; } else dhT = -1;
    if (dhT >= 0 && tNow - dhT > 0.30f) { dhT = -1; toUndo("TREAD_SHORT", dH, odo - odoFront + UNDO_EXTRA); return true; }
    return false;
  }
  void beginSwing(int i, bool rear) {
    si = i; L0 = lg->L[i];
    float y0 = lg->y[i]; yLand = y0 + (rear ? (pseq ? P_SWING_REAR : SWING_FWD_REAR) : SWING_FWD); swY0 = y0;
    if (rear) yLand = minf(yLand, lg->y[i - 2] + (HIP_Y[i - 2] - HIP_Y[i]) - WHEEL_GAP);   // 12-19: 같은 쪽 앞바퀴와 안 겹치게 (중심 간격 ≥ 72 mm)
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
      if (!raw && lg->dz[i] - dzStart < -TIP_DZ) { ph = SW_CATCH; swV = 0; tipped = true; dzMin = lg->dz[i]; lg->yt[i] = lg->y[i]; return false; }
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
    if (ph == SW_LIFT || ph == SW_FWD) lg->swL[i] = smooth(lg->swL[i], swV, Llift, qRear ? V_LIFT_REAR : V_LIFT, qRear ? A_LIFT_REAR : A_LIFT, dt);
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
        if (!raw && i < 2 && !touched && !tipped && !irAbort) { fail("TOO_HIGH_FRONT", 0, C_ABORT); toAbort(); }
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
    if (!raw && st != C_DONE && st != C_FAIL && st != C_ABORT && st != C_UNDO && st != C_IDLE && tNow - tStart > CLIMB_TMAX) { fail("TIMEOUT", CLIMB_TMAX, C_ABORT); toAbort(); }
    if (st != C_DONE && st != C_FAIL && st != C_IDLE && imu->up[2] < 0.64f) {   // 12-19: 50° 넘게 기울면 넘어진 것 → 실패 (전엔 넘어져도 OK 로 끝남)
      fail("TIPPED", acosf(clampf(imu->up[2], -1, 1)) * 57.3f, C_FAIL); u[0] = u[1] = 0;
    }
    switch (st) {
      case C_CREEP:
        for (int k = 0; k < 2; k++) if (ir[k] >= IR_TOUCH) creepStop[k] = true;
        if (creepStop[0] && creepStop[1]) go(C_PUSH);
        else if (odo - mark > CREEP_MAX) fail("NO_FACE", 0, C_FAIL);
        else { out[0] = creepStop[0] ? 0 : CREEP_PWM; out[1] = creepStop[1] ? 0 : CREEP_PWM; }
        break;
      case C_PUSH:
        out[0] = out[1] = PUSH_PWM;
        if (tNow - tSt > PUSH_T) {
          if (!raw && autoBackD > 0.001f) { out[0] = out[1] = 0; go(C_BACK0); }   // 자동: 먼저 살짝 후진
          else { lg->setY(SHIFT_FRONT); lg->hLowTgt = H_CLIMB; go(C_SHIFT_B); }
        }
        break;
      case C_BACK0:                                    // 12-19 자동 턱: 턱 면에서 2 cm 뒤로 → 넘기 시작 (메가는 여기서 리깅 표로 넘김)
        out[0] = out[1] = -BACKOFF_PWM;
        if (mark - odo >= autoBackD || tNow - tSt > 0.4f + 20.0f * autoBackD) { out[0] = out[1] = 0; lg->setY(SHIFT_FRONT); lg->hLowTgt = H_CLIMB; go(C_SHIFT_B); }
        break;
      case C_SHIFT_B:
        if (lg->settled() && tNow - tSt > 0.5f) { backRear = false; go(C_BACKOFF); }
        break;
      case C_BACKOFF:                                  // 살짝 후진 (턱 면에서 바퀴 떼기) → 멈추고 앞다리 (backRear 면 뒷다리)
        out[0] = out[1] = -BACKOFF_PWM;
        if (mark - odo >= (backRear ? REAR_BACK_D : BACKOFF_D) || tNow - tSt > (backRear ? 2 : 1) * BACKOFF_TMAX) {
          out[0] = out[1] = 0;
          if (backRear) { q[0] = 2; q[1] = 3; qn = 2; qi = 0; qRear = true; ph = SW_NONE; go(C_SWING); }
          else { backD = maxf(0.0f, mark - odo); q[0] = 0; q[1] = 1; qn = 2; qi = 0; qRear = false; ph = SW_NONE; go(C_SWING); }
        }
        break;
      case C_SWING:
        if (ph == SW_NONE) {
          int i = q[qi]; float D;
          float sp = clampf(imu->up[1], -0.9f, 0.9f), tq = sp / sqrtf(1 - sp * sp);   // 몸 피치 반영 (12-18 실기: 앞이 턱 위면 무게중심이 뒤로 비침)
          if (qRear && leanI < 0 && LEAN_L > 0) { leanI = i - 2; lg->o[leanI] += LEAN_L; }   // 같은 쪽 앞다리 (SW_PRE 가 다 늘 때까지 기다림)
          float m = preShift(lg->yt, i, qRear ? SWING_FWD_REAR : SWING_FWD, MARGIN, comAdj, D, lg->L, tq);
          if (!raw && m < MARGIN_MIN) { qn = 0; toUndo("COM_MARGIN", m, odo + UNDO_EXTRA); break; }
          for (int j = 0; j < 4; j++) lg->yt[j] += D;
          preT = tNow; preD = D; ph = SW_PRE;
        } else if (ph == SW_PRE) {
          if (lg->settled() && tNow - preT > (fabsf(preD) > 1e-4f ? 0.15f : 0)) beginSwing(q[qi], qRear);
        } else if (swingStep(dt)) {
          ph = SW_NONE;
          if (leanI >= 0) { lg->o[leanI] -= LEAN_L; leanI = -1; }
          if (pseq && qRear && qi == 0 && qn > 1 && !tipped) {   // 사용자: 세 다리 올라가면 무게중심을 앞으로 조금 (바퀴 잡고 네 발을 뒤로 = 몸이 앞으로)
            lg->yt[0] -= P_COM_FWD; lg->yt[1] -= P_COM_FWD;   // 앞발만 뒤로 (바퀴 풀고 굴림) → 앞오른–뒷왼 대각선이 무게중심 뒤로 (시뮬 실측: 앞바퀴가 무게중심보다 100 mm 앞이라 넘어짐)
            lg->o[0] -= P_FDROP; lg->o[1] -= P_FDROP;          // 12-19 사용자: 코 들지 말고 박고 있기 → 앞다리 접어 코 숙인 채 마지막 뒷다리
          } else if (qRear && qi == 0 && qn > 1 && !tipped) {      // 12-19 사용자: 첫 뒷다리를 턱 위에 올린 뒤 그 다리를 펴서 뒤를 밀어 올리고 나서 반대 뒷다리를 듦
            int a = q[0], b = 5 - a; float H = isNone(Hir) ? Hlvl : Hir;
            pushD = clampf(lg->L[b] - H + REAR_PUSH - lg->L[a], 0, 0.05f);   // 몸이 수평 + 여유 만큼만 (이미 높으면 0)
            pushI = a; lg->o[a] += pushD;                     // (SW_PRE 가 다 펴질 때까지 기다림, 닿는 한계에서 자름)
          } else if (qRear && pushI >= 0) { lg->o[pushI] -= pushD; pushI = -1; }   // 두 번째 뒷다리도 올라가면 되돌림
          if (irAbort) { fail("TOO_HIGH_IR", Hir, C_ABORT); toAbort(); break; }
          if (tipped) { comAdj -= TIP_COM_STEP; ev(tNow, QC_F("TIP_CATCH"), comAdj); break; }
          if (++qi < qn) break;
          if (!qRear) {
            if (!raw && maxf(Hf[0], Hf[1]) < H_FLAT) { fail("TOO_HIGH_FLOOR", 0, C_ABORT); toAbort(); break; }
            float yf = (lg->y[0] + lg->y[1]) * 0.5f, yr = (lg->y[2] + lg->y[3]) * 0.5f;
            float frontC = -WHEEL_R - backD + SWING_FWD;
            driveD = -(frontC - (0.17f + yf - yr) + WHEEL_R) + DRIVE_EXTRA;
            if (raw) { pseq = true; Hlvl = hdiff(); posture(); go(C_SHIFT_F); }   // 사용자 순서: 자세(앞발 앞 · 코 숙임) 먼저, 그다음 전진
            else go(C_DRIVE);
          } else go(C_DRIVE_OFF);   // (C_REFOOT 앞발 되돌림은 뒷바퀴가 턱 끝에서 떨어져 안 씀, 12-18)
        }
        if (st == C_SWING && qRear && ph != SW_NONE && ph != SW_PRE) {   // 뒷다리를 턱보다 높이 든 뒤(앞으로 옮길 때)부터 spinT 초 동안 양쪽 바퀴를 앞으로 (12-18 사용자)
          if (isNone(tSpin) && ph >= SW_FWD) tSpin = tNow;                    // 12-19: 들기 중엔 안 돌림 → 바퀴가 턱 면을 안 긁음 (살짝 후진과 같이)
          if (!isNone(tSpin) && tNow - tSpin < spinT) out[0] = out[1] = REAR_LIFT_PWM;
        } else tSpin = NONE;
        break;
      case C_DRIVE:
        if (tNow - tSt < 0.05f) {
          if (!pseq) Hlvl = hdiff();
          odoFront = odo;
          if (!pseq) { float oa = (lg->o[0] + lg->o[1]) * 0.5f; lg->o[0] = lg->o[1] = oa; }   // 12-19: 앞다리 둘 다 올라간 뒤 좌우 같은 길이로 (닿은 순간 길이가 달라 남던 것)
          // TOO_HIGH_PITCH (잰 높이 > 85 mm 면 되돌아 나옴) 은 뺌: 실기 75 mm 턱에서 IMU 장착 오차로 잘못 걸림 (12-18 사용자 결정)
        }
        drv(DRIVE_PWM, yawErr, out);
        if (treadShort()) { out[0] = out[1] = 0; break; }
        if (driveT >= 0 ? tNow - tSt >= driveT : odo - mark >= driveD) { if (pseq) { backRear = true; go(C_BACKOFF); } else go(C_PUSH2); }
        break;
      case C_PUSH2:
        out[0] = out[1] = driveT >= 0 ? 0 : PUSH_PWM;    // 시간 지정이면 밀기 없음 (주행 시간에 다 포함, 12-18 사용자)
        if (treadShort()) { out[0] = out[1] = 0; break; }
        if (tNow - tSt > (driveT >= 0 ? 0.0f : PUSH_T)) {
          { float y[4] = {FRONT_Y_REAR, FRONT_Y_REAR2, SHIFT_REAR, SHIFT_REAR}; lg->setYs(y); }   // 뒷왼다리(2)를 먼저 듦 → 앞왼(0) 앞, 앞오른(1) 뒤   // 뒷바퀴는 같은 쪽 앞바퀴 72 mm 뒤까지 앞으로 (사진: 뒷바퀴가 뒤 고관절보다 앞, 턱 안쪽 깊이)
          // 12-18: 뒷다리 들기 전에 몸을 반듯하게 (앞이 턱 위라 코가 들리면 무게중심이 뒤로 비쳐 넘어감). IMU 루프 아님, 잰 높이차만큼 한 번
          { float H = isNone(Hir) ? Hlvl : Hir, dL = (lg->L[0] + lg->L[1]) * 0.5f + H + REAR_UP_CLR - (lg->L[2] + lg->L[3]) * 0.5f;
            if (dL > 0) { lg->o[2] += dL; lg->o[3] += dL; } }   // 12-19: 뒷다리 = 앞다리 + 턱 높이 + 여유 (IMU 아님, 실기 IMU 피치 0° 라 덜 폄 → 뒷바퀴가 턱 면에 걸림). 닿는 한계에서 자름
          go(C_SHIFT_F);
        }
        break;
      case C_SHIFT_F:
        if (lg->settled() && tNow - tSt > 0.5f) { if (pseq) go(C_DRIVE); else { backRear = true; go(C_BACKOFF); } }   // 12-19 사용자: 뒷바퀴가 턱 면에 안 닿게 살짝 후진 뒤 뒷다리
        break;
      case C_STAIR:
        toUndo("STAIR_AHEAD", 0, UNDO_ALL);
        break;
      case C_UNDO:
        drv(-UNDO_PWM, yawErr, out);
        if (mark - odo >= undoD) { lg->setY(0); lg->hLowTgt = RIDE_H; out[0] = out[1] = 0; go(C_ABORT); }
        break;
      case C_REFOOT:
        brake = true;
        if ((lg->settled() && tNow - tSt > 0.3f) || tNow - tSt > 1.5f) { brake = false; go(C_DRIVE_OFF); }
        break;
      case C_DRIVE_OFF: {
        if (tNow - tSt < 0.05f) Hoff = hdiff();
        if (tNow - tSt > 0.3f) lg->yt[0] = lg->yt[1] = (lg->yt[2] + lg->yt[3]) * 0.5f;   // 뒷바퀴가 턱 끝에서 벗어난 뒤 당겼던 앞발 되돌림
        drv(DRIVE_PWM, yawErr, out);
        float dH = hdiff() - Hoff;
        if (dH > TREAD_DH && tNow - tSt > 0.3f) { if (dhT < 0) dhT = tNow; } else dhT = -1;
        if (!raw && dhT >= 0 && tNow - dhT > 0.15f) { dhT = -1; out[0] = out[1] = 0; go(C_STAIR); }
        else if (odo - mark >= OFF_D) go(C_SLOW_STOP);
        break;
      }
      case C_SLOW_STOP:
        drv(DRIVE_PWM * maxf(0.0f, 1 - (tNow - tSt) / STOP_T), yawErr, out);
        if (tNow - tSt > STOP_T + 0.4f) {
          lg->setY(0); lg->hLowTgt = RIDE_H;
          if (raw) for (int i = 0; i < 4; i++) lg->o[i] = 0;   // 수동: 턱 위 평평한 곳에서 네 다리 같게 (보정 안 남김, 12-19)
          go(C_CENTER);
        }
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
    u[0] = toward(u[0], clampf(out[0] * spd, -1, 1), PWM_SLEW * dt); u[1] = toward(u[1], clampf(out[1] * spd, -1, 1), PWM_SLEW * dt);
  }
};

}  // namespace qc
