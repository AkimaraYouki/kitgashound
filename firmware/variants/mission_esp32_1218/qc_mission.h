#line 1 "/home/parksuho/arduino_quad/arduino/mission_esp32/qc_mission.h"
// qc_mission.h — 코스 주행 상태머신 (mission.MissionController 와 같은 식, 2026-11-25 판)
//   입력 15 Hz: 초음파 F·FL·FR·L·R [m|NONE], 방향 yaw, 정강이 IR (왼·오), 가스, 기울기·피치 [deg], (걷기) 보폭 속도 추정.
//   출력: 왼·오른 PWM (걷기면 보폭 배율로 바뀜). STEP 상태가 되면 Robot 이 턱 넘기를 돌리고 climbDone 으로 돌려줌.
#pragma once
#include "qc_base.h"

namespace qc {

struct MTune {                                          // mission.TUNE (바퀴 기본값), walkPreset() 이 걷기 값으로
  float rate_hz = 15, d_ref = 0.19f, v_fwd = 0.65f, v_slow = 0.45f, v_side = 0.50f;
  float wall_near = 0.27f, jump = 0.08f, recess_sure = 0.31f, recess_max = 0.55f;
  float door_confirm = 0.08f, door_stop_after = 0.30f, door_dwell = 4.0f, mq2_alarm = 150.0f;
  float corner_fwd = 0.155f; int open_confirm = 4;
  float obst_see = 0.40f, obst_tall = 0.12f, corner_fl = 0.35f, f_hold = 0.08f, ir_both = 0.0f; int dec_n = 5;   // ir_both 0: 리밋 스위치 한쪽만 닿아도 턱
  float reacq_turn = 0.50f, av_box_max = 0.45f; bool right_first = true;
  bool wall_align = true; float wa_ds = 0.30f, wa_gain = 0.6f, wa_min = 6 * DEG, wa_max = 30 * DEG;
  bool inner_corner = true; int wall_ends_max = -1;     // -1 = 벽 끝 수로 끝내지 않음
  float backup_to = 0.14f, side_clear = 0.22f, pass_clear = 0.28f, av_front_stop = 0.15f, ir_step = 0.10f;
  bool step_detour = true;
  float dt_lat = 0.60f, dt_pass = 1.50f, dt_front_stop = 0.12f;
  float tilt_rough = 3.0f, drop_pitch = 4.0f, flat_pitch = 1.5f, end_hold = 1.0f, step_end_tmax = 25.0f;
  float v_rough = 0.45f, rough_hold = 1.0f;
  float k_yaw = 4.0f, k_c = 12.0f, k_steer = 0.30f, k_steer_wall = 0.50f, steer_max = 0.35f;
  float k_align = 0.3f, align_emax = 0.04f, b_max = 10 * DEG;
  float v_turn = 0.80f, turn_min = 0.50f, turn_slow = 25 * DEG, turn_tol = 3 * DEG, turn_tmax = 6.0f;
  float icr_y = -0.059f, settle = 0.25f;
  bool center_narrow = true, gas_defer = true, av_rel = true;
  float v_top = NONE, turn_pause = 0, ret_short = 0, stop_d = 0; bool ret_meas = false, no_step_on_top = false;
  void walkPreset() {                                    // mission.run 걷기 덮어쓰기 (예전 시험장 동작)
    icr_y = 0; turn_tmax = 15; ir_step = 0.25f; ret_short = 0.10f; turn_pause = 0.6f; turn_tol = 5 * DEG; dt_pass = 1.25f;
    ret_meas = true; dt_lat = 0.70f; stop_d = 0.05f; no_step_on_top = true; ir_both = 0; inner_corner = false; backup_to = 0.22f;
    wall_align = false; k_steer_wall = 0.30f; k_align = 1.0f; gas_defer = false; av_rel = false; center_narrow = false; v_top = 0.35f;
  }
};

enum MState : uint8_t { M_SETTLE, M_FOLLOW, M_DOOR_GO, M_DOOR_WAIT, M_CORNER_GO, M_REACQ, M_PRE, M_TURN0, M_TURN, M_APPROACH,
                        M_AV_BACK, M_AV_SIDE, M_AV_PASS, M_AV_RET, M_AV_DONE, M_DT_SIDE, M_DT_PASS, M_DT_RET, M_DT_DONE,
                        M_STEP, M_ALERT, M_END, M_NONE };
inline const char *mName(MState s) {
  static const char *n[] = {"SETTLE", "FOLLOW", "DOOR_GO", "DOOR_WAIT", "CORNER_GO", "REACQ", "PRE", "TURN0", "TURN", "APPROACH",
                            "AV_BACK", "AV_SIDE", "AV_PASS", "AV_RET", "AV_DONE", "DT_SIDE", "DT_PASS", "DT_RET", "DT_DONE",
                            "STEP", "ALERT", "END", "-"};
  return n[s];
}
enum Side : uint8_t { S_WALL, S_RECESS, S_OPEN, S_RECESS_PLUS, S_NONE };
inline const char *sName(Side s) { static const char *n[] = {"wall", "recess", "open", "recess+", "-"}; return n[s]; }

struct Mission {
  MTune T;
  MState st = M_SETTLE, after = M_FOLLOW, turnThen = M_NONE; float tSt = 0;
  float yaw = 0, yawGrid = 0, b = 0, odo = 0, mark = 0, u[2] = {0, 0}, turnAng = 0; int turnSign = 1;
  Side side = S_WALL, prevSide = S_WALL, cand = S_NONE; int candN = 0; float rRef = NONE;
  float doorS0 = NONE; bool doorDone = false; int doorN = 0, wallsEnded = 0;
  float tNow = 0, roughUntil = -1, Lnow = NONE;
  bool onStep = false, dropSeen = false; float onStepT = 0, flatT = NONE;
  bool fLastOk = false; float fLastF = 0, fLastYaw = 0, fLastOdo = 0;
  bool irArmed = true, gasWait = false;
  float decR[16], decFL[16]; int decN = 0;             // 앞 막힘 판단용 측정 (중앙값)
  struct { float lat, r0, ret, seenEnd, passEnd, rs[16]; int rsN, farN; bool saw; } A;
  float waO[64], waR[64], waY[64]; int waN = 0;          // 벽 방향 맞추기 표본
  float appLost = NONE; int reacqN = 0; float mq2Max = 0, dtExtra = 0, dtRmin = 9.0f, dtRs[160]; int dtRsN = 0;

  void reset(const MTune &t) { MTune keep = t; *this = Mission(); T = keep; avReset(); }
  void avReset() { A.lat = 0; A.r0 = A.ret = A.seenEnd = A.passEnd = NONE; A.rsN = 0; A.farN = 0; A.saw = false; }
  float yawT() const { return wrapf(yawGrid + b); }
  void go(MState s) { st = s; tSt = tNow; decN = 0; mark = odo; }
  void goAfter(MState s, MState a) { after = a; go(s); }
  void turn(float ang, MState then, bool pre) { turnAng = ang; turnThen = then; go((pre && fabsf(T.icr_y) > 0.005f) ? M_PRE : M_TURN0); }

  bool sideClass(float R) {
    if (!isNone(R) && isNone(rRef)) rRef = R;
    Side c;
    if (isNone(R) || R >= T.recess_max) c = S_OPEN;
    else if (side == S_OPEN) c = R < T.wall_near ? S_WALL : S_RECESS;
    else if (R - rRef > T.jump) c = side == S_RECESS ? S_RECESS_PLUS : S_RECESS;
    else if (rRef - R > T.jump) c = S_WALL;
    else c = side;
    if (c == side) { cand = S_NONE; candN = 0; if (!isNone(R)) rRef = isNone(rRef) ? R : 0.7f * rRef + 0.3f * R; return false; }
    if (c == cand) candN++; else { cand = c; candN = 1; }
    if (candN >= (c == S_OPEN ? T.open_confirm : 2)) {
      if (c == S_RECESS_PLUS) { prevSide = S_WALL; side = S_RECESS; } else { prevSide = side; side = c; }
      rRef = R; cand = S_NONE; candN = 0; return true;
    }
    return false;
  }
  void wallAlign(float R) {
    if (isNone(R) || side != S_WALL || (waN > 0 && fabsf(R - waR[waN - 1]) > 0.04f)) { waN = 0; return; }
    if (waN < 64) { waO[waN] = odo; waR[waN] = R; waY[waN] = yaw; waN++; }
    if (waN < 2 || waO[waN - 1] - waO[0] < T.wa_ds) return;
    float ss = 0, cs = 0; for (int i = 0; i < waN; i++) { ss += sinf(waY[i]); cs += cosf(waY[i]); }
    float yc = atan2f(ss / waN, cs / waN), dev = 0;
    for (int i = 0; i < waN; i++) dev = maxf(dev, fabsf(wrapf(waY[i] - yc)));
    if (dev < 12 * DEG) {                              // 최소제곱 기울기 dR/ds
      float mo = 0, mr = 0; for (int i = 0; i < waN; i++) { mo += waO[i] - waO[0]; mr += waR[i]; } mo /= waN; mr /= waN;
      float sxy = 0, sxx = 0; for (int i = 0; i < waN; i++) { float x = waO[i] - waO[0] - mo; sxy += x * (waR[i] - mr); sxx += x * x; }
      float slope = sxx > 1e-12f ? sxy / sxx : 0;
      float alpha = asinf(clampf(slope, -0.95f, 0.95f));
      float corr = wrapf(wrapf(yc - alpha) - yawT());
      if (fabsf(alpha) < T.wa_max && fabsf(corr) > T.wa_min && fabsf(corr) < T.wa_max) yawGrid = wrapf(yawGrid + T.wa_gain * corr);
    }
    waN = 0;
  }
  void drive(float v, float R, bool follow, float out[2]) {
    if (v > 0 && tNow < roughUntil) v = minf(v, T.v_rough);
    if (v > 0 && onStep && !isNone(T.v_top)) v = minf(v, T.v_top);
    if (follow && T.wall_align && (st == M_FOLLOW || st == M_APPROACH)) wallAlign(R);
    float w = T.k_yaw * wrapf(yawT() - yaw);
    bool wallFollow = follow && !isNone(R) && side == S_WALL;
    if (wallFollow) {
      float dref = T.d_ref;
      if (T.center_narrow && !isNone(Lnow) && Lnow < dref) dref = (Lnow + R) / 2;   // 좁은 길: 두 벽 가운데
      float e = dref - R;
      w += T.k_c * e;
      if (fabsf(e) < T.align_emax) b = clampf(b + T.k_align * e / T.rate_hz, -T.b_max, T.b_max);
    }
    float d = clampf((wallFollow ? T.k_steer_wall : T.k_steer) * w, -T.steer_max, T.steer_max);
    out[0] = v - d; out[1] = v + d;
  }
  bool isStep(const float ir[2], float F) const {
    float mx = maxf(ir[0], ir[1]), mn = minf(ir[0], ir[1]);
    return irArmed && mx > T.ir_step && mn >= T.ir_step * T.ir_both && (isNone(F) || F > T.obst_tall + 0.08f) && !(onStep && T.no_step_on_top);
  }
  bool doorCheck() {
    if (side == S_RECESS && !isNone(doorS0) && !doorDone && odo - doorS0 >= T.door_confirm) {
      doorN++; doorDone = true; ev(tNow, QC_F("DOOR"), doorN); go(M_DOOR_GO); return true;
    }
    return false;
  }
  void stepEnd(float pitch) {                          // 턱 넘은 뒤 판 끝: 앞으로 숙여짐 → 다시 평평 end_hold 초면 턱 끝
    if (!onStep) return;
    if (tNow - onStepT > T.step_end_tmax) { onStep = false; return; }
    if (pitch < -T.drop_pitch && !dropSeen) { dropSeen = true; ev(tNow, QC_F("STEP_DROP"), pitch); roughUntil = tNow + T.rough_hold; }
    if (dropSeen) {
      if (fabsf(pitch) < T.flat_pitch) {
        if (isNone(flatT)) flatT = tNow;
        if (tNow - flatT > T.end_hold) { onStep = false; ev(tNow, QC_F("STEP_END")); out.put(QC_F("STEP_END,t=%.1f"), tNow); }
      } else flatT = NONE;
    }
  }
  void climbDone(float t, bool ok, float dist, const char *why) {   // t: 지금 (턱 넘는 동안 미션은 멈춰 있어 tNow 가 오래됨)
    tNow = t; odo += dist; mark = odo;
    if (ok) { ev(tNow, QC_F("CLIMB_DONE"), dist); onStep = true; onStepT = tNow; dropSeen = false; flatT = NONE; go(M_FOLLOW); return; }
    if (T.step_detour) {
      dtExtra = T.ret_meas ? maxf(0.0f, -dist) : 0;
      ev(tNow, QC_F("CLIMB_FAIL")); out.put(QC_F("STEP_SKIP,t=%.1f,%s"), tNow, why ? why : "?");
      dtRmin = 9.0f; dtRsN = 0;
      turn(HALF_PI_F, M_DT_SIDE, true);
    } else { ev(tNow, QC_F("CLIMB_FAIL")); out.put(QC_F("STEP_FAIL,t=%.1f,%s"), tNow, why ? why : "?"); go(M_END); }
  }

  // 15 Hz
  void step(float t, float dt, float F, float FL, float FR, float L, float R, float yawNow, const float ir[2], float mq2,
            float tilt, float pitch, float vEst /* NONE = 바퀴 */) {
    (void)FR;
    yaw = yawNow; tNow = t; Lnow = L;
    if (!isNone(F)) { fLastOk = true; fLastF = F; fLastYaw = yaw; fLastOdo = odo; }
    else if (fLastOk && fLastF < T.f_hold && fabsf(wrapf(yaw - fLastYaw)) < 10 * DEG && fabsf(odo - fLastOdo) < 0.08f) F = fLastF;
    float irMax = maxf(ir[0], ir[1]);
    if (st == M_TURN0 || st == M_TURN || st == M_SETTLE || st == M_PRE) irArmed = false;
    else if (irMax < T.ir_step) irArmed = true;
    if (isNone(F) && !irArmed && irMax > T.ir_step) F = 0.01f;   // 돌자마자 IR 이 이미 봄 + 초음파 2 cm 아래 = 바로 앞 벽
    stepEnd(pitch);
    if (tilt > T.tilt_rough) roughUntil = t + T.rough_hold;
    if (!isNone(vEst)) odo += vEst * dt;
    else if ((u[0] > 0) == (u[1] > 0)) {
      float s = u[0] + u[1], um = s / 2;
      float v = fabsf(s) > 0.1f ? V_A * um + (um > 0.05f ? V_B : (um < -0.05f ? -V_B : 0)) : 0;
      odo += clampf(v, -0.6f, 0.6f) * dt;
    }
    bool changed = sideClass(R);
    if (changed && st != M_DOOR_GO && st != M_DOOR_WAIT) {
      if (side == S_WALL) { doorS0 = NONE; doorDone = false; }
      else if (side == S_RECESS && prevSide == S_WALL) { doorS0 = odo; doorDone = false; }
    }
    MState into = (st == M_PRE || st == M_TURN0 || st == M_TURN || st == M_SETTLE) ? turnThen : M_NONE;
    bool blind = (st >= M_AV_SIDE && st <= M_DT_DONE && st != M_AV_BACK) || (into >= M_AV_BACK && into <= M_DT_DONE);
    if (st != M_ALERT && st != M_END && mq2 > T.mq2_alarm && blind && T.gas_defer) {
      if (!gasWait) { gasWait = true; ev(t, QC_F("GAS_DEFER"), mq2); }   // 회피·우회 중엔 오른쪽이 벽을 안 봄 → 마친 뒤 경보
    } else if (st != M_ALERT && st != M_END && mq2 > T.mq2_alarm) {
      bool atDoor = st == M_DOOR_GO || st == M_DOOR_WAIT || side == S_RECESS;
      if (side == S_RECESS && st != M_DOOR_GO && st != M_DOOR_WAIT && !doorDone) { doorN++; doorDone = true; }
      ev(t, QC_F("GAS"), mq2);
      out.put(QC_F("GAS_ALERT,t=%.1f,door=%d,after_door=%d,gas=%.0f"), t, atDoor ? doorN : 0, doorN, mq2);
      go(M_ALERT);
    }
    float o[2] = {0, 0};
    switch (st) {
      case M_ALERT: case M_END: case M_STEP: break;
      case M_SETTLE: if (t - tSt >= T.settle) go(after); break;
      case M_FOLLOW: follow(F, FL, R, ir, changed, o); break;
      case M_DOOR_GO:
        drive(T.v_slow, R, false, o);
        if (odo - doorS0 >= T.door_stop_after) { ev(t, QC_F("DOOR_STOP"), doorN); mq2Max = 0; go(M_DOOR_WAIT); }
        break;
      case M_DOOR_WAIT:
        mq2Max = maxf(mq2Max, mq2);
        if (t - tSt >= T.door_dwell) { out.put(QC_F("DOOR,t=%.1f,door=%d,gas=%.0f"), t, doorN, mq2Max); go(M_FOLLOW); }
        break;
      case M_CORNER_GO:
        drive(T.v_slow, NONE, false, o);
        if (odo - mark >= T.corner_fwd || (T.inner_corner && !isNone(F) && F < T.obst_tall)) turn(-HALF_PI_F, M_REACQ, true);
        break;
      case M_REACQ:
        drive(T.v_slow, NONE, false, o);
        if (side == S_WALL || side == S_RECESS) { reacqN = 0; go(M_FOLLOW); }
        else if (T.inner_corner && !isNone(F) && F < T.obst_see) { reacqN = 0; go(M_APPROACH); }
        else if (T.inner_corner && odo - mark > T.reacq_turn && reacqN < 2) { reacqN++; ev(t, QC_F("UTURN"), reacqN); turn(-HALF_PI_F, M_REACQ, true); }
        else if (odo - mark > 1.2f) { ev(t, QC_F("END_NO_WALL")); go(M_END); }
        break;
      case M_PRE:
        drive(0.45f, NONE, false, o);
        if (odo - mark >= fabsf(T.icr_y) - 0.01f) go(M_TURN0);
        break;
      case M_TURN0:
        if (t - tSt < T.turn_pause) { u[0] = u[1] = 0; return; }
        yawGrid = wrapf(yawGrid + turnAng); turnSign = turnAng > 0 ? 1 : -1; go(M_TURN);
        break;
      case M_TURN: {
        float err = wrapf(yawT() - yaw);
        if (fabsf(err) > 170 * DEG) err = turnSign * fabsf(err);
        if (fabsf(err) < T.turn_tol || err * turnSign < 0 || t - tSt > T.turn_tmax) goAfter(M_SETTLE, turnThen);
        else {
          float mag = fabsf(err) > T.turn_slow ? T.v_turn : maxf(T.turn_min, T.v_turn * fabsf(err) / T.turn_slow);
          float uu = err > 0 ? mag : -mag; o[0] = -uu; o[1] = uu;
        }
        break;
      }
      case M_APPROACH: approach(F, FL, R, ir, changed, o); break;
      case M_AV_BACK: case M_AV_SIDE: case M_AV_PASS: case M_AV_RET: case M_AV_DONE: avoid(F, R, o); break;
      case M_DT_SIDE: case M_DT_PASS: case M_DT_RET: case M_DT_DONE: detour(R, F, o); break;
      default: break;
    }
    u[0] = o[0]; u[1] = o[1];
  }

  void follow(float F, float FL, float R, const float ir[2], bool changed, float o[2]) {
    (void)FL;
    if (changed) {
      if (prevSide == S_WALL && side == S_RECESS) { doorS0 = odo; doorDone = false; }
      if (side == S_WALL) { doorS0 = NONE; doorDone = false; }
      if (side == S_OPEN && (prevSide == S_WALL || prevSide == S_RECESS)) {
        wallsEnded++; ev(tNow, QC_F("WALL_END"), wallsEnded);
        if (T.wall_ends_max >= 0 && wallsEnded >= T.wall_ends_max) { go(M_END); return; }
        go(M_CORNER_GO); return;
      }
    }
    if (doorCheck()) { drive(T.v_slow, R, false, o); return; }
    if (!isNone(F) && F < T.obst_see) { go(M_APPROACH); drive(T.v_slow, R, true, o); return; }
    if (isStep(ir, F)) { ev(tNow, QC_F("STEP"), maxf(ir[0], ir[1])); go(M_STEP); return; }
    drive(T.v_fwd, R, true, o);
  }
  void approach(float F, float FL, float R, const float ir[2], bool changed, float o[2]) {
    if (changed && side == S_WALL) { doorS0 = NONE; doorDone = false; }
    if (changed && prevSide == S_WALL && side == S_RECESS) { doorS0 = odo; doorDone = false; }
    if ((isNone(F) || F >= T.obst_tall) && doorCheck()) { drive(T.v_slow, R, false, o); return; }
    if (!isNone(F) && F < T.obst_tall) {
      if (T.inner_corner) {                            // 멈춰서 dec_n 번 재고 중앙값 (NONE = 멂)
        if (decN < 16) { decR[decN] = isNone(R) ? 9.0f : R; decFL[decN] = isNone(FL) ? 9.0f : FL; decN++; }
        if (decN < T.dec_n) return;
        R = median(decR, decN); FL = median(decFL, decN); decN = 0;
      }
      if (T.inner_corner && T.right_first && (isNone(R) || R >= T.recess_max)) { ev(tNow, QC_F("RIGHT_OPEN")); turn(-HALF_PI_F, M_REACQ, false); }
      else if (T.inner_corner && !isNone(FL) && FL < T.corner_fl) { ev(tNow, QC_F("INNER_CORNER")); turn(HALF_PI_F, M_FOLLOW, false); }
      else {
        ev(tNow, QC_F("OBSTACLE"), F);
        avReset(); A.r0 = (!isNone(R) && R < T.recess_max && side == S_WALL) ? R : NONE;
        go(M_AV_BACK);
      }
      return;
    }
    if (isStep(ir, F)) { ev(tNow, QC_F("STEP"), maxf(ir[0], ir[1])); go(M_STEP); return; }
    if (isNone(F) || F > T.obst_see + 0.15f) {          // 낮은 턱이 빔 아래로 사라짐 → IR 볼 때까지 천천히
      if (isNone(appLost)) appLost = odo;
      if (odo - appLost > 0.35f) { appLost = NONE; go(M_FOLLOW); }
    } else appLost = NONE;
    drive(T.v_slow, R, true, o);
  }
  void detour(float R, float F, float o[2]) {
    float rExp = T.dt_lat + T.d_ref;
    if (st == M_DT_PASS && !isNone(R) && R > rExp - 0.15f && R < rExp + 0.12f && T.ret_meas) {
      if (dtRsN < 160) dtRs[dtRsN++] = R;                // 지나가며 오른쪽 벽까지: 예상 ±15 cm 안 값 전체의 중앙값
      dtRmin = medianN(dtRs, dtRsN);
    }
    if (st == M_DT_DONE) {
      ev(tNow, QC_F("DETOUR_DONE"));
      float rs = T.ret_short;
      side = (!isNone(R) && R >= T.wall_near + rs && R < T.recess_max + rs) ? S_RECESS : ((!isNone(R) && R < T.wall_near + rs) ? S_WALL : S_OPEN);
      cand = S_NONE; candN = 0; rRef = R; doorS0 = NONE; doorDone = false;
      if (side == S_RECESS && (R >= T.recess_sure || rs > 0)) doorS0 = odo - T.door_confirm;
      go(M_FOLLOW); return;
    }
    float key = st == M_DT_PASS ? T.dt_pass : T.dt_lat;
    float ang = st == M_DT_RET ? HALF_PI_F : -HALF_PI_F;
    MState then = st == M_DT_SIDE ? M_DT_PASS : (st == M_DT_PASS ? M_DT_RET : M_DT_DONE);
    float goal = key + (st == M_DT_PASS ? dtExtra : 0);
    if (st == M_DT_RET) {
      goal -= T.ret_short;
      if (T.ret_meas && dtRmin < 2.0f) goal = dtRmin - T.d_ref - T.ret_short;
      goal -= T.stop_d;
    }
    if (odo - mark >= goal) { turn(ang, then, true); return; }
    if (st == M_DT_RET && !isNone(F) && F < T.dt_front_stop) { turn(ang, then, true); return; }
    drive(T.v_side, NONE, false, o);
  }
  void avoid(float F, float R, float o[2]) {
    if (st == M_AV_BACK) {
      if (!isNone(F) && F >= T.backup_to) { turn(HALF_PI_F, M_AV_SIDE, false); return; }
      o[0] = o[1] = -T.v_side; return;
    }
    if ((st == M_AV_SIDE || st == M_AV_PASS) && T.inner_corner && !isNone(F) && F < T.obst_tall) {
      ev(tNow, QC_F("AV_BLOCKED")); avReset(); go(M_APPROACH); return;        // 회피 길도 막힘 → 처음부터 다시 판단
    }
    if (st == M_AV_SIDE) {
      if (T.inner_corner && isNone(A.seenEnd) && side != S_OPEN && odo - mark > T.av_box_max) {
        ev(tNow, QC_F("WALL_NOT_BOX"), odo - mark);           // 상자치고 너무 김 = 벽 모서리 → 이 벽을 오른쪽에 두고 따라감
        avReset(); side = S_WALL; cand = S_NONE; candN = 0; rRef = R; doorS0 = NONE; doorDone = false;
        go(M_FOLLOW); return;
      }
      if (isNone(A.seenEnd) && side == S_OPEN && odo - mark > 0.05f) A.seenEnd = odo;
      if (!isNone(A.seenEnd) && odo - A.seenEnd >= T.side_clear) { A.lat = odo - mark; A.seenEnd = NONE; turn(-HALF_PI_F, M_AV_PASS, false); return; }
      if (odo - mark > 1.0f) { A.lat = odo - mark; turn(-HALF_PI_F, M_AV_PASS, false); return; }
      drive(T.v_side, NONE, false, o); return;
    }
    if (st == M_AV_PASS) {
      float thr = maxf(0.30f, A.lat + T.d_ref - 0.12f);
      bool near_ = !isNone(R) && R < thr;
      if (near_) A.saw = true;
      A.farN = near_ ? 0 : A.farN + 1;
      if (A.saw && A.farN >= 3 && isNone(A.passEnd)) A.passEnd = odo;
      if (!isNone(A.passEnd) && odo - A.passEnd >= T.pass_clear) { turn(-HALF_PI_F, M_AV_RET, false); return; }
      if (odo - mark > 1.5f) { turn(-HALF_PI_F, M_AV_RET, false); return; }
      drive(T.v_side, NONE, false, o); return;
    }
    if (st == M_AV_RET) {
      if (odo - mark >= A.lat - T.ret_short - T.stop_d || (!isNone(F) && F < T.av_front_stop)) { A.ret = odo - mark; turn(HALF_PI_F, M_AV_DONE, false); return; }
      drive(T.v_side, NONE, false, o); return;
    }
    if (st == M_AV_DONE) {
      if (T.av_rel) {                                  // 멈춰서 오른쪽을 dec_n 번 재고 중앙값 (메아리 한 번 놓침 = '열림' 착각)
        if (A.rsN < 16) A.rs[A.rsN++] = R;
        if (A.rsN < T.dec_n) return;
        float okv[16]; int n = 0; for (int i = 0; i < A.rsN; i++) if (!isNone(A.rs[i])) okv[n++] = A.rs[i];
        R = n * 2 > A.rsN ? median(okv, n) : NONE;
      }
      ev(tNow, QC_F("AVOID_DONE"), A.lat);
      float rs = T.ret_short; bool sure = false;
      if (T.av_rel && !isNone(A.r0) && !isNone(A.ret)) { // 상대 판정: 피하기 전 벽 거리 + (옆으로 간 − 돌아온) 보다 7.5 cm 넘게 멀면 문 홈
        float ex = A.r0 + A.lat - A.ret; rs = 0;
        side = (isNone(R) || R >= T.recess_max) ? S_OPEN : (R - ex >= 0.075f ? S_RECESS : S_WALL);
        cand = S_NONE; candN = 0; sure = side == S_RECESS;
      } else {
        side = (!isNone(R) && R >= T.wall_near + rs && R < T.recess_max + rs) ? S_RECESS : ((!isNone(R) && R < T.wall_near + rs) ? S_WALL : S_OPEN);
        cand = S_NONE; candN = 0;
      }
      rRef = R;
      if (side == S_RECESS && (sure || R >= T.recess_sure || rs > 0)) {
        doorS0 = odo - T.door_stop_after; doorN++; doorDone = true; ev(tNow, QC_F("DOOR"), doorN); go(M_DOOR_GO);
      } else go(M_FOLLOW);
    }
  }
};

}  // namespace qc
