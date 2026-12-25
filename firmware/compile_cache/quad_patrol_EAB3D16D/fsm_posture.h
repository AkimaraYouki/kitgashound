#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/fsm_posture.h"
// fsm_posture.h — 자세 바꾸기 FSM (일어나기 · 앉기 · 4족 ↔ 바퀴)
//
//   상태     동작                                         전이 조건                    다음 상태
//   R_NONE   (미션 자세 그대로)                           rise                         R_UP
//                                                         sit                          R_SIT
//                                                         W,1 / W,0 (이동 방식 바꾸기)  R_SWAP
//                                                         조립 도구 자세에서 주행 명령  R_TAKE
//   R_UP     누운 자세 → 90 mm → 160 mm (2 s)              2 s 지남                     R_NONE
//   R_SIT    지금 자세 → 90 mm, 서보 신호 끊음 (2 s)        2 s 지남                     R_NONE
//   R_SWAP   90 mm 로 앉기 (1.5 s) → 바꾸기 → 일어나기 (2 s) 3.5 s 지남                  R_NONE
//   R_TAKE   조립 도구 자세 → 미션 자세 (2 s)               2 s 지남                     R_NONE
//   긴급 정지 E 는 어느 상태든 그 자리에서 R_NONE
#pragma once
bool msnReady() { return msnOn && ramp == R_NONE; }
void msnRelease() {                                                    // USB 도구가 서보 · 바퀴를 잡음: 미션은 대기, 바퀴 멈춤, 관절은 지금 자세 그대로
  rigToolStop(F("미션 놓음")); if (!rigTool) { rigOn = false; robot.rigHold = false; }
  if (!msnOn && ramp == R_NONE) return;
  msnOn = false; ramp = R_NONE;
  robot.cmd("M,I");
  wheelsStop(); wLast[0] = wLast[1] = -9999;
  sayLegs();
}
void rampStart(uint8_t kind) {                                         // 지금 도구 자세 (힘 빠진 관절은 누운 자세) 에서 출발
  for (int k = 0; k < 8; k++) {
    float rest = (k % 2 ? QK_REST : QH_REST) * qc::DEG;
    qFrom[k] = isnan(allq[k]) ? rest : WK_SIDE[k / 2] * allq[k] * qc::DEG;
  }
  rollTrim(qFrom, -1);                                                 // 지금 서보 각 = 보정 들어간 값 → 보정 빼고 출발 (출력에서 다시 들어감)
  for (int k = 0; k < 8; k++) qOut[k] = qFrom[k];
  wkOn = wkStop = false;
  if (whL || whR) wheelsStop();
  wLast[0] = wLast[1] = -9999; wheelsMsn(0, 0, true, false);         // 일어나기 · 앉기 · 넘어가는 동안 바퀴 브레이크 (풀린 바퀴가 따로 굴러 몸이 도는 것 막음)
  msnOn = true; ramp = kind; rampT0 = msnT;
  sayLegs();
}
void msnRise() { robot.cmd("M,I"); rampStart(R_UP); btSay("ACK,rise"); Serial.println(F("RISE: 누운 → 90 mm → 160 mm, 2 초")); }
void msnSit() {
  for (int k = 0; k < 8; k++) if (isnan(allq[k])) { btSay("ERR,sit,legs_off"); Serial.println(F("SIT: 힘 빠진 관절이 있음 (지금 자세를 몰라서 안 함)")); return; }
  robot.cmd("M,I");
  rampStart(R_SIT); btSay("ACK,sit"); Serial.println(F("SIT: 2 초에 90 mm 까지 앉고 다리 신호 끊음"));
}
void legsTick() {                                                      // 50 Hz, robot.tick50 뒤
  if (!msnReady()) robot.legsIdle();                                   // 안 쥔 동안 수평 유지가 쌓이지 않게 (넘어갈 목표 = 반듯한 주행 자세)
  if (ramp == R_SWAP) {                                                // 앉고 → 코어 이동 방식 바꾸고 → 그 자세로 일어남
    float s = msnT - rampT0, tg[8], via[8]; pose90(via);
    if (s < SWAP_SIT) { float a = s / SWAP_SIT; for (int k = 0; k < 8; k++) qOut[k] = qFrom[k] + a * (via[k] - qFrom[k]); }
    else {
      if (!swapped) { swapped = true; robot.setWalkNow(swapTo); Serial.println(swapTo ? F("SWAP: 앉음 → 4족") : F("SWAP: 앉음 → 바퀴")); }
      float a = qc::clampf((s - SWAP_SIT) / RAMP_S, 0, 1);
      for (int k = 0; k < 8; k++) tg[k] = robot.q[k];
      for (int k = 0; k < 8; k++) qOut[k] = via[k] + a * (tg[k] - via[k]);
      if (a >= 1) { ramp = R_NONE; qToTool(qOut); reportQ(); sayLegs(); btSay(swapTo ? "ACK,W,1" : "ACK,W,0"); return; }   // msnOn 그대로 = 미션이 쥠
    }
    qToTool(qOut);
    return;
  }
  if (ramp != R_NONE) {
    float a = qc::clampf((msnT - rampT0) / RAMP_S, 0, 1);
    float tg[8], via[8]; pose90(via);
    if (ramp == R_SIT) for (int k = 0; k < 8; k++) tg[k] = via[k];
    else if (ramp == R_UP) poseH(tg, 0.160f);
    else for (int k = 0; k < 8; k++) tg[k] = robot.q[k];
    bool twoStage = ramp == R_UP;                                       // 실기에서 잘 된 그대로: 90 mm 까지 0.66 s, 160 mm 까지 1.34 s
    for (int k = 0; k < 8; k++) {
      if (!twoStage) qOut[k] = qFrom[k] + a * (tg[k] - qFrom[k]);
      else if (a < 0.33f) qOut[k] = qFrom[k] + (a / 0.33f) * (via[k] - qFrom[k]);
      else qOut[k] = via[k] + ((a - 0.33f) / 0.67f) * (tg[k] - via[k]);
    }
    qToTool(qOut);
    if (a >= 1) {
      if (ramp == R_SIT) { for (int k = 0; k < 8; k++) { chOff(chn[k]); allq[k] = NAN; } cur = NAN; msnOn = false; Serial.println(F("SIT: 다리 신호 끊음")); }
      else if (ramp == R_UP) { msnOn = false; Serial.println(F("RISE: 160 mm 섬 (그 자세 그대로)")); }   // 미션 코어에 안 넘김: 앱 주행을 시작할 때만 넘어감
      else Serial.println(F("미션 자세로 넘어감"));
      ramp = R_NONE;
      reportQ(); sayLegs();
    }
    return;
  }
  if (!msnOn) return;
  if (rigTick()) return;                                               // 턱 넘기 = 리깅 표
  for (int k = 0; k < 8; k++) qOut[k] = robot.q[k];
  qToTool(qOut);
}
