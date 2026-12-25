#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/climb_rig.h"
// climb_rig.h — 턱 넘기 관절 각도 표 재생 (턱 넘기 FSM 뒷부분)
//   fsm_climb.h 가 앞바퀴를 턱 면에 붙이고 C_SHIFT_B 가 되면 여기서 넘겨받습니다.
//   표 (climb_table.h) = 손으로 관절 각도를 하나씩 재서 만든 24 단계. 단계 사이 각은 시간으로 잇고, 관절마다 90°/s 로 따라갑니다.
//   단계 i 재생 → 시간 다 됨 → 단계 i+1 … 마지막 단계 → 주행 자세 127 mm 로 맞추고 성공 (C_DONE)
//   50° 넘게 기울거나 (TIPPED) 긴급 정지 (ESTOP) 면 그 자리에서 실패 (C_FAIL)
#pragma once
// ---------------------------------------------------------------- 미션 자동 턱 넘기 = 리깅 표 재생
//   미션 턱 넘기가 다가감 · 밀기로 앞바퀴를 턱 면에 붙이고 '무게 뒤로' 로 넘어가는 순간 이 표로 넘김 (climber 는 멈춤).
//   리깅 앱과 같게: 단계 사이 각을 시간으로 잇고, 관절마다 90°/s 로 따라감, 바퀴 = 표 세기 (0 = 풀림).
//   끝 = 다리 상태를 주행 127 mm 로 맞추고 climber 성공 → 미션이 원래대로 이어감. 50° 넘게 기울거나 E 면 그 자리에서 멈추고 실패.
bool rigOn = false, rigTool = false; uint8_t rigI = 0; float rigT0 = 0, rigLast = 0; int16_t rigW[2] = {0, 0};
float (&rigQ0)[8] = qFrom, (&rigOut)[8] = qOut;                        // RAM: 일어나기 · 앉기 배열을 같이 씀 (리깅은 ramp 없을 때만 돎)
void rigBegin(float now, bool tool) {
  RigKey k; memcpy_P(&k, &RIG_CLIMB[0], sizeof k);
  for (int j = 0; j < 8; j++) rigQ0[j] = rigOut[j] = isnan(allq[j]) ? k.q[j] * 0.1f : allq[j];
  rigOn = true; rigTool = tool; rigI = 0; rigT0 = rigLast = now; rigW[0] = rigW[1] = 0;
  Serial.print(F("턱 넘기 리깅 시작 (")); Serial.print(RIG_CLIMB_N); Serial.println(tool ? F(" 단계, USB rig)") : F(" 단계, 미션)"));
}
bool rigStep(float now) {                                              // 관절 한 번 (50 Hz), 마지막 단계까지 갔으면 false
  float dt = qc::clampf(now - rigLast, 0, 0.1f); rigLast = now;
  RigKey k; memcpy_P(&k, &RIG_CLIMB[rigI], sizeof k);
  float T = qc::maxf(0.05f, k.ms * 0.001f), a = qc::clampf((now - rigT0) / T, 0, 1), mx = MOVE_DEG_PER_S * dt;
  for (int j = 0; j < 8; j++) {
    float tg = rigQ0[j] + a * (k.q[j] * 0.1f - rigQ0[j]);
    rigOut[j] += qc::clampf(tg - rigOut[j], -mx, mx);
    float d = rigOut[j]; clampDeg(j, d); allq[j] = d; chUs(chn[j], usOf(j, d));
  }
  if (sel >= 0) cur = allq[sel];
  rigW[0] = k.wl; rigW[1] = k.wr;
  if (a >= 1) {
    if (rigI + 1 >= RIG_CLIMB_N) return false;
    for (int j = 0; j < 8; j++) rigQ0[j] = k.q[j] * 0.1f;
    rigI++; rigT0 = now;
  }
  return true;
}
void rigToolStop(const __FlashStringHelper *why) {
  if (!(rigOn && rigTool)) return;
  rigOn = rigTool = false; wheelsStop();
  Serial.print(F("턱 넘기 리깅 멈춤 (")); Serial.print(why); Serial.print(F(", ")); Serial.print(rigI + 1); Serial.println(F(" 단계)"));
  reportQ();
}
unsigned long rigMs = 0;
void rigPoll() {                                                       // USB rig: loop 에서 50 Hz
  if (!(rigOn && rigTool) || millis() - rigMs < 20) return;
  rigMs = millis();
  bool more = rigStep(rigMs * 0.001f);
  static int16_t w0 = 9999, w1 = 9999;
  if (rigW[0] != w0 || rigW[1] != w1) { w0 = rigW[0]; w1 = rigW[1]; wheelSet(0, w0); wheelSet(1, w1); }   // 0 = 풀림 (wh 와 같음)
  if (!more) { rigOn = rigTool = false; w0 = w1 = 9999; wheelsStop(); Serial.println(F("턱 넘기 리깅 끝 (USB rig)")); reportQ(); }
}
bool rigCmd(char *s) {                                                 // rig = 확정 턱 넘기 리깅 재생 (앞바퀴를 턱에서 0–30 mm), rig stop = 멈춤
  if (!(s[0] == 'r' && s[1] == 'i' && s[2] == 'g' && (s[3] == ' ' || s[3] == 0))) return false;
  if (strstr(s, "stop")) { rigToolStop(F("rig stop")); return true; }
  rigBegin(millis() * 0.001f, true); rigMs = 0;
  return true;
}
void rigEnd(bool ok, const char *why) {                                // 미션 쪽 끝
  rigOn = false; robot.rigHold = false; robot.extU[0] = robot.extU[1] = 0;
  if (ok) {
    float y[4] = {0, 0, 0, 0}, L[4] = {0.127f, 0.127f, 0.127f, 0.127f};
    robot.legs.init(0.127f); robot.legs.setLegs(y, L); robot.legs.climbMode(false); robot.legs.setY(0); robot.legs.hLowTgt = robot.cfg.bodyH;
    robot.climber.odo = 0.40f; robot.climber.why = nullptr; robot.climber.st = qc::C_DONE;
  } else { robot.climber.why = why; robot.climber.st = qc::C_FAIL; robot.uL = robot.uR = 0; }
  Serial.print(F("턱 넘기 리깅 ")); Serial.println(ok ? F("끝 (성공, 미션)") : F("중단 (미션)"));
  char b[48]; snprintf(b, sizeof b, "CLIMB_RIG,%s,%d", ok ? "OK" : why, rigI + 1); btSay(b);
}
bool rigTick() {                                                       // 미션 50 Hz, 관절을 맡았으면 true
  if (rigOn && rigTool) return false;
  if (!rigOn) {
    if (!(robot.climbing && robot.climber.st == qc::C_SHIFT_B)) return false;
    rigBegin(msnT, false); robot.rigHold = true; btSay("CLIMB_RIG,start");
  }
  if (!robot.climbing) { rigOn = false; robot.rigHold = false; return false; }   // 미션이 턱 넘기를 그만둠 (모드 바뀜 등)
  if (robot.estop) { rigEnd(false, "ESTOP"); return true; }
  if (robot.imu.up[2] < 0.64f) { rigEnd(false, "TIPPED"); return true; }
  bool more = rigStep(msnT);
  robot.extU[0] = rigW[0] / 255.0f; robot.extU[1] = rigW[1] / 255.0f;
  if (!more) rigEnd(true, nullptr);
  return true;
}
