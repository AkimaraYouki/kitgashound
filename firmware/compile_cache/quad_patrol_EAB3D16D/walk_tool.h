#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/walk_tool.h"
// walk_tool.h — USB 조립 도구의 걷기 명령 (wk on / wk 왼 오른 / wk off). 걷기 동작 자체는 fsm_walk.h
#pragma once
// ---------------------------------------------------------------- 걷기 (시뮬 트롯 그대로: arduino_quad/arduino/mission_esp32 의 qc_walk.h · qc_walk_table.h · qc_base.h 복사본)
//   wk on = 걷기 자세 (160 mm) 로 천천히, wk 왼 오른 (−1…1, 1 = 시뮬 보폭 100 %) 을 0.1 초마다, 0.4 초 끊기면 제자리 멈춤, wk off = 멈춘 뒤 끔
#include "fsm_walk.h"
qc::Walk wk;
bool wkOn = false, wkStop = false;
bool lvOn = false;                                 // 조립 도구 수평 유지 (lv on/off, 아래 미션 뒤에)
unsigned long wkMs = 0, wkCmdMs = 0, wkRepMs = 0;
const float WK_SIDE[4] = {-1, 1, -1, 1};          // URDF 각 = 좌우 × 펌웨어 관절각 (왼쪽 −, mission_mega 와 같은 규약)
float wkD[8];
void wkDeg(const float q[8]) { for (int k = 0; k < 8; k++) { wkD[k] = WK_SIDE[k / 2] * q[k] * 57.29578f; clampDeg(k, wkD[k]); } }
void wkReport() {
  Serial.print(F("@K,")); Serial.print(wkOn ? 1 : 0); Serial.print(','); Serial.print(wk.a, 2);
  Serial.print(','); Serial.print(wk.s[0], 2); Serial.print(','); Serial.print(wk.s[1], 2);
  for (int k = 0; k < 8; k++) { Serial.print(','); Serial.print(wkD[k], 1); }
  Serial.println();
}
void wkLevel(float dt);                                                 // 걸으며 수평 유지 (IMU 는 아래 robot)
void wkPoll() {
  if (!wkOn) return;
  unsigned long now = millis();
  if (now - wkMs < 20) return;
  float dt = (now - wkMs) / 1000.0f; if (dt > 0.05f) dt = 0.05f;
  wkMs = now;
  if (wkStop || now - wkCmdMs > 400) wk.command(0, 0);      // GUI 가 끊기면 제자리 멈춤
  float q[8];
  wkLevel(dt); wk.step(dt, q); wkDeg(q);
  for (int k = 0; k < 8; k++) { allq[k] = wkD[k]; chUs(chn[k], usOf(k, wkD[k])); }
  if (wkStop && !wk.moving) { wkOn = wkStop = false; Serial.println(F("걷기 끝 (걷기 자세로 서 있음)")); wkReport(); return; }
  if (now - wkRepMs >= 100) { wkRepMs = now; wkReport(); }
}
bool wkCmd(char *s) {
  if (!(s[0] == 'w' && s[1] == 'k' && (s[2] == ' ' || s[2] == 0))) return false;
  char *p = s + 2; while (*p == ' ') p++;
  if (!strncmp(p, "on", 2)) {
    wk.reset(); float q[8]; wk.joints(q); wkDeg(q);           // 발 안 든 걷기 자세
    float st0[8], maxd = 0;
    for (int k = 0; k < 8; k++) { st0[k] = isnan(allq[k]) ? wkD[k] : allq[k]; maxd = max(maxd, fabs(wkD[k] - st0[k])); }
    int steps = max(1, (int)(maxd / (MOVE_DEG_PER_S * 0.02) + 0.5));
    for (int n = 1; n <= steps; n++) {
      float a = (float)n / steps;
      for (int k = 0; k < 8; k++) { allq[k] = st0[k] + a * (wkD[k] - st0[k]); chUs(chn[k], usOf(k, allq[k])); }
      delay(20);
    }
    wkOn = true; wkStop = false; wkMs = wkCmdMs = millis();
    Serial.println(F("걷기 자세 (160 mm). wk 왼 오른 (−1…1) 을 0.1 초마다 보내면 걸음"));
    wkReport();
    return true;
  }
  if (!strncmp(p, "off", 3)) { if (wkOn) wkStop = true; else Serial.println(F("걷기 꺼져 있음")); return true; }
  if (!wkOn) { Serial.println(F("!! 먼저 wk on (걷기 자세)")); return true; }
  char *e; float l = strtod(p, &e); float r = strtod(e, &e);
  wk.command(constrain(l, -1.0f, 1.0f) * qc::WK_U_FULL, constrain(r, -1.0f, 1.0f) * qc::WK_U_FULL);
  wkStop = false; wkCmdMs = millis();
  return true;
}
