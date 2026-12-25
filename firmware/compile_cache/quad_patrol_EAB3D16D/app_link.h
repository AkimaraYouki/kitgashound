#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/app_link.h"
// app_link.h — 블루투스 앱 명령 처리 + 주기 실행
//   주기: IMU 200 Hz, 초음파 하나씩 (5 개 15 Hz), 다리 · 바퀴 50 Hz, 판단 (FSM) 15 Hz, 상태 줄 5 Hz
#pragma once
// 블루투스 한 줄 (앱). USB 에는 @B 로 보여 줌 (수동 D · 핑 P 는 너무 잦아서 뺌)
void msnBtLine(char *p) {
  while (*p == ' ') p++;
  if (!*p) return;
  if (p[0] != 'D' && p[0] != 'P' && !msnUsb) { Serial.print(F("@B,")); Serial.println(p); }
  char low[6]; uint8_t n = 0;
  for (uint8_t i = 0; p[i] && n < 5; i++) if (p[i] != ' ') low[n++] = (p[i] >= 'A' && p[i] <= 'Z') ? p[i] + 32 : p[i];
  low[n] = 0;
  if (!strcmp_P(low, PSTR("rise"))) { msnRise(); return; }
  if (!strcmp_P(low, PSTR("sit"))) { msnSit(); return; }
  char buf[112];
  if (p[0] == 'T') {                                                   // 원시값: 초음파 cm ×5, 스위치 ×2, MQ2 ppm ×2, 가속도 g, 자이로 °/s
    float a[3] = {0, 0, 0}, g[3] = {0, 0, 0}; mpuRead(a, g);
    auto cm = [](float v) { return qc::isNone(v) ? -1 : (int)lroundf(v * 100); };
    qc::fmt(buf, sizeof buf, QC_F("RAW,%d,%d,%d,%d,%d,%d,%d,%.0f,%.0f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f"), cm(usVal[0]), cm(usVal[1]), cm(usVal[2]), cm(usVal[3]),
        cm(usVal[4]), digitalRead(SW_PIN[0]) == LOW, digitalRead(SW_PIN[1]) == LOW, mqAdc(0), mqAdc(1), a[0], a[1], a[2], g[0] / qc::DEG, g[1] / qc::DEG, g[2] / qc::DEG);
    btSay(buf); return;
  }
  if (p[0] == 'B') {
    qc::fmt(buf, sizeof buf, QC_F("LINK,bt_baud=9600,bt_rx=%lu,bt_drop=%u,legs=%d"), btBytes, btQ.drop, legsState());
    btSay(buf); return;
  }
  if (p[0] == 'C' && (p[1] == ',' ? p[2] : p[1]) == 'S') { msnSaveCfg(); btSay("ACK,C,S"); return; }
  if (p[0] == 'E') {                                                   // 긴급 정지: 일어나는 중이면 그 자리에서 (도구가 지금 자세를 쥠)
    lvOn = false;
    robot.cmd(p);
    if (ramp != R_NONE) { ramp = R_NONE; msnOn = false; reportQ(); }
    wheelsStop(); wLast[0] = wLast[1] = -9999;
    sayLegs(); return;
  }
  if (p[0] == 'W') {                                                   // 4족 ↔ 바퀴 (바꿀 때 앉기 · 일어나기 한 번씩)
    bool on = atoi(p + (p[1] == ',' ? 2 : 1)) != 0;
    int ls = legsState();
    if (ramp != R_NONE) { btSay("ERR,W,busy"); return; }
    if (ls == 0 || on == robot.walk) { robot.cmd(p); return; }        // 힘 빠짐: 표시만 (일어날 때 그 모드) · 같은 모드: 그대로
    robot.cmd("M,I"); swapTo = on; swapped = false;
    rampStart(R_SWAP); btSay(on ? "SWAP,1" : "SWAP,0"); return;
  }
  bool moves = p[0] == 'D' || p[0] == 'R' || (p[0] == 'M' && (p[1] == ',' ? p[2] : p[1]) != 'I');   // R = 가스 경보 확인 뒤 이어가기
  if (moves && !msnReady()) {
    if (legsState() == 2) rampStart(R_TAKE);                           // 도구가 쥐고 있던 자세에서 2 초에 미션 자세로 넘어감
    else if (ramp == R_NONE) { btSay("ERR,legs_off"); return; }
  }
  if (p[0] == 'C' && (p[1] == ',' ? p[2] : p[1]) == 'A') sayLegs();
  if (!robot.cmd(p)) { qc::fmt(buf, sizeof buf, QC_F("ERR,unknown,%c"), p[0]); btSay(buf); }
}

uint32_t mT0, mImu, mUs, mLeg, mCtl, mTel;
void msnBegin() {
  for (int k = 0; k < 5; k++) { pinMode(US_ECHO[k], INPUT); echoReg[k] = portInputRegister(digitalPinToPort(US_ECHO[k])); echoMask[k] = digitalPinToBitMask(US_ECHO[k]); }
  TCCR2A = _BV(WGM21); TCCR2B = _BV(CS21); OCR2A = 99; TIMSK2 = _BV(OCIE2A);   // CTC, 16 MHz / 8 / 100 = 20 kHz
  mpuWake(); Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(3); Wire.endTransmission();   // DLPF 44 Hz (±250 °/s, ±2 g 기본)
  robot.begin(false);
  msnLoadCfg();
  robot.cfg.walk = false;
  mT0 = mImu = mUs = mLeg = mCtl = mTel = micros();
  btSay("READY,QUAD-MEGA");
}
void msnPoll() {
  uint32_t now = micros();
  msnT = (now - mT0) * 1e-6f;
  if (now - mImu >= 5000) {                                            // 200 Hz IMU
    float dt = (now - mImu) * 1e-6f; mImu = now;
    float a[3], g[3]; if (mpuRead(a, g)) robot.imuStep(g, a, dt);
  }
  if (now - mUs >= 13333) {                                            // 초음파 하나씩 (5 개 15 Hz)
    mUs = now;
    { float raw = usResult(usK); usCm[usK] = qc::isNone(raw) ? -1 : raw * 100; usVal[usK] = usK >= 3 ? usMed(usK, raw) : raw; }   // @E 는 원시, 미션 옆 (L R) 은 중앙값 (앞은 늦으면 벽 접촉 늘어 원시, SIL )
    usK = (usK + 1) % 5; usFire(usK);
  }
  if (now - mLeg >= 20000) {                                           // 50 Hz 다리
    float dt = (now - mLeg) * 1e-6f; mLeg = now;
    robot.ir[0] = swRead(0); robot.ir[1] = swRead(1);
    robot.tick50(msnT, dt);
    legsTick();
    if (msnReady()) wheelsMsn(robot.wheelL(), robot.wheelR(), robot.lock, robot.coast);
  }
  if (now - mCtl >= 66667) {                                           // 15 Hz 판단
    float dt = (now - mCtl) * 1e-6f; mCtl = now;
    for (int k = 0; k < 5; k++) robot.us[k] = usVal[k];
    robot.mq2 = qc::maxf(mqAdc(0), mqAdc(1));                         // 원시 ADC
    robot.tick15(msnT, dt);
    if (msnReady()) wheelsMsn(robot.wheelL(), robot.wheelR(), robot.lock, robot.coast);
  }
  if (now - mTel >= 200000) {                                          // 5 Hz 상태 줄 + 관절각 (앱 3D)
    mTel = now;
    char b[160]; robot.telemetry(b, sizeof b); btSay(b);
    if (msnReady()) reportQ();                                         // USB GUI 3D 도 미션 다리 자세를 따라가게
    int n = snprintf(b, sizeof b, "J,%d", legsState());
    for (int k = 0; k < 8; k++) n += snprintf(b + n, sizeof b - n, isnan(allq[k]) ? ",n" : ",%d", isnan(allq[k]) ? 0 : (int)lroundf(allq[k]));
    btSay(b);
  }
  for (const char *s; (s = qc::out.pop());) {
    btSay(s);
    if (strncmp(s, "ACK", 3) && strncmp(s, "PONG", 4)) { Serial.print(F("미션 ")); Serial.println(s); }
  }
  btQ.pump(Serial3);
}
