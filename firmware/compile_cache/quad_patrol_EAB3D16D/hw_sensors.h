#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/hw_sensors.h"
// hw_sensors.h — 센서 · 바퀴 · 블루투스 입출력
//   초음파 5 개 (F · FL · FR · L · R), MPU6050, 리밋 스위치 2 개, MQ-2 2 개, L298N 바퀴 (PCA9685 8–13 채널), HC-06 (Serial3 9600)
#pragma once
#include "base.h"
// ---------------------------------------------------------------- 센서 · 바퀴 · 블루투스 (메가만, 핀은 펌웨어 mission_mega 와 같음)
const uint8_t W_EN[2] = {8, 13}, W_IN1[2] = {9, 12}, W_IN2[2] = {10, 11};  // PCA9685 채널 [왼, 오른] (실기: 오른쪽 방향 뒤집고 좌우 바꿈), + = IN1 켬 = 앞
const uint8_t US_TRIG[5] = {47, 51, 43, 35, 39};                       // 배선 (바탕화면 메가_배선_핀표.txt)
const uint8_t US_ECHO[5] = {49, 53, 45, 37, 41};                       // F FL FR L R
const uint8_t SW_PIN[2] = {A2, A3}, MQ_PIN[2] = {A0, A1};          // MQ2 1번 A0 · 2번 A1 (좌우는 GUI 보고 선 교환), 리밋 스위치는 아직 없음 → A2 · A3 로 비켜 둠
const uint8_t MPU_ADDR = 0x68;
const unsigned int WH_MAX_MS = 1000;      // 바퀴 한 번 명령의 최대 시간 (GUI 는 누르는 동안 0.1 초마다 300 ms 로 다시 보냄)
bool sensOn = false;
unsigned long sensMs = 0, usMs = 0, whUntil = 0, btMs = 0, btBytes = 0;
uint8_t usIdx = 0, btN = 0;
float usCm[5] = {-1, -1, -1, -1, -1};
int whL = 0, whR = 0;
char btLine[65];

void pcaDuty(uint8_t ch, uint16_t d) {                 // 0 = 완전 끔 … 4096 = 완전 켬 (PCA9685 주기 약 58 Hz)
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);
  if (d >= 4096) { Wire.write(0); Wire.write(0x10); Wire.write(0); Wire.write(0); }
  else if (d == 0) { Wire.write(0); Wire.write(0); Wire.write(0); Wire.write(0x10); }
  else { Wire.write(0); Wire.write(0); Wire.write(d & 0xFF); Wire.write(d >> 8); }
  Wire.endTransmission();
}
void wheelSet(uint8_t k, int v) {
  v = constrain(v, -255, 255);
  pcaDuty(W_IN1[k], v > 0 ? 4096 : 0);
  pcaDuty(W_IN2[k], v < 0 ? 4096 : 0);
  int a = abs(v);
  pcaDuty(W_EN[k], a >= 255 ? 4096 : (uint16_t)((long)a * 4096 / 255));
}
void wheelsStop() { wheelSet(0, 0); wheelSet(1, 0); whL = whR = 0; whUntil = 0; }
bool mpuWake() { Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0); return Wire.endTransmission() == 0; }
void sensBegin() {
  wheelsStop();
  for (uint8_t k = 0; k < 5; k++) { pinMode(US_TRIG[k], OUTPUT); digitalWrite(US_TRIG[k], LOW); pinMode(US_ECHO[k], INPUT_PULLUP); }
  for (uint8_t k = 0; k < 2; k++) pinMode(SW_PIN[k], INPUT_PULLUP);
  Serial3.begin(9600);
}
// GUI 용 한 줄: @E,가속도 x y z [g],자이로 x y z [°/s],초음파 F FL FR L R [cm, -1 = 응답 없음],스위치 왼 오른 (1 = 눌림),MQ2 A2 A3 (원시값),바퀴 왼 오른 (PWM),블루투스 받은 바이트
void sensLine() {
  int16_t v[7];
  bool ok = false;
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU_ADDR, (uint8_t)14) == 14) {
    for (uint8_t i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
    ok = true;
  }
  Serial.print(F("@E"));
  for (uint8_t i = 0; i < 3; i++) { Serial.print(','); if (ok) Serial.print(v[i] / 16384.0f, 3); else Serial.print(F("nan")); }
  for (uint8_t i = 4; i < 7; i++) { Serial.print(','); if (ok) Serial.print(v[i] / 131.0f, 1); else Serial.print(F("nan")); }
  for (uint8_t k = 0; k < 5; k++) { Serial.print(','); Serial.print(usCm[k], 1); }
  for (uint8_t k = 0; k < 2; k++) { Serial.print(','); Serial.print(digitalRead(SW_PIN[k]) == LOW ? 1 : 0); }
  for (uint8_t k = 0; k < 2; k++) { Serial.print(','); Serial.print(analogRead(MQ_PIN[k])); }
  Serial.print(','); Serial.print(whL); Serial.print(','); Serial.print(whR);
  Serial.print(','); Serial.println(btBytes);
}
void handle(char *s);
void msnBtLine(char *p);
bool msnUsb = false;                                               // msn 줄이 USB 에서 왔으면 @B (블루투스 받음) 로 안 찍음
void btFlush() { btLine[btN] = 0; btN = 0; msnBtLine(btLine); }   // 블루투스 한 줄 → 미션 (앱 프로토콜)
void sensPoll() {
  if (whUntil && (long)(millis() - whUntil) >= 0) { wheelsStop(); Serial.println(F("@W,0,0")); }   // 명령이 끊기면 멈춤
  while (Serial3.available()) {
    char c = Serial3.read();
    btBytes++;
    if (c == '\r') continue;
    if (c == '\n') { if (btN) btFlush(); continue; }
    btLine[btN++] = c; btMs = millis();
    if (btN >= sizeof(btLine) - 1) btFlush();
  }
  if (btN && millis() - btMs > 80) btFlush();               // 줄 끝 없이 온 글도 잠깐 뒤 올림
  {                                                         // GUI 리밋 스위치: 바뀌면 바로 (20 ms 떨림 거름) + 1 초마다 '@L,왼,오른' (1 = 눌림). @E 보다 가벼워 걷기 · 재생 중에도
    static uint8_t swLast = 0xFF; static uint32_t swMs = 0;
    uint8_t sw = (digitalRead(SW_PIN[0]) == LOW ? 1 : 0) | (digitalRead(SW_PIN[1]) == LOW ? 2 : 0);
    if ((sw != swLast && millis() - swMs >= 20) || millis() - swMs >= 1000) {
      swLast = sw; swMs = millis(); Serial.print(F("@L,")); Serial.print(sw & 1); Serial.print(','); Serial.println(sw >> 1);
    }
  }
  if (!sensOn) return;
  if (millis() - sensMs >= 100) { sensMs = millis(); sensLine(); }
}
// 센서 명령. 처리했으면 true
bool sensCmd(char *s) {
  if (!strncmp(s, "sens", 4)) {
    sensOn = !(s[4] == ' ' && s[5] == '0');
    if (sensOn) mpuWake();
    Serial.println(sensOn ? F("센서 읽기 켬 (@E 0.1 초마다)") : F("센서 읽기 끔"));
    return true;
  }
  if (s[0] == 'w' && s[1] == 'h' && (s[2] == ' ' || s[2] == 0)) {   // wh 왼 오른 ms  (PWM −255…255, ms ≤ 1000)
    char *p = s + 2, *e;
    long l = strtol(p, &e, 10); p = e;
    long r = strtol(p, &e, 10); p = e;
    long ms = strtol(p, &e, 10);
    if (ms <= 0 || (l == 0 && r == 0)) { wheelsStop(); return true; }
    if (ms > WH_MAX_MS) ms = WH_MAX_MS;
    whL = constrain(l, -255, 255); whR = constrain(r, -255, 255);
    wheelSet(0, whL); wheelSet(1, whR);
    whUntil = millis() + ms;
    if (!whUntil) whUntil = 1;
    return true;
  }
  return false;
}


// 초음파: 13 ms 마다 하나씩 쏘고 Timer2 50 us 인터럽트가 그 ECHO 핀 하나만 봄 (ECHO 핀이 핀 변화 인터럽트를 못 씀). 0.86 cm 단위
volatile uint8_t *echoReg[5]; uint8_t echoMask[5];
volatile uint8_t echoK = 0, echoSt = 0;                                // 0 안 봄, 1 올라가길 기다림, 2 내려가길 기다림, 3 끝
volatile uint16_t echoTick = 0, echoRiseT = 0, echoLen = 0;
ISR(TIMER2_COMPA_vect) {
  echoTick++;
  uint8_t st = echoSt;
  if (st == 0 || st == 3) return;
  bool hi = *echoReg[echoK] & echoMask[echoK];
  if (st == 1) { if (hi) { echoRiseT = echoTick; echoSt = 2; } }
  else if (!hi) { echoLen = echoTick - echoRiseT; echoSt = 3; }
}
int usK = 0;
float usVal[5] = {qc::NONE, qc::NONE, qc::NONE, qc::NONE, qc::NONE};
int16_t usHist[5][3] = {{-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}};   // 센서마다 최근 3 번 [mm], −1 = 없음
float usMed(uint8_t k, float v) {                                      // 3 번 중앙값: 한 번 튀거나 한 번 놓친 값은 버림 (왼쪽 센서 20 ↔ 190 cm 튐, 12 % 놓침)
  int16_t *h = usHist[k]; h[0] = h[1]; h[1] = h[2]; h[2] = qc::isNone(v) ? -1 : (int16_t)lroundf(v * 1000);
  int16_t a[3]; uint8_t n = 0;
  for (uint8_t i = 0; i < 3; i++) if (h[i] >= 0) { int16_t x = h[i]; uint8_t j = n++; while (j && a[j - 1] > x) { a[j] = a[j - 1]; j--; } a[j] = x; }
  if (n == 0) return qc::NONE;
  if (n == 2) return a[0] * 0.001f;                                    // 둘만 있으면 가까운 쪽 (부딪힘 쪽으로 안전)
  return a[n / 2] * 0.001f;
}
void usFire(int k) {
  noInterrupts(); echoK = k; echoSt = 1; interrupts();
  digitalWrite(US_TRIG[k], HIGH); delayMicroseconds(10); digitalWrite(US_TRIG[k], LOW);
}
float usResult(int k) {                                               // [m], 없으면 NONE
  noInterrupts(); bool done = echoK == k && echoSt == 3; uint16_t n = echoLen; echoSt = 0; interrupts();
  if (!done) return qc::NONE;
  float d = n * 50 * 1.715e-4f;
  return (d < 0.02f || d > 2.0f) ? qc::NONE : d;
}
float usBlocking(int k) { usFire(k); uint32_t t0 = micros(); while (echoSt != 3 && micros() - t0 < 12000) {} return usResult(k); }

// IMU → 몸통 (x 오른쪽, y 앞, z 위). IMU 가 z −90° 로 붙음: 몸통 x = IMU y, y = −IMU x (mission_mega 와 같음)
bool mpuRead(float acc[3], float gyr[3]) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t r[7]; for (int i = 0; i < 7; i++) { int hi = Wire.read(); r[i] = (int16_t)((hi << 8) | Wire.read()); }
  acc[0] = r[1] / 16384.0f; acc[1] = -r[0] / 16384.0f; acc[2] = r[2] / 16384.0f;
  const float g = qc::DEG / 131.0f;
  gyr[0] = r[5] * g; gyr[1] = -r[4] * g; gyr[2] = r[6] * g;
  return true;
}
// MQ2: RL 5 kΩ, 깨끗한 공기 Rs/R0 = 9.83, LPG 곡선으로 ppm (시뮬 문턱 150 ppm 과 같은 눈금)
// ppm 환산 · 부팅 때 기준 잡기 없앰 → 원시 ADC (0–1023, 4 번 평균) 로 판단. 깨끗한 공기 12–21 (모듈 부하 1 kΩ 라 바닥 근처),
//   ppm 환산은 바닥 근처 ADC 1–2 흔들림에 몇 배씩 뛰고 부팅 때 기준이 어긋나면 1,000 ppm 넘게 나옴. 경보 문턱 (cfg.gasAlarm) 도 ADC.
float mqAdc(int k) { int s = 0; for (int n = 0; n < 4; n++) s += analogRead(MQ_PIN[k]); return s * 0.25f; }
bool swState[2] = {false, false}; uint8_t swCnt[2] = {0, 0};
float swRead(int k) {                                                  // 떨림 40 ms 거른 눌림 → 제어 코어 IR 포화값 10
  bool raw = digitalRead(SW_PIN[k]) == LOW;
  if (raw != swState[k]) { if (++swCnt[k] >= 2) { swState[k] = raw; swCnt[k] = 0; } } else swCnt[k] = 0;
  return swState[k] ? 10.0f : 0.0f;
}
