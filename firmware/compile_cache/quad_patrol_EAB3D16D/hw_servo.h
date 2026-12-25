#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/hw_servo.h"
// hw_servo.h — 다리 서보 8 개 출력 (PCA9685) · 관절마다 방향 · 영점 보정 (EEPROM) · 관절각 ↔ 펄스
//   조립 자세 = URDF 영점: 모든 관절 0° (허벅지 · 정강이가 일자로 수직 아래).
//   서보 500–2500 us = URDF 아래 제한 – 위 제한 (180°), 가운데 1500 us = 제한의 가운데.
//   PCA9685 채널: 0 fhl, 1 fkl, 2 fhr, 3 fkr, 4 thl, 5 tkl, 6 thr, 7 tkr (앞 f / 뒤 t, 고관절 h / 무릎 k, 왼 l / 오른 r)
//   PCA9685 발진기가 보드마다 달라 펄스가 짧게 나옴 → cal 명령으로 실제 주기를 재서 맞춤 (시행착오 ①).
#pragma once


#define I2C_PINS "SDA 20, SCL 21"
#define BOARD "메가"

const float US_PER_DEG = 2000.0 / 180.0;     // MG996R: 500–2500 us 가 약 180°
const int US_MIN = 500, US_MAX = 2500;
const float MOVE_DEG_PER_S = 90.0;            // 혼 끼운 뒤 천천히 움직이는 속도

#ifndef FPSTR
#define FPSTR(p) (reinterpret_cast<const __FlashStringHelper *>(p))
#endif
struct Joint {
  const char *urdf;  // URDF 관절 이름
  const char *ab;    // 약자 (앞 f / 뒤 t, 고관절 h / 무릎 k, 오른 r / 왼 l)
  const char *ko;
  int8_t side;       // 오른쪽 +1, 왼쪽 -1 (펌웨어 관절각 = side × URDF 각)
  bool knee;
  int16_t lo, hi;    // URDF 제한 [deg]
};

// 순서 = 펌웨어 관절 순서 (FL 고관절·무릎, FR, BL, BR)
// 관절 이름은 플래시 (RAM): 출력은 FPSTR, 비교는 strcmp_P
const char JU0[] PROGMEM = "front_hip_left", JA0[] PROGMEM = "fhl", JK0[] PROGMEM = "앞왼 고관절";
const char JU1[] PROGMEM = "front_knee_left", JA1[] PROGMEM = "fkl", JK1[] PROGMEM = "앞왼 무릎";
const char JU2[] PROGMEM = "front_hip_right", JA2[] PROGMEM = "fhr", JK2[] PROGMEM = "앞오른 고관절";
const char JU3[] PROGMEM = "front_knee_right", JA3[] PROGMEM = "fkr", JK3[] PROGMEM = "앞오른 무릎";
const char JU4[] PROGMEM = "tail_hip_left", JA4[] PROGMEM = "thl", JK4[] PROGMEM = "뒤왼 고관절";
const char JU5[] PROGMEM = "tail_knee_left", JA5[] PROGMEM = "tkl", JK5[] PROGMEM = "뒤왼 무릎";
const char JU6[] PROGMEM = "tail_hip_right", JA6[] PROGMEM = "thr", JK6[] PROGMEM = "뒤오른 고관절";
const char JU7[] PROGMEM = "tail_knee_right", JA7[] PROGMEM = "tkr", JK7[] PROGMEM = "뒤오른 무릎";
const Joint J[8] = {
  {JU0, JA0, JK0,   -1, false, -90, 90},
  {JU1, JA1, JK1,     -1, true, -180, 0},
  {JU2, JA2, JK2, +1, false, -90, 90},
  {JU3, JA3, JK3,   +1, true, -45, 135},
  {JU4, JA4, JK4,   -1, false, -90, 90},   // URDF 에는 front_hip_left 로 이름이 겹쳐 있음
  {JU5, JA5, JK5,     -1, true, -180, 0},    // URDF 에는 front_knee_left 로 이름이 겹쳐 있음
  {JU6, JA6, JK6, +1, false, -90, 90},
  {JU7, JA7, JK7,   +1, true, 0, 180},
};

int8_t sgn[8];          // 펄스 방향: URDF + 로 갈 때 펄스가 늘면 +1
uint8_t chn[8];         // PCA9685 채널 (D9 모드에선 안 씀)
int16_t trim[8];        // 미세 보정 [us]
int sel = -1;           // 지금 고른 관절 (힘을 받는 서보)
float cur = NAN;        // 지금 명령한 URDF 관절각, NAN = 출력 꺼짐
float allq[8] = {NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN};   // 관절마다 지금 각 (전체 자세 q 명령용), NAN = 꺼짐

// ---------------------------------------------------------------- 출력 (핀 하나)
#include <Wire.h>
const uint8_t PCA_ADDR = 0x40;
void pcaWrite(uint8_t reg, uint8_t v) { Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.write(v); Wire.endTransmission(); }
void outBegin() {
  Wire.begin();
  Wire.setWireTimeout(25000, true);   // I2C 선이 잘못돼도 여기서 멈춰 버리지 않게 (25 ms 넘으면 포기, AVR 코어 1.8.3+)
  pcaWrite(0x00, 0x10); pcaWrite(0xFE, 121);                     // 50 Hz: 25 MHz / (4096 · 50) − 1
  pcaWrite(0x00, 0x20); delay(1); pcaWrite(0x00, 0xA0); pcaWrite(0x01, 0x04);
}
// PCA9685 발진기는 25 MHz 라고 돼 있지만 보드마다 26–27 MHz 쯤 되기도 해서 펄스가 짧게 나옴 (1500 us → 1400 us 정도).
// cal: 15 번 채널 신호 핀 → 우노·메가 D8 점퍼로 실제 주기를 재서 펄스를 맞춤. 잰 값은 EEPROM 과 펌웨어 PCA_PERIOD_US 로.
const uint8_t CAL_CH = 15, CAL_PIN = 8;
float pcaPeriod = 20000.0;   // 실제 PWM 주기 [us] (재기 전엔 이론값)
bool pcaCal = false;
bool pcaFound() { Wire.beginTransmission(PCA_ADDR); return Wire.endTransmission() == 0; }
void i2cScan() {                                       // 보이는 I2C 주소 전부 (PCA9685 0x40~0x7F, MPU6050 0x68)
  Serial.print(F("I2C 장치:"));
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.print(F(" 0x")); if (a < 16) Serial.print('0'); Serial.print(a, HEX); n++; }
  }
  Serial.println(n ? F("") : F(" 없음 (" I2C_PINS ", PCA9685 VCC 5V, GND 확인)"));
}
void chUs(uint8_t ch, int us) {
  uint16_t t = (uint16_t)(us * 4096.0 / pcaPeriod + 0.5);
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch); Wire.write(0); Wire.write(0); Wire.write(t & 0xFF); Wire.write(t >> 8);
  Wire.endTransmission();
}
void chOff(uint8_t ch) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch); Wire.write(0); Wire.write(0); Wire.write(0); Wire.write(0x10);
  Wire.endTransmission();
}
void outUs(int us) { if (sel >= 0) chUs(chn[sel], us); }       // 고른 관절의 채널
void outOff() { if (sel >= 0) chOff(chn[sel]); }
void outAllOff() { for (uint8_t c = 0; c < 16; c++) chOff(c); }
// D8 에서 상승 에지 사이 시간 10 번 평균 [us], 실패하면 0
float measurePeriod() {
  pinMode(CAL_PIN, INPUT);
  uint32_t t0 = micros();
  auto waitRise = [&]() -> bool {
    while (digitalRead(CAL_PIN)) if (micros() - t0 > 400000UL) return false;
    while (!digitalRead(CAL_PIN)) if (micros() - t0 > 400000UL) return false;
    return true;
  };
  if (!waitRise()) return 0;
  uint32_t a = micros();
  for (int k = 0; k < 10; k++) if (!waitRise()) return 0;
  return (micros() - a) / 10.0;
}

// ---------------------------------------------------------------- EEPROM (관절마다 방향·보정)
const uint8_t EE_MAGIC = 0x5C;      // 방향·보정 (예전 저장값 그대로 읽힘)
const uint8_t EE_CH_MAGIC = 0x6A;   // 채널 (주소 40~48)
void saveEe() {
  EEPROM.update(0, EE_MAGIC);
  for (int i = 0; i < 8; i++) { EEPROM.update(1 + i, (uint8_t)sgn[i]); EEPROM.put(20 + 2 * i, trim[i]); }
  EEPROM.update(40, EE_CH_MAGIC);
  for (int i = 0; i < 8; i++) EEPROM.update(41 + i, chn[i]);
  if (pcaCal) { EEPROM.update(50, 0x7C); EEPROM.put(51, pcaPeriod); }
}
void defaults() { for (int i = 0; i < 8; i++) { sgn[i] = -1; trim[i] = 0; chn[i] = i; } }
// EEPROM 이 빈 새 보드 (예: 우노 → 메가로 옮김): 우노에서 맞춘 값으로 시작.
// firmware_values.txt: SERVO_SIGN {-1,-1,+1,+1,-1,-1,+1,+1} = 방향 × 좌우 → 방향 전부 +1, SERVO_CENTER_US − 1500 = 보정. PCA 주기는 같은 PCA 보드로 잰 17213 us.
const int8_t SEED_SGN[8] = {+1, +1, +1, +1, +1, +1, +1, +1};
const int16_t SEED_TRIM[8] = {60, -95, -25, -10, 65, -30, 85, 0};   // 메가 교체: 고장 난 메가 EEPROM 의 마지막 보정값 (GUI 기록 18:46)
const float SEED_PCA_PERIOD = 17213.0;
bool seeded = false;
void seedIfBlank() {
  if (EEPROM.read(0) == EE_MAGIC || EEPROM.read(40) == EE_CH_MAGIC || EEPROM.read(50) == 0x7C) return;   // 하나라도 저장돼 있으면 그대로
  for (int i = 0; i < 8; i++) { sgn[i] = SEED_SGN[i]; trim[i] = SEED_TRIM[i]; chn[i] = i; }
  pcaPeriod = SEED_PCA_PERIOD; pcaCal = true;
  saveEe();
  seeded = true;
}
void loadEe() {
  defaults();
  if (EEPROM.read(40) == EE_CH_MAGIC) for (int i = 0; i < 8; i++) { uint8_t c = EEPROM.read(41 + i); if (c < 16) chn[i] = c; }
  if (EEPROM.read(50) == 0x7C) { float P; EEPROM.get(51, P); if (P > 15000 && P < 25000) { pcaPeriod = P; pcaCal = true; } }
  if (EEPROM.read(0) != EE_MAGIC) return;
  for (int i = 0; i < 8; i++) {
    int8_t s = (int8_t)EEPROM.read(1 + i);
    int16_t t;
    EEPROM.get(20 + 2 * i, t);
    if (s == 1 || s == -1) sgn[i] = s;
    if (t >= -300 && t <= 300) trim[i] = t;
  }
}

// ---------------------------------------------------------------- 관절각 ↔ 펄스
float mid(int i) { return (J[i].lo + J[i].hi) * 0.5; }
int usOf(int i, float deg) {
  long us = lround(1500 + trim[i] + sgn[i] * (deg - mid(i)) * US_PER_DEG);
  if (us < US_MIN) us = US_MIN;
  if (us > US_MAX) us = US_MAX;
  return (int)us;
}
void writeDeg(float deg) { outUs(usOf(sel, deg)); cur = deg; if (sel >= 0) allq[sel] = deg; }
void off() { outOff(); cur = NAN; if (sel >= 0) allq[sel] = NAN; }

bool clampDeg(int i, float &deg) {
  if (deg < J[i].lo) { deg = J[i].lo; return true; }
  if (deg > J[i].hi) { deg = J[i].hi; return true; }
  return false;
}

// 천천히 이동. 시리얼로 아무 글자나 오면 멈춤. 반환: 끝까지 갔으면 true
bool moveTo(float target) {
  if (isnan(cur)) { writeDeg(target); delay(400); return true; }
  float a = cur, step = MOVE_DEG_PER_S * 0.01;
  while (fabs(target - a) > step) {
    a += (target > a) ? step : -step;
    writeDeg(a);
    delay(10);
    if (Serial.available()) { Serial.println(F("  멈춤 (들어온 명령 실행)")); return false; }
  }
  writeDeg(target);
  return true;
}


bool pcaHeld() {
  for (int k = 0; k < 8; k++) {
    uint8_t r = 0x06 + 4 * chn[k], v[4];
    Wire.beginTransmission(PCA_ADDR); Wire.write(r); if (Wire.endTransmission() != 0) return false;
    if (Wire.requestFrom((int)PCA_ADDR, 4) != 4) return false;
    for (int i = 0; i < 4; i++) v[i] = Wire.read();
    if ((v[1] & 0x10) || (v[3] & 0x10)) return false;
    uint16_t t = v[2] | ((v[3] & 0x0F) << 8);
    float us = t * pcaPeriod / 4096.0f;
    if (us < 450 || us > 2550) return false;
    float d = (us - 1500 - trim[k]) / (sgn[k] * US_PER_DEG) + mid(k);
    allq[k] = d;
  }
  return true;
}
