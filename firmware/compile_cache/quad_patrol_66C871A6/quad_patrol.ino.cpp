#include <Arduino.h>
#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
// quad_patrol.ino: 바퀴 달린 4족 순찰 로봇 (모빌리티기초설계2 4조)
//   아두이노 메가 2560 + PCA9685 (서보 8 개, L298N 바퀴) + 초음파 5 개 + MPU6050 + 리밋 스위치 2 개 + MQ-2 2 개 + HC-06
//
// FSM 은 강의 21-22차시 방식대로 enum 으로 상태를 정의하고 switch-case 로 전이를 나눴습니다.
// 각 FSM 구역 맨 위에 상태 전이 표가 있습니다.
//
// 구역 (위에서 아래 순서)
//    1. 서보 출력, 영점 보정
//    2. 공통 수학, 다리 기하
//    3. 센서, 바퀴, 블루투스
//    4. 걸음 표
//    5. 4족 보행 FSM
//    6. USB 걷기 명령
//    7. 다리 기구학
//    8. 자세 추정 (IMU)
//    9. 턱 넘기 FSM (앞부분)
//   10. 코스 주행 FSM
//   11. 모드 FSM
//   12. 턱 넘기 관절 각도 표
//   13. 제어 코어와 하드웨어 연결
//   14. 턱 넘기 FSM (각도 표 재생)
//   15. 자세 바꾸기 FSM
//   16. 앱 명령, 주기 실행
//   17. USB 조립 도구 명령
//   마지막: setup(), loop()
//
// 안전 (fail-safe): E 긴급 정지, 수동 명령 0.5 s 끊기면 정지, 턱 넘기 중 50° 넘게 기울면 중단, I2C 25 ms 타임아웃

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <new>  // reset 을 제자리 생성으로
#include <avr/pgmspace.h>
#include <EEPROM.h>
#include <Wire.h>



#define I2C_PINS "SDA 20, SCL 21"
#define BOARD "메가"

const float US_PER_DEG = 2000.0 / 180.0;  
const int US_MIN = 500, US_MAX = 2500;
const float MOVE_DEG_PER_S = 90.0; 

#ifndef FPSTR
#define FPSTR(p) (reinterpret_cast<const __FlashStringHelper *>(p))
#endif
struct Joint {
  const char *urdf;  // URDF 관절 이름
  const char *ab;  // 약자
  const char *ko;
  int8_t side;  // 오른쪽 +1, 왼쪽 -1
  bool knee;
  int16_t lo, hi;  // URDF 제한 [deg]
};

// 순서 = 펌웨어 관절 순서
const char JU0[] PROGMEM = "front_hip_left", JA0[] PROGMEM = "fhl", JK0[] PROGMEM = "앞왼 고관절";
const char JU1[] PROGMEM = "front_knee_left", JA1[] PROGMEM = "fkl", JK1[] PROGMEM = "앞왼 무릎";
const char JU2[] PROGMEM = "front_hip_right", JA2[] PROGMEM = "fhr", JK2[] PROGMEM = "앞오른 고관절";
const char JU3[] PROGMEM = "front_knee_right", JA3[] PROGMEM = "fkr", JK3[] PROGMEM = "앞오른 무릎";
const char JU4[] PROGMEM = "tail_hip_left", JA4[] PROGMEM = "thl", JK4[] PROGMEM = "뒤왼 고관절";
const char JU5[] PROGMEM = "tail_knee_left", JA5[] PROGMEM = "tkl", JK5[] PROGMEM = "뒤왼 무릎";
const char JU6[] PROGMEM = "tail_hip_right", JA6[] PROGMEM = "thr", JK6[] PROGMEM = "뒤오른 고관절";
const char JU7[] PROGMEM = "tail_knee_right", JA7[] PROGMEM = "tkr", JK7[] PROGMEM = "뒤오른 무릎";
const Joint J[8] = {
    {JU0, JA0, JK0, -1, false, -90, 90}, {JU1, JA1, JK1, -1, true, -180, 0},
    {JU2, JA2, JK2, +1, false, -90, 90}, {JU3, JA3, JK3, +1, true, -45, 135},
    {JU4, JA4, JK4, -1, false, -90, 90},  // URDF 에는 front_hip_left 로 이름이 겹쳐 있음
    {JU5, JA5, JK5, -1, true, -180, 0},  // URDF 에는 front_knee_left 로 이름이 겹쳐 있음
    {JU6, JA6, JK6, +1, false, -90, 90}, {JU7, JA7, JK7, +1, true, 0, 180},
};

int8_t sgn[8];  // 펄스 방향: URDF + 로 갈 때 펄스가 늘면 +1
uint8_t chn[8];  // PCA9685 채널 (D9 모드에선 안 씀)
int16_t trim[8];  // 미세 보정 [us]
int sel = -1;  // 지금 고른 관절 (힘을 받는 서보)
float cur = NAN;  // 지금 명령한 URDF 관절각, NAN = 출력 꺼짐
float allq[8] = {NAN, NAN, NAN, NAN,
                 NAN, NAN, NAN, NAN};  // 관절마다 지금 각 (전체 자세 q 명령용), NAN = 꺼짐

// ---------------------------------------------------------------- 출력 (핀 하나)
const uint8_t PCA_ADDR = 0x40;
#line 87 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void pcaWrite(uint8_t reg, uint8_t v);
#line 93 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void outBegin();
#line 108 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool pcaFound();
#line 112 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void i2cScan();
#line 126 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void chUs(uint8_t ch, int us);
#line 136 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void chOff(uint8_t ch);
#line 145 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void outUs(int us);
#line 148 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void outOff();
#line 151 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void outAllOff();
#line 155 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
float measurePeriod();
#line 175 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void saveEe();
#line 188 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void defaults();
#line 202 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void seedIfBlank();
#line 215 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void loadEe();
#line 241 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
float mid(int i);
#line 244 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
int usOf(int i, float deg);
#line 250 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void writeDeg(float deg);
#line 255 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void off();
#line 261 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool clampDeg(int i, float &deg);
#line 274 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool moveTo(float target);
#line 294 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool pcaHeld();
#line 634 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void pcaDuty(uint8_t ch, uint16_t d);
#line 655 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void wheelSet(uint8_t k, int v);
#line 662 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void wheelsStop();
#line 668 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool mpuWake();
#line 674 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void sensBegin();
#line 685 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void sensLine();
#line 731 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void btFlush();
#line 736 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void sensPoll();
#line 776 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool sensCmd(char *s);
#line 830 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
float usMed(uint8_t k, float v);
#line 851 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void usFire(int k);
#line 860 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
float usResult(int k);
#line 870 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
float usBlocking(int k);
#line 877 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool mpuRead(float acc[3], float gyr[3]);
#line 898 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
float mqAdc(int k);
#line 905 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
float swRead(int k);
#line 1273 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void wkDeg(const float q[8]);
#line 1279 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void wkReport();
#line 1295 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void wkPoll();
#line 1322 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool wkCmd(char *s);
#line 3431 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void btSay(const char *s);
#line 3447 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void msnLoadCfg();
#line 3467 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void msnSaveCfg();
#line 3495 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void rollTrim(float q[8], float sgn);
#line 3503 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void qToTool(const float q0[8]);
#line 3515 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void poseH(float q[8], float h);
#line 3522 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void pose90(float q[8]);
#line 3525 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
int legsState();
#line 3532 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void sayLegs();
#line 3537 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void reportQ();
#line 3548 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void wheelsMsn(float uL, float uR, bool lock, bool coast);
#line 3587 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void rigBegin(float now, bool tool);
#line 3600 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool rigStep(float now);
#line 3625 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void rigToolStop(const __FlashStringHelper *why);
#line 3637 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void rigPoll();
#line 3656 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool rigCmd(char *s);
#line 3666 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void rigEnd(bool ok, const char *why);
#line 3691 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool rigTick();
#line 3735 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool msnReady();
#line 3739 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void msnRelease();
#line 3753 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void rampStart(uint8_t kind);
#line 3769 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void msnRise();
#line 3775 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void msnSit();
#line 3787 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void legsTick();
#line 3965 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void msnBegin();
#line 3988 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void msnPoll();
#line 4055 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool lvCmd(char *s);
#line 4099 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void lvPoll();
#line 4125 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void printDir(int i);
#line 4134 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void printJoint(int i);
#line 4166 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void help();
#line 4216 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void printFirmware();
#line 4245 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void st();
#line 4264 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void dump();
#line 4279 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
int findJoint(const char *s);
#line 4293 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void select(int n);
#line 4303 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
bool needSel();
#line 4689 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void setup();
#line 4732 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void loop();
#line 87 "/home/parksuho/.claude/jobs/9d937131/tmp/merge_test/quad_patrol/quad_patrol.ino"
void pcaWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  Wire.write(v);
  Wire.endTransmission();
}
void outBegin() {
  Wire.begin();
  Wire.setWireTimeout(25000, true);  // I2C 선이 잘못돼도 여기서 멈춰 버리지 않게
  pcaWrite(0x00, 0x10);
  pcaWrite(0xFE, 121);  // 50 Hz: 25 MHz / (4096, 50) − 1
  pcaWrite(0x00, 0x20);
  delay(1);
  pcaWrite(0x00, 0xA0);
  pcaWrite(0x01, 0x04);
}
// PCA9685 발진기는 25 MHz 라고 돼 있지만 보드마다 26–27 MHz 쯤 되기도 해서 펄스가 짧게 나옴
// cal: 15 번 채널 신호 핀 -> 우노, 메가 D8 점퍼로 실제 주기를 재서 펄스를 맞춤
const uint8_t CAL_CH = 15, CAL_PIN = 8;
float pcaPeriod = 20000.0;
bool pcaCal = false;
bool pcaFound() {
  Wire.beginTransmission(PCA_ADDR);
  return Wire.endTransmission() == 0;
}
void i2cScan() {  // 보이는 I2C 주소 전부
  Serial.print(F("I2C 장치:"));
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print(F(" 0x"));
      if (a < 16) Serial.print('0');
      Serial.print(a, HEX);
      n++;
    }
  }
  Serial.println(n ? F("") : F(" 없음 (" I2C_PINS ", PCA9685 VCC 5V, GND 확인)"));
}
void chUs(uint8_t ch, int us) {
  uint16_t t = (uint16_t)(us * 4096.0 / pcaPeriod + 0.5);
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);
  Wire.write(0);
  Wire.write(0);
  Wire.write(t & 0xFF);
  Wire.write(t >> 8);
  Wire.endTransmission();
}
void chOff(uint8_t ch) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);
  Wire.write(0);
  Wire.write(0);
  Wire.write(0);
  Wire.write(0x10);
  Wire.endTransmission();
}
void outUs(int us) {
  if (sel >= 0) chUs(chn[sel], us);
}  // 고른 관절의 채널
void outOff() {
  if (sel >= 0) chOff(chn[sel]);
}
void outAllOff() {
  for (uint8_t c = 0; c < 16; c++) chOff(c);
}
// D8 에서 상승 에지 사이 시간 10 번 평균 [us], 실패하면 0
float measurePeriod() {
  pinMode(CAL_PIN, INPUT);
  uint32_t t0 = micros();
  auto waitRise = [&]() -> bool {
    while (digitalRead(CAL_PIN))
      if (micros() - t0 > 400000UL) return false;
    while (!digitalRead(CAL_PIN))
      if (micros() - t0 > 400000UL) return false;
    return true;
  };
  if (!waitRise()) return 0;
  uint32_t a = micros();
  for (int k = 0; k < 10; k++)
    if (!waitRise()) return 0;
  return (micros() - a) / 10.0;
}

// ---------------------------------------------------------------- EEPROM (관절마다 방향, 보정)
const uint8_t EE_MAGIC = 0x5C;
const uint8_t EE_CH_MAGIC = 0x6A;  // 채널 (주소 40~48)
void saveEe() {
  EEPROM.update(0, EE_MAGIC);
  for (int i = 0; i < 8; i++) {
    EEPROM.update(1 + i, (uint8_t)sgn[i]);
    EEPROM.put(20 + 2 * i, trim[i]);
  }
  EEPROM.update(40, EE_CH_MAGIC);
  for (int i = 0; i < 8; i++) EEPROM.update(41 + i, chn[i]);
  if (pcaCal) {
    EEPROM.update(50, 0x7C);
    EEPROM.put(51, pcaPeriod);
  }
}
void defaults() {
  for (int i = 0; i < 8; i++) {
    sgn[i] = -1;
    trim[i] = 0;
    chn[i] = i;
  }
}
// EEPROM 이 빈 새 보드: 우노에서 맞춘 값으로 시작
// firmware_values.txt: SERVO_SIGN {-1,-1,+1,+1,-1,-1,+1,+1} = 방향 × 좌우 -> 방향 전부 +1, SERVO_CENTER_US − 1500 = 보정
const int8_t SEED_SGN[8] = {+1, +1, +1, +1, +1, +1, +1, +1};
// 메가 교체: 고장 난 메가 EEPROM 의 마지막 보정값 (GUI 기록 18:46)
const int16_t SEED_TRIM[8] = {60, -95, -25, -10, 65, -30, 85, 0};
const float SEED_PCA_PERIOD = 17213.0;
bool seeded = false;
void seedIfBlank() {
  // 하나라도 저장돼 있으면 그대로
  if (EEPROM.read(0) == EE_MAGIC || EEPROM.read(40) == EE_CH_MAGIC || EEPROM.read(50) == 0x7C) return;
  for (int i = 0; i < 8; i++) {
    sgn[i] = SEED_SGN[i];
    trim[i] = SEED_TRIM[i];
    chn[i] = i;
  }
  pcaPeriod = SEED_PCA_PERIOD;
  pcaCal = true;
  saveEe();
  seeded = true;
}
void loadEe() {
  defaults();
  if (EEPROM.read(40) == EE_CH_MAGIC)
    for (int i = 0; i < 8; i++) {
      uint8_t c = EEPROM.read(41 + i);
      if (c < 16) chn[i] = c;
    }
  if (EEPROM.read(50) == 0x7C) {
    float P;
    EEPROM.get(51, P);
    if (P > 15000 && P < 25000) {
      pcaPeriod = P;
      pcaCal = true;
    }
  }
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
float mid(int i) {
  return (J[i].lo + J[i].hi) * 0.5;
}
int usOf(int i, float deg) {
  long us = lround(1500 + trim[i] + sgn[i] * (deg - mid(i)) * US_PER_DEG);
  if (us < US_MIN) us = US_MIN;
  if (us > US_MAX) us = US_MAX;
  return (int)us;
}
void writeDeg(float deg) {
  outUs(usOf(sel, deg));
  cur = deg;
  if (sel >= 0) allq[sel] = deg;
}
void off() {
  outOff();
  cur = NAN;
  if (sel >= 0) allq[sel] = NAN;
}

bool clampDeg(int i, float &deg) {
  if (deg < J[i].lo) {
    deg = J[i].lo;
    return true;
  }
  if (deg > J[i].hi) {
    deg = J[i].hi;
    return true;
  }
  return false;
}

// 천천히 이동
bool moveTo(float target) {
  if (isnan(cur)) {
    writeDeg(target);
    delay(400);
    return true;
  }
  float a = cur, step = MOVE_DEG_PER_S * 0.01;
  while (fabs(target - a) > step) {
    a += (target > a) ? step : -step;
    writeDeg(a);
    delay(10);
    if (Serial.available()) {
      Serial.println(F("  멈춤 (들어온 명령 실행)"));
      return false;
    }
  }
  writeDeg(target);
  return true;
}

bool pcaHeld() {
  for (int k = 0; k < 8; k++) {
    uint8_t r = 0x06 + 4 * chn[k], v[4];
    Wire.beginTransmission(PCA_ADDR);
    Wire.write(r);
    if (Wire.endTransmission() != 0) return false;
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

// ======================================================================
// 2. 수학, 다리
// ======================================================================
// 공통 수학 함수, 상수, 출력 줄 버퍼, 다리 기하학
// 좌표: 몸통 x 오른쪽, y 앞, z 위
#define QC_PROGMEM PROGMEM  // 메가: 큰 상수 표는 플래시에
#define QC_F(s) (reinterpret_cast<const qc::PStr *>(PSTR(s)))

namespace qc {

struct PStr;  
inline float pgmF(const float *p) {
  return pgm_read_float(p);
}
inline char pgmC(const char *p) {
  return (char)pgm_read_byte(p);
}
inline const char *pstr(const char *p) {
  static char b[3][12];
  static uint8_t k = 0;
  k = (k + 1) % 3;
  strncpy_P(b[k], p, 11);
  b[k][11] = 0;
  return b[k];
}

constexpr float PI_F = 3.14159265f, HALF_PI_F = 1.57079633f, TWO_PI_F = 6.28318531f;
constexpr float DEG = PI_F / 180.0f;
constexpr float NONE = -1e9f; 
inline bool isNone(float x) {
  return x < -1e8f;
}
inline float wrapf(float a) {
  while (a > PI_F) a -= TWO_PI_F;
  while (a < -PI_F) a += TWO_PI_F;
  return a;
}
inline float clampf(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}
inline float minf(float a, float b) {
  return a < b ? a : b;
}
inline float maxf(float a, float b) {
  return a > b ? a : b;
}
inline float toward(float x, float t, float s) {
  return fabsf(t - x) <= s ? t : x + (t > x ? s : -s);
}
inline float smooth(float x, float &v, float tgt, float vmax, float amax, float dt) {
  float e = tgt - x;
  if (fabsf(e) < 1e-6f && fabsf(v) <= amax * dt) {
    v = 0;
    return tgt;
  }
  float vd = minf(vmax, sqrtf(2 * amax * fabsf(e)));
  v = toward(v, e > 0 ? vd : -vd, amax * dt);
  float dx = v * dt;
  if ((e > 0 && dx >= e) || (e < 0 && dx <= e)) {
    v = 0;
    return tgt;
  }
  return x + dx;
}
// 작은 배열 중앙값 (n ≤ 16)
inline float median(const float *v, int n) {
  float s[16];
  if (n > 16) n = 16;
  for (int i = 0; i < n; i++) s[i] = v[i];
  for (int i = 1; i < n; i++) {
    float x = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > x) {
      s[j + 1] = s[j];
      j--;
    }
    s[j + 1] = x;
  }
  return n % 2 ? s[n / 2] : 0.5f * (s[n / 2 - 1] + s[n / 2]);
}

inline float medianN(const float *v, int n) {  // 긴 배열 (n ≤ 160) 중앙값
  float s[160];
  if (n > 160) n = 160;
  if (n <= 0) return 0;
  for (int i = 0; i < n; i++) s[i] = v[i];
  for (int i = 1; i < n; i++) {
    float x = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > x) {
      s[j + 1] = s[j];
      j--;
    }
    s[j + 1] = x;
  }
  return n % 2 ? s[n / 2] : 0.5f * (s[n / 2 - 1] + s[n / 2]);
}

// ---------------- 한 줄 서식: AVR (아두이노 메가) 의 printf 는 %f 를 못 써서 여기서 직접 (%d %i %u %ld %lu %s %c %.Nf %%) ----------------
inline int vfmtx(char *b, int n, const char *f, va_list ap,
                 bool pgm) {  // pgm: 서식 문자열이 플래시에 있음 (QC_F)
  int k = 0;
  auto rd = [&](const char *p) -> char { return pgm ? pgmC(p) : *p; };
  auto put = [&](char c) {
    if (k < n - 1) b[k] = c;
    k++;
  };
  auto putu = [&](unsigned long v) {
    char t[12];
    int m = 0;
    do {
      t[m++] = '0' + v % 10;
      v /= 10;
    } while (v);
    while (m) put(t[--m]);
  };
  for (; rd(f); f++) {
    if (rd(f) != '%') {
      put(rd(f));
      continue;
    }
    f++;
    int prec = -1;
    if (rd(f) == '.') {
      prec = 0;
      f++;
      while (rd(f) >= '0' && rd(f) <= '9') {
        prec = prec * 10 + (rd(f) - '0');
        f++;
      }
    }
    bool lng = false;
    if (rd(f) == 'l') {
      lng = true;
      f++;
    }
    switch (rd(f)) {
      case 'd':
      case 'i': {
        long v = lng ? va_arg(ap, long) : va_arg(ap, int);
        if (v < 0) {
          put('-');
          v = -v;
        }
        putu((unsigned long)v);
        break;
      }
      case 'u':
        putu(lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned int));
        break;
      case 's': {
        const char *s = va_arg(ap, const char *);
        while (s && *s) put(*s++);
        break;
      }
      // 플래시 문자열 (AVR 만)
      case 'S': {
        const char *s = va_arg(ap, const char *);
        while (s && pgmC(s)) put(pgmC(s++));
        break;
      }
      case 'c':
        put((char)va_arg(ap, int));
        break;
      case 'f': {
        double v = va_arg(ap, double);
        if (prec < 0) prec = 6;
        if (prec > 6) prec = 6;
        if (v != v) {
          put('n');
          put('a');
          put('n');
          break;
        }
        if (v < 0) {
          put('-');
          v = -v;
        }
        unsigned long sc = 1;
        for (int i = 0; i < prec; i++) sc *= 10;
        unsigned long r = (unsigned long)(v * sc + 0.5);
        putu(r / sc);
        if (prec) {
          put('.');
          unsigned long fr = r % sc;
          for (unsigned long d = sc / 10; d; d /= 10) {
            put('0' + fr / d);
            fr %= d;
          }
        }
        break;
      }
      case '%':
        put('%');
        break;
      default:
        put('%');
        put(rd(f));
        break;
    }
    if (!rd(f)) break;
  }
  if (n > 0) b[k < n ? k : n - 1] = 0;
  return k;
}
inline int vfmt(char *b, int n, const char *f, va_list ap) {
  return vfmtx(b, n, f, ap, false);
}
inline int fmt(char *b, int n, const char *f, ...) {
  va_list ap;
  va_start(ap, f);
  int r = vfmtx(b, n, f, ap, false);
  va_end(ap);
  return r;
}
inline int fmt(char *b, int n, const PStr *f, ...) {
  va_list ap;
  va_start(ap, f);
  int r = vfmtx(b, n, (const char *)f, ap, true);
  va_end(ap);
  return r;
}

// ---------------- 메시지 줄 버퍼: 블루투스로 보낼 줄 (GAS_ALERT, DOOR, EV ...) ----------------
struct Lines {
  static constexpr int N = 6, W = 80;
  char buf[N][W];
  int head = 0, tail = 0;
  bool events = true;  // EV 줄 (상태 사건) 도 보낼지
  void put(const char *f, ...) {
    va_list ap;
    va_start(ap, f);
    vput(f, ap, false);
    va_end(ap);
  }
  void put(const PStr *f, ...) {
    va_list ap;
    va_start(ap, f);
    vput((const char *)f, ap, true);
    va_end(ap);
  }
  void vput(const char *f, va_list ap, bool pgm) {
    int n = (head + 1) % N;
    if (n == tail) tail = (tail + 1) % N;  // 가득 차면 오래된 것 버림
    vfmtx(buf[head], W, f, ap, pgm);
    head = n;
  }
  const char *pop() {
    if (tail == head) return nullptr;
    const char *s = buf[tail];
    tail = (tail + 1) % N;
    return s;
  }
};
template <class T>
struct OutHolder {
  static Lines v;
};
template <class T>
Lines OutHolder<T>::v;
static Lines &out = OutHolder<void>::v;
inline void ev(float t, const char *name, float v = 0) {
  if (out.events) out.put(QC_F("EV,%.2f,%s,%.3f"), t, name, v);
}
inline void ev(float t, const PStr *name, float v = 0) {  // 이름이 QC_F (메가는 플래시)
  if (out.events) out.put(QC_F("EV,%.2f,%S,%.3f"), t, name, v);
}

// ---------------- 몸통, 다리 기하 ----------------
constexpr float L_LINK = 0.100f;  // 허벅지, 정강이 길이 (평면 RR 다리)
constexpr float D_SAFE = 0.094f, D_REACH = 0.196f, D_MAXK = 0.198f;
constexpr float H_MIN = 0.0915f, H_MAX = 0.185f;
constexpr float RIDE_H = 0.09228f;  // 주행
constexpr float WHEEL_R = 0.03f;
constexpr float HIP_Y[4] = {0.07f, 0.07f, -0.10f, -0.10f};
constexpr float WHEEL_X[4] = {-0.0695f, 0.0695f, -0.0695f, 0.0695f};
// 고관절 − 네 고관절 가운데
constexpr float PX[4] = {-0.05f, 0.05f, -0.05f, 0.05f}, PY[4] = {0.085f, 0.085f, -0.085f, -0.085f};
constexpr float COM_Y0 = -0.045f, COM_K = 0.0475f;
constexpr float V_A = 0.613f, V_B = -0.0566f;  // 바퀴 속도 추정 v = a*PWM + b (실측)
inline float liftLen(float y) {
  float v = D_SAFE * D_SAFE - y * y;
  return v > 0 ? sqrtf(v) : 0;
}
inline float reachLen(float y) {
  float v = D_REACH * D_REACH - y * y;
  return v > 0 ? sqrtf(v) : 0;
}
// 평면 2 링크 역기구학: 발끝 (y, z) -> (고관절, 무릎)
inline void ik(float y, float z, float &qh, float &qk) {
  float d = sqrtf(y * y + z * z);
  if (d > D_MAXK) {
    y *= D_MAXK / d;
    z *= D_MAXK / d;
    d = D_MAXK;
  }
  qk = 2.0f * acosf(clampf(d / (2.0f * L_LINK), -1.0f, 1.0f));
  qh = atan2f(y, -z) - 0.5f * qk;
}

}  // namespace qc

// ======================================================================
// 3. 센서, 바퀴, 블루투스
// ======================================================================
// 센서 / 바퀴 / 블루투스 입출력
//   초음파 5 개 (F / FL / FR / L / R), MPU6050, 리밋 스위치 2 개, MQ-2 2 개, L298N 바퀴 (PCA9685 8–13 채널), HC-06 (Serial3 9600)
// ---------------------------------------------------------------- 센서 ,  바퀴 ,  블루투스 (메가만, 핀은 펌웨어 mission_mega 와 같음)
const uint8_t W_EN[2] = {8, 13}, W_IN1[2] = {9, 12}, W_IN2[2] = {10, 11};
const uint8_t US_TRIG[5] = {47, 51, 43, 35, 39};  // 배선
const uint8_t US_ECHO[5] = {49, 53, 45, 37, 41};  // F FL FR L R
// MQ2 1번 A0, 2번 A1, 리밋 스위치는 아직 없음 -> A2, A3 로 비켜 둠
const uint8_t SW_PIN[2] = {A2, A3}, MQ_PIN[2] = {A0, A1};
const uint8_t MPU_ADDR = 0x68;
const unsigned int WH_MAX_MS = 1000;  // 바퀴 한 번 명령의 최대 시간
bool sensOn = false;
unsigned long sensMs = 0, usMs = 0, whUntil = 0, btMs = 0, btBytes = 0;
uint8_t usIdx = 0, btN = 0;
float usCm[5] = {-1, -1, -1, -1, -1};
int whL = 0, whR = 0;
char btLine[65];

void pcaDuty(uint8_t ch, uint16_t d) {  // 0 = 완전 끔 … 4096 = 완전 켬
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);
  if (d >= 4096) {
    Wire.write(0);
    Wire.write(0x10);
    Wire.write(0);
    Wire.write(0);
  } else if (d == 0) {
    Wire.write(0);
    Wire.write(0);
    Wire.write(0);
    Wire.write(0x10);
  } else {
    Wire.write(0);
    Wire.write(0);
    Wire.write(d & 0xFF);
    Wire.write(d >> 8);
  }
  Wire.endTransmission();
}
void wheelSet(uint8_t k, int v) {
  v = constrain(v, -255, 255);
  pcaDuty(W_IN1[k], v > 0 ? 4096 : 0);
  pcaDuty(W_IN2[k], v < 0 ? 4096 : 0);
  int a = abs(v);
  pcaDuty(W_EN[k], a >= 255 ? 4096 : (uint16_t)((long)a * 4096 / 255));
}
void wheelsStop() {
  wheelSet(0, 0);
  wheelSet(1, 0);
  whL = whR = 0;
  whUntil = 0;
}
bool mpuWake() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  return Wire.endTransmission() == 0;
}
void sensBegin() {
  wheelsStop();
  for (uint8_t k = 0; k < 5; k++) {
    pinMode(US_TRIG[k], OUTPUT);
    digitalWrite(US_TRIG[k], LOW);
    pinMode(US_ECHO[k], INPUT_PULLUP);
  }
  for (uint8_t k = 0; k < 2; k++) pinMode(SW_PIN[k], INPUT_PULLUP);
  Serial3.begin(9600);
}
// GUI 용 한 줄: @E,가속도 x y z [g],자이로 x y z [°/s],초음파 F FL FR L R [cm, -1 = 응답 없음],스위치 왼 오른 (1 = 눌림),MQ2 A2 A3 (원시값),바퀴 왼 오른 (PWM),블루투스 받은 바이트
void sensLine() {
  int16_t v[7];
  bool ok = false;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU_ADDR, (uint8_t)14) == 14) {
    for (uint8_t i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
    ok = true;
  }
  Serial.print(F("@E"));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(',');
    if (ok)
      Serial.print(v[i] / 16384.0f, 3);
    else
      Serial.print(F("nan"));
  }
  for (uint8_t i = 4; i < 7; i++) {
    Serial.print(',');
    if (ok)
      Serial.print(v[i] / 131.0f, 1);
    else
      Serial.print(F("nan"));
  }
  for (uint8_t k = 0; k < 5; k++) {
    Serial.print(',');
    Serial.print(usCm[k], 1);
  }
  for (uint8_t k = 0; k < 2; k++) {
    Serial.print(',');
    Serial.print(digitalRead(SW_PIN[k]) == LOW ? 1 : 0);
  }
  for (uint8_t k = 0; k < 2; k++) {
    Serial.print(',');
    Serial.print(analogRead(MQ_PIN[k]));
  }
  Serial.print(',');
  Serial.print(whL);
  Serial.print(',');
  Serial.print(whR);
  Serial.print(',');
  Serial.println(btBytes);
}
void handle(char *s);
void msnBtLine(char *p);
bool msnUsb = false;  // msn 줄이 USB 에서 왔으면 @B (블루투스 받음) 로 안 찍음
void btFlush() {
  btLine[btN] = 0;
  btN = 0;
  msnBtLine(btLine);
}  // 블루투스 한 줄 -> 미션 (앱 프로토콜)
void sensPoll() {
  // 명령이 끊기면 멈춤
  if (whUntil && (long)(millis() - whUntil) >= 0) {
    wheelsStop();
    Serial.println(F("@W,0,0"));
  }
  while (Serial3.available()) {
    char c = Serial3.read();
    btBytes++;
    if (c == '\r') continue;
    if (c == '\n') {
      if (btN) btFlush();
      continue;
    }
    btLine[btN++] = c;
    btMs = millis();
    if (btN >= sizeof(btLine) - 1) btFlush();
  }
  if (btN && millis() - btMs > 80) btFlush();  // 줄 끝 없이 온 글도 잠깐 뒤 올림
  // GUI 리밋 스위치: 바뀌면 바로 (20 ms 떨림 거름) + 1 초마다 '@L,왼,오른' (1 = 눌림)
  {
    static uint8_t swLast = 0xFF;
    static uint32_t swMs = 0;
    uint8_t sw = (digitalRead(SW_PIN[0]) == LOW ? 1 : 0) | (digitalRead(SW_PIN[1]) == LOW ? 2 : 0);
    if ((sw != swLast && millis() - swMs >= 20) || millis() - swMs >= 1000) {
      swLast = sw;
      swMs = millis();
      Serial.print(F("@L,"));
      Serial.print(sw & 1);
      Serial.print(',');
      Serial.println(sw >> 1);
    }
  }
  if (!sensOn) return;
  if (millis() - sensMs >= 100) {
    sensMs = millis();
    sensLine();
  }
}
// 센서 명령
bool sensCmd(char *s) {
  if (!strncmp(s, "sens", 4)) {
    sensOn = !(s[4] == ' ' && s[5] == '0');
    if (sensOn) mpuWake();
    Serial.println(sensOn ? F("센서 읽기 켬 (@E 0.1 초마다)") : F("센서 읽기 끔"));
    return true;
  }
  if (s[0] == 'w' && s[1] == 'h' && (s[2] == ' ' || s[2] == 0)) {  // wh 왼 오른 ms
    char *p = s + 2, *e;
    long l = strtol(p, &e, 10);
    p = e;
    long r = strtol(p, &e, 10);
    p = e;
    long ms = strtol(p, &e, 10);
    if (ms <= 0 || (l == 0 && r == 0)) {
      wheelsStop();
      return true;
    }
    if (ms > WH_MAX_MS) ms = WH_MAX_MS;
    whL = constrain(l, -255, 255);
    whR = constrain(r, -255, 255);
    wheelSet(0, whL);
    wheelSet(1, whR);
    whUntil = millis() + ms;
    if (!whUntil) whUntil = 1;
    return true;
  }
  return false;
}

// 초음파: 13 ms 마다 하나씩 쏘고 Timer2 50 us 인터럽트가 그 ECHO 핀 하나만 봄
volatile uint8_t *echoReg[5];
uint8_t echoMask[5];
volatile uint8_t echoK = 0, echoSt = 0;  // 0 안 봄, 1 올라가길 기다림, 2 내려가길 기다림, 3 끝
volatile uint16_t echoTick = 0, echoRiseT = 0, echoLen = 0;
ISR(TIMER2_COMPA_vect) {
  echoTick++;
  uint8_t st = echoSt;
  if (st == 0 || st == 3) return;
  bool hi = *echoReg[echoK] & echoMask[echoK];
  if (st == 1) {
    if (hi) {
      echoRiseT = echoTick;
      echoSt = 2;
    }
  } else if (!hi) {
    echoLen = echoTick - echoRiseT;
    echoSt = 3;
  }
}
int usK = 0;
float usVal[5] = {qc::NONE, qc::NONE, qc::NONE, qc::NONE, qc::NONE};
// 센서마다 최근 3 번 [mm], −1 = 없음
int16_t usHist[5][3] = {{-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}};
float usMed(uint8_t k, float v) {  // 3 번 중앙값: 한 번 튀거나 한 번 놓친 값은 버림
  int16_t *h = usHist[k];
  h[0] = h[1];
  h[1] = h[2];
  h[2] = qc::isNone(v) ? -1 : (int16_t)lroundf(v * 1000);
  int16_t a[3];
  uint8_t n = 0;
  for (uint8_t i = 0; i < 3; i++)
    if (h[i] >= 0) {
      int16_t x = h[i];
      uint8_t j = n++;
      while (j && a[j - 1] > x) {
        a[j] = a[j - 1];
        j--;
      }
      a[j] = x;
    }
  if (n == 0) return qc::NONE;
  if (n == 2) return a[0] * 0.001f;  // 둘만 있으면 가까운 쪽 (부딪힘 쪽으로 안전)
  return a[n / 2] * 0.001f;
}
void usFire(int k) {
  noInterrupts();
  echoK = k;
  echoSt = 1;
  interrupts();
  digitalWrite(US_TRIG[k], HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG[k], LOW);
}
float usResult(int k) {  // [m], 없으면 NONE
  noInterrupts();
  bool done = echoK == k && echoSt == 3;
  uint16_t n = echoLen;
  echoSt = 0;
  interrupts();
  if (!done) return qc::NONE;
  float d = n * 50 * 1.715e-4f;
  return (d < 0.02f || d > 2.0f) ? qc::NONE : d;
}
float usBlocking(int k) {
  usFire(k);
  uint32_t t0 = micros();
  while (echoSt != 3 && micros() - t0 < 12000) {}
  return usResult(k);
}

bool mpuRead(float acc[3], float gyr[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) {
    int hi = Wire.read();
    r[i] = (int16_t)((hi << 8) | Wire.read());
  }
  acc[0] = r[1] / 16384.0f;
  acc[1] = -r[0] / 16384.0f;
  acc[2] = r[2] / 16384.0f;
  const float g = qc::DEG / 131.0f;
  gyr[0] = r[5] * g;
  gyr[1] = -r[4] * g;
  gyr[2] = r[6] * g;
  return true;
}
// ppm 환산, 부팅 때 기준 잡기 없앰 -> 원시 ADC 로 판단
// ppm 환산은 바닥 근처 ADC 1–2 흔들림에 몇 배씩 뛰고 부팅 때 기준이 어긋나면 1,000 ppm 넘게 나옴
float mqAdc(int k) {
  int s = 0;
  for (int n = 0; n < 4; n++) s += analogRead(MQ_PIN[k]);
  return s * 0.25f;
}
bool swState[2] = {false, false};
uint8_t swCnt[2] = {0, 0};
float swRead(int k) {  // 떨림 40 ms 거른 눌림 -> 제어 코어 IR 포화값 10
  bool raw = digitalRead(SW_PIN[k]) == LOW;
  if (raw != swState[k]) {
    if (++swCnt[k] >= 2) {
      swState[k] = raw;
      swCnt[k] = 0;
    }
  } else
    swCnt[k] = 0;
  return swState[k] ? 10.0f : 0.0f;
}

// ======================================================================
// 4. 걸음 표
// ======================================================================
// 4족 보행 걸음 표. 한 주기 36 프레임 (네 다리 발끝 위치), 걷는 높이별 보정 표 WK_HT
namespace qc {
constexpr int WK_N = 36;
constexpr float WK_H = 0.16f, WK_HNOM = 0.1566574f, WK_PHASE_RATE = 39.09546f;  // 프레임/s
constexpr float WK_SF = 1.0f, WK_CF = 0.01f;
constexpr float WK_U_FULL = 0.65f, WK_S_RATE = 4.0f, WK_A_RATE = 3.0f, WK_S_STOP = 0.06f;
constexpr float WK_V_FULL = 0.27f, WK_W_FULL = 0.464f, WK_TB_L = 0.2f, WK_TB_R = 0.3f;
constexpr float WK_ZG[4] = {-0.1572991f, -0.1568752f, -0.1555762f, -0.1568793f};
constexpr float WK_YM[4] = {-0.01793165f, -0.02513623f, -0.03280279f, -0.03172615f};
constexpr float WK_YM_EFF[4] = {-0.00793165f, -0.01513623f, -0.03280279f, -0.03172615f};
// 프레임별 발끝 [다리][y, z] (고관절 기준, m)
const float WK_FOOT[36][4][2] QC_PROGMEM = {
    // 메가는 플래시 (읽을 땐 pgmF)
    {{0.0426983f, -0.1502637f},
     {-0.04638946f, -0.1550465f},
     {-0.04408677f, -0.1541817f},
     {0.005870487f, -0.145025f}},
    {{0.05073188f, -0.1505053f},
     {-0.05279503f, -0.1551018f},
     {-0.04817858f, -0.1539326f},
     {0.01767811f, -0.1447208f}},
    {{0.05367063f, -0.1509054f},
     {-0.05946156f, -0.1550234f},
     {-0.05206457f, -0.1538925f},
     {0.02659376f, -0.1450915f}},
    {{0.05145021f, -0.1516821f},
     {-0.06595912f, -0.1548944f},
     {-0.05634534f, -0.1540206f},
     {0.03280064f, -0.1461461f}},
    {{0.04478672f, -0.1528915f},
     {-0.07197618f, -0.1548366f},
     {-0.06140483f, -0.1542209f},
     {0.03644974f, -0.1477465f}},
    {{0.03498828f, -0.1543757f},
     {-0.0773096f, -0.1549679f},
     {-0.06717843f, -0.154396f},
     {0.03743929f, -0.1496564f}},
    {{0.02365282f, -0.1558162f},
     {-0.08173571f, -0.1553469f},
     {-0.07314383f, -0.1544984f},
     {0.03544743f, -0.1516118f}},
    {{0.01234128f, -0.156866f},
     {-0.08483123f, -0.1559239f},
     {-0.07852673f, -0.1545489f},
     {0.03020185f, -0.153387f}},
    {{0.002306641f, -0.1572991f},
     {-0.08585558f, -0.1565238f},
     {-0.08260462f, -0.1546131f},
     {0.02183923f, -0.1548345f}},
    {{-0.005672501f, -0.1571064f},
     {-0.08379517f, -0.1568752f},
     {-0.08494538f, -0.1547441f},
     {0.01114836f, -0.1558922f}},
    {{-0.01134355f, -0.1564927f},
     {-0.0776057f, -0.1566839f},
     {-0.08545668f, -0.1549229f},
     {-0.0004647901f, -0.1565616f}},
    {{-0.01493574f, -0.1557772f},
     {-0.06659567f, -0.1557317f},
     {-0.0842278f, -0.1550288f},
     {-0.01132262f, -0.156877f}},
    {{-0.01705178f, -0.1552447f},
     {-0.05081542f, -0.1539647f},
     {-0.08126223f, -0.1548619f},
     {-0.02001186f, -0.1568793f}},
    {{-0.01852341f, -0.1550193f},
     {-0.03128864f, -0.1515397f},
     {-0.07626875f, -0.1542163f},
     {-0.02588577f, -0.1566061f}},
    {{-0.02024956f, -0.1550207f},
     {-0.009964985f, -0.1488056f},
     {-0.06866035f, -0.1529753f},
     {-0.02930547f, -0.1560971f}},
    {{-0.02302936f, -0.1550225f},
     {0.01062974f, -0.1462223f},
     {-0.05781125f, -0.1511889f},
     {-0.03149708f, -0.1554047f}},
    {{-0.02740496f, -0.1547845f},
     {0.02795445f, -0.1442411f},
     {-0.04348561f, -0.1490957f},
     {-0.03406597f, -0.1545988f}},
    {{-0.03353885f, -0.1541933f},
     {0.0400484f, -0.1431837f},
     {-0.02624536f, -0.1470732f},
     {-0.03836191f, -0.153758f}},
    {{-0.04115738f, -0.1533404f},
     {0.04596684f, -0.1431621f},
     {-0.007623019f, -0.1455311f},
     {-0.0449574f, -0.1529496f}},
    {{-0.04958797f, -0.1524977f},
     {0.04591894f, -0.1440612f},
     {0.01007408f, -0.1447851f},
     {-0.05345467f, -0.1522087f}},
    {{-0.05789662f, -0.1519965f},
     {0.04107882f, -0.1455888f},
     {0.02430989f, -0.1449595f},
     {-0.06269344f, -0.1515293f}},
    {{-0.06510009f, -0.1520662f},
     {0.03315703f, -0.1473701f},
     {0.03304017f, -0.1459559f},
     {-0.07125643f, -0.1508745f}},
    {{-0.07039523f, -0.1527074f},
     {0.02389699f, -0.149055f},
     {0.03534028f, -0.147498f},
     {-0.07804136f, -0.1502047f}},
    {{-0.07333279f, -0.1536621f},
     {0.01466933f, -0.1504009f},
     {0.03169238f, -0.1492328f},
     {-0.08264506f, -0.1495109f}},
    {{-0.07387458f, -0.1545016f},
     {0.006278972f, -0.1513104f},
     {0.02381015f, -0.1508467f},
     {-0.08539648f, -0.1488356f}},
    {{-0.0723108f, -0.1547958f},
     {-0.0009975112f, -0.1518191f},
     {0.01406033f, -0.1521511f},
     {-0.08703941f, -0.1482692f}},
    {{-0.0690666f, -0.1542926f},
     {-0.007218167f, -0.1520489f},
     {0.004699428f, -0.1531083f},
     {-0.08822619f, -0.1479165f}},
    {{-0.0644727f, -0.1530274f},
     {-0.01254767f, -0.1521484f},
     {-0.002786885f, -0.1537959f},
     {-0.08906855f, -0.1478478f}},
    {{-0.05859417f, -0.1513149f},
     {-0.01710575f, -0.1522451f},
     {-0.008004565f, -0.1543316f},
     {-0.08896227f, -0.1480524f}},
    {{-0.05119389f, -0.1496247f},
     {-0.02094335f, -0.1524195f},
     {-0.01154105f, -0.1547987f},
     {-0.08677375f, -0.1484205f}},
    {{-0.04185727f, -0.1483977f},
     {-0.02412258f, -0.1527026f},
     {-0.01451103f, -0.155205f},
     {-0.08130908f, -0.1487637f}},
    {{-0.03024087f, -0.1478803f},
     {-0.02682389f, -0.1530874f},
     {-0.01797708f, -0.1554908f},
     {-0.07185702f, -0.1488732f}},
    {{-0.01635438f, -0.1480502f},
     {-0.02939588f, -0.1535428f},
     {-0.0224965f, -0.1555762f},
     {-0.0585648f, -0.148596f}},
    {{-0.0007654531f, -0.1486598f},
     {-0.03230217f, -0.1540228f},
     {-0.02796804f, -0.1554193f},
     {-0.04248386f, -0.1478998f}},
    {{0.01536129f, -0.1493734f},
     {-0.03598117f, -0.1544715f},
     {-0.03380533f, -0.1550557f},
     {-0.02527226f, -0.1469009f}},
    {{0.03042309f, -0.1499313f},
     {-0.04068647f, -0.1548294f},
     {-0.03931647f, -0.1545952f},
     {-0.008692866f, -0.1458422f}},
};
// 비트 i = 다리 i 공중
constexpr unsigned char WK_AIR[36] = {9,  9,  9,  9,  11, 9,  8,  8,  8,  0,  0,  0,  3,  3,  7,  7,  15, 15,
                                      15, 15, 15, 15, 15, 15, 15, 15, 15, 11, 11, 11, 11, 11, 11, 11, 11, 11};
constexpr int WK_HT_N = 6;  // 걷기 높이 표 (이 사이만, 밖은 끝값)
enum { HT_H, HT_RATE, HT_SF, HT_CF, HT_V, HT_W, HT_TBL, HT_TBR };
// 높이, 재생 프레임/s, 앞 보폭, 앞발 앞으로, 전진 m/s, 회전 rad/s, 회전 후진 섞기 왼, 오
const float WK_HT[8][6] QC_PROGMEM = {
    {0.13f, 0.14f, 0.145f, 0.15f, 0.155f, 0.16f},
    {30.45858f, 32.98112f, 34.23475f, 35.44741f, 36.83523f, 39.09546f},
    {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f},
    {0.07f, 0.06f, 0.05f, 0.04f, 0.03f, 0.01f},
    {0.183f, 0.2f, 0.212f, 0.224f, 0.247f, 0.27f},
    {0.2f, 0.251f, 0.265f, 0.285f, 0.3f, 0.464f},
    {0.2f, 0.2f, 0.28f, 0.36f, 0.34f, 0.2f},
    {0.3f, 0.3f, 0.33f, 0.36f, 0.33f, 0.3f},
};
}  // namespace qc

// ======================================================================
// 5. 4족 보행 FSM
// ======================================================================
// 4족 보행: 명령에 따라 정해진 걸음 루프가 구동됩니다.
//
//   상태      동작                                              전이 조건                        다음 상태
//   정지      네 발 땅, 걷기 자세 160 mm                          D 명령 (좌 / 우 보폭 ≠ 0)         걷기
//   걷기      36 프레임 걸음 루프 (walk_table.h) 를 좌 / 우 보폭    D,S 또는 명령이 0.5 s 끊김        멈추기
//             배율로 재생 (바퀴는 잠금)
//   멈추기    보폭 -> 0, 그다음 발 들기 -> 0                         발이 다 내려옴 (moving = false)   정지
//
//   명령 -> 좌 / 우 보폭:  전진 F (+, +)   후진 B (−, −)   우회전 R (+, −)   좌회전 L (−, +)
//   보폭은 공중 다리만 바꿔 땅의 발이 미끄러지지 않음. 걷는 높이 130–160 mm 는 높이 표 (WK_HT) 로 보간.

namespace qc {

constexpr float WK_H_RATE = 0.03f, WK_CF_RATE = 0.15f;  // m/s 걷는 높이, 앞발 옮김 변화 한계
inline float htAt(int row, float h) {  // 걷기 높이 표 보간 (밖은 끝값)
  if (h <= pgmF(&WK_HT[HT_H][0])) return pgmF(&WK_HT[row][0]);
  for (int k = 1; k < WK_HT_N; k++) {
    float h1 = pgmF(&WK_HT[HT_H][k]);
    if (h <= h1) {
      float h0 = pgmF(&WK_HT[HT_H][k - 1]), w = (h - h0) / (h1 - h0);
      return (1 - w) * pgmF(&WK_HT[row][k - 1]) + w * pgmF(&WK_HT[row][k]);
    }
  }
  return pgmF(&WK_HT[row][WK_HT_N - 1]);
}
inline float clampWalkH(float h) {
  return clampf(h, pgmF(&WK_HT[HT_H][0]), pgmF(&WK_HT[HT_H][WK_HT_N - 1]));
}

#ifndef QC_WK_LV_K
#define QC_WK_LV_K 1.5f
#endif
#ifndef QC_WK_LV_TAU
#define QC_WK_LV_TAU 0.25f
#endif
constexpr float WK_LV_K = QC_WK_LV_K, WK_LV_TAU = QC_WK_LV_TAU, WK_LV_MAX = 0.020f;
#ifndef QC_WK_LIFT_K
#define QC_WK_LIFT_K 2.0f
#endif
constexpr float WK_LIFT_K = QC_WK_LIFT_K;  // 부드러운 표는 발을 덜 들어 2.0
struct Walk {
  float phase = 0, s[4] = {0, 0, 0, 0}, tgt[2] = {0, 0}, a = 0;
  float h = WK_H, hT = WK_H, cf[2] = {WK_CF, WK_CF};
  float off[4] = {0, 0, 0, 0}, yoff[4] = {0, 0, 0, 0};
  float lv[4] = {0, 0, 0, 0}, upF[2] = {0, 0};  // 수평 유지 다리 길이 더함 (+ = 길게), 거른 기울기
  bool moving = false;

  void reset() {
    float k = hT;
    *this = Walk();
    hT = k;
  }  // 높이 설정은 남김
  void command(float uL, float uR) {  // 미션, 수동 PWM 꼴
    float sl = uL / WK_U_FULL, sr = uR / WK_U_FULL;
    float tau = (sr - sl) / 2, phi = (sr + sl) / 2;
    if (fabsf(tau) > fabsf(phi)) {  // 제자리 회전 쪽: 트롯 회전은 몸이 앞으로 -> 뒤로 섞어 상쇄
      phi -= htAt(tau > 0 ? HT_TBL : HT_TBR, h) * (fabsf(tau) - fabsf(phi));
      sl = phi - tau;
      sr = phi + tau;
    }
    float mx = maxf(fabsf(sl), fabsf(sr));
    if (mx > 1.0f) {
      sl /= mx;
      sr /= mx;
    }
    tgt[0] = sl;
    tgt[1] = sr;
  }
  bool isAir(int i) const {
    int f = ((int)floorf(phase)) % WK_N;
    if (f < 0) f += WK_N;
    return ((WK_AIR[f] >> i) & 1) || ((WK_AIR[(f + 1) % WK_N] >> i) & 1);
  }
  void setHeight(float hh) { hT = clampWalkH(hh); }
  void level(const float up[3], float dt, float k = WK_LV_K) {
    float w = minf(1.0f, dt / WK_LV_TAU);
    upF[0] += w * (up[0] - upF[0]);
    upF[1] += w * (up[1] - upF[1]);
    if (k <= 0 || !moving) return;
    float m = 0;
    for (int i = 0; i < 4; i++) {
      lv[i] = clampf(lv[i] - k * dt * (PX[i] * upF[0] + PY[i] * upF[1]), -WK_LV_MAX, WK_LV_MAX);
      m += lv[i];
    }
    for (int i = 0; i < 4; i++) lv[i] -= m / 4;
  }
  float ymEff(int i) const { return WK_YM[i] + (i < 2 ? cf[i] : 0.0f); }  // 지금 서 있을 발 앞뒤
  float ymEffT(int i) const {
    return WK_YM[i] + (i < 2 ? htAt(HT_CF, hT) : 0.0f);
  }  // 목표 높이에서 서 있을 발 앞뒤
  void step(float dt, float q[8]) {
    bool go = maxf(fabsf(tgt[0]), fabsf(tgt[1])) > WK_S_STOP;
    h += clampf(hT - h, -WK_H_RATE * dt, WK_H_RATE * dt);
    float cfT = htAt(HT_CF, h);
    for (int i = 0; i < 2; i++)
      if (isAir(i) && a > 0.5f) cf[i] += clampf(cfT - cf[i], -WK_CF_RATE * dt, WK_CF_RATE * dt);
    for (int i = 0; i < 4; i++) {
      float tg = (i == 0 || i == 2) ? tgt[0] : tgt[1];
      if (!go) tg = 0;
      if ((isAir(i) && a > 0.3f) || (a < 0.05f && !go && fabsf(tg) < 1e-6f))
        s[i] += clampf(tg - s[i], -WK_S_RATE * dt, WK_S_RATE * dt);
    }
    float smax = 0;
    for (int i = 0; i < 4; i++) smax = maxf(smax, fabsf(s[i]));
    float aT = (go || smax > 0.02f) ? 1.0f : 0.0f;
    a += clampf(aT - a, -WK_A_RATE * dt, WK_A_RATE * dt);
    moving = a > 0;
    if (moving) {
      phase += dt * htAt(HT_RATE, h);
      phase = fmodf(phase, (float)WK_N);
    }
    joints(q);
  }
  void joints(float q[8]) const {
    float f = floorf(phase), w = phase - f;
    int k0 = ((int)f) % WK_N, k1 = (k0 + 1) % WK_N;
    float dz = h - WK_HNOM, sf = htAt(HT_SF, h);
    for (int i = 0; i < 4; i++) {
      float fy = (1 - w) * pgmF(&WK_FOOT[k0][i][0]) + w * pgmF(&WK_FOOT[k1][i][0]);
      float fz = (1 - w) * pgmF(&WK_FOOT[k0][i][1]) + w * pgmF(&WK_FOOT[k1][i][1]);
      float sc = s[i] * (i < 2 ? sf : 1.0f);
      float y = ymEff(i) + yoff[i] + sc * (fy - WK_YM[i]);
      float up = fz - WK_ZG[i];
      if (up > 0) up *= WK_LIFT_K;
      float z = WK_ZG[i] + a * up - dz - off[i] - a * lv[i];
      ik(y, z, q[2 * i], q[2 * i + 1]);
    }
  }
  void stanceFeet(float y[4], float L[4]) const {  // 멈춰 섰을 때 발
    float dz = h - WK_HNOM;
    for (int i = 0; i < 4; i++) {
      y[i] = ymEff(i) + yoff[i];
      L[i] = -(WK_ZG[i] - dz - off[i]);
    }
  }
  void setStance(const float y[4], const float L[4]) {  // 다리 자세 그대로에서 걷기 시작
    h = hT;
    cf[0] = cf[1] = htAt(HT_CF, h);  // 다리 자세에서 넘어올 땐 목표 높이로 서 있음
    float dz = h - WK_HNOM;
    for (int i = 0; i < 4; i++) {
      yoff[i] = y[i] - ymEff(i);
      off[i] = L[i] + WK_ZG[i] - dz;
      s[i] = 0;
    }
    a = 0;
  }
  bool irOk(int side) const {  // 그 IR 을 믿을 수 있는 걸음 위상
    if (a < 0.05f) return true;
    float smin = s[0];
    for (int i = 1; i < 4; i++) smin = minf(smin, s[i]);
    if (a < 0.9f || smin < 0.2f) return false;
    float f = fmodf(phase / WK_N, 1.0f);
    return side == 0 ? (f >= 10.0f / 12 || f < 4.0f / 12) : (f >= 4.0f / 12 && f < 10.0f / 12);
  }
  void velocity(float &v, float &w) const {
    float sl = (s[0] + s[2]) / 2, sr = (s[1] + s[3]) / 2;
    v = htAt(HT_V, h) * a * (sl + sr) / 2;
    w = htAt(HT_W, h) * a * (sr - sl) / 2;
  }
};

}  // namespace qc

// ======================================================================
// 6. USB 걷기 명령
// ======================================================================
// USB 조립 도구의 걷기 명령 (wk on / wk 왼 오른 / wk off). 걷기 동작 자체는 fsm_walk.h
// ---------------------------------------------------------------- 걷기 (시뮬 트롯 그대로: arduino_quad/arduino/mission_esp32 의 qc_walk.h ,  qc_walk_table.h ,  qc_base.h 복사본)
qc::Walk wk;
bool wkOn = false, wkStop = false;
bool lvOn = false;  // 조립 도구 수평 유지
unsigned long wkMs = 0, wkCmdMs = 0, wkRepMs = 0;
const float WK_SIDE[4] = {-1, 1, -1, 1};
float wkD[8];
void wkDeg(const float q[8]) {
  for (int k = 0; k < 8; k++) {
    wkD[k] = WK_SIDE[k / 2] * q[k] * 57.29578f;
    clampDeg(k, wkD[k]);
  }
}
void wkReport() {
  Serial.print(F("@K,"));
  Serial.print(wkOn ? 1 : 0);
  Serial.print(',');
  Serial.print(wk.a, 2);
  Serial.print(',');
  Serial.print(wk.s[0], 2);
  Serial.print(',');
  Serial.print(wk.s[1], 2);
  for (int k = 0; k < 8; k++) {
    Serial.print(',');
    Serial.print(wkD[k], 1);
  }
  Serial.println();
}
void wkLevel(float dt);  // 걸으며 수평 유지
void wkPoll() {
  if (!wkOn) return;
  unsigned long now = millis();
  if (now - wkMs < 20) return;
  float dt = (now - wkMs) / 1000.0f;
  if (dt > 0.05f) dt = 0.05f;
  wkMs = now;
  if (wkStop || now - wkCmdMs > 400) wk.command(0, 0);  // GUI 가 끊기면 제자리 멈춤
  float q[8];
  wkLevel(dt);
  wk.step(dt, q);
  wkDeg(q);
  for (int k = 0; k < 8; k++) {
    allq[k] = wkD[k];
    chUs(chn[k], usOf(k, wkD[k]));
  }
  if (wkStop && !wk.moving) {
    wkOn = wkStop = false;
    Serial.println(F("걷기 끝 (걷기 자세로 서 있음)"));
    wkReport();
    return;
  }
  if (now - wkRepMs >= 100) {
    wkRepMs = now;
    wkReport();
  }
}
bool wkCmd(char *s) {
  if (!(s[0] == 'w' && s[1] == 'k' && (s[2] == ' ' || s[2] == 0))) return false;
  char *p = s + 2;
  while (*p == ' ') p++;
  if (!strncmp(p, "on", 2)) {
    wk.reset();
    float q[8];
    wk.joints(q);
    wkDeg(q);  // 발 안 든 걷기 자세
    float st0[8], maxd = 0;
    for (int k = 0; k < 8; k++) {
      st0[k] = isnan(allq[k]) ? wkD[k] : allq[k];
      maxd = max(maxd, fabs(wkD[k] - st0[k]));
    }
    int steps = max(1, (int)(maxd / (MOVE_DEG_PER_S * 0.02) + 0.5));
    for (int n = 1; n <= steps; n++) {
      float a = (float)n / steps;
      for (int k = 0; k < 8; k++) {
        allq[k] = st0[k] + a * (wkD[k] - st0[k]);
        chUs(chn[k], usOf(k, allq[k]));
      }
      delay(20);
    }
    wkOn = true;
    wkStop = false;
    wkMs = wkCmdMs = millis();
    Serial.println(F("걷기 자세 (160 mm). wk 왼 오른 (−1…1) 을 0.1 초마다 보내면 걸음"));
    wkReport();
    return true;
  }
  if (!strncmp(p, "off", 3)) {
    if (wkOn)
      wkStop = true;
    else
      Serial.println(F("걷기 꺼져 있음"));
    return true;
  }
  if (!wkOn) {
    Serial.println(F("!! 먼저 wk on (걷기 자세)"));
    return true;
  }
  char *e;
  float l = strtod(p, &e);
  float r = strtod(e, &e);
  wk.command(constrain(l, -1.0f, 1.0f) * qc::WK_U_FULL, constrain(r, -1.0f, 1.0f) * qc::WK_U_FULL);
  wkStop = false;
  wkCmdMs = millis();
  return true;
}

// ======================================================================
// 7. 다리 기구학
// ======================================================================
// 네 다리 발 위치 명령 -> 관절각. 바퀴 주행 중 수평 유지 (IMU 기울기만큼 다리 길이 보정)

namespace qc {

constexpr float K_LEVEL = 0.40f, LEVEL_DB = 0.0005f, V_LEN = 0.25f, V_Y = 0.06f, V_H = 0.04f,
                V_LEN_CLIMB = 0.08f;
constexpr float A_Y = 0.25f, A_H = 0.15f, A_SWING = 0.40f, V_SWING = 0.10f;

struct Legs {
  float y[4], yt[4], o[4], L[4], Lt[4], swL[4], dz[4], vy[4], hV;
  bool sw[4];
  float hLow, hLowTgt, hEff, k, vLen;
  bool levelOn;
  void init(float h) {
    for (int i = 0; i < 4; i++) {
      y[i] = yt[i] = o[i] = swL[i] = dz[i] = vy[i] = 0;
      L[i] = Lt[i] = h;
      sw[i] = false;
    }
    hV = 0;
    hLow = hLowTgt = hEff = h;
    k = K_LEVEL;
    vLen = V_LEN;
    levelOn = true;
  }
  // 턱 넘을 땐 수평 유지 안 함
  void climbMode(bool on) {
    k = on ? 0.0f : K_LEVEL;
    vLen = on ? V_LEN_CLIMB : V_LEN;
  }
  void sense(const float up[3]) {
    for (int i = 0; i < 4; i++) dz[i] = PX[i] * up[0] + PY[i] * up[1];
  }
  float omin() const {
    float m = 1;
    for (int i = 0; i < 4; i++)
      if (!sw[i] && o[i] < m) m = o[i];
    return m;
  }
  void lift(int i) {
    float m0 = omin();
    sw[i] = true;
    swL[i] = L[i];
    float d = omin() - m0;
    hLow += d;
    hLowTgt += d;
  }
  void join(int i) {
    sw[i] = true;
    float m = omin();
    o[i] = L[i] - hLow + m;
    if (o[i] < m) hLow -= m - o[i];
    sw[i] = false;
  }
  void update(float dt) {
    int ns = 0;
    for (int i = 0; i < 4; i++) ns += !sw[i];
    if (levelOn && ns >= 3)
      for (int i = 0; i < 4; i++)
        if (!sw[i] && fabsf(dz[i]) > LEVEL_DB) o[i] -= k * dz[i];
    float m = omin(), span = H_MAX - H_MIN, cap = 1;
    for (int i = 0; i < 4; i++)
      if (!sw[i]) {
        if (o[i] > m + span) o[i] = m + span;
        float c = reachLen(y[i]) - (o[i] - m);
        if (c < cap) cap = c;
      }
    hEff = minf(hLowTgt, maxf(cap - 0.003f, H_MIN));
    hLow = smooth(hLow, hV, hEff, V_H, A_H, dt);
    for (int i = 0; i < 4; i++) {
      float t = sw[i] ? swL[i] : hLow + o[i] - m;
      float hi = minf(H_MAX, reachLen(y[i]));
      t = clampf(t, H_MIN - 0.03f, hi);
      if (!sw[i]) o[i] = t - hLow + m;
      Lt[i] = t;
      L[i] = toward(L[i], t, vLen * dt);
      y[i] = smooth(y[i], vy[i], yt[i], sw[i] ? V_SWING : V_Y, sw[i] ? A_SWING : A_Y, dt);
    }
  }
  bool settled() const {
    for (int i = 0; i < 4; i++)
      if (fabsf(y[i] - yt[i]) > 1e-4f || fabsf(L[i] - Lt[i]) > 5e-4f) return false;
    return fabsf(hLow - hEff) < 1e-4f;
  }
  void setY(float v) {
    for (int i = 0; i < 4; i++) yt[i] = v;
  }
  void setYs(const float v[4]) {
    for (int i = 0; i < 4; i++) yt[i] = v[i];
  }
  void setLegs(const float yy[4], const float LL[4]) {
    float m = 1;
    for (int i = 0; i < 4; i++) m = minf(m, LL[i]);
    for (int i = 0; i < 4; i++) {
      y[i] = yt[i] = yy[i];
      L[i] = Lt[i] = LL[i];
      o[i] = LL[i] - m;
      vy[i] = 0;
      sw[i] = false;
    }
    hLow = hLowTgt = hEff = m;
    hV = 0;
  }
  // 관절 목표 8 개
  void q(float out[8]) const {
    for (int i = 0; i < 4; i++) {
      float yy = y[i], zz = -L[i], d = sqrtf(yy * yy + zz * zz);
      if (d < D_SAFE - 0.004f) {
        float s = (D_SAFE - 0.004f) / d;
        yy *= s;
        zz *= s;
      }
      ik(yy, zz, out[2 * i], out[2 * i + 1]);
    }
  }
};

// 다리 is 를 들어 yland 로 옮길 때 나머지 셋 삼각형 안 무게중심 여유 [m]
// Lp, tq: 몸이 피치 θ (코 들림 +) 로 기울면 바닥에 비치는 발 = y + L*tanθ, 무게중심 = cy + COM_ZH*tanθ
constexpr float COM_ZH = 0.035f;
constexpr float SHIFT_LO = -0.120f, SHIFT_LO_F = -0.160f;  // 앞다리는 턱 위에서 짧아 더 뒤로
inline float comMargin(const float y[4], int is, float yland, float comAdj, const float *Lp = nullptr,
                       float tq = 0) {
  float worst = 1;
  for (int pass = 0; pass < 2; pass++) {
    float sum = 0, px[3], py[3];
    int n = 0;
    for (int j = 0; j < 4; j++) sum += (j == is) ? (pass ? yland : y[j]) : y[j];
    float cy = COM_Y0 + comAdj + COM_K * sum + COM_ZH * tq;
    for (int j = 0; j < 4; j++)
      if (j != is) {
        px[n] = WHEEL_X[j];
        py[n] = HIP_Y[j] + y[j] + (Lp ? Lp[j] * tq : 0);
        n++;
      }
    float area = (px[1] - px[0]) * (py[2] - py[0]) - (py[1] - py[0]) * (px[2] - px[0]),
          sg = area >= 0 ? 1.0f : -1.0f;
    for (int a = 0; a < 3; a++) {
      int b = (a + 1) % 3;
      float ex = px[b] - px[a], ey = py[b] - py[a];
      float dist = (ex * (cy - py[a]) - ey * (0 - px[a])) / sqrtf(ex * ex + ey * ey) * sg;
      if (dist < worst) worst = dist;
    }
  }
  return worst;
}
// 발 전체를 D 만큼 옮겨 여유 ≥ need 인 가장 작은 |D|
inline float preShift(const float y[4], int is, float swing, float need, float comAdj, float &Dout,
                      const float *Lp = nullptr, float tq = 0) {
  float best = 0, bestM = -1, yy[4];
  for (int k = 0; k <= 40; k++)
    for (int s = -1; s <= 1; s += 2) {
      if (k == 0 && s > 0) continue;
      float D = s * k * 0.002f, lo = 1, hi = -1;
      bool bad = false;
      for (int j = 0; j < 4; j++) {
        yy[j] = y[j] + D;
        if (yy[j] < (j < 2 ? SHIFT_LO_F : SHIFT_LO)) bad = true;
        lo = minf(lo, yy[j]);
        hi = maxf(hi, yy[j]);
      }
      if (bad || hi > 0.10f || yy[is] + swing > 0.11f) continue;
      float m = comMargin(yy, is, yy[is] + swing, comAdj, Lp, tq);
      if (m >= need) {
        Dout = D;
        return m;
      }
      if (m > bestM) {
        best = D;
        bestM = m;
      }
    }
  Dout = best;
  return bestM;
}

}  // namespace qc

// ======================================================================
// 8. 자세 추정 (IMU)
// ======================================================================
// MPU6050 자세 추정 (상보 필터). 자이로를 적분하고 가속도로 기울기를 보정
// 방향 = 몸 앞쪽(+y) 의 수평 방향
// 걸을 땐 몸이 흔들려 z 각속도만 적분하면 틀어지므로 바퀴, 걷기 모두 이 방식

namespace qc {

struct Ahrs {
  float q[4] = {1, 0, 0, 0};  // 몸 -> 세계 (w, x, y, z)
  float yaw = 0, bias = 0, t = 0, still = 0;
  float up[3] = {0, 0, 1};  // 세계 '위' 를 몸 좌표로
  float pitchDeg = 0, tiltDeg = 0;  // 코 들림 +, 기울기
  float calibSkip = 1.0f, calibT = 2.0f, stillT = 0.3f, alpha = 0.02f, kp = 1.0f;
  float calSum = 0;
  int calN = 0;
  bool ok = false;

  void reset(float skip, float calib) {
    *this = Ahrs();
    calibSkip = skip;
    calibT = calib;
  }
  static void mat(const float *q, float R[9]) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0] = 1 - 2 * (y * y + z * z);
    R[1] = 2 * (x * y - w * z);
    R[2] = 2 * (x * z + w * y);
    R[3] = 2 * (x * y + w * z);
    R[4] = 1 - 2 * (x * x + z * z);
    R[5] = 2 * (y * z - w * x);
    R[6] = 2 * (x * z - w * y);
    R[7] = 2 * (y * z + w * x);
    R[8] = 1 - 2 * (x * x + y * y);
  }
  void derive() {
    float R[9];
    mat(q, R);
    up[0] = R[6];
    up[1] = R[7];
    up[2] = R[8];
    yaw = atan2f(-R[1], R[4]);
    pitchDeg = asinf(clampf(up[1], -1, 1)) / DEG;
    tiltDeg = acosf(clampf(up[2], -1, 1)) / DEG;
  }
  // w: 자이로 [rad/s] 몸 좌표, a: 가속도 [g 또는 아무 단위] 몸 좌표 (중력 반대 = 위), still: 서 있음 (바퀴 0, 걸음 멈춤)
  void update(const float w_in[3], const float a[3], float dt, bool stillNow) {
    t += dt;
    float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float u[3] = {0, 0, 1};
    bool accOk = an > 1e-6f;
    if (accOk)
      for (int i = 0; i < 3; i++) u[i] = a[i] / an;
    if ((!ok || t <= calibT) && accOk) {  // 처음, 보정 중: 롤, 피치는 가속도에서 바로, 방향 0
      float ax[3] = {u[1], -u[0], 0};  // up × z
      float s = sqrtf(ax[0] * ax[0] + ax[1] * ax[1]), c = u[2];
      if (s > 1e-9f) {
        float ang = atan2f(s, c), h = 0.5f * ang, sh = sinf(h) / s;
        q[0] = cosf(h);
        q[1] = ax[0] * sh;
        q[2] = ax[1] * sh;
        q[3] = 0;
      } else {
        q[0] = 1;
        q[1] = q[2] = q[3] = 0;
      }
      ok = true;
      derive();
    }
    if (t <= calibT) {  // 출발 전: 처음 calibSkip 는 버리고 평균
      if (t > calibSkip) {
        calSum += w_in[2];
        calN++;
        bias = calSum / calN;
      }
      return;
    }
    still = stillNow ? still + dt : 0;
    if (still > stillT) bias += alpha * (w_in[2] - bias);
    float w[3] = {w_in[0], w_in[1], w_in[2] - bias};
    float R[9];
    mat(q, R);
    float v[3] = {R[6], R[7], R[8]};  // 추정 자세의 '위' (몸 좌표)
    bool gate = an > 0.5f * 1.0f && an < 1.5f * 1.0f;
    if (accOk && (gate || an > 2.0f)) {  // 큰 가속 중엔 보정 안 함
      w[0] += kp * (u[1] * v[2] - u[2] * v[1]);
      w[1] += kp * (u[2] * v[0] - u[0] * v[2]);
      w[2] += kp * (u[0] * v[1] - u[1] * v[0]);
    }
    float wn = sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (wn > 1e-12f) {
      float ang = wn * dt, h = 0.5f * ang, s = sinf(h) / wn;
      float d[4] = {cosf(h), w[0] * s, w[1] * s, w[2] * s};
      float r[4] = {q[0] * d[0] - q[1] * d[1] - q[2] * d[2] - q[3] * d[3],
                    q[0] * d[1] + q[1] * d[0] + q[2] * d[3] - q[3] * d[2],
                    q[0] * d[2] - q[1] * d[3] + q[2] * d[0] + q[3] * d[1],
                    q[0] * d[3] + q[1] * d[2] - q[2] * d[1] + q[3] * d[0]};
      float n = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);
      for (int i = 0; i < 4; i++) q[i] = r[i] / n;
    }
    derive();
  }
  bool calibrated() const { return t > calibT; }
};

}  // namespace qc

// ======================================================================
// 9. 턱 넘기 FSM (앞부분)
// ======================================================================
// 턱 넘기 FSM (앞부분: 턱 면까지 붙이기)
//
//   상태        출력 (바퀴)                     전이 조건                                   다음 상태
//   C_IDLE      정지                             start() (리밋 스위치가 눌림)                C_CREEP
//   C_CREEP     좌우 따로 천천히 전진            양쪽 리밋 스위치 눌림                       C_PUSH
//                                                25 cm 를 가도 안 눌림                       C_FAIL (NO_FACE)
//   C_PUSH      양쪽 약하게 밀기 0.6 s           0.6 s 지남 (자동 턱이면)                    C_BACK0
//                                                0.6 s 지남 (수동 K 명령이면)                C_SHIFT_B
//   C_BACK0     턱 면에서 살짝 후진              후진 거리 (앱 C,K, 기본 20 mm) 도달          C_SHIFT_B
//   C_SHIFT_B   바퀴 풀림                        여기서 메가가 관절 각도 표 재생으로 넘김     (climb_rig.h)
//   C_ABORT     0.6 s 후진 후 주행 자세          자세가 자리 잡음                            C_FAIL
//   어느 상태든  50° 넘게 기울면 C_FAIL (TIPPED), 60 s 넘으면 C_ABORT (TIMEOUT)
//
//   턱을 올라가는 관절 동작은 손으로 잰 각도 표 (climb_table.h) 를 climb_rig.h 가 재생합니다.

namespace qc {

constexpr float CREEP_PWM = 0.40f, IR_TOUCH = 1.0f, CREEP_MAX = 0.25f, PUSH_PWM = 0.30f, PUSH_T = 0.6f;
constexpr float SHIFT_FRONT = -0.02f, H_CLIMB = 0.17f;  // 표 재생 직전 발 위치, 몸 높이 [m]
constexpr float K_LEVEL_CLIMB = 0.12f;
constexpr float CLIMB_TMAX = 60.0f, BACKOFF_PWM = 0.30f, PWM_SLEW = 2.5f;

enum CState : uint8_t { C_IDLE, C_CREEP, C_PUSH, C_BACK0, C_SHIFT_B, C_ABORT, C_DONE, C_FAIL };
inline const char *cName(CState s) {
  static const char n[][8] QC_PROGMEM = {"IDLE",    "CREEP", "PUSH", "BACK0",
                                         "SHIFT_B", "ABORT", "DONE", "FAIL"};
  return pstr(n[s]);
}

struct Climber {
  Legs *lg = nullptr;
  Ahrs *imu = nullptr;
  CState st = C_IDLE;
  float tNow = 0, tSt = 0, tStart = 0, odo = 0, mark = 0, u[2] = {0, 0};
  bool creepStop[2] = {false, false};
  float autoBackD = 0.020f;  // 자동 턱 감지 후 후진 거리 [m] (앱 C,K)
  float failVal = 0;
  const char *why = nullptr;
  bool manual = false;  // 수동 K 명령: 이미 턱 앞에 대 놓았으므로 후진 없이 바로

  void attach(Legs *l, Ahrs *i) {
    lg = l;
    imu = i;
  }
  void go(CState s) {  // 상태 들어가기
    if (s == C_DONE || s == C_FAIL)
      lg->climbMode(false);
    else if (s == C_ABORT)
      lg->k = K_LEVEL_CLIMB;
    st = s;
    tSt = tNow;
    mark = odo;
  }
  void start(float t) {
    tNow = t;
    tStart = t;
    odo = 0;
    why = nullptr;
    failVal = 0;
    manual = false;
    creepStop[0] = creepStop[1] = false;
    u[0] = u[1] = 0;
    lg->climbMode(true);
    go(C_CREEP);
  }
  void startManual(float t) {
    start(t);
    manual = true;
    creepStop[0] = creepStop[1] = true;
    for (int i = 0; i < 4; i++) lg->o[i] = 0;  // 앞 시도의 다리 길이 보정 지우기
    go(C_PUSH);
  }
  bool done() const { return st == C_DONE || st == C_FAIL; }
  bool coast() const { return st == C_SHIFT_B; }  // 표 재생 넘기는 동안 바퀴 풀어 둠
  void fail(const char *w, float v, CState next) {
    why = w;
    failVal = v;
    go(next);
  }
  void toShift() {
    lg->setY(SHIFT_FRONT);
    lg->hLowTgt = H_CLIMB;
    go(C_SHIFT_B);
  }

  // 50 Hz 마다 호출. ir = 리밋 스위치 (눌림 10, 뗌 0)
  void step(float t, float dt, const float ir[2]) {
    tNow = t;
    float um = (u[0] + u[1]) * 0.5f, out[2] = {0, 0};
    // 바퀴 세기로 어림한 거리
    if (fabsf(um) > 0.05f && (u[0] > 0) == (u[1] > 0)) odo += (V_A * um + (um > 0 ? V_B : -V_B)) * dt;
    lg->sense(imu->up);
    // 안전 검사 (모든 상태 공통)
    if (!done() && st != C_ABORT && st != C_IDLE && tNow - tStart > CLIMB_TMAX) {
      fail("TIMEOUT", CLIMB_TMAX, C_ABORT);
      lg->setY(0);
      lg->hLowTgt = RIDE_H;
    }
    if (!done() && st != C_IDLE && imu->up[2] < 0.64f) {
      fail("TIPPED", acosf(clampf(imu->up[2], -1, 1)) * 57.3f, C_FAIL);
      u[0] = u[1] = 0;
    }

    switch (st) {
      case C_CREEP:
        for (int k = 0; k < 2; k++)
          if (ir[k] >= IR_TOUCH) creepStop[k] = true;
        if (creepStop[0] && creepStop[1])
          go(C_PUSH);
        else if (odo - mark > CREEP_MAX)
          fail("NO_FACE", 0, C_FAIL);
        else {
          out[0] = creepStop[0] ? 0 : CREEP_PWM;
          out[1] = creepStop[1] ? 0 : CREEP_PWM;
        }
        break;
      case C_PUSH:
        out[0] = out[1] = PUSH_PWM;
        if (tNow - tSt > PUSH_T) {
          if (!manual && autoBackD > 0.001f) {
            out[0] = out[1] = 0;
            go(C_BACK0);
          } else
            toShift();
        }
        break;
      case C_BACK0:
        out[0] = out[1] = -BACKOFF_PWM;
        if (mark - odo >= autoBackD || tNow - tSt > 0.4f + 20.0f * autoBackD) {
          out[0] = out[1] = 0;
          toShift();
        }
        break;
      case C_ABORT:
        if (tNow - tSt < 0.6f) out[0] = out[1] = -0.4f;
        if (lg->settled() && tNow - tSt > 1.0f) go(C_FAIL);
        break;
      default:
        break;  // C_IDLE, C_SHIFT_B, C_DONE, C_FAIL: 바퀴 0
    }
    lg->update(dt);
    u[0] = toward(u[0], clampf(out[0], -1, 1), PWM_SLEW * dt);
    u[1] = toward(u[1], clampf(out[1], -1, 1), PWM_SLEW * dt);
  }
};

}  // namespace qc

// ======================================================================
// 10. 코스 주행 FSM
// ======================================================================
// 코스 주행 FSM (오른쪽 벽 따라가기, 앱 C,L,1 이면 왼쪽 벽)
//
// 상위 상태 = 발표 자료의 FSM 그림 / 상태 전이 표와 같은 9 개 (CourseState).
// 코드에서는 상위 상태 하나를 몇 개의 세부 단계 (MState) 로 나눠 구현하고, courseState() 가 세부 단계 -> 상위 상태로 바꿔 줍니다.
//
//   상위 상태       입력 조건 (전이)                       다음 상태              세부 단계 (MState)
//   대기            앱 '코스 시작'                          벽 따라가기             M_SETTLE (2 초 정지, 방향 기준 0), M_END
//   벽 따라가기     R 이 5 cm 이상 갑자기 증가              문 가스 측정            M_FOLLOW (벽 거리 19 cm, PID),
//                   R > 55 cm (여러 번 연속)                오른쪽 회전             M_APPROACH (앞 F < 40 cm 면 천천히,
//                   F < 12 cm, FL < 35 cm                   왼쪽 회전                F < 12 cm 면 멈춰서 5 번 잰 중앙값으로 결정)
//                   F < 12 cm, 그 밖 (상자)                 상자 회피
//                   정강이 스위치 눌림 + F 비어 있음         턱 넘기
//   문 가스 측정    30 cm 더 가서 멈춤, 4 초 측정 끝         벽 따라가기             M_DOOR_GO, M_DOOR_WAIT
//   오른쪽 회전     90° 돌고 벽 다시 찾음                    벽 따라가기             M_CORNER_GO, M_PRE, M_TURN0, M_TURN, M_SETTLE, M_REACQ
//   왼쪽 회전       90° 돌기 끝                              벽 따라가기             M_PRE, M_TURN0, M_TURN, M_SETTLE
//   상자 회피       후진 -> 옆 -> 지나감 -> 복귀 끝          벽 따라가기             M_AV_BACK, M_AV_SIDE, M_AV_PASS, M_AV_RET, M_AV_DONE, M_AV_SQZ
//   턱 넘기         넘음                                     벽 따라가기             M_STEP (턱 넘기 FSM 이 바퀴 / 다리를 맡음)
//                   못 넘음                                  우회
//   우회            옆 -> 지나감 -> 복귀 끝                  벽 따라가기             M_DT_SIDE, M_DT_PASS, M_DT_RET, M_DT_DONE
//   가스 경보       앱에서 확인 (R 명령)                     경보 직전 상태          M_ALERT
//   모든 상태       MQ-2 > 문턱 (앱 설정)                    가스 경보
//
//   입력 15 Hz: 초음파 F / FL / FR / L / R [m], 방향 yaw, 리밋 스위치 (왼 / 오), 가스, 기울기 / 피치 [deg]
//   출력: 왼 / 오른 바퀴 PWM (4족이면 좌우 보폭 배율)

namespace qc {

#ifndef RREF_BAND
#define RREF_BAND 0.03f
#endif
struct MTune {
  float rate_hz = 15, d_ref = 0.19f, v_fwd = 0.65f, v_slow = 0.45f, v_side = 0.50f;
  float wall_near = 0.27f, jump = 0.05f, recess_sure = 0.31f, recess_max = 0.55f;
  float door_confirm = 0.08f, door_stop_after = 0.30f, door_dwell = 4.0f, mq2_alarm = 150.0f;
  float corner_fwd = 0.155f;
  int open_confirm = 4;
  // ir_both 0: 리밋 스위치 한쪽만 닿아도 턱
  float obst_see = 0.40f, obst_tall = 0.12f, corner_fl = 0.35f, f_hold = 0.15f, ir_both = 0.0f;
  int dec_n = 5;
  float reacq_turn = 0.50f, av_box_max = 0.45f;
  bool right_first = true;
  bool wall_align = true;
  float wa_ds = 0.30f, wa_gain = 0.6f, wa_min = 6 * DEG, wa_max = 30 * DEG;
  bool inner_corner = true;
  int wall_ends_max = -1;  // -1 = 벽 끝 수로 끝내지 않음
  // 좁은 복도 틈 지나가기: 폭 sq_w 아래면, 40° 비껴 맞은편 벽 sq_d 까지
  float sq_w = 0.80f, sq_ang = 0.85f, sq_d = 0.09f, sq_back = 0.25f;
  // 대각 거리 유지: 벽 따라가기, 문, 모서리에서 FL, FR 이 이보다 가까우면 반대로 꺾음
  float diag_near = 0.13f, k_diag = 15.0f;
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
  float v_top = NONE, turn_pause = 0, ret_short = 0, stop_d = 0;
  bool ret_meas = false, no_step_on_top = false;
  void walkPreset() {
    icr_y = 0;
    turn_tmax = 15;
    ir_step = 0.25f;
    ret_short = 0.10f;
    turn_pause = 0.6f;
    turn_tol = 5 * DEG;
    dt_pass = 1.25f;
    ret_meas = true;
    dt_lat = 0.70f;
    stop_d = 0.05f;
    no_step_on_top = true;
    ir_both = 0;
    inner_corner = false;
    backup_to = 0.22f;
    wall_align = false;
    k_steer_wall = 0.30f;
    k_align = 1.0f;
    gas_defer = false;
    av_rel = false;
    center_narrow = false;
    v_top = 0.35f;
  }
};

constexpr float R_JUMP = 0.25f;
constexpr uint8_t R_HOLD_N = 3;  // 벽 쪽 지속 확인
// 상위 상태: 발표 자료 FSM 과 같은 9 개
enum CourseState : uint8_t {
  CS_IDLE,        // 대기
  CS_FOLLOW,      // 벽 따라가기
  CS_DOOR,        // 문 가스 측정
  CS_TURN_RIGHT,  // 오른쪽 회전 (모서리)
  CS_TURN_LEFT,   // 왼쪽 회전
  CS_AVOID,       // 상자 회피
  CS_CLIMB,       // 턱 넘기
  CS_DETOUR,      // 우회
  CS_ALERT        // 가스 경보
};
// 세부 단계
enum MState : uint8_t {
  M_SETTLE,
  M_FOLLOW,
  M_DOOR_GO,
  M_DOOR_WAIT,
  M_CORNER_GO,
  M_REACQ,
  M_PRE,
  M_TURN0,
  M_TURN,
  M_APPROACH,
  M_AV_BACK,
  M_AV_SIDE,
  M_AV_PASS,
  M_AV_RET,
  M_AV_DONE,
  M_AV_SQZ,
  M_DT_SIDE,
  M_DT_PASS,
  M_DT_RET,
  M_DT_DONE,
  M_STEP,
  M_ALERT,
  M_END,
  M_NONE
};
inline const char *mName(MState s) {
  static const char n[][10] QC_PROGMEM = {
      "SETTLE",  "FOLLOW",   "DOOR_GO", "DOOR_WAIT", "CORNER_GO", "REACQ",  "PRE",     "TURN0",
      "TURN",    "APPROACH", "AV_BACK", "AV_SIDE",   "AV_PASS",   "AV_RET", "AV_DONE", "AV_SQZ",
      "DT_SIDE", "DT_PASS",  "DT_RET",  "DT_DONE",   "STEP",      "ALERT",  "END",     "-"};
  return pstr(n[s]);
}
enum Side : uint8_t { S_WALL, S_RECESS, S_OPEN, S_RECESS_PLUS, S_NONE };
inline const char *sName(Side s) {
  static const char n[][8] QC_PROGMEM = {"wall", "recess", "open", "recess+", "-"};
  return pstr(n[s]);
}

struct Mission {
  MTune T;
  MState st = M_SETTLE, after = M_FOLLOW, turnThen = M_NONE;
  float tSt = 0;
  float yaw = 0, yawGrid = 0, b = 0, odo = 0, mark = 0, u[2] = {0, 0}, turnAng = 0;
  int turnSign = 1;
  Side side = S_WALL, prevSide = S_WALL, cand = S_NONE;
  int candN = 0;
  float rRef = NONE;
  float doorS0 = NONE;
  bool doorDone = false;
  int doorN = 0, wallsEnded = 0;
  float tNow = 0, roughUntil = -1, Lnow = NONE;
  bool onStep = false, dropSeen = false;
  float onStepT = 0, flatT = NONE;
  bool fLastOk = false;
  float fLastF = 0, fLastYaw = 0, fLastOdo = 0;
  float rHold = NONE;
  uint8_t rFar = 0;
  float retUntil = -1, FRnow = NONE, FLnow = NONE;
  bool irArmed = true, gasWait = false;
  bool gasLatch = false;
  MState alertPrev = M_FOLLOW;  // 가스: 멈췄다가 앱 확인 (R) 으로 하던 일 이어감
  float decR[16], decFL[16];
  int decN = 0;  // 앞 막힘 판단용 측정 (중앙값)
  // sq: 0 = 보통 회피, 1 = 좁은 길 비껴 가기, 2 = 상자 옆 지나가기
  struct {
    float lat, r0, ret, seenEnd, passEnd, rs[16], sqRmin;
    int rsN, farN;
    bool saw;
    uint8_t sq;
  } A;
  float waO0 = 0;
  int16_t waO[64], waR[64], waY[64];
  int waN = 0;
  float appLost = NONE;
  int reacqN = 0;
  float mq2Max = 0, dtExtra = 0, dtRmin = 9.0f;
  int16_t dtRs[160];
  int dtRsN = 0;

  // *this = Mission() 은 1.6 KB 임시 객체 (메가 스택 넘침)
  void reset(const MTune &t) {
    MTune keep = t;
    this->~Mission();
    new (this) Mission();
    T = keep;
    avReset();
  }
  void avReset() {
    A.lat = 0;
    A.r0 = A.ret = A.seenEnd = A.passEnd = NONE;
    A.rsN = 0;
    A.farN = 0;
    A.saw = false;
    A.sq = 0;
    A.sqRmin = 9.0f;
  }
  float yawT() const { return wrapf(yawGrid + b); }
  void go(MState s) {
    st = s;
    tSt = tNow;
    decN = 0;
    mark = odo;
  }
  void goAfter(MState s, MState a) {
    after = a;
    go(s);
  }
  // 세부 단계 -> 상위 상태
  CourseState courseState() const {
    bool turning = st == M_PRE || st == M_TURN0 || st == M_TURN || (st == M_SETTLE && turnThen != M_NONE);
    if (turning) {
      MState next = st == M_SETTLE ? after : turnThen;
      if (next >= M_AV_BACK && next <= M_AV_SQZ) return CS_AVOID;
      if (next >= M_DT_SIDE && next <= M_DT_DONE) return CS_DETOUR;
      return turnAng > 0 ? CS_TURN_LEFT : CS_TURN_RIGHT;
    }
    switch (st) {
      case M_FOLLOW:
      case M_APPROACH:
        return CS_FOLLOW;
      case M_DOOR_GO:
      case M_DOOR_WAIT:
        return CS_DOOR;
      case M_CORNER_GO:
      case M_REACQ:
        return CS_TURN_RIGHT;
      case M_STEP:
        return CS_CLIMB;
      case M_ALERT:
        return CS_ALERT;
      default:
        break;
    }
    if (st >= M_AV_BACK && st <= M_AV_SQZ) return CS_AVOID;
    if (st >= M_DT_SIDE && st <= M_DT_DONE) return CS_DETOUR;
    return CS_IDLE;  // M_SETTLE (출발 전), M_END
  }
  void turn(float ang, MState then, bool pre) {
    turnAng = ang;
    turnThen = then;
    go((pre && fabsf(T.icr_y) > 0.005f) ? M_PRE : M_TURN0);
  }

  bool sideClass(float R) {
    if (!isNone(R) && isNone(rRef)) rRef = R;
    Side c;
    if (isNone(R) || R >= T.recess_max)
      c = S_OPEN;
    else if (side == S_OPEN)
      c = R < T.wall_near ? S_WALL : S_RECESS;
    else if (R - rRef > T.jump)
      c = side == S_RECESS ? S_RECESS_PLUS : S_RECESS;
    else if (rRef - R > T.jump)
      c = S_WALL;
    else
      c = side;
    if (c == side) {  // 기준은 작은 흔들림만 따라감
      cand = S_NONE;
      candN = 0;
      if (!isNone(R) && (isNone(rRef) || fabsf(R - rRef) < RREF_BAND))
        rRef = isNone(rRef) ? R : 0.7f * rRef + 0.3f * R;
      return false;
    }
    if (c == cand)
      candN++;
    else {
      cand = c;
      candN = 1;
    }
    if (candN >= (c == S_OPEN ? T.open_confirm : 2)) {
      if (c == S_RECESS_PLUS) {
        prevSide = S_WALL;
        side = S_RECESS;
      } else {
        prevSide = side;
        side = c;
      }
      rRef = R;
      cand = S_NONE;
      candN = 0;
      return true;
    }
    return false;
  }
  void wallAlign(float R) {
    if (isNone(R) || side != S_WALL || (waN > 0 && fabsf(R - waR[waN - 1] * 1e-3f) > 0.04f)) {
      waN = 0;
      return;
    }
    if (waN == 0) waO0 = odo;
    if (waN < 64) {
      waO[waN] = (int16_t)lroundf(clampf(odo - waO0, -30.0f, 30.0f) * 1000);
      waR[waN] = (int16_t)lroundf(clampf(R, -30.0f, 30.0f) * 1000);
      waY[waN] = (int16_t)lroundf(wrapf(yaw) * 1e4f);
      waN++;
    }
    if (waN < 2 || (waO[waN - 1] - waO[0]) * 1e-3f < T.wa_ds) return;
    float ss = 0, cs = 0;
    for (int i = 0; i < waN; i++) {
      ss += sinf(waY[i] * 1e-4f);
      cs += cosf(waY[i] * 1e-4f);
    }
    float yc = atan2f(ss / waN, cs / waN), dev = 0;
    for (int i = 0; i < waN; i++) dev = maxf(dev, fabsf(wrapf(waY[i] * 1e-4f - yc)));
    if (dev < 12 * DEG) {  // 최소제곱 기울기 dR/ds
      float mo = 0, mr = 0;
      for (int i = 0; i < waN; i++) {
        mo += (waO[i] - waO[0]) * 1e-3f;
        mr += waR[i] * 1e-3f;
      }
      mo /= waN;
      mr /= waN;
      float sxy = 0, sxx = 0;
      for (int i = 0; i < waN; i++) {
        float x = (waO[i] - waO[0]) * 1e-3f - mo;
        sxy += x * (waR[i] * 1e-3f - mr);
        sxx += x * x;
      }
      float slope = sxx > 1e-12f ? sxy / sxx : 0;
      float alpha = asinf(clampf(slope, -0.95f, 0.95f));
      float corr = wrapf(wrapf(yc - alpha) - yawT());
      if (fabsf(alpha) < T.wa_max && fabsf(corr) > T.wa_min && fabsf(corr) < T.wa_max)
        yawGrid = wrapf(yawGrid + T.wa_gain * corr);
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
      if (T.center_narrow && !isNone(Lnow) && Lnow < dref) dref = (Lnow + R) / 2;  // 좁은 길: 두 벽 가운데
      float e = dref - R;
      if (odo < retUntil) e = maxf(e, -0.06f);  // 좁은 길 지나간 뒤 복귀 (squeeze)
      w += T.k_c * e;
      if (fabsf(e) < T.align_emax) b = clampf(b + T.k_align * e / T.rate_hz, -T.b_max, T.b_max);
    }
    // 대각 거리 유지
    if (v > 0 && T.diag_near > 0 &&
        (st == M_FOLLOW || st == M_DOOR_GO || st == M_CORNER_GO || st == M_REACQ)) {
      // 벽 쪽 대각이 가까움 -> 벽 반대로
      if (!isNone(FRnow) && FRnow < T.diag_near) w += T.k_diag * (T.diag_near - FRnow);
      // 반대쪽 대각이 가까움 -> 벽 쪽으로
      if (!isNone(FLnow) && FLnow < T.diag_near) w -= T.k_diag * (T.diag_near - FLnow);
    }
    float d = clampf((wallFollow ? T.k_steer_wall : T.k_steer) * w, -T.steer_max, T.steer_max);
    out[0] = v - d;
    out[1] = v + d;
  }
  bool isStep(const float ir[2], float F) const {
    float mx = maxf(ir[0], ir[1]), mn = minf(ir[0], ir[1]);
    return irArmed && mx > T.ir_step && mn >= T.ir_step * T.ir_both &&
           (isNone(F) || F > T.obst_tall + 0.08f) && !(onStep && T.no_step_on_top);
  }
  bool doorCheck() {
    if (side == S_RECESS && !isNone(doorS0) && !doorDone && odo - doorS0 >= T.door_confirm) {
      doorN++;
      doorDone = true;
      ev(tNow, QC_F("DOOR"), doorN);
      go(M_DOOR_GO);
      return true;
    }
    return false;
  }
  void stepEnd(float pitch) {  // 턱 넘은 뒤 판 끝: 앞으로 숙여짐 -> 다시 평평 end_hold 초면 턱 끝
    if (!onStep) return;
    if (tNow - onStepT > T.step_end_tmax) {
      onStep = false;
      return;
    }
    if (pitch < -T.drop_pitch && !dropSeen) {
      dropSeen = true;
      ev(tNow, QC_F("STEP_DROP"), pitch);
      roughUntil = tNow + T.rough_hold;
    }
    if (dropSeen) {
      if (fabsf(pitch) < T.flat_pitch) {
        if (isNone(flatT)) flatT = tNow;
        if (tNow - flatT > T.end_hold) {
          onStep = false;
          ev(tNow, QC_F("STEP_END"));
          out.put(QC_F("STEP_END,t=%.1f"), tNow);
        }
      } else
        flatT = NONE;
    }
  }
  void climbDone(float t, bool ok, float dist, const char *why) {  // t: 지금
    tNow = t;
    odo += dist;
    mark = odo;
    if (ok) {
      ev(tNow, QC_F("CLIMB_DONE"), dist);
      onStep = true;
      onStepT = tNow;
      dropSeen = false;
      flatT = NONE;
      go(M_FOLLOW);
      return;
    }
    if (T.step_detour) {
      dtExtra = T.ret_meas ? maxf(0.0f, -dist) : 0;
      ev(tNow, QC_F("CLIMB_FAIL"));
      out.put(QC_F("STEP_SKIP,t=%.1f,%s"), tNow, why ? why : "?");
      dtRmin = 9.0f;
      dtRsN = 0;
      turn(HALF_PI_F, M_DT_SIDE, true);
    } else {
      ev(tNow, QC_F("CLIMB_FAIL"));
      out.put(QC_F("STEP_FAIL,t=%.1f,%s"), tNow, why ? why : "?");
      go(M_END);
    }
  }

  // 15 Hz
  void step(float t, float dt, float F, float FL, float FR, float L, float R, float yawNow, const float ir[2],
            float mq2, float tilt, float pitch, float vEst /* NONE = 바퀴 */) {
    yaw = yawNow;
    tNow = t;
    Lnow = L;
    FRnow = FR;
    FLnow = FL;
    if (!isNone(F)) {
      fLastOk = true;
      fLastF = F;
      fLastYaw = yaw;
      fLastOdo = odo;
    } else if (fLastOk && fLastF < T.f_hold && fabsf(wrapf(yaw - fLastYaw)) < 10 * DEG &&
               fabsf(odo - fLastOdo) < 0.08f)
      F = fLastF;
    float irMax = maxf(ir[0], ir[1]);
    if (st == M_TURN0 || st == M_TURN || st == M_SETTLE || st == M_PRE)
      irArmed = false;
    else if (irMax < T.ir_step)
      irArmed = true;
    if (isNone(F) && !irArmed && irMax > T.ir_step)
      F = 0.01f;  // 돌자마자 IR 이 이미 봄 + 초음파 2 cm 아래 = 바로 앞 벽
    stepEnd(pitch);
    if (tilt > T.tilt_rough) roughUntil = t + T.rough_hold;
    if (!isNone(vEst))
      odo += vEst * dt;
    else if ((u[0] > 0) == (u[1] > 0)) {
      float s = u[0] + u[1], um = s / 2;
      float v = fabsf(s) > 0.1f ? V_A * um + (um > 0.05f ? V_B : (um < -0.05f ? -V_B : 0)) : 0;
      odo += clampf(v, -0.6f, 0.6f) * dt;
    }
    // 벽 쪽 지속 확인
    // 피하기, 돌기 중엔 안 씀
    if ((st == M_FOLLOW || st == M_APPROACH) && !isNone(rHold) && (isNone(R) || R > rHold + R_JUMP) &&
        ++rFar < R_HOLD_N)
      R = rHold;
    else {
      rFar = 0;
      rHold = R;
    }
    bool changed = sideClass(R);
    if (changed && st != M_DOOR_GO && st != M_DOOR_WAIT) {
      if (side == S_WALL) {
        doorS0 = NONE;
        doorDone = false;
      } else if (side == S_RECESS && prevSide == S_WALL) {
        doorS0 = odo;
        doorDone = false;
      }
    }
    MState into = (st == M_PRE || st == M_TURN0 || st == M_TURN || st == M_SETTLE) ? turnThen : M_NONE;
    bool blind =
        (st >= M_AV_SIDE && st <= M_DT_DONE && st != M_AV_BACK) || (into >= M_AV_BACK && into <= M_DT_DONE);
    if (st != M_ALERT && st != M_END && !gasLatch && mq2 > T.mq2_alarm && blind && T.gas_defer) {
      // 회피, 우회 중엔 오른쪽이 벽을 안 봄 -> 마친 뒤 경보
      if (!gasWait) {
        gasWait = true;
        ev(t, QC_F("GAS_DEFER"), mq2);
      }
    } else if (st != M_ALERT && st != M_END && !gasLatch && mq2 > T.mq2_alarm) {
      bool atDoor = st == M_DOOR_GO || st == M_DOOR_WAIT || side == S_RECESS;
      if (side == S_RECESS && st != M_DOOR_GO && st != M_DOOR_WAIT && !doorDone) {
        doorN++;
        doorDone = true;
      }
      ev(t, QC_F("GAS"), mq2);
      out.put(QC_F("GAS_ALERT,t=%.1f,door=%d,after_door=%d,gas=%.0f"), t, atDoor ? doorN : 0, doorN, mq2);
      alertPrev = st;
      gasLatch = true;
      gasWait = false;
      go(M_ALERT);
    }
    float o[2] = {0, 0};
    switch (st) {
      case M_ALERT:
      case M_END:
      case M_STEP:
        break;
      case M_SETTLE:
        if (t - tSt >= T.settle) go(after);
        break;
      case M_FOLLOW:
        follow(F, FL, R, ir, changed, o);
        break;
      case M_DOOR_GO:
        drive(T.v_slow, R, false, o);
        if (odo - doorS0 >= T.door_stop_after) {
          ev(t, QC_F("DOOR_STOP"), doorN);
          mq2Max = 0;
          go(M_DOOR_WAIT);
        }
        break;
      case M_DOOR_WAIT:
        mq2Max = maxf(mq2Max, mq2);
        if (t - tSt >= T.door_dwell) {
          out.put(QC_F("DOOR,t=%.1f,door=%d,gas=%.0f"), t, doorN, mq2Max);
          go(M_FOLLOW);
        }
        break;
      case M_CORNER_GO:
        drive(T.v_slow, NONE, false, o);
        if (odo - mark >= T.corner_fwd || (T.inner_corner && !isNone(F) && F < T.obst_tall))
          turn(-HALF_PI_F, M_REACQ, true);
        break;
      case M_REACQ:
        drive(T.v_slow, NONE, false, o);
        if (side == S_WALL || side == S_RECESS) {
          reacqN = 0;
          go(M_FOLLOW);
        } else if (T.inner_corner && !isNone(F) && F < T.obst_see) {
          reacqN = 0;
          go(M_APPROACH);
        } else if (T.inner_corner && odo - mark > T.reacq_turn && reacqN < 2) {
          reacqN++;
          ev(t, QC_F("UTURN"), reacqN);
          turn(-HALF_PI_F, M_REACQ, true);
        } else if (odo - mark > 1.2f) {
          ev(t, QC_F("END_NO_WALL"));
          go(M_END);
        }
        break;
      case M_PRE:
        drive(0.45f, NONE, false, o);
        if (odo - mark >= fabsf(T.icr_y) - 0.01f) go(M_TURN0);
        break;
      case M_TURN0:
        if (t - tSt < T.turn_pause) {
          u[0] = u[1] = 0;
          return;
        }
        yawGrid = wrapf(yawGrid + turnAng);
        turnSign = turnAng > 0 ? 1 : -1;
        go(M_TURN);
        break;
      case M_TURN: {
        float err = wrapf(yawT() - yaw);
        if (fabsf(err) > 170 * DEG) err = turnSign * fabsf(err);
        if (fabsf(err) < T.turn_tol || err * turnSign < 0 || t - tSt > T.turn_tmax)
          goAfter(M_SETTLE, turnThen);
        else {
          float mag =
              fabsf(err) > T.turn_slow ? T.v_turn : maxf(T.turn_min, T.v_turn * fabsf(err) / T.turn_slow);
          float uu = err > 0 ? mag : -mag;
          o[0] = -uu;
          o[1] = uu;
        }
        break;
      }
      case M_APPROACH:
        approach(F, FL, R, ir, changed, o);
        break;
      case M_AV_BACK:
      case M_AV_SIDE:
      case M_AV_PASS:
      case M_AV_RET:
      case M_AV_DONE:
        avoid(F, R, o);
        break;
      case M_AV_SQZ:
        squeeze(F, R, o);
        break;
      case M_DT_SIDE:
      case M_DT_PASS:
      case M_DT_RET:
      case M_DT_DONE:
        detour(R, F, o);
        break;
      default:
        break;
    }
    u[0] = o[0];
    u[1] = o[1];
  }

  void follow(float F, float FL, float R, const float ir[2], bool changed, float o[2]) {
    (void)FL;
    if (changed) {
      if (prevSide == S_WALL && side == S_RECESS) {
        doorS0 = odo;
        doorDone = false;
      }
      if (side == S_WALL) {
        doorS0 = NONE;
        doorDone = false;
      }
      if (side == S_OPEN && (prevSide == S_WALL || prevSide == S_RECESS)) {
        wallsEnded++;
        ev(tNow, QC_F("WALL_END"), wallsEnded);
        if (T.wall_ends_max >= 0 && wallsEnded >= T.wall_ends_max) {
          go(M_END);
          return;
        }
        go(M_CORNER_GO);
        return;
      }
    }
    if (doorCheck()) {
      drive(T.v_slow, R, false, o);
      return;
    }
    if (!isNone(F) && F < T.obst_see) {
      go(M_APPROACH);
      drive(T.v_slow, R, true, o);
      return;
    }
    if (isStep(ir, F)) {
      ev(tNow, QC_F("STEP"), maxf(ir[0], ir[1]));
      go(M_STEP);
      return;
    }
    drive(T.v_fwd, R, true, o);
  }
  void approach(float F, float FL, float R, const float ir[2], bool changed, float o[2]) {
    // 얕은 상자: 앞 빔이 13 cm 에서 상자 모서리를 놓침 -> 벽 쪽 앞 대각선이 보는 상자 면을 앞 거리로
    if (isNone(F) && !isNone(FRnow) && FRnow < T.obst_tall) F = FRnow;
    if (changed && side == S_WALL) {
      doorS0 = NONE;
      doorDone = false;
    }
    if (changed && prevSide == S_WALL && side == S_RECESS) {
      doorS0 = odo;
      doorDone = false;
    }
    if ((isNone(F) || F >= T.obst_tall) && doorCheck()) {
      drive(T.v_slow, R, false, o);
      return;
    }
    if (!isNone(F) && F < T.obst_tall) {
      if (T.inner_corner) {  // 멈춰서 dec_n 번 재고 중앙값 (NONE = 멂)
        if (decN < 16) {
          decR[decN] = isNone(R) ? 9.0f : R;
          decFL[decN] = isNone(FL) ? 9.0f : FL;
          decN++;
        }
        if (decN < T.dec_n) return;
        R = median(decR, decN);
        FL = median(decFL, decN);
        decN = 0;
      }
      // 벽 쪽이 열렸다는 판단은 굳힌 벽 상태 도 열림일 때만
      if (T.inner_corner && T.right_first && (isNone(R) || R >= T.recess_max) && side != S_WALL &&
          side != S_RECESS) {
        ev(tNow, QC_F("RIGHT_OPEN"));
        turn(-HALF_PI_F, M_REACQ, false);
      } else if (T.inner_corner && !isNone(FL) && FL < T.corner_fl) {
        ev(tNow, QC_F("INNER_CORNER"));
        turn(HALF_PI_F, M_FOLLOW, false);
      } else {
        ev(tNow, QC_F("OBSTACLE"), F);
        avReset();
        A.r0 = (!isNone(R) && R < T.recess_max && side == S_WALL) ? R : NONE;
        // 좁은 복도 (50–60 cm)
        if (!isNone(Lnow) && !isNone(R) && Lnow + R + 0.12f < T.sq_w) {
          A.sq = 1;
          ev(tNow, QC_F("NARROW"), Lnow + R + 0.12f);
        }
        go(M_AV_BACK);
      }
      return;
    }
    if (isStep(ir, F)) {
      ev(tNow, QC_F("STEP"), maxf(ir[0], ir[1]));
      go(M_STEP);
      return;
    }
    if (isNone(F) || F > T.obst_see + 0.15f) {  // 낮은 턱이 빔 아래로 사라짐 -> IR 볼 때까지 천천히
      if (isNone(appLost)) appLost = odo;
      if (odo - appLost > 0.35f) {
        appLost = NONE;
        go(M_FOLLOW);
      }
    } else
      appLost = NONE;
    drive(T.v_slow, R, true, o);
  }
  void detour(float R, float F, float o[2]) {
    float rExp = T.dt_lat + T.d_ref;
    if (st == M_DT_PASS && !isNone(R) && R > rExp - 0.15f && R < rExp + 0.12f && T.ret_meas) {
      if (dtRsN < 160) {  // 지나가며 오른쪽 벽까지: 예상 ±15 cm 안 값 전체의 중앙값 (정렬해 넣음)
        int16_t x = (int16_t)lroundf(clampf(R, -30.0f, 30.0f) * 1000);
        int j = dtRsN++;
        while (j > 0 && dtRs[j - 1] > x) {
          dtRs[j] = dtRs[j - 1];
          j--;
        }
        dtRs[j] = x;
      }
      dtRmin = (dtRsN % 2 ? dtRs[dtRsN / 2] : 0.5f * (dtRs[dtRsN / 2 - 1] + dtRs[dtRsN / 2])) * 1e-3f;
    }
    if (st == M_DT_DONE) {
      ev(tNow, QC_F("DETOUR_DONE"));
      float rs = T.ret_short;
      side = (!isNone(R) && R >= T.wall_near + rs && R < T.recess_max + rs)
                 ? S_RECESS
                 : ((!isNone(R) && R < T.wall_near + rs) ? S_WALL : S_OPEN);
      cand = S_NONE;
      candN = 0;
      rRef = R;
      doorS0 = NONE;
      doorDone = false;
      if (side == S_RECESS && (R >= T.recess_sure || rs > 0)) doorS0 = odo - T.door_confirm;
      go(M_FOLLOW);
      return;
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
    if (odo - mark >= goal) {
      turn(ang, then, true);
      return;
    }
    if (st == M_DT_RET && !isNone(F) && F < T.dt_front_stop) {
      turn(ang, then, true);
      return;
    }
    drive(T.v_side, NONE, false, o);
  }
  // 좁은 복도 (50–60 cm) 에서 벽 쪽 상자: 90° 돌아 옆으로 가면 몸 길이 때문에 맞은편 벽에 먼저 닿음 (U 턴 원인)
  // sq 1: 40° 비낀 채 맞은편 벽이 sq_d 될 때까지 -> 원래 방향으로 돌아 sq 2: 맞은편 벽을 sq_d 로 따라가며 상자 옆을 지나감
  // 벽 쪽 센서가 상자 끝 을 보고 pass_clear 더 가면 원래 벽 따라가기로
  void squeeze(float F, float R, float o[2]) {
    // 가면서 sq_ang 까지 꺾어 비껴 감, 다시 펴는 동안 더 가는 만큼 (sq_d + 6 cm) 일찍 끝
    if (A.sq == 1) {
      float hd = wrapf(yaw - yawT());
      float lat = isNone(Lnow) ? NONE : Lnow * cosf(hd);
      if ((!isNone(lat) && lat <= T.sq_d + 0.10f) || (!isNone(F) && F < T.obst_tall) || odo - mark > 0.60f) {
        ev(tNow, QC_F("SQZ_PASS"), odo - mark);
        A.sq = 2;
        mark = odo;
        A.r0 = NONE;
        A.saw = false;
        A.sqRmin = 9.0f;
        A.farN = 0;
        return;
      }
      float w = T.k_yaw * wrapf(yawT() + T.sq_ang - yaw);
      float d = clampf(T.k_steer * w, -T.steer_max, T.steer_max);
      o[0] = T.v_slow - d;
      o[1] = T.v_slow + d;
      return;
    }
    // 틈이 로봇보다 좁음: 돌지 말고 멈춤
    if (!isNone(F) && F < T.obst_tall) {
      ev(tNow, QC_F("NO_GAP"), F);
      go(M_END);
      return;
    }
    if (!isNone(R)) {  // 상자 면을 본 뒤 다시 8 cm 넘게 멀어지면 상자 끝
      if (isNone(A.r0) || R > A.r0) A.r0 = A.saw ? A.r0 : R;
      if (R < A.sqRmin) A.sqRmin = R;
      if (!A.saw && !isNone(A.r0) && R < A.r0 - 0.08f) A.saw = true;
      if (!A.saw || R < A.sqRmin + 0.08f)
        A.farN = 0;
      else if (++A.farN >= 3 && isNone(A.passEnd))
        A.passEnd = odo;
    } else if (A.saw && ++A.farN >= 3 && isNone(A.passEnd))
      A.passEnd = odo;
    if ((!isNone(A.passEnd) && odo - A.passEnd >= T.pass_clear) || odo - mark > 1.5f) {
      ev(tNow, QC_F("AVOID_DONE"), odo - mark);
      side = (!isNone(R) && R < T.recess_max) ? S_WALL : S_OPEN;
      cand = S_NONE;
      candN = 0;
      rRef = R;
      doorS0 = NONE;
      doorDone = false;
      avReset();
      retUntil = odo + 1.0f;
      go(M_FOLLOW);
      return;  // 1 m 동안은 원래 벽으로 완만히
    }
    float w = T.k_yaw * wrapf(yawT() - yaw);
    if (!isNone(Lnow))
      w -= T.k_c * clampf(T.sq_d - Lnow, -0.06f, 0.06f);  // 맞은편 (왼쪽) 벽 따라가기: 멀면 왼쪽으로
    float d = clampf(T.k_steer_wall * w, -T.steer_max, T.steer_max);
    o[0] = T.v_slow - d;
    o[1] = T.v_slow + d;
  }
  // 앱 확인 (R): 가스로 멈춘 자리에서 하던 일 이어감 (상태 시간은 새로)
  bool resume() {
    if (st != M_ALERT) return false;
    ev(tNow, QC_F("RESUME"), (float)alertPrev);
    go(alertPrev);
    return true;
  }
  void avoid(float F, float R, float o[2]) {
    if (st == M_AV_BACK) {
      if (A.sq && !isNone(F) && F >= T.sq_back) {
        go(M_AV_SQZ);
        return;
      }  // 제자리 회전 X -> 가면서 꺾음
      if (!A.sq && !isNone(F) && F >= T.backup_to) {
        turn(HALF_PI_F, M_AV_SIDE, false);
        return;
      }
      o[0] = o[1] = -T.v_side;
      return;
    }
    // 좁은 복도 (50–60 cm): 맞은편 벽까지 비킨 게 최대 -> 바로 지나가기
    if (st == M_AV_SIDE && odo - mark > 0.05f && !isNone(F) && F < T.obst_tall) {
      ev(tNow, QC_F("AV_NARROW"), odo - mark);
      A.lat = odo - mark;
      A.seenEnd = NONE;
      turn(-HALF_PI_F, M_AV_PASS, false);
      return;
    }
    if (st == M_AV_PASS && T.inner_corner && !isNone(F) && F < T.obst_tall) {
      ev(tNow, QC_F("AV_BLOCKED"));
      avReset();
      go(M_APPROACH);
      return;  // 회피 길도 막힘 -> 처음부터 다시 판단
    }
    if (st == M_AV_SIDE) {
      if (T.inner_corner && isNone(A.seenEnd) && side != S_OPEN && odo - mark > T.av_box_max) {
        ev(tNow, QC_F("WALL_NOT_BOX"),
           odo - mark);  // 상자치고 너무 김 = 벽 모서리 -> 이 벽을 오른쪽에 두고 따라감
        avReset();
        side = S_WALL;
        cand = S_NONE;
        candN = 0;
        rRef = R;
        doorS0 = NONE;
        doorDone = false;
        go(M_FOLLOW);
        return;
      }
      if (isNone(A.seenEnd) && side == S_OPEN && odo - mark > 0.05f) A.seenEnd = odo;
      if (!isNone(A.seenEnd) && odo - A.seenEnd >= T.side_clear) {
        A.lat = odo - mark;
        A.seenEnd = NONE;
        turn(-HALF_PI_F, M_AV_PASS, false);
        return;
      }
      if (odo - mark > 1.0f) {
        A.lat = odo - mark;
        turn(-HALF_PI_F, M_AV_PASS, false);
        return;
      }
      drive(T.v_side, NONE, false, o);
      return;
    }
    if (st == M_AV_PASS) {
      float thr = maxf(0.30f, A.lat + T.d_ref - 0.12f);
      bool near_ = !isNone(R) && R < thr;
      if (near_) A.saw = true;
      A.farN = near_ ? 0 : A.farN + 1;
      if (A.saw && A.farN >= 3 && isNone(A.passEnd)) A.passEnd = odo;
      if (!isNone(A.passEnd) && odo - A.passEnd >= T.pass_clear) {
        turn(-HALF_PI_F, M_AV_RET, false);
        return;
      }
      if (odo - mark > 1.5f) {
        turn(-HALF_PI_F, M_AV_RET, false);
        return;
      }
      drive(T.v_side, NONE, false, o);
      return;
    }
    if (st == M_AV_RET) {
      if (odo - mark >= A.lat - T.ret_short - T.stop_d || (!isNone(F) && F < T.av_front_stop)) {
        A.ret = odo - mark;
        turn(HALF_PI_F, M_AV_DONE, false);
        return;
      }
      drive(T.v_side, NONE, false, o);
      return;
    }
    if (st == M_AV_DONE) {
      if (T.av_rel) {  // 멈춰서 오른쪽을 dec_n 번 재고 중앙값
        if (A.rsN < 16) A.rs[A.rsN++] = R;
        if (A.rsN < T.dec_n) return;
        float okv[16];
        int n = 0;
        for (int i = 0; i < A.rsN; i++)
          if (!isNone(A.rs[i])) okv[n++] = A.rs[i];
        R = n * 2 > A.rsN ? median(okv, n) : NONE;
      }
      ev(tNow, QC_F("AVOID_DONE"), A.lat);
      float rs = T.ret_short;
      bool sure = false;
      // 상대 판정: 피하기 전 벽 거리 + (옆으로 간 − 돌아온) 보다 7.5 cm 넘게 멀면 문 홈
      if (T.av_rel && !isNone(A.r0) && !isNone(A.ret)) {
        float ex = A.r0 + A.lat - A.ret;
        rs = 0;
        side = (isNone(R) || R >= T.recess_max) ? S_OPEN : (R - ex >= 0.075f ? S_RECESS : S_WALL);
        cand = S_NONE;
        candN = 0;
        sure = side == S_RECESS;
      } else {
        side = (!isNone(R) && R >= T.wall_near + rs && R < T.recess_max + rs)
                   ? S_RECESS
                   : ((!isNone(R) && R < T.wall_near + rs) ? S_WALL : S_OPEN);
        cand = S_NONE;
        candN = 0;
      }
      rRef = R;
      if (side == S_RECESS && (sure || R >= T.recess_sure || rs > 0)) {
        doorS0 = odo - T.door_stop_after;
        doorN++;
        doorDone = true;
        ev(tNow, QC_F("DOOR"), doorN);
        go(M_DOOR_GO);
      } else
        go(M_FOLLOW);
    }
  }
};

}  // namespace qc

// ======================================================================
// 11. 모드 FSM
// ======================================================================
// 모드 FSM (로봇 전체) + 앱 명령 해석 + 상태 줄
//
//   상태          동작                                      전이 조건                         다음 상태
//   MODE_IDLE     정지 (바퀴 브레이크)                      앱 M,M                            MODE_MANUAL
//                                                           앱 M,C                            MODE_COURSE
//   MODE_MANUAL   조이스틱 D 명령대로 바퀴 / 4족 보행        D 명령이 0.5 s 끊김               (정지, 모드 그대로)
//                                                           리밋 스위치 눌림 + 전진 중         턱 넘기 (fsm_climb.h)
//   MODE_COURSE   15 Hz 마다 코스 FSM (fsm_course.h)        코스 FSM 이 M_STEP                 턱 넘기 -> 끝나면 코스로
//   모든 모드     앱 M,I                                    -> MODE_IDLE
//                 앱 E (긴급 정지)                           바퀴 0, 턱 넘기 중단, 정지
//
//   이동 방식 (바퀴 ↔ 4족) 바꾸기는 Xfer 상태로 천천히: X_STOP (걸음 멈춤) -> X_TO_RIDE / X_TO_WALK (자세 옮김)
//   주기: imuStep() 200 Hz, tick50() 50 Hz (다리 / 턱 넘기 / 걷기 -> 관절 / 바퀴), tick15() 15 Hz (코스 판단)

namespace qc {

enum Mode : uint8_t { MODE_IDLE, MODE_MANUAL, MODE_COURSE };
inline const char *modeName(Mode m) {
  static const char n[][7] QC_PROGMEM = {"IDLE", "MANUAL", "COURSE"};
  return pstr(n[m]);
}
// X_WK_IN: 수동 걷기 시작 = 조립 GUI wk on 과 같은 표 자세로 천천히
enum Xfer : uint8_t { X_NONE, X_STOP, X_TO_RIDE, X_RIDE_TOP, X_TO_WALK, X_WK_IN };
constexpr float APP_STRIDE = 0.5f;  // 앱 수동 걷기 보폭 = 조립 GUI 기본 50 %
constexpr float COURSE_STRIDE = 0.5f;
constexpr float COURSE_CORNER_ADD = 0.06f;
constexpr float WK_IN_RATE = 1.5708f;  // 걷기 자세로 옮기는 관절 속도 rad/s
inline const char *xferName(Xfer x) {
  static const char n[][9] QC_PROGMEM = {"-", "STOP", "TO_RIDE", "RIDE_TOP", "TO_WALK"};
  return pstr(n[x]);
}

struct Settings {  // 앱이 바꾸는 값 (펌웨어가 플래시에 저장)
  float gasAlarm = 150.0f;  // 가스 경보 문턱
  float dRef = 0.19f, vFwd = 0.65f;  // 벽 거리 [m], 직진 PWM
  bool wallLeft = false;  // 코스: 왼쪽 벽 따라가기 (C,L,1)
  // 코스 파라미터 (앱 C,<키>,값)
  // D 문 깊이, O 열린 곳, F 문 확인 거리, P 문 지나 멈춤, T 문 대기 (0.1 s), B 장애물 감지
  // K 턱 감지 후 후진, U 피하기 전 후진, E 옆으로 비킨 뒤 더 가기, X 장애물 지나 더 가기
  // N 좁은 길 판단 폭, W 좁은 길 맞은편 벽 거리, J 대각 최소 거리, Y 좌우 기울기 보정 (0.1°)
  // 단위는 따로 없으면 mm
  int16_t par[14] = {50, 550, 80, 300, 40, 400, 20, 0, 220, 280, 800, 90, 130, 110};
  bool walk = false;  // 이동 방식: 걷기
  float bodyH = RIDE_H;  // 수동 바퀴 몸 높이 [m]
  float walkH = WK_H;  // 수동 걷는 높이 [m]
  bool level = false;  // 바퀴 주행 수평 유지 (IMU)
};

// 코스 파라미터 (Cfg::par) 앱 키, 범위
constexpr int NPAR = 14;
constexpr char PAR_KEYS[] = "DOFPTBKUEXNWJY";
constexpr int16_t PAR_LO[NPAR] = {20, 250, 0, 0, 5, 150, 0, 0, 100, 100, 0, 50, 0, -200},
                  PAR_HI[NPAR] = {200, 2000, 400, 800, 300, 1000, 60, 400, 500, 600, 1500, 200, 250, 200};
struct Robot {
  Ahrs imu;
  Legs legs;
  Climber climber;
  Walk wk;
  Mission ms;
  Settings cfg;
  Mode mode = MODE_IDLE;
  bool walk = false, climbing = false;
  Xfer xfer = X_NONE;
  float xferT = 0;
  bool xferClimb = false;
  // 메가: 턱 넘기를 밖 (리깅 표 재생) 이 맡음 -> climber 멈춤, 바퀴 = extU (−1…1, 0 = 풀림)
  bool rigHold = false;
  float extU[2] = {0, 0};
  // 코스 시작 때 정한 따라갈 벽 (주행 중 바뀌지 않게)
  MTune walkT;
  float pitchF = 0, t = 0, yaw0 = 0, t0 = 0;
  bool courseLeft = false;
  uint8_t gasN = 0;
  bool gasOn = false;
  float qIn[8], inDur = 0;  // X_WK_IN 시작 관절각, 걸리는 시간
  float us[5] = {NONE, NONE, NONE, NONE, NONE}, ir[2] = {0, 0}, mq2 = 0;
  // coast: 세기 0 인 바퀴를 브레이크 대신 풀어 둠
  float q[8], uL = 0, uR = 0;
  bool lock = false, estop = false, coast = false;
  float manU[2] = {0, 0}, manT = -1;
  bool saveReq = false;
  bool manClimb = false;
  bool swArmed = true;  // swArmed: 리밋 스위치가 한 번 떼져야 다음 자동 턱

  // ---------- 시작 ----------
  void begin(bool walkStance) {
    legs.init(RIDE_H);
    climber.attach(&legs, &imu);
    wk.reset();
    walk = walkStance;
    xfer = X_NONE;
    climbing = false;
    imu.reset(walk ? 1.0f : 0.0f, walk ? 2.0f : 1.0f);
    if (walk)
      wk.joints(q);
    else
      legs.q(q);
  }
  // 미션이 다리를 쥐지 않은 동안 매 틱: 바퀴 다리 상태를 깨끗한 주행 자세로
  // 다리가 안 따라오는데 수평 유지가 기울기를 쌓으면 넘어갈 때 한쪽 다리만 끝까지 펴진 자세가 됨 (실기)
  void legsIdle() {
    if (walk || xfer != X_NONE || climbing) return;
    legs.init(cfg.bodyH);
    legs.k = cfg.level ? K_LEVEL : 0.0f;
    legs.q(q);
  }
  void abortClimb() {  // 턱 넘기 중간에 끊으면 든 다리는 내려 짚고 보통 다리 자세로
    if (climbing) {
      for (int i = 0; i < 4; i++)
        if (legs.sw[i]) legs.join(i);
      legs.climbMode(false);
      legs.setY(0);
      legs.hLowTgt = cfg.bodyH;
    }
    climbing = false;
    manClimb = false;
  }
  void walkHeight() { wk.setHeight(mode == MODE_COURSE ? WK_H : cfg.walkH); }
  float relYaw() const { return wrapf(imu.yaw - yaw0); }
  void startCourse(float tNow) {  // 앱 '코스 시작': 지금 방향 = 0, 미션 처음부터
    MTune T;
    if (walk) {
      T.walkPreset();
      T.corner_fwd += COURSE_CORNER_ADD;
    }
    T.mq2_alarm = cfg.gasAlarm;
    T.d_ref = cfg.dRef;
    T.v_fwd = cfg.vFwd;
    T.jump = cfg.par[0] * 1e-3f;
    T.recess_max = cfg.par[1] * 1e-3f;
    T.door_confirm = cfg.par[2] * 1e-3f;
    T.door_stop_after = cfg.par[3] * 1e-3f;
    T.door_dwell = cfg.par[4] * 0.1f;
    T.obst_see = cfg.par[5] * 1e-3f;
    if (cfg.par[7] > 0) T.backup_to = cfg.par[7] * 1e-3f;  // 0 = 기본
    T.side_clear = cfg.par[8] * 1e-3f;
    T.pass_clear = cfg.par[9] * 1e-3f;
    T.sq_w = cfg.par[10] * 1e-3f;
    T.sq_d = cfg.par[11] * 1e-3f;
    T.diag_near = cfg.par[12] * 1e-3f;
    ms.reset(T);
    ms.tSt = tNow - t0;
    walkT = T;
    yaw0 = imu.yaw;
    mode = MODE_COURSE;
    climbing = false;
    estop = false;
    courseLeft = cfg.wallLeft;
  }
  void setWalkNow(bool on) {  // 앉은 자세에서 바로 바꿈
    cfg.walk = on;
    walk = on;
    xfer = X_NONE;
    climbing = false;
    if (on) {
      wk.reset();
      walkHeight();
      wk.joints(q);
    } else {
      legs.init(cfg.bodyH);
      legs.k = cfg.level ? K_LEVEL : 0.0f;
      legs.q(q);
    }
  }
  void setWalk(bool on) {  // 이동 방식 바꾸기: 걷는 자세 ↔ 주행 자세
    if (on == walk && xfer == X_NONE) return;
    if (on) {
      float y[4];
      walkHeight();
      for (int i = 0; i < 4; i++) y[i] = wk.ymEffT(i);
      legs.climbMode(false);
      legs.setYs(y);
      legs.hLowTgt = wk.hT;
      xfer = X_TO_WALK;
      xferT = t;
      walk = true;
    } else {
      xfer = X_STOP;
      xferT = t;
      xferClimb = false;
    }
  }

  // ---------- 200 Hz: 자세 추정 ----------
  void imuStep(const float g[3], const float a[3], float dt) {
    bool still = (walk && xfer == X_NONE ? !wk.moving : (uL == 0 && uR == 0)) && !climbing;
    imu.update(g, a, dt, still);
  }

  // ---------- 50 Hz: 다리 ----------
  void tick50(float tNow, float dt) {
    t = tNow;
    pitchF += minf(1.0f, dt / 0.5f) * (imu.pitchDeg - pitchF);  // 걸음 흔들림 거른 피치 (판 끝 판단용)
    float qx[8];
    bool haveQx = false;
    // 수동: 명령 끊기면 정지
    if (mode == MODE_MANUAL && manT >= 0 && t - manT > 0.5f) {
      manU[0] = manU[1] = 0;
      manT = -1;
    }
    if (climbing && rigHold) {
      uL = extU[0];
      uR = extU[1];
    } else if (climbing) {
      climber.autoBackD = cfg.par[6] * 1e-3f;  // 앱 C,K (턱 감지 후 후진 mm)
      climber.step(t, dt, ir);
      uL = climber.u[0];
      uR = climber.u[1];
      if (climber.done() && manClimb) {
        out.put(QC_F("CLIMB,%s,%s,%.1f,%d"), climber.st == C_DONE ? "OK" : "FAIL",
                climber.why ? climber.why : "-", t - climber.tStart,
                (int)lroundf(climber.failVal * 1000));  // 끝 = 실패 판정 값 mm
        climbing = false;
        manClimb = false;
        uL = uR = 0;
        manU[0] = manU[1] = 0;
      } else if (climber.done()) {
        ms.climbDone(t - t0, climber.st == C_DONE, climber.odo, climber.why);
        if (walk && ms.onStep) {  // 판 위, 판 끝은 바퀴로
          legs.climbMode(false);
          walkT = ms.T;
          ms.T.v_top = NONE;
          xfer = X_RIDE_TOP;
          xferT = t;
        } else if (walk) {
          float y[4];
          walkHeight();
          for (int i = 0; i < 4; i++) y[i] = wk.ymEffT(i);
          legs.setYs(y);
          legs.hLowTgt = wk.hT;
          legs.climbMode(false);
          xfer = X_TO_WALK;
          xferT = t;
        }
        climbing = false;
        uL = uR = 0;
      }
    } else if (xfer == X_STOP) {  // 걸음 멈춤 -> 발 그대로 다리 자세로 -> 주행 자세 (바퀴 풂)
      wk.command(0, 0);
      wk.step(dt, qx);
      haveQx = true;
      float smax = 0;
      for (int i = 0; i < 4; i++) smax = maxf(smax, fabsf(wk.s[i]));
      if (!wk.moving && smax < 0.02f) {
        float y[4], L[4];
        wk.stanceFeet(y, L);
        legs.init(wk.h);
        legs.setLegs(y, L);
        legs.setY(0);
        legs.hLowTgt = RIDE_H;
        xfer = X_TO_RIDE;
        xferT = t;
      }
    } else if (xfer == X_RIDE_TOP) {
      legs.sense(imu.up);
      legs.update(dt);
      if (!ms.onStep || ms.st == M_ALERT || ms.st == M_END) {
        ms.T = walkT;
        float y[4];
        walkHeight();
        for (int i = 0; i < 4; i++) y[i] = wk.ymEffT(i);
        legs.setYs(y);
        legs.hLowTgt = wk.hT;
        uL = uR = 0;
        xfer = X_TO_WALK;
        xferT = t;
      }
    } else if (xfer == X_TO_RIDE || xfer == X_TO_WALK) {
      legs.sense(imu.up);
      legs.update(dt);
      if (legs.settled() && t - xferT > 0.5f) {
        if (xfer == X_TO_RIDE) {
          if (xferClimb) {
            climber.start(t);
            climbing = true;
          }  // 코스 걷기 중 턱
          else
            walk = false;  // 수동: 바퀴로
          xfer = X_NONE;
        } else if (mode == MODE_MANUAL) {  // 수동: GUI wk on 처럼 표 걷기 자세 (발 오차 안 물려받음)
          wk.reset();
          float qt[8], mx = 0;
          wk.joints(qt);
          for (int k = 0; k < 8; k++) {
            qIn[k] = q[k];
            mx = maxf(mx, fabsf(qt[k] - q[k]));
          }
          inDur = maxf(0.2f, mx / WK_IN_RATE);
          xfer = X_WK_IN;
          xferT = t;
          walk = true;
        } else {
          wk.setStance(legs.y, legs.L);
          walk = true;
          xfer = X_NONE;
        }
        xferClimb = false;
      }
    } else if (xfer == X_WK_IN) {
      float a = minf(1.0f, (t - xferT) / inDur), qt[8];
      wk.joints(qt);
      for (int k = 0; k < 8; k++) qx[k] = qIn[k] + a * (qt[k] - qIn[k]);
      haveQx = true;
      uL = uR = 0;
      if (a >= 1.0f) xfer = X_NONE;
    } else if (!walk) {
      if (mode == MODE_MANUAL || mode == MODE_IDLE) legs.hLowTgt = cfg.bodyH;
      legs.k = cfg.level ? K_LEVEL : 0.0f;  // 바퀴 주행 수평 유지 켬/끔
      legs.sense(imu.up);
      legs.update(dt);
      if (mode == MODE_MANUAL) {
        uL = manU[0];
        uR = manU[1];
      } else if (mode == MODE_IDLE)
        uL = uR = 0;
    }
    walkHeight();
    // 관절 출력
    if (haveQx)
      for (int i = 0; i < 8; i++) q[i] = qx[i];
    else if (walk && !climbing && xfer == X_NONE) {
      // GUI wk 와 같은 꼴
      if (mode == MODE_MANUAL)
        wk.command(manU[0] * WK_U_FULL * APP_STRIDE, manU[1] * WK_U_FULL * APP_STRIDE);
      else if (mode == MODE_COURSE)
        wk.command(uL * COURSE_STRIDE, uR * COURSE_STRIDE);
      else
        wk.command(0, 0);
      wk.level(imu.up, dt);
      wk.step(dt, q);
    } else
      legs.q(q);
    if (estop) uL = uR = 0;
    coast = climbing && (rigHold || climber.coast()) && !estop;
    lock = (walk && !climbing && (xfer == X_NONE || xfer == X_STOP || xfer == X_WK_IN));
  }
  // 바퀴 PWM
  float wheelL() const { return (walk && !climbing && xfer != X_RIDE_TOP) ? 0 : uL; }
  float wheelR() const { return (walk && !climbing && xfer != X_RIDE_TOP) ? 0 : uR; }

  // ---------- 15 Hz: 판단 ----------
  void tick15(float tNow, float dt) {
    t = tNow;
    // 가스 경보는 로봇이 판단 (코스는 미션이 따로): 문턱 넘은 채 0.2 s, 80 % 아래로 내려가면 다시
    if (mode != MODE_COURSE) {
      if (mq2 > cfg.gasAlarm) {
        if (gasN < 3) gasN++;
        if (gasN == 3 && !gasOn) {
          gasOn = true;
          out.put(QC_F("GAS_ALERT,t=%.1f,door=0,gas=%.0f,mode=%s"), t, mq2, modeName(mode));
        }
      } else {
        gasN = 0;
        if (mq2 < 0.8f * cfg.gasAlarm) gasOn = false;
      }
    }
    if (!imu.calibrated() || estop) return;
    float tr = t - t0;
    // 자동 턱 (수동): 리밋 스위치 (한쪽만 눌려도) + 앞 초음파가 높은 벽을 안 봄 = 빔 아래 낮은 턱
    if (maxf(ir[0], ir[1]) < 0.5f) swArmed = true;
    const bool fClear = isNone(us[0]) || us[0] > 0.20f;
    if (mode == MODE_MANUAL && !walk && !climbing && xfer == X_NONE && swArmed && fClear &&
        maxf(ir[0], ir[1]) > 0.5f && manU[0] > 0.1f && manU[1] > 0.1f) {
      swArmed = false;
      climber.start(t);
      climbing = true;
      manClimb = true;
      manU[0] = manU[1] = 0;
      uL = uR = 0;
      out.put(QC_F("CLIMB_AUTO,t=%.1f,mode=MANUAL"), tr);
      return;
    }
    if (mode == MODE_COURSE && !climbing && (xfer == X_NONE || xfer == X_RIDE_TOP)) {
      bool wk_ = walk && xfer == X_NONE;
      float irc[2] = {ir[0], ir[1]};
      if (wk_)
        for (int i = 0; i < 2; i++)
          if (!wk.irOk(i)) irc[i] = 0;
      float v = NONE, w;
      if (wk_) wk.velocity(v, w);
      const bool m = courseLeft;  // 왼쪽 벽: 거울
      if (m) {
        float x = irc[0];
        irc[0] = irc[1];
        irc[1] = x;
      }
      ms.step(tr, dt, us[0], us[m ? 2 : 1], us[m ? 1 : 2], us[m ? 4 : 3], us[m ? 3 : 4],
              m ? -relYaw() : relYaw(), irc, mq2, imu.tiltDeg, xfer == X_RIDE_TOP ? imu.pitchDeg : pitchF, v);
      uL = ms.u[m ? 1 : 0];
      uR = ms.u[m ? 0 : 1];
      if (ms.st == M_STEP) {
        if (walk) {
          xfer = X_STOP;
          xferT = t;
          xferClimb = true;
        }  // 걷기 미션도 턱은 바퀴 섞어서
        else {
          climber.start(t);
          climbing = true;
        }
        uL = uR = 0;
      }
    }
    if (estop) uL = uR = 0;
  }

  // ---------- 앱 명령 (한 줄, 블루투스 프로토콜) ----------
  static int num(const char *&p) {
    if (*p == ',') p++;
    bool neg = *p == '-';
    if (neg) p++;
    int v = 0;
    while (*p >= '0' && *p <= '9') v = v * 10 + (*p++ - '0');
    return neg ? -v : v;
  }
  // 반환: 코어가 처리했으면 true
  bool cmd(const char *p) {
    char c = *p++;
    switch (c) {
      case 'M': {  // M,C 코스 / M,M 수동 / M,I 대기
        char k = p[0] == ',' ? p[1] : p[0];
        manU[0] = manU[1] = 0;
        abortClimb();
        estop = false;
        if (k == 'C')
          startCourse(t);
        else if (k == 'M')
          mode = MODE_MANUAL;
        else
          mode = MODE_IDLE;
        if (mode != MODE_COURSE) {
          uL = uR = 0;
        }
        out.put(QC_F("ACK,M,%s"), modeName(mode));
        return true;
      }
      // 걷기 1 / 바퀴 0
      case 'W': {
        bool on = num(p) != 0;
        cfg.walk = on;
        setWalk(on);
        out.put(QC_F("ACK,W,%d"), on);
        return true;
      }
      case 'D': {  // D,F,60 수동: F B L R S, D,A,왼%,오% 조이스틱
        char d = p[0] == ',' ? p[1] : p[0];
        p += (p[0] == ',' ? 2 : 1);
        float v = num(p) * 0.01f;
        // D,A,왼%,오% 조이스틱
        if (d == 'A') {
          manU[0] = clampf(v, -1, 1);
          manU[1] = clampf(num(p) * 0.01f, -1, 1);
          manT = t;
          return true;
        }
        manU[0] = d == 'F' ? v : d == 'B' ? -v : d == 'L' ? -v : d == 'R' ? v : 0;
        manU[1] = d == 'F' ? v : d == 'B' ? -v : d == 'L' ? v : d == 'R' ? -v : 0;
        manT = t;
        return true;
      }
      // 걷는 높이 mm
      case 'G': {
        cfg.walkH = clampWalkH(num(p) * 0.001f);
        out.put(QC_F("ACK,G,%d"), (int)lroundf(cfg.walkH * 1000));
        return true;
      }
      // 바퀴 주행 수평 유지 1/0
      case 'L': {
        cfg.level = num(p) != 0;
        out.put(QC_F("ACK,L,%d"), cfg.level);
        return true;
      }
      // K,80 수동 턱 넘기 (턱 높이 mm): 수동, 바퀴, 서 있을 때, 앞바퀴를 턱 앞에 대 놓고
      case 'K': {
        int mm = num(p);
        if (mode != MODE_MANUAL || walk || xfer != X_NONE || climbing || estop) {
          out.put(QC_F("ERR,climb (수동 바퀴 모드에서만)"));
          return true;
        }
        climber.startManual(t);
        climbing = true;
        manClimb = true;
        manU[0] = manU[1] = 0;
        out.put(QC_F("ACK,K,%d"), mm);
        return true;
      }
      case 'H': {
        cfg.bodyH = clampf(num(p) * 0.001f, RIDE_H, H_CLIMB);
        out.put(QC_F("ACK,H,%d"), (int)lroundf(cfg.bodyH * 1000));
        return true;
      }
      // C,G,150 가스 문턱 / C,R,190 벽 거리 mm / C,V,65 직진 % / C,L,1 왼쪽 벽 / C,A 설정 보내기
      case 'C': {
        char k = p[0] == ',' ? p[1] : p[0];
        p += (p[0] == ',' ? 2 : 1);
        if (k == 'S') return false;  // 저장은 펌웨어
        if (k == 'A') {
          sendCfg();
          return true;
        }
        int v = num(p);
        if (k == 'G')
          cfg.gasAlarm = (float)v;
        else if (k == 'R')
          cfg.dRef = v * 0.001f;
        else if (k == 'V')
          cfg.vFwd = v * 0.01f;
        else if (k == 'L')
          cfg.wallLeft = v != 0;  // 코스 따라갈 벽: 1 왼쪽 / 0 오른쪽 (다음 코스 시작부터)
        else if (const char *pk = strchr(PAR_KEYS, k)) {  // 코스 파라미터 D O F P T B (다음 코스 시작부터)
          int i = pk - PAR_KEYS;
          v = v < PAR_LO[i] ? PAR_LO[i] : (v > PAR_HI[i] ? PAR_HI[i] : v);
          cfg.par[i] = (int16_t)v;
        }
        if (mode == MODE_COURSE) {
          ms.T.mq2_alarm = cfg.gasAlarm;
          ms.T.d_ref = cfg.dRef;
          ms.T.v_fwd = cfg.vFwd;
        }
        out.put(QC_F("ACK,C,%c,%d"), k, v);
        return true;
      }
      // IMU 보정 (가만히, 수평에서 1 s)
      case 'Z': {
        imu.reset(0.0f, 1.0f);
        imu.t = 0;
        t0 = t;
        out.put(QC_F("ACK,Z"));
        return true;
      }
      case 'P': {
        out.put(QC_F("PONG,%d"), num(p));
        return true;
      }
      case 'R': {  // 가스 경보 확인: 코스가 멈춘 자리에서 이어감
        bool ok = mode == MODE_COURSE ? ms.resume() : false;
        out.put(QC_F("ACK,R,%d"), ok);
        return true;
      }  // 블루투스 왕복, 손실 확인
      case 'E': {
        mode = MODE_IDLE;
        estop = true;
        abortClimb();
        manU[0] = manU[1] = 0;
        uL = uR = 0;
        out.put(QC_F("ACK,E"));
        return true;
      }
      case 'S':
        status();
        return true;
      default:
        return false;
    }
  }
  void sendCfg() {
    out.put(QC_F("CFG,gas=%.0f,dref=%d,v=%d,walk=%d,h=%d,wh=%d,lv=%d,side=%c"), cfg.gasAlarm,
            (int)lroundf(cfg.dRef * 1000), (int)lroundf(cfg.vFwd * 100), cfg.walk,
            (int)lroundf(cfg.bodyH * 1000), (int)lroundf(cfg.walkH * 1000), cfg.level,
            cfg.wallLeft ? 'L' : 'R');
    out.put(QC_F("CFG2,dj=%d,op=%d,dc=%d,dp=%d,dw=%d,ob=%d,bk=%d"), cfg.par[0], cfg.par[1], cfg.par[2],
            cfg.par[3], cfg.par[4], cfg.par[5], cfg.par[6]);
    // 80 자 넘지 않게 나눔
    out.put(QC_F("CFG3,bu=%d,sc=%d,pc=%d,nw=%d,nd=%d,dg=%d,rt=%d"), cfg.par[7], cfg.par[8], cfg.par[9],
            cfg.par[10], cfg.par[11], cfg.par[12], cfg.par[13]);
  }
  const char *stateName() const {
    if (climbing) return cName(climber.st);
    if (mode == MODE_COURSE)
      return climbing ? cName(climber.st) : (xfer != X_NONE ? xferName(xfer) : mName(ms.st));

    return xfer != X_NONE ? xferName(xfer) : "-";
  }
  void status() {
    out.put(QC_F("ST,t=%.1f,mode=%s,walk=%d,state=%s,climb=%s,door=%d,gas=%.0f"), t, modeName(mode), walk,
            stateName(), climbing ? cName(climber.st) : "-", ms.doorN, mq2);
  }
  // 5 Hz 상태 줄: T,시간×10,모드,걷기,상태,문,방향°,앞cm,오른cm,IR×100,가스,몸높이mm,기울기°×10
  // ,앞왼cm,앞오른cm,왼cm,IR왼×100,IR오×100,피치°×10 (코 들림 +),롤°×10 (오른쪽 내려감 +),바퀴왼×100,바퀴오×100
  void telemetry(char *buf, int n) const {
    auto cm = [](float v) { return isNone(v) ? -1 : (int)lroundf(v * 100); };
    float rollDeg = asinf(clampf(-imu.up[0], -1, 1)) / DEG;
    fmt(buf, n, QC_F("T,%ld,%s,%d,%s,%d,%d,%d,%d,%d,%.0f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d"), lroundf(t * 10),
        modeName(mode), walk, stateName(), ms.doorN, (int)lroundf(relYaw() / DEG), cm(us[0]), cm(us[4]),
        (int)lroundf(maxf(ir[0], ir[1]) * 100), mq2,
        (int)lroundf((walk && xfer == X_NONE && !climbing ? wk.h : legs.hLow) * 1000),
        (int)lroundf(imu.tiltDeg * 10), cm(us[1]), cm(us[2]), cm(us[3]), (int)lroundf(ir[0] * 100),
        (int)lroundf(ir[1] * 100), (int)lroundf(imu.pitchDeg * 10), (int)lroundf(rollDeg * 10),
        (int)lroundf(wheelL() * 100), (int)lroundf(wheelR() * 100));
  }
};

}  // namespace qc

// ======================================================================
// 12. 턱 넘기 관절 각도 표
// ======================================================================
// 턱 넘기 관절 각도 표 24 단계 (손으로 관절마다 각도를 재서 rig_gui.py 로 저장한 것)
// 원본: rig_1219_0317_높이.json
// 각 = URDF 도구 각 ×10, ms = 이 단계로 가는 시간, wl wr = 바퀴 PWM −255…255 (0 = 풀림)
struct RigKey {
  int16_t q[8];
  uint16_t ms;
  int16_t wl, wr;
};
const RigKey RIG_CLIMB[] PROGMEM = {
    {{369, -737, -369, 737, 369, -737, -369, 737}, 500, 0, 0},  // 1 시작 160
    {{10, -225, -10, 225, 153, -304, -153, 304}, 1000, 0, 0},  // 2 몸 193 앞발 35 뒷발 0
    {{626, -1252, -82, 281, 152, -304, -152, 304}, 1400, 0, 0},  // 3 앞왼 접어 올림 (천천히, 무릎 125°)
    {{236, -1134, -82, 281, 152, -304, -152, 304}, 500, 0, 0},  // 4 앞왼 앞으로
    {{-59, -884, -82, 281, 152, -304, -152, 304}, 400, 0, 0},  // 5 앞왼 턱 위
    {{-62, -766, -82, 281, 152, -304, -152, 304}, 500, 0, 0},  // 6 앞왼 내려놓기
    {{-62, -766, -626, 1252, 152, -304, -152, 304}, 1400, 0, 0},  // 7 앞오른 접어 올림 (천천히, 무릎 125°)
    {{-62, -766, -236, 1134, 152, -304, -152, 304}, 500, 0, 0},  // 8 앞오른 앞으로
    {{-62, -766, 59, 884, 152, -304, -152, 304}, 400, 0, 0},  // 9 앞오른 턱 위
    {{-62, -766, 62, 766, 152, -304, -152, 304}, 500, 0, 0},  // 10 앞오른 내려놓기
    {{332, -1196, -332, 1196, 255, -216, -255, 216}, 1200, 130, 130},  // 11 전진 앞발 45 뒷발 뒤로
    {{332, -1196, -332, 1196, 255, -216, -255, 216}, 1200, 90, 90},  // 12 뒷바퀴 벽에 붙이기
    {{229, -1216, -229, 1216, 255, -216, -255, 216}, 800, 0, 0},  // 13 앞무릎 꿇기
    {{229, -1216, -229, 1216, 721, -989, -255, 216}, 1000, 0, 0},  // 14 뒷왼 벽 따라 올림
    {{229, -1216, -229, 1216, 798, -1192, -255, 216}, 400, 0, 0},  // 15 뒷왼 턱 위로
    {{229, -1216, -229, 1216, 616, -1233, -255, 216}, 500, 0, 0},  // 16 뒷왼 앞으로
    {{229, -1216, -229, 1216, 531, -1063, -255, 216}, 500, 0, 0},  // 17 뒷왼 내려놓기
    {{193, -1270, -193, 1270, 506, -1072, -255, 216},
     1200,
     0,
     0},  // 18 앞무릎 깊게 꿇고 뒷왼 길게 (몸 기울임)
    {{193, -1270, -193, 1270, 506, -1072, -900, 1105}, 1100, 0, 0},  // 19 뒷오른 들기
    {{193, -1270, -193, 1270, 506, -1072, -457, 1270}, 600, 0, 0},  // 20 뒷오른 앞으로
    {{193, -1270, -193, 1270, 506, -1072, -349, 878}, 600, 0, 0},  // 21 뒷오른 턱 위 내려놓기
    {{229, -1216, -229, 1216, 513, -1026, -416, 1015}, 500, 0, 0},  // 22 뒷오른 내려놓기
    {{229, -1216, -229, 1216, 513, -1026, -416, 1015}, 1200, 75, 75},  // 23 전진
    {{506, -1012, -506, 1012, 506, -1012, -506, 1012}, 1200, 0, 0},  // 24 127 로
};
const uint8_t RIG_CLIMB_N = 24;

// ======================================================================
// 13. 제어 코어와 하드웨어 연결
// ======================================================================
// 제어 코어 (fsm_mode.h 의 qc::Robot) 와 실제 하드웨어 연결
//   블루투스 송신 큐, 앱 설정 저장 (EEPROM), 관절각 -> 서보 출력, 바퀴 PWM 출력
// ---------------------------------------------------------------- 미션 (블루투스 앱): mission_mega 의 제어 코어 qc::Robot 을 USB 조립 도구와 같이 돌림
// 블루투스 (HC-06) = 앱 프로토콜, 상태 줄 T 5 Hz + 관절각 J 5 Hz
// 서보 주인은 하나: USB 로 서보, 바퀴를 움직이는 명령이 오면 도구, rise 나 앱 주행이 오면 미션
// rise, sit 은 루프 안에서 20 ms 씩
qc::Robot robot;
void wkLevel(float dt) {
  wk.level(robot.imu.up, dt);
}
// 블루투스 9600 bps 는 한 글자 1 ms -> 큐에 넣고 송신 버퍼 비는 만큼만
template <int N>
struct TxQ {
  char b[N];
  uint16_t h = 0, t = 0;
  uint16_t drop = 0;
  uint16_t room() const { return (uint16_t)((t + N - h - 1) % N); }
  void line(const char *s) {
    uint16_t n = strlen(s) + 1;
    if (n > room()) {
      drop++;
      return;
    }
    while (*s) {
      b[h] = *s++;
      h = (h + 1) % N;
    }
    b[h] = '\n';
    h = (h + 1) % N;
  }
  void pump(HardwareSerial &p) {
    int k = p.availableForWrite();
    while (k-- > 0 && t != h) {
      p.write(b[t]);
      t = (t + 1) % N;
    }
  }
};
TxQ<320> btQ;
void btSay(const char *s) {
  btQ.line(s);
}

// 미션 설정 저장: EEPROM 128 번지부터 (조립 도구는 0–55)
// 0x5A = 좌우 기울기 보정 par[13] 까지, 0x59 = 대각 최소 거리 par[12] 까지, 0x58 = 피하기 파라미터 par[11] 까지, 0x57 = 턱 감지 후 후진 par[6] 까지, 0x56 = 코스 파라미터 6 개, 0x55 = 코스 따라갈 벽 side (1 왼쪽), 0x54 = 미로 칸 폭 mz, 0x53 = 수평 유지 lv, 0x52 = wh 까지, 0x51 = wh 없음
struct MsnSaved {
  uint8_t magic;
  float gas, dref, vfwd, h;
  uint8_t walk;
  float wh;
  uint8_t lv;
  float reserved;
  uint8_t side;
  int16_t par[qc::NPAR];
};
void msnLoadCfg() {
  MsnSaved s;
  EEPROM.get(128, s);
  if (s.magic < 0x51 || s.magic > 0x5A) return;
  robot.cfg.gasAlarm = s.gas;
  robot.cfg.dRef = s.dref;
  robot.cfg.vFwd = s.vfwd;
  robot.cfg.bodyH = s.h;
  if (s.magic >= 0x52 && s.wh == s.wh) robot.cfg.walkH = qc::clampWalkH(s.wh);
  if (s.magic >= 0x53) robot.cfg.level = s.lv != 0;
  if (s.magic >= 0x55) robot.cfg.wallLeft = s.side == 1;
  if (s.magic >= 0x56)
    for (int i = 0; i < (s.magic >= 0x5A   ? qc::NPAR
                         : s.magic >= 0x59 ? 13
                         : s.magic >= 0x58 ? 12
                         : s.magic >= 0x57 ? 7
                                           : 6);
         i++)
      robot.cfg.par[i] = (int16_t)qc::clampf(s.par[i], qc::PAR_LO[i], qc::PAR_HI[i]);
}
void msnSaveCfg() {
  MsnSaved s{0x5A,
             robot.cfg.gasAlarm,
             robot.cfg.dRef,
             robot.cfg.vFwd,
             robot.cfg.bodyH,
             (uint8_t)robot.cfg.walk,
             robot.cfg.walkH,
             (uint8_t)robot.cfg.level,
             0.0f,
             (uint8_t)robot.cfg.wallLeft,
             {}};
  for (int i = 0; i < qc::NPAR; i++) s.par[i] = robot.cfg.par[i];
  EEPROM.put(128, s);
}

// 다리: 펌웨어 관절각 q [rad] (네 다리 같은 규약) ↔ 도구 URDF 각 allq [deg] = 좌우 × q
const float QH_REST = -49.5f, QK_REST = 151.0f;
const float RAMP_S = 2.0f, SIT_H = 0.090f;
// R_SWAP = 4족 ↔ 바퀴: 앉기 1.5 s -> 바꾸기 -> 일어나기 2 s (그 모드 서 있는 자세)
enum { R_NONE, R_UP, R_SIT, R_TAKE, R_SWAP };
bool msnOn = false;
uint8_t ramp = R_NONE;
bool swapTo = false, swapped = false;
const float SWAP_SIT = 1.5f;
float msnT = 0, rampT0 = 0, qFrom[8], qOut[8];
int16_t wLast[2] = {-9999, -9999};
// 턱 넘기 리깅 표, GUI 조립 명령 (q, g, a) 은 그대로
void rollTrim(float q[8], float sgn) {
  float t = sgn * tanf(robot.cfg.par[qc::NPAR - 1] * 0.1f * qc::DEG);
  if (t == 0) return;
  for (int l = 0; l < 4; l++) {
    float qh = q[2 * l], qk = q[2 * l + 1], d = 2 * qc::L_LINK * cosf(qk / 2), ph = qh + qk / 2;
    qc::ik(d * sinf(ph), -d * cosf(ph) + qc::PX[l] * t, q[2 * l], q[2 * l + 1]);
  }
}
void qToTool(const float q0[8]) {
  float q[8];
  for (int k = 0; k < 8; k++) q[k] = q0[k];
  rollTrim(q, 1);
  for (int k = 0; k < 8; k++) {
    float d = WK_SIDE[k / 2] * q[k] * 57.29578f;
    clampDeg(k, d);
    allq[k] = d;
    chUs(chn[k], usOf(k, d));
  }
  if (sel >= 0) cur = allq[sel];
}
void poseH(float q[8], float h) {
  float qk = 2 * acosf(h / 0.2f);
  for (int l = 0; l < 4; l++) {
    q[2 * l] = -qk / 2;
    q[2 * l + 1] = qk;
  }
}
void pose90(float q[8]) {
  poseH(q, SIT_H);
}
int legsState() {  // 1 = 미션이 세움, 2 = 도구가 8 개 다 쥠, 0 = 힘 빠진 관절 있음
  if (msnOn && ramp == R_NONE) return 1;
  if (ramp != R_NONE) return 3;  // 3 = 일어나는, 앉는 중
  for (int k = 0; k < 8; k++)
    if (isnan(allq[k])) return 0;
  return 2;
}
void sayLegs() {
  char l[10];
  snprintf(l, sizeof l, "LEGS,%d", legsState());
  btSay(l);
}
void reportQ() {
  Serial.print(F("@Q"));
  for (int k = 0; k < 8; k++) {
    Serial.print(',');
    if (isnan(allq[k]))
      Serial.print(F("nan"));
    else
      Serial.print(allq[k], 1);
  }
  Serial.println();
}
void wheelsMsn(float uL, float uR, bool lock,
               bool coast) {  // −1…1, 0 이나 잠금 = 브레이크, coast 면 0 = 풀림
  float u[2] = {uL, uR};
  for (int i = 0; i < 2; i++) {
    bool brake = lock || fabsf(u[i]) < 0.02f;
    if (brake && coast && !lock) {  // 턱 넘기 중 발 옮길 때 바퀴가 같이 돌게
      if (wLast[i] == 32767) continue;
      wLast[i] = 32767;
      pcaDuty(W_IN1[i], 0);
      pcaDuty(W_IN2[i], 0);
      pcaDuty(W_EN[i], 0);
      continue;
    }
    int16_t code = brake ? 0 : (int16_t)lroundf(qc::clampf(u[i], -1, 1) * 4095);
    if (code == wLast[i]) continue;
    wLast[i] = code;
    pcaDuty(W_IN1[i], (brake || code > 0) ? 4096 : 0);
    pcaDuty(W_IN2[i], (brake || code < 0) ? 4096 : 0);
    pcaDuty(W_EN[i], brake ? 4096 : (uint16_t)abs(code));
  }
}

// ======================================================================
// 14. 턱 넘기 FSM (각도 표 재생)
// ======================================================================
// 턱 넘기 관절 각도 표 재생 (턱 넘기 FSM 뒷부분)
//   fsm_climb.h 가 앞바퀴를 턱 면에 붙이고 C_SHIFT_B 가 되면 여기서 넘겨받습니다.
//   표 (climb_table.h) = 손으로 관절 각도를 하나씩 재서 만든 24 단계. 단계 사이 각은 시간으로 잇고, 관절마다 90°/s 로 따라갑니다.
//   단계 i 재생 -> 시간 다 됨 -> 단계 i+1 … 마지막 단계 -> 주행 자세 127 mm 로 맞추고 성공 (C_DONE)
//   50° 넘게 기울거나 (TIPPED) 긴급 정지 (ESTOP) 면 그 자리에서 실패 (C_FAIL)
// ---------------------------------------------------------------- 미션 자동 턱 넘기 = 리깅 표 재생
// 미션 턱 넘기가 다가감, 밀기로 앞바퀴를 턱 면에 붙이고 '무게 뒤로' 로 넘어가는 순간 이 표로 넘김 (climber 는 멈춤)
// 리깅 앱과 같게: 단계 사이 각을 시간으로 잇고, 관절마다 90°/s 로 따라감, 바퀴 = 표 세기 (0 = 풀림)
// 끝 = 다리 상태를 주행 127 mm 로 맞추고 climber 성공 -> 미션이 원래대로 이어감
bool rigOn = false, rigTool = false;
uint8_t rigI = 0;
float rigT0 = 0, rigLast = 0;
int16_t rigW[2] = {0, 0};
float (&rigQ0)[8] = qFrom, (&rigOut)[8] = qOut;
void rigBegin(float now, bool tool) {
  RigKey k;
  memcpy_P(&k, &RIG_CLIMB[0], sizeof k);
  for (int j = 0; j < 8; j++) rigQ0[j] = rigOut[j] = isnan(allq[j]) ? k.q[j] * 0.1f : allq[j];
  rigOn = true;
  rigTool = tool;
  rigI = 0;
  rigT0 = rigLast = now;
  rigW[0] = rigW[1] = 0;
  Serial.print(F("턱 넘기 리깅 시작 ("));
  Serial.print(RIG_CLIMB_N);
  Serial.println(tool ? F(" 단계, USB rig)") : F(" 단계, 미션)"));
}
bool rigStep(float now) {  // 관절 한 번 (50 Hz), 마지막 단계까지 갔으면 false
  float dt = qc::clampf(now - rigLast, 0, 0.1f);
  rigLast = now;
  RigKey k;
  memcpy_P(&k, &RIG_CLIMB[rigI], sizeof k);
  float T = qc::maxf(0.05f, k.ms * 0.001f), a = qc::clampf((now - rigT0) / T, 0, 1), mx = MOVE_DEG_PER_S * dt;
  for (int j = 0; j < 8; j++) {
    float tg = rigQ0[j] + a * (k.q[j] * 0.1f - rigQ0[j]);
    rigOut[j] += qc::clampf(tg - rigOut[j], -mx, mx);
    float d = rigOut[j];
    clampDeg(j, d);
    allq[j] = d;
    chUs(chn[j], usOf(j, d));
  }
  if (sel >= 0) cur = allq[sel];
  rigW[0] = k.wl;
  rigW[1] = k.wr;
  if (a >= 1) {
    if (rigI + 1 >= RIG_CLIMB_N) return false;
    for (int j = 0; j < 8; j++) rigQ0[j] = k.q[j] * 0.1f;
    rigI++;
    rigT0 = now;
  }
  return true;
}
void rigToolStop(const __FlashStringHelper *why) {
  if (!(rigOn && rigTool)) return;
  rigOn = rigTool = false;
  wheelsStop();
  Serial.print(F("턱 넘기 리깅 멈춤 ("));
  Serial.print(why);
  Serial.print(F(", "));
  Serial.print(rigI + 1);
  Serial.println(F(" 단계)"));
  reportQ();
}
unsigned long rigMs = 0;
void rigPoll() {  // USB rig: loop 에서 50 Hz
  if (!(rigOn && rigTool) || millis() - rigMs < 20) return;
  rigMs = millis();
  bool more = rigStep(rigMs * 0.001f);
  static int16_t w0 = 9999, w1 = 9999;
  if (rigW[0] != w0 || rigW[1] != w1) {
    w0 = rigW[0];
    w1 = rigW[1];
    wheelSet(0, w0);
    wheelSet(1, w1);
  }
  if (!more) {
    rigOn = rigTool = false;
    w0 = w1 = 9999;
    wheelsStop();
    Serial.println(F("턱 넘기 리깅 끝 (USB rig)"));
    reportQ();
  }
}
bool rigCmd(char *s) {
  if (!(s[0] == 'r' && s[1] == 'i' && s[2] == 'g' && (s[3] == ' ' || s[3] == 0))) return false;
  if (strstr(s, "stop")) {
    rigToolStop(F("rig stop"));
    return true;
  }
  rigBegin(millis() * 0.001f, true);
  rigMs = 0;
  return true;
}
void rigEnd(bool ok, const char *why) {  // 미션 쪽 끝
  rigOn = false;
  robot.rigHold = false;
  robot.extU[0] = robot.extU[1] = 0;
  if (ok) {
    float y[4] = {0, 0, 0, 0}, L[4] = {0.127f, 0.127f, 0.127f, 0.127f};
    robot.legs.init(0.127f);
    robot.legs.setLegs(y, L);
    robot.legs.climbMode(false);
    robot.legs.setY(0);
    robot.legs.hLowTgt = robot.cfg.bodyH;
    robot.climber.odo = 0.40f;
    robot.climber.why = nullptr;
    robot.climber.st = qc::C_DONE;
  } else {
    robot.climber.why = why;
    robot.climber.st = qc::C_FAIL;
    robot.uL = robot.uR = 0;
  }
  Serial.print(F("턱 넘기 리깅 "));
  Serial.println(ok ? F("끝 (성공, 미션)") : F("중단 (미션)"));
  char b[48];
  snprintf(b, sizeof b, "CLIMB_RIG,%s,%d", ok ? "OK" : why, rigI + 1);
  btSay(b);
}
bool rigTick() {  // 미션 50 Hz, 관절을 맡았으면 true
  if (rigOn && rigTool) return false;
  if (!rigOn) {
    if (!(robot.climbing && robot.climber.st == qc::C_SHIFT_B)) return false;
    rigBegin(msnT, false);
    robot.rigHold = true;
    btSay("CLIMB_RIG,start");
  }
  // 미션이 턱 넘기를 그만둠 (모드 바뀜 등)
  if (!robot.climbing) {
    rigOn = false;
    robot.rigHold = false;
    return false;
  }
  if (robot.estop) {
    rigEnd(false, "ESTOP");
    return true;
  }
  if (robot.imu.up[2] < 0.64f) {
    rigEnd(false, "TIPPED");
    return true;
  }
  bool more = rigStep(msnT);
  robot.extU[0] = rigW[0] / 255.0f;
  robot.extU[1] = rigW[1] / 255.0f;
  if (!more) rigEnd(true, nullptr);
  return true;
}

// ======================================================================
// 15. 자세 바꾸기 FSM
// ======================================================================
// 자세 바꾸기 FSM (일어나기 / 앉기 / 4족 ↔ 바퀴)
//
//   상태     동작                                         전이 조건                    다음 상태
//   R_NONE   (미션 자세 그대로)                           rise                         R_UP
//                                                         sit                          R_SIT
//                                                         W,1 / W,0 (이동 방식 바꾸기)  R_SWAP
//                                                         조립 도구 자세에서 주행 명령  R_TAKE
//   R_UP     누운 자세 -> 90 mm -> 160 mm (2 s)              2 s 지남                     R_NONE
//   R_SIT    지금 자세 -> 90 mm, 서보 신호 끊음 (2 s)        2 s 지남                     R_NONE
//   R_SWAP   90 mm 로 앉기 (1.5 s) -> 바꾸기 -> 일어나기 (2 s) 3.5 s 지남                  R_NONE
//   R_TAKE   조립 도구 자세 -> 미션 자세 (2 s)               2 s 지남                     R_NONE
//   긴급 정지 E 는 어느 상태든 그 자리에서 R_NONE
bool msnReady() {
  return msnOn && ramp == R_NONE;
}
// USB 도구가 서보, 바퀴를 잡음: 미션은 대기, 바퀴 멈춤, 관절은 지금 자세 그대로
void msnRelease() {
  rigToolStop(F("미션 놓음"));
  if (!rigTool) {
    rigOn = false;
    robot.rigHold = false;
  }
  if (!msnOn && ramp == R_NONE) return;
  msnOn = false;
  ramp = R_NONE;
  robot.cmd("M,I");
  wheelsStop();
  wLast[0] = wLast[1] = -9999;
  sayLegs();
}
void rampStart(uint8_t kind) {  // 지금 도구 자세 에서 출발
  for (int k = 0; k < 8; k++) {
    float rest = (k % 2 ? QK_REST : QH_REST) * qc::DEG;
    qFrom[k] = isnan(allq[k]) ? rest : WK_SIDE[k / 2] * allq[k] * qc::DEG;
  }
  rollTrim(qFrom, -1);  // 지금 서보 각 = 보정 들어간 값 -> 보정 빼고 출발 (출력에서 다시 들어감)
  for (int k = 0; k < 8; k++) qOut[k] = qFrom[k];
  wkOn = wkStop = false;
  if (whL || whR) wheelsStop();
  wLast[0] = wLast[1] = -9999;
  wheelsMsn(0, 0, true, false);  // 일어나기, 앉기, 넘어가는 동안 바퀴 브레이크
  msnOn = true;
  ramp = kind;
  rampT0 = msnT;
  sayLegs();
}
void msnRise() {
  robot.cmd("M,I");
  rampStart(R_UP);
  btSay("ACK,rise");
  Serial.println(F("RISE: 누운 → 90 mm → 160 mm, 2 초"));
}
void msnSit() {
  for (int k = 0; k < 8; k++)
    if (isnan(allq[k])) {
      btSay("ERR,sit,legs_off");
      Serial.println(F("SIT: 힘 빠진 관절이 있음 (지금 자세를 몰라서 안 함)"));
      return;
    }
  robot.cmd("M,I");
  rampStart(R_SIT);
  btSay("ACK,sit");
  Serial.println(F("SIT: 2 초에 90 mm 까지 앉고 다리 신호 끊음"));
}
void legsTick() {  // 50 Hz, robot.tick50 뒤
  if (!msnReady()) robot.legsIdle();  // 안 쥔 동안 수평 유지가 쌓이지 않게
  if (ramp == R_SWAP) {  // 앉고 -> 코어 이동 방식 바꾸고 -> 그 자세로 일어남
    float s = msnT - rampT0, tg[8], via[8];
    pose90(via);
    if (s < SWAP_SIT) {
      float a = s / SWAP_SIT;
      for (int k = 0; k < 8; k++) qOut[k] = qFrom[k] + a * (via[k] - qFrom[k]);
    } else {
      if (!swapped) {
        swapped = true;
        robot.setWalkNow(swapTo);
        Serial.println(swapTo ? F("SWAP: 앉음 → 4족") : F("SWAP: 앉음 → 바퀴"));
      }
      float a = qc::clampf((s - SWAP_SIT) / RAMP_S, 0, 1);
      for (int k = 0; k < 8; k++) tg[k] = robot.q[k];
      for (int k = 0; k < 8; k++) qOut[k] = via[k] + a * (tg[k] - via[k]);
      // msnOn 그대로 = 미션이 쥠
      if (a >= 1) {
        ramp = R_NONE;
        qToTool(qOut);
        reportQ();
        sayLegs();
        btSay(swapTo ? "ACK,W,1" : "ACK,W,0");
        return;
      }
    }
    qToTool(qOut);
    return;
  }
  if (ramp != R_NONE) {
    float a = qc::clampf((msnT - rampT0) / RAMP_S, 0, 1);
    float tg[8], via[8];
    pose90(via);
    if (ramp == R_SIT)
      for (int k = 0; k < 8; k++) tg[k] = via[k];
    else if (ramp == R_UP)
      poseH(tg, 0.160f);
    else
      for (int k = 0; k < 8; k++) tg[k] = robot.q[k];
    // 실기에서 잘 된 그대로: 90 mm 까지 0.66 s, 160 mm 까지 1.34 s
    bool twoStage = ramp == R_UP;
    for (int k = 0; k < 8; k++) {
      if (!twoStage)
        qOut[k] = qFrom[k] + a * (tg[k] - qFrom[k]);
      else if (a < 0.33f)
        qOut[k] = qFrom[k] + (a / 0.33f) * (via[k] - qFrom[k]);
      else
        qOut[k] = via[k] + ((a - 0.33f) / 0.67f) * (tg[k] - via[k]);
    }
    qToTool(qOut);
    if (a >= 1) {
      if (ramp == R_SIT) {
        for (int k = 0; k < 8; k++) {
          chOff(chn[k]);
          allq[k] = NAN;
        }
        cur = NAN;
        msnOn = false;
        Serial.println(F("SIT: 다리 신호 끊음"));
      }
      // 미션 코어에 안 넘김: 앱 주행을 시작할 때만 넘어감
      else if (ramp == R_UP) {
        msnOn = false;
        Serial.println(F("RISE: 160 mm 섬 (그 자세 그대로)"));
      } else
        Serial.println(F("미션 자세로 넘어감"));
      ramp = R_NONE;
      reportQ();
      sayLegs();
    }
    return;
  }
  if (!msnOn) return;
  if (rigTick()) return;  // 턱 넘기 = 리깅 표
  for (int k = 0; k < 8; k++) qOut[k] = robot.q[k];
  qToTool(qOut);
}

// ======================================================================
// 16. 앱 명령, 주기 실행
// ======================================================================
// 블루투스 앱 명령 처리 + 주기 실행
//   주기: IMU 200 Hz, 초음파 하나씩 (5 개 15 Hz), 다리 / 바퀴 50 Hz, 판단 (FSM) 15 Hz, 상태 줄 5 Hz
// 블루투스 한 줄 (앱)
void msnBtLine(char *p) {
  while (*p == ' ') p++;
  if (!*p) return;
  if (p[0] != 'D' && p[0] != 'P' && !msnUsb) {
    Serial.print(F("@B,"));
    Serial.println(p);
  }
  char low[6];
  uint8_t n = 0;
  for (uint8_t i = 0; p[i] && n < 5; i++)
    if (p[i] != ' ') low[n++] = (p[i] >= 'A' && p[i] <= 'Z') ? p[i] + 32 : p[i];
  low[n] = 0;
  if (!strcmp_P(low, PSTR("rise"))) {
    msnRise();
    return;
  }
  if (!strcmp_P(low, PSTR("sit"))) {
    msnSit();
    return;
  }
  char buf[112];
  // 원시값: 초음파 cm ×5, 스위치 ×2, MQ2 ppm ×2, 가속도 g, 자이로 °/s
  if (p[0] == 'T') {
    float a[3] = {0, 0, 0}, g[3] = {0, 0, 0};
    mpuRead(a, g);
    auto cm = [](float v) { return qc::isNone(v) ? -1 : (int)lroundf(v * 100); };
    qc::fmt(buf, sizeof buf, QC_F("RAW,%d,%d,%d,%d,%d,%d,%d,%.0f,%.0f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f"),
            cm(usVal[0]), cm(usVal[1]), cm(usVal[2]), cm(usVal[3]), cm(usVal[4]),
            digitalRead(SW_PIN[0]) == LOW, digitalRead(SW_PIN[1]) == LOW, mqAdc(0), mqAdc(1), a[0], a[1],
            a[2], g[0] / qc::DEG, g[1] / qc::DEG, g[2] / qc::DEG);
    btSay(buf);
    return;
  }
  if (p[0] == 'B') {
    qc::fmt(buf, sizeof buf, QC_F("LINK,bt_baud=9600,bt_rx=%lu,bt_drop=%u,legs=%d"), btBytes, btQ.drop,
            legsState());
    btSay(buf);
    return;
  }
  if (p[0] == 'C' && (p[1] == ',' ? p[2] : p[1]) == 'S') {
    msnSaveCfg();
    btSay("ACK,C,S");
    return;
  }
  if (p[0] == 'E') {  // 긴급 정지: 일어나는 중이면 그 자리에서 (도구가 지금 자세를 쥠)
    lvOn = false;
    robot.cmd(p);
    if (ramp != R_NONE) {
      ramp = R_NONE;
      msnOn = false;
      reportQ();
    }
    wheelsStop();
    wLast[0] = wLast[1] = -9999;
    sayLegs();
    return;
  }
  if (p[0] == 'W') {  // 4족 ↔ 바퀴
    bool on = atoi(p + (p[1] == ',' ? 2 : 1)) != 0;
    int ls = legsState();
    if (ramp != R_NONE) {
      btSay("ERR,W,busy");
      return;
    }
    if (ls == 0 || on == robot.walk) {
      robot.cmd(p);
      return;
    }  // 힘 빠짐: 표시만 (일어날 때 그 모드), 같은 모드: 그대로
    robot.cmd("M,I");
    swapTo = on;
    swapped = false;
    rampStart(R_SWAP);
    btSay(on ? "SWAP,1" : "SWAP,0");
    return;
  }
  // R = 가스 경보 확인 뒤 이어가기
  bool moves = p[0] == 'D' || p[0] == 'R' || (p[0] == 'M' && (p[1] == ',' ? p[2] : p[1]) != 'I');
  if (moves && !msnReady()) {
    if (legsState() == 2)
      rampStart(R_TAKE);  // 도구가 쥐고 있던 자세에서 2 초에 미션 자세로 넘어감
    else if (ramp == R_NONE) {
      btSay("ERR,legs_off");
      return;
    }
  }
  if (p[0] == 'C' && (p[1] == ',' ? p[2] : p[1]) == 'A') sayLegs();
  if (!robot.cmd(p)) {
    qc::fmt(buf, sizeof buf, QC_F("ERR,unknown,%c"), p[0]);
    btSay(buf);
  }
}

uint32_t mT0, mImu, mUs, mLeg, mCtl, mTel;
void msnBegin() {
  for (int k = 0; k < 5; k++) {
    pinMode(US_ECHO[k], INPUT);
    echoReg[k] = portInputRegister(digitalPinToPort(US_ECHO[k]));
    echoMask[k] = digitalPinToBitMask(US_ECHO[k]);
  }
  // CTC, 16 MHz / 8 / 100 = 20 kHz
  TCCR2A = _BV(WGM21);
  TCCR2B = _BV(CS21);
  OCR2A = 99;
  TIMSK2 = _BV(OCIE2A);
  // DLPF 44 Hz
  mpuWake();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(3);
  Wire.endTransmission();
  robot.begin(false);
  msnLoadCfg();
  robot.cfg.walk = false;
  mT0 = mImu = mUs = mLeg = mCtl = mTel = micros();
  btSay("READY,QUAD-MEGA");
}
void msnPoll() {
  uint32_t now = micros();
  msnT = (now - mT0) * 1e-6f;
  if (now - mImu >= 5000) {  // 200 Hz IMU
    float dt = (now - mImu) * 1e-6f;
    mImu = now;
    float a[3], g[3];
    if (mpuRead(a, g)) robot.imuStep(g, a, dt);
  }
  if (now - mUs >= 13333) {  // 초음파 하나씩 (5 개 15 Hz)
    mUs = now;
    {
      float raw = usResult(usK);
      usCm[usK] = qc::isNone(raw) ? -1 : raw * 100;
      usVal[usK] = usK >= 3 ? usMed(usK, raw) : raw;
    }
    usK = (usK + 1) % 5;
    usFire(usK);
  }
  if (now - mLeg >= 20000) {  // 50 Hz 다리
    float dt = (now - mLeg) * 1e-6f;
    mLeg = now;
    robot.ir[0] = swRead(0);
    robot.ir[1] = swRead(1);
    robot.tick50(msnT, dt);
    legsTick();
    if (msnReady()) wheelsMsn(robot.wheelL(), robot.wheelR(), robot.lock, robot.coast);
  }
  if (now - mCtl >= 66667) {  // 15 Hz 판단
    float dt = (now - mCtl) * 1e-6f;
    mCtl = now;
    for (int k = 0; k < 5; k++) robot.us[k] = usVal[k];
    robot.mq2 = qc::maxf(mqAdc(0), mqAdc(1));  // 원시 ADC
    robot.tick15(msnT, dt);
    if (msnReady()) wheelsMsn(robot.wheelL(), robot.wheelR(), robot.lock, robot.coast);
  }
  if (now - mTel >= 200000) {  // 5 Hz 상태 줄 + 관절각 (앱 3D)
    mTel = now;
    char b[160];
    robot.telemetry(b, sizeof b);
    btSay(b);
    if (msnReady()) reportQ();  // USB GUI 3D 도 미션 다리 자세를 따라가게
    int n = snprintf(b, sizeof b, "J,%d", legsState());
    for (int k = 0; k < 8; k++)
      n += snprintf(b + n, sizeof b - n, isnan(allq[k]) ? ",n" : ",%d",
                    isnan(allq[k]) ? 0 : (int)lroundf(allq[k]));
    btSay(b);
  }
  for (const char *s; (s = qc::out.pop());) {
    btSay(s);
    if (strncmp(s, "ACK", 3) && strncmp(s, "PONG", 4)) {
      Serial.print(F("미션 "));
      Serial.println(s);
    }
  }
  btQ.pump(Serial3);
}

// ======================================================================
// 17. USB 조립 도구 명령
// ======================================================================
// USB 조립 도구 (PC 의 servo_gui.py 가 보내는 글 명령)
//   관절 고르기 -> z (0°) -> 혼 끼우기 -> + / - / t (영점 보정) -> save. 시리얼 115200, 줄 끝 NL, help.
// ---------------------------------------------------------------- 조립 도구 수평 유지 (시험용)
// 높이 목표 = 지금 높이 (자세로 옮겨 가지 않음)
qc::Legs lvLegs;
unsigned long lvMs = 0, lvRepMs = 0;
bool lvCmd(char *s) {
  if (!(s[0] == 'l' && s[1] == 'v' && (s[2] == ' ' || s[2] == 0))) return false;
  char *p = s + 2;
  while (*p == ' ') p++;
  if (!strncmp(p, "off", 3)) {
    lvOn = false;
    Serial.println(F("수평 유지 끔 (지금 자세 그대로)"));
    reportQ();
    return true;
  }
  if (msnOn || ramp != R_NONE) {
    Serial.println(F("!! 미션이 다리를 쥐고 있음 (lv 안 켬)"));
    return true;
  }
  float y[4], L[4], m = 1;
  for (int i = 0; i < 4; i++) {
    if (isnan(allq[2 * i]) || isnan(allq[2 * i + 1])) {
      Serial.println(F("!! 8 관절이 모두 켜져 있어야 함 (일어나기 먼저)"));
      return true;
    }
    float qh = WK_SIDE[i] * allq[2 * i] / 57.29578f, qk = WK_SIDE[i] * allq[2 * i + 1] / 57.29578f;
    float d = 2 * qc::L_LINK * cosf(qk / 2), ph = qh + qk / 2;
    y[i] = d * sinf(ph);
    L[i] = d * cosf(ph);
    m = min(m, L[i]);
    if (qk < 0.05f || L[i] < qc::H_MIN - 0.03f || L[i] > qc::reachLen(y[i]) - 0.003f) {
      Serial.print(F("!! 수평 유지는 무릎 뒤로 접힌 서 있는 자세만 ("));
      Serial.print(FPSTR(J[2 * i].ab));
      Serial.print(F(" 다리 높이 "));
      Serial.print(L[i] * 1000, 0);
      Serial.println(F(" mm, 62–185 mm 범위)"));
      return true;
    }
  }
  lvLegs.init(m);
  lvLegs.setLegs(y, L);
  lvLegs.k = qc::K_LEVEL;
  lvOn = true;
  lvMs = millis();
  Serial.print(F("수평 유지 켬 (지금 높이 "));
  Serial.print(m * 1000, 0);
  Serial.println(F(" mm 기준, 앱 바퀴 주행과 같은 식). lv off 로 끔"));
  return true;
}
void lvPoll() {
  if (!lvOn) return;
  if (msnOn || ramp != R_NONE) {
    lvOn = false;
    Serial.println(F("수평 유지 끔 (미션이 다리를 쥠)"));
    return;
  }
  unsigned long now = millis();
  if (now - lvMs < 20) return;
  float dt = (now - lvMs) / 1000.0f;
  if (dt > 0.05f) dt = 0.05f;
  lvMs = now;
  lvLegs.sense(robot.imu.up);
  lvLegs.update(dt);
  float q[8];
  lvLegs.q(q);
  qToTool(q);
  if (now - lvRepMs >= 200) {
    lvRepMs = now;
    reportQ();
  }
}

// 켤 때: PCA 가 8 관절 모두 서보 펄스를 내고 있으면 (메가만 다시 켜짐) 그 자세를 allq 로 읽고 그대로 둠

// ---------------------------------------------------------------- 출력 글
void printDir(int i) {  // + 로 갈 때 실제 움직임
  Serial.print(F("  (+ 면 "));
  if (J[i].knee)
    Serial.print(J[i].side > 0 ? F("발이 앞으로, 무릎 접힘") : F("발이 뒤로, 무릎 펴짐"));
  else
    Serial.print(J[i].side > 0 ? F("무릎이 앞으로") : F("무릎이 뒤로"));
  Serial.print(F(")"));
}

void printJoint(int i) {
  Serial.print(i == sel ? F("* ") : F("  "));
  Serial.print(FPSTR(J[i].ab));
  Serial.print(F(" "));
  Serial.print(FPSTR(J[i].urdf));
  Serial.print(F(" ("));
  Serial.print(FPSTR(J[i].ko));
  Serial.print(F(")"));
  Serial.print(F("  제한 "));
  Serial.print(J[i].lo);
  Serial.print(F("~"));
  Serial.print(J[i].hi);
  Serial.print(F("°  방향 "));
  Serial.print(sgn[i] > 0 ? F("+") : F("-"));
  Serial.print(F("  ch "));
  Serial.print(chn[i]);
  Serial.print(F("  보정 "));
  Serial.print(trim[i]);
  Serial.print(F(" us"));
  Serial.print(F("  0° = "));
  Serial.print(usOf(i, 0));
  Serial.print(F(" us"));
  if (i == sel && !isnan(cur)) {
    Serial.print(F("  지금 "));
    Serial.print(cur, 1);
    Serial.print(F("° ("));
    Serial.print(usOf(i, cur));
    Serial.print(F(" us)"));
  }
  Serial.println();
}

void help() {
  Serial.println(F("\n=== MG996R 조립 영점 맞추기 (서보 하나씩, URDF 관절 이름·제한) ==="));
  Serial.println(
      F("출력: PCA9685, 관절마다 자기 채널 (0 fhl 1 fkl 2 fhr 3 fkr 4 thl 5 tkl 6 thr 7 tkr). 고른 서보 "
        "하나만 힘"));
  Serial.println(F("조립 자세 = 모든 관절 0° (다리를 편 상태, 수직 아래). 각도는 URDF 각 관절 기준."));
  Serial.println(
      F("관절 고르기: fhl fkl fhr fkr thl tkl thr tkr (f 앞 / t·b 뒤, h 고관절 / k 무릎, r 오른 / l 왼),"));
  Serial.println(
      F("             URDF 이름 (예: front_hip_right), 번호 0~7 도 됨. 고르면 이전 관절은 힘이 빠지고, z 로 "
        "0°"));
  Serial.println(F("명령 (입력 후 엔터)"));
  Serial.println(F("  help, ?      이 도움말"));
  Serial.println(F("  list         8 관절 표 (제한, 방향, 보정, 0° 펄스)"));
  Serial.println(F("  z            조립 자세 0° (다리 편 상태)"));
  Serial.println(F("  c            서보 가운데 (1500 us + 보정) = URDF 제한의 가운데"));
  Serial.println(F("  a 각도       URDF 관절각으로 (예: a -30). 제한 밖이면 끝에서 멈춤"));
  Serial.println(F("  + / -        1° 씩,  ++ / --  10° 씩 (제한 안에서만)"));
  Serial.println(F("  lo / hi      URDF 아래·위 제한 끝까지 (천천히, 다른 명령을 넣으면 멈춤)"));
  Serial.println(F("  sw           아래 제한 → 위 제한 → 0° 왕복 (다른 명령을 넣으면 멈춤)"));
  Serial.println(F("  g 각도       바로 그 각도로 (천천히 가지 않음, GUI 슬라이더용)"));
  Serial.println(F("  t 숫자       미세 보정 us (예: t 25, -300~300). t+ / t- 는 5 us 씩"));
  Serial.println(F("  r            방향 뒤집기 (움직임이 안내와 반대면)"));
  Serial.println(F("  us 펄스      펄스 직접 (500~2500, 서보 자체 확인용)"));
  Serial.println(F("  off          출력 끄기 (서보 빼기 전에)"));
  Serial.println(F("  all          8 개 모두 0° (전부 끼운 뒤 확인, 로봇을 들고),  alloff  전부 힘 빼기"));
  Serial.println(
      F("  q a0 … a7    전체 자세: URDF 각 8 개 (fhl fkl fhr fkr thl tkl thr tkr), 같이 천천히. GUI 전체 "
        "자세 탭이 씀"));
  Serial.println(F("  sens 1 / 0   센서 읽기 켬/끔 (@E 줄 0.1 초마다). GUI 센서·바퀴 탭이 씀"));
  Serial.println(
      F("  wh 왼 오른 ms  바퀴 PWM -255~255 를 ms 동안 (최대 1000, 새 명령 없으면 멈춤),  bt 글  블루투스로 "
        "보내기"));
  Serial.println(F("  ch 번호      고른 관절의 PCA9685 채널 바꾸기 (0~15, save 로 저장)"));
  Serial.println(F("  scan         I2C 장치 찾기 (배선 고친 뒤 다시 확인, 찾으면 PCA9685 다시 설정)"));
  Serial.println(F("  cal          PCA9685 펄스 보정: 15 번 채널 신호 핀 → " BOARD
                   " D8 점퍼 꽂고 실행 (PCA 보드마다 한 번)"));
  Serial.println(F("  save         지금 관절의 방향·보정 저장 (EEPROM),  reset  전부 기본값으로"));
  Serial.println(F("  p            펌웨어에 넣을 값 출력 (SERVO_SIGN, SERVO_CENTER_US, ZERO_DEG)"));
  Serial.println(
      F("순서: 관절 고르기 (예: fhr) → 그 서보 꽂기 (혼은 빼 둠) → z → 다리가 편 상태로 수직이 되게 혼 "
        "끼우기 (톱니 한 칸 14.4°)"));
  Serial.println(
      F("      → t 로 미세 보정 → 제한 안쪽으로 조금 움직여 방향 확인 (틀리면 r) → sw 로 걸림 확인 → save → "
        "off → 서보 빼기"));
  Serial.println(
      F("주의: 무릎 0° 는 제한 끝 (fkl tkl tkr 는 500 또는 2500 us). 서보가 웅 소리를 내며 버티면 t 로 조금 "
        "안쪽으로."));
}

void printFirmware() {
  // 펌웨어 관절각 q = side × URDF 각
  Serial.println(
      F("// 펌웨어 '보정' 블록에 붙여 넣기 (mission.ino / mission_esp32.ino). 순서 FL 고관절·무릎, FR, BL, "
        "BR"));
  Serial.print(F("const int SERVO_SIGN[8] = {"));
  for (int i = 0; i < 8; i++) {
    Serial.print(sgn[i] * J[i].side > 0 ? F("+1") : F("-1"));
    if (i < 7) Serial.print(F(", "));
  }
  Serial.println(F("};"));
  Serial.print(F("const int SERVO_CENTER_US[8] = {"));
  for (int i = 0; i < 8; i++) {
    Serial.print(1500 + trim[i]);
    if (i < 7) Serial.print(F(", "));
  }
  Serial.println(F("};"));
  Serial.print(F("const float PCA_PERIOD_US = "));
  Serial.print(pcaPeriod, 0);
  Serial.println(pcaCal ? F(".0f;   // PCA9685 실제 주기 (cal 로 잼)") : F(".0f;   // 아직 안 잼 (cal)"));
  Serial.print(F("const float ZERO_DEG[8] = {"));
  for (int i = 0; i < 8; i++) {
    Serial.print(J[i].side * mid(i), 0);
    if (i < 7) Serial.print(F(", "));
  }
  Serial.println(F("};   // 서보 가운데일 때 관절각 (펌웨어 규약)"));
}

// GUI 용 한 줄 상태: @S,관절(없으면 -),각도(꺼짐이면 nan),펄스(꺼짐이면 -1),방향,보정
void st() {
  Serial.print(F("@S,"));
  if (sel < 0) {
    Serial.println(F("-,nan,-1,0,0"));
    return;
  }
  Serial.print(FPSTR(J[sel].ab));
  Serial.print(',');
  if (isnan(cur))
    Serial.print(F("nan"));
  else
    Serial.print(cur, 1);
  Serial.print(',');
  Serial.print(isnan(cur) ? -1 : usOf(sel, cur));
  Serial.print(',');
  Serial.print(sgn[sel]);
  Serial.print(',');
  Serial.println(trim[sel]);
}
void dump() {
  Serial.println(F("@M,PCA"));  // GUI: 출력 방식
  for (int i = 0; i < 8; i++) {
    Serial.print(F("@J,"));
    Serial.print(i);
    Serial.print(',');
    Serial.print(FPSTR(J[i].ab));
    Serial.print(',');
    Serial.print(sgn[i]);
    Serial.print(',');
    Serial.println(trim[i]);
  }
}

// ---------------------------------------------------------------- 관절 고르기
int findJoint(const char *s) {
  if (s[0] >= '0' && s[0] <= '7' && s[1] == 0) return s[0] - '0';
  if (strlen(s) == 3) {  // 뒤다리는 b 로 써도 됨 (bhr = thr)
    char ab[4];
    strcpy(ab, s);
    if (ab[0] == 'b') ab[0] = 't';
    for (int i = 0; i < 8; i++)
      if (!strcmp_P(ab, J[i].ab)) return i;
  }
  for (int i = 0; i < 8; i++)
    if (!strcmp_P(s, J[i].urdf)) return i;
  return -1;
}

void select(int n) {
  off();
  sel = n;
  Serial.print(F("고름 → "));
  printJoint(n);
  Serial.print(F("  z 로 0°"));
  printDir(n);
  Serial.println();
}

bool needSel() {
  if (sel >= 0) return true;
  Serial.println(F("먼저 관절을 고르세요 (예: fhr). list 로 표 보기"));
  return false;
}

// ---------------------------------------------------------------- 명령
void handle(char *s) {
  while (*s == ' ') s++;
  if (s[0] == 'b' && s[1] == 't' && s[2] == ' ') {  // bt 글 -> 블루투스 (대소문자 그대로)
    Serial3.println(s + 3);
    Serial.print(F("블루투스로 보냄: "));
    Serial.println(s + 3);
    return;
  }
  // msn 줄 -> 앱이 보낸 줄과 똑같이 미션으로
  if (!strncmp(s, "msn ", 4)) {
    msnUsb = true;
    msnBtLine(s + 4);
    msnUsb = false;
    return;
  }
  for (char *p = s; *p; p++)
    if (*p >= 'A' && *p <= 'Z') *p += 32;
  if (!*s) return;
  if (!strcmp_P(s, PSTR("rise"))) {
    msnRise();
    return;
  }
  if (!strcmp_P(s, PSTR("sit"))) {
    msnSit();
    return;
  }
  {  // 서보, 바퀴를 움직이는 USB 명령이면 미션은 놓음
    bool ro = !strncmp(s, "sens", 4) || !strcmp_P(s, PSTR("help")) || !strcmp_P(s, PSTR("?")) ||
              !strcmp_P(s, PSTR("h")) || !strcmp_P(s, PSTR("list")) || !strcmp_P(s, PSTR("l")) ||
              !strcmp_P(s, PSTR("p")) || !strcmp_P(s, PSTR("dump")) || !strcmp_P(s, PSTR("scan")) ||
              (s[0] == 'b' && s[1] == 't' && s[2] == ' ');
    if (!ro) msnRelease();
  }
  if (sensCmd(s)) return;
  if (lvCmd(s)) return;
  if (lvOn) {
    lvOn = false;
    Serial.println(F("수평 유지 멈춤 (다른 명령)"));
  }
  if (wkCmd(s)) return;
  if (wkOn) {
    wkOn = wkStop = false;
    Serial.println(F("걷기 멈춤 (다른 명령)"));
  }
  if (rigCmd(s)) return;
  rigToolStop(F("다른 명령"));

  if (!strcmp_P(s, PSTR("help")) || !strcmp_P(s, PSTR("?")) || !strcmp_P(s, PSTR("h"))) {
    help();
    return;
  }
  if (!strcmp_P(s, PSTR("list")) || !strcmp_P(s, PSTR("l"))) {
    for (int i = 0; i < 8; i++) printJoint(i);
    return;
  }
  int n = findJoint(s);
  if (n >= 0) {
    select(n);
    return;
  }
  if (!strcmp_P(s, PSTR("off"))) {
    off();
    Serial.println(F("출력 끔 (서보 빼도 됨)"));
    return;
  }
  // PCA9685 펄스 보정
  if (!strcmp_P(s, PSTR("cal")) || (s[0] == 'c' && s[1] == 'a' && s[2] == 'l' && s[3] == ' ')) {
    float P = atof(s + 3);
    if (P <= 0) {
      Serial.println(F("PCA9685 15 번 채널 → D8 로 주기 재는 중..."));
      chUs(CAL_CH, 1500);
      delay(60);
      P = measurePeriod();
      chOff(CAL_CH);
      if (P <= 0) {
        Serial.println(F("!! D8 에 펄스가 안 들어옴: PCA9685 15 번 채널의 신호 핀(노랑) → " BOARD
                         " D8 점퍼를 확인하세요"));
        return;
      }
    }
    if (P < 15000 || P > 25000) {
      Serial.print(F("!! 잰 주기가 이상함: "));
      Serial.println(P, 0);
      return;
    }
    pcaPeriod = P;
    pcaCal = true;
    saveEe();
    Serial.print(F("PCA9685 실제 주기 "));
    Serial.print(P, 0);
    Serial.print(F(" us ("));
    Serial.print(1e6 / P, 2);
    Serial.print(F(" Hz, 발진기 약 "));
    Serial.print(25.0 * 20000.0 / P, 2);
    Serial.println(F(" MHz). 펄스 보정 적용·저장. 점퍼는 빼도 됨"));
    if (!isnan(cur)) writeDeg(cur);
    return;
  }
  if (!strcmp_P(s, PSTR("scan"))) {
    i2cScan();
    Serial.println(pcaFound() ? F("PCA9685 찾음 (0x40)") : F("!! PCA9685 0x40 없음"));
    if (pcaFound()) outBegin();
    return;
  }
  if (!strcmp_P(s, PSTR("alloff"))) {
    outAllOff();
    cur = NAN;
    for (int k = 0; k < 8; k++) allq[k] = NAN;
    Serial.println(F("전부 힘 뺌"));
    return;
  }
  // arm 시작 8 개 목표 8 개: 힘 빠진 관절은 시작 자세(누운 자세)로 켜고 8 개 같이 12°/s 로 목표까지
  if (!strncmp(s, "arm ", 4)) {
    float v[16];
    char *p = s + 3;
    int m = 0;
    while (m < 16) {
      while (*p == ' ' || *p == ',') p++;
      char *e;
      float x = strtod(p, &e);
      if (e == p) break;
      v[m++] = x;
      p = e;
    }
    if (m != 8 && m != 16) {
      Serial.println(F("!! arm 뒤에 각도 8 개 (목표) 또는 16 개 (시작 8 · 목표 8)"));
      return;
    }
    float tg[8], st0[8], maxd = 0;
    int n = 0;
    for (int k = 0; k < 8; k++) {
      tg[k] = v[m == 16 ? 8 + k : k];
      clampDeg(k, tg[k]);
      float s0 = v[k];
      clampDeg(k, s0);
      if (isnan(allq[k])) {
        st0[k] = (m == 16) ? s0 : tg[k];
        n++;
      } else
        st0[k] = allq[k];
      maxd = max(maxd, fabs(tg[k] - st0[k]));
    }
    // 8 개 동시에 켬
    for (int k = 0; k < 8; k++)
      if (isnan(allq[k])) {
        allq[k] = st0[k];
        chUs(chn[k], usOf(k, st0[k]));
      }
    if (n) delay(400);  // 켜진 자세에서 잠깐 멈춤
    const float ARM_DEG_PER_S = 12.0;  // 천천히
    int steps = max(1, (int)(maxd / (ARM_DEG_PER_S * 0.02) + 0.5));
    for (int i = 1; i <= steps; i++) {
      float a = (float)i / steps;
      for (int k = 0; k < 8; k++) {
        allq[k] = st0[k] + a * (tg[k] - st0[k]);
        chUs(chn[k], usOf(k, allq[k]));
      }
      if (sel >= 0) cur = allq[sel];
      if (i < steps) {
        delay(20);
        if (Serial.available()) break;
      }
    }
    Serial.print(F("ARM: 힘 빠졌던 관절 "));
    Serial.print(n);
    Serial.print(F(" 개를 누운 자세로 켜고 "));
    Serial.print(maxd, 0);
    Serial.println(F("° 를 12°/s 로 올림"));
    Serial.print(F("@Q"));
    for (int k = 0; k < 8; k++) {
      Serial.print(',');
      Serial.print(allq[k], 1);
    }
    Serial.println();
    return;
  }
  if (s[0] == 'q' && (s[1] == ' ' || s[1] == ',')) {  // 전체 자세: q a0 … a7
    float tg[8];
    char *p = s + 1;
    for (int k = 0; k < 8; k++) {
      while (*p == ' ' || *p == ',') p++;
      char *e;
      tg[k] = strtod(p, &e);
      if (e == p) {
        Serial.println(F("!! q 뒤에 각도 8 개 (fhl fkl fhr fkr thl tkl thr tkr 순서)"));
        return;
      }
      p = e;
      clampDeg(k, tg[k]);
    }
    float st0[8], maxd = 0;
    for (int k = 0; k < 8; k++) {
      st0[k] = isnan(allq[k]) ? tg[k] : allq[k];
      maxd = max(maxd, fabs(tg[k] - st0[k]));
    }
    int steps =
        max(1, (int)(maxd / (MOVE_DEG_PER_S * 0.02) + 0.5));  // 20 ms 마다, 가장 많이 가는 관절이 90°/s
    for (int n = 1; n <= steps; n++) {
      float a = (float)n / steps;
      for (int k = 0; k < 8; k++) {
        allq[k] = st0[k] + a * (tg[k] - st0[k]);
        chUs(chn[k], usOf(k, allq[k]));
      }
      if (sel >= 0) cur = allq[sel];
      if (n < steps) {
        delay(20);
        if (Serial.available()) break;
      }  // 새 명령이 오면 그 자리에서 멈추고 그 명령으로
    }
    Serial.print(F("@Q"));
    for (int k = 0; k < 8; k++) {
      Serial.print(',');
      if (isnan(allq[k]))
        Serial.print(F("nan"));
      else
        Serial.print(allq[k], 1);
    }
    Serial.println();
    return;
  }
  if (!strcmp_P(s, PSTR("all"))) {  // 8 개 모두 0° (조립 확인)
    for (int k = 0; k < 8; k++) {
      chUs(chn[k], usOf(k, 0));
      allq[k] = 0;
      delay(120);
    }
    if (sel >= 0) cur = 0;
    Serial.println(F("8 개 모두 0° (다리 편 상태)"));
    return;
  }
  if (!strcmp_P(s, PSTR("reset"))) {
    defaults();
    saveEe();
    Serial.println(F("전부 기본값으로 되돌리고 저장함"));
    return;
  }
  if (!strcmp_P(s, PSTR("p"))) {
    printFirmware();
    return;
  }
  if (!strcmp_P(s, PSTR("dump"))) {
    dump();
    return;
  }

  if (!needSel()) return;
  int i = sel;
  if (!strcmp_P(s, PSTR("save"))) {
    saveEe();
    Serial.print(FPSTR(J[i].ab));
    Serial.println(F(" 방향·보정·채널 저장함"));
    return;
  }
  if (s[0] == 'c' && s[1] == 'h') {
    int c = atoi(s + 2);
    if (c < 0 || c > 15) {
      Serial.println(F("채널은 0~15"));
      return;
    }
    off();
    chn[i] = (uint8_t)c;
    Serial.print(F("채널 "));
    Serial.print(c);
    Serial.println(F(" 로 바꿈 (힘 뺀 상태). z 로 움직여 보고 save"));
    return;
  }
  if (s[0] == 'g' &&
      (s[1] == ' ' || (s[1] >= '0' && s[1] <= '9') || s[1] == '-')) {  // 바로 이동 (출력 글 없음)
    float tgt = atof(s + 1);
    clampDeg(i, tgt);
    writeDeg(tgt);
    return;
  }
  if (!strcmp_P(s, PSTR("z"))) {
    moveTo(0);
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("c"))) {
    moveTo(mid(i));
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("lo"))) {
    moveTo(J[i].lo);
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("hi"))) {
    moveTo(J[i].hi);
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("sw"))) {
    Serial.println(F("왕복: 아래 제한 → 위 제한 → 0°"));
    if (moveTo(J[i].lo) && moveTo(J[i].hi)) moveTo(0);
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("r"))) {
    sgn[i] = -sgn[i];
    Serial.print(F("방향 뒤집음 → "));
    Serial.println(sgn[i] > 0 ? F("+") : F("-"));
    if (!isnan(cur)) writeDeg(cur);
    Serial.println(F("  save 로 저장"));
    return;
  }
  if (!strcmp_P(s, PSTR("+")) || !strcmp_P(s, PSTR("-")) || !strcmp_P(s, PSTR("++")) ||
      !strcmp_P(s, PSTR("--"))) {
    if (isnan(cur)) {
      Serial.println(F("먼저 z 로 0° 로 보내세요"));
      return;
    }
    float d = (s[1] ? 10.0 : 1.0) * (s[0] == '+' ? 1 : -1);
    float tgt = cur + d;
    if (clampDeg(i, tgt)) Serial.println(F("  URDF 제한 끝"));
    moveTo(tgt);
    Serial.print(F("  "));
    Serial.print(cur, 1);
    Serial.print(F("° = "));
    Serial.print(usOf(i, cur));
    Serial.print(F(" us"));
    printDir(i);
    Serial.println(F(" 반대로 움직였으면 r"));
    return;
  }
  if (s[0] == 'a' && (s[1] == ' ' || (s[1] >= '0' && s[1] <= '9') || s[1] == '-')) {
    float tgt = atof(s + 1);
    if (clampDeg(i, tgt)) {
      Serial.print(F("  URDF 제한 밖이라 "));
      Serial.print(tgt, 0);
      Serial.println(F("° 에서 멈춤"));
    }
    moveTo(tgt);
    printJoint(i);
    return;
  }
  if (s[0] == 't') {
    if (!strcmp_P(s, PSTR("t+")))
      trim[i] += 5;
    else if (!strcmp_P(s, PSTR("t-")))
      trim[i] -= 5;
    else
      trim[i] = (int16_t)atoi(s + 1);
    if (trim[i] > 300) trim[i] = 300;
    if (trim[i] < -300) trim[i] = -300;
    if (!isnan(cur)) writeDeg(cur);
    Serial.print(F("보정 "));
    Serial.print(trim[i]);
    Serial.print(F(" us (약 "));
    Serial.print(trim[i] / US_PER_DEG, 1);
    Serial.println(F("°). save 로 저장"));
    return;
  }
  if (s[0] == 'u' && s[1] == 's') {
    int us = atoi(s + 2);
    if (us < US_MIN || us > US_MAX) {
      Serial.println(F("500~2500 사이로"));
      return;
    }
    outUs(us);
    cur = NAN;
    Serial.print(F("펄스 "));
    Serial.print(us);
    Serial.println(F(" us (관절각 모름 상태, + / - 전에 z)"));
    return;
  }
  Serial.print(F("모르는 명령: "));
  Serial.print(s);
  Serial.println(F("  (help)"));
}

// ======================================================================
// 시작, 루프
// ======================================================================

char buf[80];
uint8_t n = 0;

void setup() {
  Serial.begin(115200);
  Serial.println(F("\nquad_patrol 시작 (메가)"));
  Serial.flush();  // 다 내보낸 뒤 I2C 시작
  outBegin();
  seedIfBlank();
  loadEe();
  // 메가만 다시 켜짐 (USB 꽂기, 업로드): PCA 가 쥐고 있던 자세를 읽고 그대로 (안 움직임)
  bool held = pcaHeld();
  if (!held) {
    outAllOff();
    for (int k = 0; k < 8; k++) allq[k] = NAN;
  }
  sensBegin();  // 바퀴는 멈춘 채, 초음파, 스위치 핀, 블루투스 Serial3 9600
  help();
  Serial.println();
  if (seeded)
    Serial.println(
        F("EEPROM 이 비어 있어 우노에서 맞춘 값 (firmware_values.txt, PCA 주기 17213 us) 으로 채움."));
  for (int i = 0; i < 8; i++) printJoint(i);
  Serial.println();
  i2cScan();
  if (pcaFound())
    Serial.println(F("PCA9685 찾음 (I2C 0x40)."));
  else
    Serial.println(
        F("!! PCA9685 가 0x40 에 안 보입니다: " I2C_PINS ", VCC 5V (V+ 와 따로), GND 연결을 확인하고 scan"));
  if (pcaCal) {
    Serial.print(F("PCA9685 펄스 보정됨: 주기 "));
    Serial.print(pcaPeriod, 0);
    Serial.println(F(" us"));
  } else
    Serial.println(F(
        "!! PCA9685 펄스 보정 안 됨: 이대로면 D9 때와 영점·각도가 다름. 15 번 채널 신호 → D8 점퍼 꽂고 cal"));
  Serial.println(F("\n관절을 고르세요 (예: fhr)."));
  dump();
  msnBegin();
  Serial.println(held ? F("다리: PCA 가 쥐고 있던 자세 그대로 (rise 나 앱 주행이면 여기서 2 초에 넘어감)")
                      : F("다리: 힘 빠짐 (rise = 누운 자세에서 2 초에 일어나기)"));
  if (held) reportQ();
  st();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n) {
        buf[n] = 0;
        bool wh = buf[0] == 'w' && (buf[1] == 'h' || (buf[1] == 'k' && buf[3] != 'o'));  // wh, wk 숫자
        // g, q 는 GUI 가 자주 보내서 되풀이 안 함
        if (buf[0] != 'g' && buf[0] != 'q' && !wh) {
          Serial.print(F("> "));
          Serial.println(buf);
        }
        n = 0;
        handle(buf);
        if (!wh) st();
      }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }
  sensPoll();
  wkPoll();
  msnPoll();
  lvPoll();
  rigPoll();
}

