#include <Arduino.h>
#line 1 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
// servo_zero_assembly — MG996R 다리 서보 조립용 영점 맞추기 (아두이노 우노 · 메가 2560)
//
// 출력 두 가지 (USE_PCA9685): 1 = PCA9685 에 8 개를 다 꽂고 관절마다 자기 채널 (기본), 0 = D9 핀 하나에 서보를 하나씩 꽂았다 뺌.
// 어느 쪽이든 한 번에 고른 서보 하나만 힘을 받는다: 관절 고르기 → (D9 면 그 서보 꽂기) → z → 혼 끼우기. PCA 면 all 로 8 개 한꺼번에 0°.
// 조립 자세 = URDF 영점: 모든 관절 0° (다리를 편 상태, 허벅지·정강이가 일자로 수직 아래).
// 관절 이름·제한 = robot/robot.urdf (src_exports/export16) 그대로. 제한 폭이 모두 180° 라서
//   서보 500 us ~ 2500 us = URDF 아래 제한 ~ 위 제한, 서보 가운데 1500 us = 제한의 가운데.
// 방향·미세 보정은 관절마다 따로 EEPROM 에 저장 (서보마다 다르니까). 시리얼 모니터 115200, 줄 끝 "새 줄(NL)", help 입력.
// PC GUI (servo_gui.py) 용으로 명령마다 끝에 '@S,관절,각도,펄스,방향,보정' 한 줄, dump 는 '@J,번호,관절,방향,보정' 8 줄.
//
// 방향 (URDF 각 관절 축 기준, 왼쪽은 축이 반대라 같은 + 가 반대로 움직임)
//   오른쪽 고관절 + = 무릎이 앞으로,  오른쪽 무릎 + = 발이 앞으로 (무릎 접힘)
//   왼쪽   고관절 + = 무릎이 뒤로,    왼쪽   무릎 - = 발이 앞으로 (무릎 접힘)
//
// 배선 (PCA9685): 우노 A4 → SDA, A5 → SCL (메가는 20 → SDA, 21 → SCL), 5V → VCC, GND → GND. 서보 전원은 PCA9685 V+ 단자에 따로 5–6 V (8 개면 5 A 이상).
//   채널 = 메가 펌웨어와 같음: 0 fhl, 1 fkl, 2 fhr, 3 fkr, 4 thl, 5 tkl, 6 thr, 7 tkr (다르면 ch 명령).
// 배선 (D9): 서보 신호(주황) → D9, 서보 전원(빨강·갈색)은 따로 5–6 V 2 A 이상, 그 GND 를 우노 GND 와 연결.
// 우노 5V 로 MG996R 을 돌리면 움직일 때 전압이 떨어져 우노가 리셋될 수 있음.

#include <EEPROM.h>

#define USE_PCA9685 1          // 1 = PCA9685 (I2C 0x40, 우노 SDA A4 · SCL A5 / 메가 20 · 21), 관절마다 자기 채널.  0 = D9 핀 하나
#if defined(__AVR_ATmega2560__)
#define I2C_PINS "SDA 20, SCL 21"
#define BOARD "메가"
#else
#define I2C_PINS "SDA A4, SCL A5"
#define BOARD "우노"
#endif
const uint8_t SERVO_PIN = 9;   // USE_PCA9685 0 일 때: D9 고정 (타이머1 하드웨어 PWM, 라이브러리 필요 없음)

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
// 관절 이름은 플래시 (12-19 RAM): 출력은 FPSTR, 비교는 strcmp_P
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
#if USE_PCA9685
#include <Wire.h>
const uint8_t PCA_ADDR = 0x40;
#line 80 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void pcaWrite(uint8_t reg, uint8_t v);
#line 81 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void outBegin();
#line 92 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool pcaFound();
#line 93 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void i2cScan();
#line 102 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void chUs(uint8_t ch, int us);
#line 108 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void chOff(uint8_t ch);
#line 113 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void outUs(int us);
#line 114 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void outOff();
#line 115 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void outAllOff();
#line 117 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
float measurePeriod();
#line 146 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void saveEe();
#line 155 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void defaults();
#line 162 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void seedIfBlank();
#line 171 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void loadEe();
#line 188 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
float mid(int i);
#line 189 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
int usOf(int i, float deg);
#line 195 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void writeDeg(float deg);
#line 196 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void off();
#line 198 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool clampDeg(int i, float &deg);
#line 205 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool moveTo(float target);
#line 219 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void printDir(int i);
#line 226 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void printJoint(int i);
#line 240 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void help();
#line 286 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void printFirmware();
#line 305 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void st();
#line 313 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void dump();
#line 322 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
int findJoint(const char *s);
#line 334 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void select(int n);
#line 346 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool needSel();
#line 368 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void pcaDuty(uint8_t ch, uint16_t d);
#line 376 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void wheelSet(uint8_t k, int v);
#line 383 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void wheelsStop();
#line 384 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool mpuWake();
#line 385 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void sensBegin();
#line 392 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void sensLine();
#line 412 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void btFlush();
#line 413 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void sensPoll();
#line 435 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool sensCmd(char *s);
#line 467 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void wkDeg(const float q[8]);
#line 468 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void wkReport();
#line 475 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void wkPoll();
#line 488 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool wkCmd(char *s);
#line 534 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void btSay(const char *s);
#line 537 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void stackPaint();
#line 538 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
int stackMinFree();
#line 555 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
float usMed(uint8_t k, float v);
#line 563 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void usFire(int k);
#line 567 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
float usResult(int k);
#line 573 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
float usBlocking(int k);
#line 576 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool mpuRead(float acc[3], float gyr[3]);
#line 589 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
float mqAdc(int k);
#line 591 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
float swRead(int k);
#line 598 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void msnLoadCfg();
#line 607 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void msnSaveCfg();
#line 622 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void rollTrim(float q[8], float sgn);
#line 630 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void qToTool(const float q0[8]);
#line 636 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void poseH(float q[8], float h);
#line 637 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void pose90(float q[8]);
#line 638 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
int legsState();
#line 644 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void sayLegs();
#line 645 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void reportQ();
#line 650 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void wheelsMsn(float uL, float uR, bool lock, bool coast);
#line 673 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void rigBegin(float now, bool tool);
#line 679 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool rigStep(float now);
#line 697 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void rigToolStop(const __FlashStringHelper *why);
#line 704 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void rigPoll();
#line 712 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool rigCmd(char *s);
#line 718 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void rigEnd(bool ok, const char *why);
#line 728 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool rigTick();
#line 742 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void msnRelease();
#line 750 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void rampStart(uint8_t kind);
#line 763 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void msnRise();
#line 764 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void msnSit();
#line 769 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void legsTick();
#line 811 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool msnReady();
#line 813 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void interferenceTest();
#line 880 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void msnBegin();
#line 892 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void climbDbg();
#line 904 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void msnPoll();
#line 950 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool lvCmd(char *s);
#line 971 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void lvPoll();
#line 984 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
bool pcaHeld();
#line 1205 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void setup();
#line 1244 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
void loop();
#line 80 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/servo_zero_assembly.ino"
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
#else
// 타이머1 고속 PWM (모드 14, TOP = ICR1): 16 MHz / 8 = 2 MHz → 0.5 us 단위, 40000 틱 = 20 ms (50 Hz). D9 = OC1A
void outBegin() {
  pinMode(SERVO_PIN, OUTPUT); digitalWrite(SERVO_PIN, LOW);
  TCCR1A = _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
  ICR1 = 39999;
}
void outUs(int us) { OCR1A = (uint16_t)us * 2; TCCR1A |= _BV(COM1A1); }   // OCR1A 는 주기 끝에 바뀌어 펄스가 끊기지 않음
void outOff() { TCCR1A &= ~(_BV(COM1A1) | _BV(COM1A0)); digitalWrite(SERVO_PIN, LOW); }   // 펄스 끊김 = 서보 힘 빠짐
void outAllOff() { outOff(); }
#endif

// ---------------------------------------------------------------- EEPROM (관절마다 방향·보정)
const uint8_t EE_MAGIC = 0x5C;      // 방향·보정 (예전 저장값 그대로 읽힘)
const uint8_t EE_CH_MAGIC = 0x6A;   // 채널 (주소 40~48)
void saveEe() {
  EEPROM.update(0, EE_MAGIC);
  for (int i = 0; i < 8; i++) { EEPROM.update(1 + i, (uint8_t)sgn[i]); EEPROM.put(20 + 2 * i, trim[i]); }
  EEPROM.update(40, EE_CH_MAGIC);
  for (int i = 0; i < 8; i++) EEPROM.update(41 + i, chn[i]);
#if USE_PCA9685
  if (pcaCal) { EEPROM.update(50, 0x7C); EEPROM.put(51, pcaPeriod); }
#endif
}
void defaults() { for (int i = 0; i < 8; i++) { sgn[i] = -1; trim[i] = 0; chn[i] = i; } }
// EEPROM 이 빈 새 보드 (예: 우노 → 메가로 옮김): 우노에서 맞춘 값으로 시작.
// firmware_values.txt (12-02): SERVO_SIGN {-1,-1,+1,+1,-1,-1,+1,+1} = 방향 × 좌우 → 방향 전부 +1, SERVO_CENTER_US − 1500 = 보정. PCA 주기는 같은 PCA 보드로 잰 17213 us.
const int8_t SEED_SGN[8] = {+1, +1, +1, +1, +1, +1, +1, +1};
const int16_t SEED_TRIM[8] = {15, -95, -45, -10, 20, -30, 15, 0};
const float SEED_PCA_PERIOD = 17213.0;
bool seeded = false;
void seedIfBlank() {
  if (EEPROM.read(0) == EE_MAGIC || EEPROM.read(40) == EE_CH_MAGIC || EEPROM.read(50) == 0x7C) return;   // 하나라도 저장돼 있으면 그대로
  for (int i = 0; i < 8; i++) { sgn[i] = SEED_SGN[i]; trim[i] = SEED_TRIM[i]; chn[i] = i; }
#if USE_PCA9685
  pcaPeriod = SEED_PCA_PERIOD; pcaCal = true;
#endif
  saveEe();
  seeded = true;
}
void loadEe() {
  defaults();
  if (EEPROM.read(40) == EE_CH_MAGIC) for (int i = 0; i < 8; i++) { uint8_t c = EEPROM.read(41 + i); if (c < 16) chn[i] = c; }
#if USE_PCA9685
  if (EEPROM.read(50) == 0x7C) { float P; EEPROM.get(51, P); if (P > 15000 && P < 25000) { pcaPeriod = P; pcaCal = true; } }
#endif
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

// ---------------------------------------------------------------- 출력 글
void printDir(int i) {                   // + 로 갈 때 실제 움직임
  Serial.print(F("  (+ 면 "));
  if (J[i].knee) Serial.print(J[i].side > 0 ? F("발이 앞으로, 무릎 접힘") : F("발이 뒤로, 무릎 펴짐"));
  else Serial.print(J[i].side > 0 ? F("무릎이 앞으로") : F("무릎이 뒤로"));
  Serial.print(F(")"));
}

void printJoint(int i) {
  Serial.print(i == sel ? F("* ") : F("  "));
  Serial.print(FPSTR(J[i].ab)); Serial.print(F(" ")); Serial.print(FPSTR(J[i].urdf)); Serial.print(F(" (")); Serial.print(FPSTR(J[i].ko)); Serial.print(F(")"));
  Serial.print(F("  제한 ")); Serial.print(J[i].lo); Serial.print(F("~")); Serial.print(J[i].hi);
  Serial.print(F("°  방향 ")); Serial.print(sgn[i] > 0 ? F("+") : F("-"));
#if USE_PCA9685
  Serial.print(F("  ch ")); Serial.print(chn[i]);
#endif
  Serial.print(F("  보정 ")); Serial.print(trim[i]); Serial.print(F(" us"));
  Serial.print(F("  0° = ")); Serial.print(usOf(i, 0)); Serial.print(F(" us"));
  if (i == sel && !isnan(cur)) { Serial.print(F("  지금 ")); Serial.print(cur, 1); Serial.print(F("° (")); Serial.print(usOf(i, cur)); Serial.print(F(" us)")); }
  Serial.println();
}

void help() {
  Serial.println(F("\n=== MG996R 조립 영점 맞추기 (서보 하나씩, URDF 관절 이름·제한) ==="));
#if USE_PCA9685
  Serial.println(F("출력: PCA9685, 관절마다 자기 채널 (0 fhl 1 fkl 2 fhr 3 fkr 4 thl 5 tkl 6 thr 7 tkr). 고른 서보 하나만 힘"));
#else
  Serial.print(F("출력: 핀 D")); Serial.println(SERVO_PIN);
#endif
  Serial.println(F("조립 자세 = 모든 관절 0° (다리를 편 상태, 수직 아래). 각도는 URDF 각 관절 기준."));
  Serial.println(F("관절 고르기: fhl fkl fhr fkr thl tkl thr tkr (f 앞 / t·b 뒤, h 고관절 / k 무릎, r 오른 / l 왼),"));
#if USE_PCA9685
  Serial.println(F("             URDF 이름 (예: front_hip_right), 번호 0~7 도 됨. 고르면 이전 관절은 힘이 빠지고, z 로 0°"));
#else
  Serial.println(F("             URDF 이름 (예: front_hip_right), 번호 0~7 도 됨. 고르면 출력이 꺼짐 → 그 서보를 꽂고 z"));
#endif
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
#if USE_PCA9685
  Serial.println(F("  all          8 개 모두 0° (전부 끼운 뒤 확인, 로봇을 들고),  alloff  전부 힘 빼기"));
  Serial.println(F("  q a0 … a7    전체 자세: URDF 각 8 개 (fhl fkl fhr fkr thl tkl thr tkr), 같이 천천히. GUI 전체 자세 탭이 씀"));
#if HAS_SENS
  Serial.println(F("  sens 1 / 0   센서 읽기 켬/끔 (@E 줄 0.1 초마다). GUI 센서·바퀴 탭이 씀"));
  Serial.println(F("  wh 왼 오른 ms  바퀴 PWM -255~255 를 ms 동안 (최대 1000, 새 명령 없으면 멈춤),  bt 글  블루투스로 보내기"));
#endif
  Serial.println(F("  ch 번호      고른 관절의 PCA9685 채널 바꾸기 (0~15, save 로 저장)"));
  Serial.println(F("  scan         I2C 장치 찾기 (배선 고친 뒤 다시 확인, 찾으면 PCA9685 다시 설정)"));
  Serial.println(F("  cal          PCA9685 펄스 보정: 15 번 채널 신호 핀 → " BOARD " D8 점퍼 꽂고 실행 (PCA 보드마다 한 번)"));
#endif
  Serial.println(F("  save         지금 관절의 방향·보정 저장 (EEPROM),  reset  전부 기본값으로"));
  Serial.println(F("  p            펌웨어에 넣을 값 출력 (SERVO_SIGN, SERVO_CENTER_US, ZERO_DEG)"));
  Serial.println(F("순서: 관절 고르기 (예: fhr) → 그 서보 꽂기 (혼은 빼 둠) → z → 다리가 편 상태로 수직이 되게 혼 끼우기 (톱니 한 칸 14.4°)"));
  Serial.println(F("      → t 로 미세 보정 → 제한 안쪽으로 조금 움직여 방향 확인 (틀리면 r) → sw 로 걸림 확인 → save → off → 서보 빼기"));
  Serial.println(F("주의: 무릎 0° 는 제한 끝 (fkl tkl tkr 는 500 또는 2500 us). 서보가 웅 소리를 내며 버티면 t 로 조금 안쪽으로."));
}

void printFirmware() {
  // 펌웨어 관절각 q = side × URDF 각. 펄스 = SERVO_CENTER_US + SERVO_SIGN × (q − ZERO_DEG) × us/deg
  Serial.println(F("// 펌웨어 '보정' 블록에 붙여 넣기 (mission.ino / mission_esp32.ino). 순서 FL 고관절·무릎, FR, BL, BR"));
  Serial.print(F("const int SERVO_SIGN[8] = {"));
  for (int i = 0; i < 8; i++) { Serial.print(sgn[i] * J[i].side > 0 ? F("+1") : F("-1")); if (i < 7) Serial.print(F(", ")); }
  Serial.println(F("};"));
  Serial.print(F("const int SERVO_CENTER_US[8] = {"));
  for (int i = 0; i < 8; i++) { Serial.print(1500 + trim[i]); if (i < 7) Serial.print(F(", ")); }
  Serial.println(F("};"));
#if USE_PCA9685
  Serial.print(F("const float PCA_PERIOD_US = ")); Serial.print(pcaPeriod, 0);
  Serial.println(pcaCal ? F(".0f;   // PCA9685 실제 주기 (cal 로 잼)") : F(".0f;   // 아직 안 잼 (cal)"));
#endif
  Serial.print(F("const float ZERO_DEG[8] = {"));
  for (int i = 0; i < 8; i++) { Serial.print(J[i].side * mid(i), 0); if (i < 7) Serial.print(F(", ")); }
  Serial.println(F("};   // 서보 가운데일 때 관절각 (펌웨어 규약)"));
}

// GUI 용 한 줄 상태: @S,관절(없으면 -),각도(꺼짐이면 nan),펄스(꺼짐이면 -1),방향,보정
void st() {
  Serial.print(F("@S,"));
  if (sel < 0) { Serial.println(F("-,nan,-1,0,0")); return; }
  Serial.print(FPSTR(J[sel].ab)); Serial.print(',');
  if (isnan(cur)) Serial.print(F("nan")); else Serial.print(cur, 1);
  Serial.print(','); Serial.print(isnan(cur) ? -1 : usOf(sel, cur));
  Serial.print(','); Serial.print(sgn[sel]); Serial.print(','); Serial.println(trim[sel]);
}
void dump() {
  Serial.println(USE_PCA9685 ? F("@M,PCA") : F("@M,D9"));   // GUI: 출력 방식
  for (int i = 0; i < 8; i++) {
    Serial.print(F("@J,")); Serial.print(i); Serial.print(','); Serial.print(FPSTR(J[i].ab)); Serial.print(',');
    Serial.print(sgn[i]); Serial.print(','); Serial.println(trim[i]);
  }
}

// ---------------------------------------------------------------- 관절 고르기
int findJoint(const char *s) {
  if (s[0] >= '0' && s[0] <= '7' && s[1] == 0) return s[0] - '0';
  if (strlen(s) == 3) {                  // 뒤다리는 b 로 써도 됨 (bhr = thr)
    char ab[4];
    strcpy(ab, s);
    if (ab[0] == 'b') ab[0] = 't';
    for (int i = 0; i < 8; i++) if (!strcmp_P(ab, J[i].ab)) return i;
  }
  for (int i = 0; i < 8; i++) if (!strcmp_P(s, J[i].urdf)) return i;
  return -1;
}

void select(int n) {
  off();
  sel = n;
#if USE_PCA9685
  Serial.print(F("고름 → ")); printJoint(n);
  Serial.print(F("  z 로 0°")); printDir(n); Serial.println();
#else
  Serial.print(F("고름 (출력 꺼짐) → ")); printJoint(n);
  Serial.print(F("  이 서보를 꽂고 z")); printDir(n); Serial.println();
#endif
}

bool needSel() {
  if (sel >= 0) return true;
  Serial.println(F("먼저 관절을 고르세요 (예: fhr). list 로 표 보기"));
  return false;
}

// ---------------------------------------------------------------- 센서 · 바퀴 · 블루투스 (메가만, 핀은 펌웨어 mission_mega 와 같음)
#if defined(__AVR_ATmega2560__)
#define HAS_SENS 1
const uint8_t W_EN[2] = {8, 13}, W_IN1[2] = {9, 12}, W_IN2[2] = {10, 11};  // PCA9685 채널 [왼, 오른] (12-17 실기: 오른쪽 방향 뒤집고 좌우 바꿈), + = IN1 켬 = 앞
const uint8_t US_TRIG[5] = {47, 51, 43, 35, 39};                       // 12-12 배선 (바탕화면 메가_배선_핀표.txt)
const uint8_t US_ECHO[5] = {49, 53, 45, 37, 41};                       // F FL FR L R
const uint8_t SW_PIN[2] = {A2, A3}, MQ_PIN[2] = {A0, A1};          // 12-17: MQ2 1번 A0 · 2번 A1 (좌우는 GUI 보고 사용자가 선 교환), 리밋 스위치는 아직 없음 → A2 · A3 로 비켜 둠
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
  {                                                         // 12-19 GUI 리밋 스위치: 바뀌면 바로 (20 ms 떨림 거름) + 1 초마다 '@L,왼,오른' (1 = 눌림). @E 보다 가벼워 걷기 · 재생 중에도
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

// ---------------------------------------------------------------- 걷기 (시뮬 트롯 그대로: arduino_quad/arduino/mission_esp32 의 qc_walk.h · qc_walk_table.h · qc_base.h 복사본)
//   wk on = 걷기 자세 (160 mm) 로 천천히, wk 왼 오른 (−1…1, 1 = 시뮬 보폭 100 %) 을 0.1 초마다, 0.4 초 끊기면 제자리 멈춤, wk off = 멈춘 뒤 끔
#include "qc_walk.h"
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
void wkLevel(float dt);                                                 // 걸으며 수평 유지 (IMU 는 아래 robot, 12-19)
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

// ---------------------------------------------------------------- 미션 (블루투스 앱, 12-18): mission_mega 의 제어 코어 qc::Robot 을 USB 조립 도구와 같이 돌림
//   블루투스 (HC-06) = 앱 프로토콜 (M · W · D · H · C · Z · P · E · S · T · X · B, rise · sit), 상태 줄 T 5 Hz + 관절각 J 5 Hz.
//   서보 주인은 하나: USB 로 서보 · 바퀴를 움직이는 명령이 오면 도구, rise 나 앱 주행이 오면 미션 (도구가 쥐고 있던 자세에서 2 초에 넘어감).
//   rise · sit 은 루프 안에서 20 ms 씩 (멈춰 기다리지 않음, 다른 글자가 와도 안 끊김, E 만 그 자리에서 멈춤).
#include "qc_robot.h"
#include "qc_rig_climb.h"                                             // 12-19 미션 자동 턱 넘기 = 확정 리깅 표 (rig_to_header.py 가 만듦)
qc::Robot robot;
void wkLevel(float dt) { wk.level(robot.imu.up, dt); }
template <int N> struct TxQ {                                          // 블루투스 9600 bps 는 한 글자 1 ms → 큐에 넣고 송신 버퍼 비는 만큼만
  char b[N]; uint16_t h = 0, t = 0; uint16_t drop = 0;
  uint16_t room() const { return (uint16_t)((t + N - h - 1) % N); }
  void line(const char *s) {
    uint16_t n = strlen(s) + 1;
    if (n > room()) { drop++; return; }
    while (*s) { b[h] = *s++; h = (h + 1) % N; }
    b[h] = '\n'; h = (h + 1) % N;
  }
  void pump(HardwareSerial &p) { int k = p.availableForWrite(); while (k-- > 0 && t != h) { p.write(b[t]); t = (t + 1) % N; } }
};
TxQ<320> btQ;
void btSay(const char *s) { btQ.line(s); }
// ---------------------------------------------------------------- RAM 스택 여유 (12-19): 부팅 때 빈 RAM 을 무늬로 칠하고, 스택이 가장 깊이 내려왔을 때 남은 양을 잼
extern uint8_t __bss_end; extern uint8_t *__brkval;
void stackPaint() { uint8_t *p = __brkval ? __brkval : &__bss_end; uint8_t *sp = (uint8_t *)SP; while (p < sp - 24) *p++ = 0xC5; }
int stackMinFree() { uint8_t *p = __brkval ? __brkval : &__bss_end; int n = 0; while (p < (uint8_t *)SP && *p == 0xC5) { p++; n++; } return n; }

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
int16_t usHist[5][3] = {{-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}};   // 12-19: 센서마다 최근 3 번 [mm], −1 = 없음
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
// 12-19: ppm 환산 · 부팅 때 기준 잡기 없앰 → 원시 ADC (0–1023, 4 번 평균) 로 판단. 깨끗한 공기 12–21 (모듈 부하 1 kΩ 라 바닥 근처),
//   ppm 환산은 바닥 근처 ADC 1–2 흔들림에 몇 배씩 뛰고 부팅 때 기준이 어긋나면 1,000 ppm 넘게 나옴. 경보 문턱 (cfg.gasAlarm) 도 ADC.
float mqAdc(int k) { int s = 0; for (int n = 0; n < 4; n++) s += analogRead(MQ_PIN[k]); return s * 0.25f; }
bool swState[2] = {false, false}; uint8_t swCnt[2] = {0, 0};
float swRead(int k) {                                                  // 떨림 40 ms 거른 눌림 → 제어 코어 IR 포화값 10
  bool raw = digitalRead(SW_PIN[k]) == LOW;
  if (raw != swState[k]) { if (++swCnt[k] >= 2) { swState[k] = raw; swCnt[k] = 0; } } else swCnt[k] = 0;
  return swState[k] ? 10.0f : 0.0f;
}
// 미션 설정 저장: EEPROM 128 번지부터 (조립 도구는 0–55)
struct MsnSaved { uint8_t magic; float gas, dref, vfwd, h; uint8_t walk; float wh; uint8_t lv; float mz; uint8_t side; int16_t par[qc::NPAR]; };   // 0x5A = 좌우 기울기 보정 par[13] 까지, 0x59 = 대각 최소 거리 par[12] 까지, 0x58 = 피하기 파라미터 par[11] 까지, 0x57 = 턱 감지 후 후진 par[6] 까지, 0x56 (12-19) = 코스 파라미터 6 개, 0x55 = 코스 따라갈 벽 side (1 왼쪽), 0x54 = 미로 칸 폭 mz, 0x53 = 수평 유지 lv, 0x52 = wh 까지, 0x51 = wh 없음
void msnLoadCfg() {
  MsnSaved s; EEPROM.get(128, s); if (s.magic < 0x51 || s.magic > 0x5A) return;
  robot.cfg.gasAlarm = s.gas; robot.cfg.dRef = s.dref; robot.cfg.vFwd = s.vfwd; robot.cfg.bodyH = s.h;
  if (s.magic >= 0x52 && s.wh == s.wh) robot.cfg.walkH = qc::clampWalkH(s.wh);
  if (s.magic >= 0x53) robot.cfg.level = s.lv != 0;
  if (s.magic >= 0x54 && s.mz == s.mz) robot.cfg.mazeCell = qc::clampf(s.mz, 0.30f, 1.20f);
  if (s.magic >= 0x55) robot.cfg.wallLeft = s.side == 1;
  if (s.magic >= 0x56) for (int i = 0; i < (s.magic >= 0x5A ? qc::NPAR : s.magic >= 0x59 ? 13 : s.magic >= 0x58 ? 12 : s.magic >= 0x57 ? 7 : 6); i++) robot.cfg.par[i] = (int16_t)qc::clampf(s.par[i], qc::PAR_LO[i], qc::PAR_HI[i]);
}
void msnSaveCfg() { MsnSaved s{0x5A, robot.cfg.gasAlarm, robot.cfg.dRef, robot.cfg.vFwd, robot.cfg.bodyH, (uint8_t)robot.cfg.walk, robot.cfg.walkH, (uint8_t)robot.cfg.level, robot.cfg.mazeCell, (uint8_t)robot.cfg.wallLeft, {}};
  for (int i = 0; i < qc::NPAR; i++) s.par[i] = robot.cfg.par[i];
  EEPROM.put(128, s); }

// 다리: 펌웨어 관절각 q [rad] (네 다리 같은 규약) ↔ 도구 URDF 각 allq [deg] = 좌우 × q
const float QH_REST = -49.5f, QK_REST = 151.0f;                        // 바닥에 놓고 힘 뺀 자세 (12-17 사진)
const float RAMP_S = 2.0f, SIT_H = 0.090f;
enum { R_NONE, R_UP, R_SIT, R_TAKE, R_SWAP };                        // R_SWAP (12-19) = 4족 ↔ 바퀴: 앉기 1.5 s → 바꾸기 → 일어나기 2 s (그 모드 서 있는 자세)                                // R_UP = 일어나기 (12-17 그대로: 누운 → 90 mm 0.66 s → 160 mm 1.34 s, 끝나면 도구가 그 자세 쥠), R_TAKE = 앱 주행 시작 때 지금 자세 → 미션 자세
bool msnOn = false; uint8_t ramp = R_NONE; bool swapTo = false, swapped = false;
const float SWAP_SIT = 1.5f;
float msnT = 0, rampT0 = 0, qFrom[8], qOut[8];
int16_t wLast[2] = {-9999, -9999};
// 12-19 좌우 기울기 보정 (실기: 일어서면 왼쪽으로 기울어 GUI 전체 자세 좌우 기울기 오른쪽 11° 에서 수평).
// GUI body_pose 와 같은 식: 다리 길이 −= PX · tan(롤) → 오른쪽 짧게 · 왼쪽 길게. 미션 자세 (일어나기 · 걷기 · 바퀴 · 앉기) 가 나가는 qToTool 에서만.
// 턱 넘기 리깅 표 · GUI 조립 명령 (q · g · a) 은 그대로. sgn −1 = 되돌리기 (지금 서보 각에서 출발할 때 두 번 안 들어가게).
void rollTrim(float q[8], float sgn) {
  float t = sgn * tanf(robot.cfg.par[qc::NPAR - 1] * 0.1f * qc::DEG);
  if (t == 0) return;
  for (int l = 0; l < 4; l++) {
    float qh = q[2 * l], qk = q[2 * l + 1], d = 2 * qc::L_LINK * cosf(qk / 2), ph = qh + qk / 2;
    qc::ik(d * sinf(ph), -d * cosf(ph) + qc::PX[l] * t, q[2 * l], q[2 * l + 1]);
  }
}
void qToTool(const float q0[8]) {
  float q[8]; for (int k = 0; k < 8; k++) q[k] = q0[k];
  rollTrim(q, 1);
  for (int k = 0; k < 8; k++) { float d = WK_SIDE[k / 2] * q[k] * 57.29578f; clampDeg(k, d); allq[k] = d; chUs(chn[k], usOf(k, d)); }
  if (sel >= 0) cur = allq[sel];
}
void poseH(float q[8], float h) { float qk = 2 * acosf(h / 0.2f); for (int l = 0; l < 4; l++) { q[2 * l] = -qk / 2; q[2 * l + 1] = qk; } }
void pose90(float q[8]) { poseH(q, SIT_H); }
int legsState() {                                                      // 1 = 미션이 세움, 2 = 도구가 8 개 다 쥠, 0 = 힘 빠진 관절 있음
  if (msnOn && ramp == R_NONE) return 1;
  if (ramp != R_NONE) return 3;                                        // 3 = 일어나는 · 앉는 중
  for (int k = 0; k < 8; k++) if (isnan(allq[k])) return 0;
  return 2;
}
void sayLegs() { char l[10]; snprintf(l, sizeof l, "LEGS,%d", legsState()); btSay(l); }
void reportQ() {
  Serial.print(F("@Q"));
  for (int k = 0; k < 8; k++) { Serial.print(','); if (isnan(allq[k])) Serial.print(F("nan")); else Serial.print(allq[k], 1); }
  Serial.println();
}
void wheelsMsn(float uL, float uR, bool lock, bool coast) {            // −1…1, 0 이나 잠금 = 브레이크 (IN1 = IN2 = 켬), coast 면 0 = 풀림 (IN1 = IN2 = 끔). 바뀔 때만 I2C
  float u[2] = {uL, uR};
  for (int i = 0; i < 2; i++) {
    bool brake = lock || fabsf(u[i]) < 0.02f;
    if (brake && coast && !lock) {                                     // 12-19: 턱 넘기 중 발 옮길 때 바퀴가 같이 돌게
      if (wLast[i] == 32767) continue;
      wLast[i] = 32767; pcaDuty(W_IN1[i], 0); pcaDuty(W_IN2[i], 0); pcaDuty(W_EN[i], 0);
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
// ---------------------------------------------------------------- 미션 자동 턱 넘기 = 리깅 표 재생 (12-19)
//   미션 턱 넘기가 다가감 · 밀기로 앞바퀴를 턱 면에 붙이고 '무게 뒤로' 로 넘어가는 순간 이 표로 넘김 (climber 는 멈춤).
//   리깅 앱과 같게: 단계 사이 각을 시간으로 잇고, 관절마다 90°/s 로 따라감, 바퀴 = 표 세기 (0 = 풀림).
//   끝 = 다리 상태를 주행 127 mm 로 맞추고 climber 성공 → 미션이 원래대로 이어감. 50° 넘게 기울거나 E 면 그 자리에서 멈추고 실패.
bool rigOn = false, rigTool = false; uint8_t rigI = 0; float rigT0 = 0, rigLast = 0; int16_t rigW[2] = {0, 0};
float (&rigQ0)[8] = qFrom, (&rigOut)[8] = qOut;                        // 12-19 RAM: 일어나기 · 앉기 배열을 같이 씀 (리깅은 ramp 없을 때만 돎)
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
  wLast[0] = wLast[1] = -9999; wheelsMsn(0, 0, true, false);         // 12-19: 일어나기 · 앉기 · 넘어가는 동안 바퀴 브레이크 (풀린 바퀴가 따로 굴러 몸이 도는 것 막음)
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
    bool twoStage = ramp == R_UP;                                       // 12-17 실기에서 잘 된 그대로: 90 mm 까지 0.66 s, 160 mm 까지 1.34 s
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
bool msnReady() { return msnOn && ramp == R_NONE; }

void interferenceTest() {                                              // 대기에서만: 혼자 쏠 때와 옆 센서 바로 뒤에 쏠 때 비교
  char line[96];
  for (int k = 0; k < 5; k++) {
    float a[7], b[7]; int na = 0, nb = 0;
    for (int n = 0; n < 7; n++) { delay(30); float v = usBlocking(k); if (!qc::isNone(v)) a[na++] = v; }
    for (int n = 0; n < 7; n++) {
      delay(30); int j = (k + 1) % 5;
      digitalWrite(US_TRIG[j], HIGH); delayMicroseconds(10); digitalWrite(US_TRIG[j], LOW); delayMicroseconds(1500);
      float v = usBlocking(k); if (!qc::isNone(v)) b[nb++] = v;
    }
    float ma = na ? qc::median(a, na) : qc::NONE, mb = nb ? qc::median(b, nb) : qc::NONE;
    qc::fmt(line, sizeof line, QC_F("XT,%d,alone_cm=%d,miss=%d/7,after_cm=%d,miss=%d/7,%s"), k, qc::isNone(ma) ? -1 : (int)lroundf(ma * 100), 7 - na,
        qc::isNone(mb) ? -1 : (int)lroundf(mb * 100), 7 - nb, (!qc::isNone(ma) && !qc::isNone(mb) && fabsf(ma - mb) > 0.05f) ? "INTERFERE" : "OK");
    btSay(line);
    while (btQ.t != btQ.h) btQ.pump(Serial3);
  }
}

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
  if (p[0] == 'X') { if (!msnOn && ramp == R_NONE) interferenceTest(); else btSay("ERR,X,idle_only"); return; }
  if (p[0] == 'B') {
    qc::fmt(buf, sizeof buf, QC_F("LINK,bt_baud=9600,bt_rx=%lu,bt_drop=%u,legs=%d,stack_free=%d"), btBytes, btQ.drop, legsState(), stackMinFree());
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
  if (p[0] == 'W') {                                                   // 4족 ↔ 바퀴 (12-19 사용자: 바꿀 때 앉기 · 일어나기 한 번씩)
    bool on = atoi(p + (p[1] == ',' ? 2 : 1)) != 0;
    int ls = legsState();
    if (ramp != R_NONE) { btSay("ERR,W,busy"); return; }
    if (ls == 0 || on == robot.walk) { robot.cmd(p); return; }        // 힘 빠짐: 표시만 (일어날 때 그 모드) · 같은 모드: 그대로
    robot.cmd("M,I"); swapTo = on; swapped = false;
    rampStart(R_SWAP); btSay(on ? "SWAP,1" : "SWAP,0"); return;
  }
  bool moves = p[0] == 'D' || p[0] == 'R' || (p[0] == 'M' && (p[1] == ',' ? p[2] : p[1]) != 'I');   // R = 가스 경보 확인 뒤 이어가기 (12-19)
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
// @C,시각 cs,단계,다리단계,든다리,피치 0.1°,롤 0.1°,앞뒤높이차 mm,기준높이차 mm,주행거리 mm,무게중심보정 mm,다리길이 mm ×4,발앞뒤 mm ×4,바퀴 % ×2
uint32_t mClb = 0;
void climbDbg() {
  const qc::Climber &c = robot.climber; const qc::Legs &g = robot.legs;
  auto mm = [](float v) { return (int)lroundf(v * 1000); };
  char b[150];
  int n = snprintf(b, sizeof b, "@C,%ld,%d,%d,%d,%d,%d,%d,%d,%d,%d", (long)lroundf(msnT * 100), (int)c.st, (int)c.ph, c.si,
      (int)lroundf(robot.imu.pitchDeg * 10), (int)lroundf(asinf(qc::clampf(-robot.imu.up[0], -1, 1)) / qc::DEG * 10),
      mm(robot.climber.hdiffC()), mm(c.Hlvl), mm(c.odo), mm(c.comAdj));
  for (int i = 0; i < 4; i++) n += snprintf(b + n, sizeof b - n, ",%d", mm(g.L[i]));
  for (int i = 0; i < 4; i++) n += snprintf(b + n, sizeof b - n, ",%d", mm(g.y[i]));
  snprintf(b + n, sizeof b - n, ",%d,%d", (int)lroundf(robot.wheelL() * 100), (int)lroundf(robot.wheelR() * 100));
  Serial.println(b);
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
    { float raw = usResult(usK); usCm[usK] = qc::isNone(raw) ? -1 : raw * 100; usVal[usK] = usK >= 3 ? usMed(usK, raw) : raw; }   // @E 는 원시, 미션 옆 (L R) 은 중앙값 (앞은 늦으면 벽 접촉 늘어 원시, SIL 12-19)
    usK = (usK + 1) % 5; usFire(usK);
  }
  if (now - mLeg >= 20000) {                                           // 50 Hz 다리
    float dt = (now - mLeg) * 1e-6f; mLeg = now;
    robot.ir[0] = swRead(0); robot.ir[1] = swRead(1);
    robot.tick50(msnT, dt);
    legsTick();
    if (robot.climbing && now - mClb >= 100000) { mClb = now; climbDbg(); }   // 턱 넘기 디버그 10 Hz (USB, GUI 가 파일로)
    if (msnReady()) wheelsMsn(robot.wheelL(), robot.wheelR(), robot.lock, robot.coast);
  }
  if (now - mCtl >= 66667) {                                           // 15 Hz 판단
    float dt = (now - mCtl) * 1e-6f; mCtl = now;
    for (int k = 0; k < 5; k++) robot.us[k] = usVal[k];
    robot.mq2 = qc::maxf(mqAdc(0), mqAdc(1));                         // 원시 ADC (12-19)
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
// ---------------------------------------------------------------- 조립 도구 수평 유지 (12-18, 시험용)
//   lv on = 지금 쥔 8 관절 자세를 발 위치로 바꿔 qc::Legs 에 넣고, 앱 바퀴 주행 수평 유지와 같은 식 (sense → update, K_LEVEL) 을 50 Hz 로.
//   높이 목표 = 지금 높이 (자세로 옮겨 가지 않음). 바퀴 wh · 센서 명령에는 계속, 서보 명령 · rise · sit · 미션 · E 면 꺼짐. lv off = 그 자리에서 멈춤.
qc::Legs lvLegs;
unsigned long lvMs = 0, lvRepMs = 0;
bool lvCmd(char *s) {
  if (!(s[0] == 'l' && s[1] == 'v' && (s[2] == ' ' || s[2] == 0))) return false;
  char *p = s + 2; while (*p == ' ') p++;
  if (!strncmp(p, "off", 3)) { lvOn = false; Serial.println(F("수평 유지 끔 (지금 자세 그대로)")); reportQ(); return true; }
  if (msnOn || ramp != R_NONE) { Serial.println(F("!! 미션이 다리를 쥐고 있음 (lv 안 켬)")); return true; }
  float y[4], L[4], m = 1;
  for (int i = 0; i < 4; i++) {
    if (isnan(allq[2 * i]) || isnan(allq[2 * i + 1])) { Serial.println(F("!! 8 관절이 모두 켜져 있어야 함 (일어나기 먼저)")); return true; }
    float qh = WK_SIDE[i] * allq[2 * i] / 57.29578f, qk = WK_SIDE[i] * allq[2 * i + 1] / 57.29578f;
    float d = 2 * qc::L_LINK * cosf(qk / 2), ph = qh + qk / 2;
    y[i] = d * sinf(ph); L[i] = d * cosf(ph); m = min(m, L[i]);
    if (qk < 0.05f || L[i] < qc::H_MIN - 0.03f || L[i] > qc::reachLen(y[i]) - 0.003f) {
      Serial.print(F("!! 수평 유지는 무릎 뒤로 접힌 서 있는 자세만 (")); Serial.print(FPSTR(J[2 * i].ab)); Serial.print(F(" 다리 높이 "));
      Serial.print(L[i] * 1000, 0); Serial.println(F(" mm, 62–185 mm 범위)")); return true;
    }
  }
  lvLegs.init(m); lvLegs.setLegs(y, L); lvLegs.k = qc::K_LEVEL;
  lvOn = true; lvMs = millis();
  Serial.print(F("수평 유지 켬 (지금 높이 ")); Serial.print(m * 1000, 0); Serial.println(F(" mm 기준, 앱 바퀴 주행과 같은 식). lv off 로 끔"));
  return true;
}
void lvPoll() {
  if (!lvOn) return;
  if (msnOn || ramp != R_NONE) { lvOn = false; Serial.println(F("수평 유지 끔 (미션이 다리를 쥠)")); return; }
  unsigned long now = millis();
  if (now - lvMs < 20) return;
  float dt = (now - lvMs) / 1000.0f; if (dt > 0.05f) dt = 0.05f;
  lvMs = now;
  lvLegs.sense(robot.imu.up); lvLegs.update(dt);
  float q[8]; lvLegs.q(q); qToTool(q);
  if (now - lvRepMs >= 200) { lvRepMs = now; reportQ(); }
}

// 켤 때: PCA 가 8 관절 모두 서보 펄스를 내고 있으면 (메가만 다시 켜짐) 그 자세를 allq 로 읽고 그대로 둠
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
#else
#define HAS_SENS 0
#endif

// ---------------------------------------------------------------- 명령
void handle(char *s) {
  while (*s == ' ') s++;
#if HAS_SENS
  if (s[0] == 'b' && s[1] == 't' && s[2] == ' ') {                  // bt 글 → 블루투스 (대소문자 그대로)
    Serial3.println(s + 3);
    Serial.print(F("블루투스로 보냄: ")); Serial.println(s + 3);
    return;
  }
  if (!strncmp(s, "msn ", 4)) { msnUsb = true; msnBtLine(s + 4); msnUsb = false; return; }       // msn 줄 → 앱이 보낸 줄과 똑같이 미션으로 (GUI 바퀴 주행 = 앱 조이스틱 경로, 수평 유지 포함, 12-18)
#endif
  for (char *p = s; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
  if (!*s) return;
#if HAS_SENS
  if (!strcmp_P(s, PSTR("rise"))) { msnRise(); return; }
  if (!strcmp_P(s, PSTR("sit"))) { msnSit(); return; }
  {                                                                   // 서보 · 바퀴를 움직이는 USB 명령이면 미션은 놓음 (읽기만 하는 명령은 그대로)
    bool ro = !strncmp(s, "sens", 4) || !strcmp_P(s, PSTR("mem")) || !strcmp_P(s, PSTR("help")) || !strcmp_P(s, PSTR("?")) || !strcmp_P(s, PSTR("h")) || !strcmp_P(s, PSTR("list")) || !strcmp_P(s, PSTR("l"))
           || !strcmp_P(s, PSTR("p")) || !strcmp_P(s, PSTR("dump")) || !strcmp_P(s, PSTR("scan")) || (s[0] == 'b' && s[1] == 't' && s[2] == ' ');
    if (!ro) msnRelease();
  }
  if (!strcmp_P(s, PSTR("mem"))) { Serial.print(F("RAM: 스택이 가장 깊을 때 남은 여유 ")); Serial.print(stackMinFree()); Serial.print(F(" B (부팅 뒤 최소, 0 이면 넘친 것)")); Serial.println(); return; }
  if (sensCmd(s)) return;
  if (lvCmd(s)) return;
  if (lvOn) { lvOn = false; Serial.println(F("수평 유지 멈춤 (다른 명령)")); }
  if (wkCmd(s)) return;
  if (wkOn) { wkOn = wkStop = false; Serial.println(F("걷기 멈춤 (다른 명령)")); }
  if (rigCmd(s)) return;
  rigToolStop(F("다른 명령"));
#endif

  if (!strcmp_P(s, PSTR("help")) || !strcmp_P(s, PSTR("?")) || !strcmp_P(s, PSTR("h"))) { help(); return; }
  if (!strcmp_P(s, PSTR("list")) || !strcmp_P(s, PSTR("l"))) { for (int i = 0; i < 8; i++) printJoint(i); return; }
  int n = findJoint(s);
  if (n >= 0) { select(n); return; }
  if (!strcmp_P(s, PSTR("off"))) { off(); Serial.println(F("출력 끔 (서보 빼도 됨)")); return; }
#if USE_PCA9685
  if (!strcmp_P(s, PSTR("cal")) || (s[0] == 'c' && s[1] == 'a' && s[2] == 'l' && s[3] == ' ')) {   // PCA9685 펄스 보정
    float P = atof(s + 3);
    if (P <= 0) {
      Serial.println(F("PCA9685 15 번 채널 → D8 로 주기 재는 중..."));
      chUs(CAL_CH, 1500); delay(60);
      P = measurePeriod();
      chOff(CAL_CH);
      if (P <= 0) { Serial.println(F("!! D8 에 펄스가 안 들어옴: PCA9685 15 번 채널의 신호 핀(노랑) → " BOARD " D8 점퍼를 확인하세요")); return; }
    }
    if (P < 15000 || P > 25000) { Serial.print(F("!! 잰 주기가 이상함: ")); Serial.println(P, 0); return; }
    pcaPeriod = P; pcaCal = true;
    saveEe();
    Serial.print(F("PCA9685 실제 주기 ")); Serial.print(P, 0); Serial.print(F(" us (")); Serial.print(1e6 / P, 2);
    Serial.print(F(" Hz, 발진기 약 ")); Serial.print(25.0 * 20000.0 / P, 2); Serial.println(F(" MHz). 펄스 보정 적용·저장. 점퍼는 빼도 됨"));
    if (!isnan(cur)) writeDeg(cur);
    return;
  }
  if (!strcmp_P(s, PSTR("scan"))) { i2cScan(); Serial.println(pcaFound() ? F("PCA9685 찾음 (0x40)") : F("!! PCA9685 0x40 없음")); if (pcaFound()) outBegin(); return; }
#endif
  if (!strcmp_P(s, PSTR("alloff"))) { outAllOff(); cur = NAN; for (int k = 0; k < 8; k++) allq[k] = NAN; Serial.println(F("전부 힘 뺌")); return; }
#if USE_PCA9685
  if (!strncmp(s, "arm ", 4)) {                                      // arm 시작 8 개 목표 8 개: 힘 빠진 관절은 시작 자세(누운 자세)로 켜고 8 개 같이 12°/s 로 목표까지 (12-17)
    float v[16]; char *p = s + 3; int m = 0;
    while (m < 16) {
      while (*p == ' ' || *p == ',') p++;
      char *e; float x = strtod(p, &e);
      if (e == p) break;
      v[m++] = x; p = e;
    }
    if (m != 8 && m != 16) { Serial.println(F("!! arm 뒤에 각도 8 개 (목표) 또는 16 개 (시작 8 · 목표 8)")); return; }
    float tg[8], st0[8], maxd = 0; int n = 0;
    for (int k = 0; k < 8; k++) {
      tg[k] = v[m == 16 ? 8 + k : k]; clampDeg(k, tg[k]);
      float s0 = v[k]; clampDeg(k, s0);
      if (isnan(allq[k])) { st0[k] = (m == 16) ? s0 : tg[k]; n++; } else st0[k] = allq[k];
      maxd = max(maxd, fabs(tg[k] - st0[k]));
    }
    for (int k = 0; k < 8; k++) if (isnan(allq[k])) { allq[k] = st0[k]; chUs(chn[k], usOf(k, st0[k])); }   // 8 개 동시에 켬
    if (n) delay(400);                                               // 켜진 자세에서 잠깐 멈춤
    const float ARM_DEG_PER_S = 12.0;                             // 12-17 사용자: 천천히
    int steps = max(1, (int)(maxd / (ARM_DEG_PER_S * 0.02) + 0.5));
    for (int i = 1; i <= steps; i++) {
      float a = (float)i / steps;
      for (int k = 0; k < 8; k++) { allq[k] = st0[k] + a * (tg[k] - st0[k]); chUs(chn[k], usOf(k, allq[k])); }
      if (sel >= 0) cur = allq[sel];
      if (i < steps) { delay(20); if (Serial.available()) break; }
    }
    Serial.print(F("ARM: 힘 빠졌던 관절 ")); Serial.print(n); Serial.print(F(" 개를 누운 자세로 켜고 ")); Serial.print(maxd, 0); Serial.println(F("° 를 12°/s 로 올림"));
    Serial.print(F("@Q"));
    for (int k = 0; k < 8; k++) { Serial.print(','); Serial.print(allq[k], 1); }
    Serial.println();
    return;
  }
  if (s[0] == 'q' && (s[1] == ' ' || s[1] == ',')) {                  // 전체 자세: q a0 … a7 (URDF 각, 펌웨어 관절 순서)
    float tg[8];
    char *p = s + 1;
    for (int k = 0; k < 8; k++) {
      while (*p == ' ' || *p == ',') p++;
      char *e; tg[k] = strtod(p, &e);
      if (e == p) { Serial.println(F("!! q 뒤에 각도 8 개 (fhl fkl fhr fkr thl tkl thr tkr 순서)")); return; }
      p = e;
      clampDeg(k, tg[k]);
    }
    float st0[8], maxd = 0;
    for (int k = 0; k < 8; k++) { st0[k] = isnan(allq[k]) ? tg[k] : allq[k]; maxd = max(maxd, fabs(tg[k] - st0[k])); }
    int steps = max(1, (int)(maxd / (MOVE_DEG_PER_S * 0.02) + 0.5));   // 20 ms 마다, 가장 많이 가는 관절이 90°/s
    for (int n = 1; n <= steps; n++) {
      float a = (float)n / steps;
      for (int k = 0; k < 8; k++) { allq[k] = st0[k] + a * (tg[k] - st0[k]); chUs(chn[k], usOf(k, allq[k])); }
      if (sel >= 0) cur = allq[sel];
      if (n < steps) { delay(20); if (Serial.available()) break; }      // 새 명령이 오면 그 자리에서 멈추고 그 명령으로
    }
    Serial.print(F("@Q"));
    for (int k = 0; k < 8; k++) { Serial.print(','); if (isnan(allq[k])) Serial.print(F("nan")); else Serial.print(allq[k], 1); }
    Serial.println();
    return;
  }
#endif
#if USE_PCA9685
  if (!strcmp_P(s, PSTR("all"))) {                                            // 8 개 모두 0° (조립 확인)
    for (int k = 0; k < 8; k++) { chUs(chn[k], usOf(k, 0)); allq[k] = 0; delay(120); }
    if (sel >= 0) cur = 0;
    Serial.println(F("8 개 모두 0° (다리 편 상태)"));
    return;
  }
#endif
  if (!strcmp_P(s, PSTR("reset"))) { defaults(); saveEe(); Serial.println(F("전부 기본값으로 되돌리고 저장함")); return; }
  if (!strcmp_P(s, PSTR("p"))) { printFirmware(); return; }
  if (!strcmp_P(s, PSTR("dump"))) { dump(); return; }

  if (!needSel()) return;
  int i = sel;
  if (!strcmp_P(s, PSTR("save"))) { saveEe(); Serial.print(FPSTR(J[i].ab)); Serial.println(F(" 방향·보정·채널 저장함")); return; }
#if USE_PCA9685
  if (s[0] == 'c' && s[1] == 'h') {
    int c = atoi(s + 2);
    if (c < 0 || c > 15) { Serial.println(F("채널은 0~15")); return; }
    off();
    chn[i] = (uint8_t)c;
    Serial.print(F("채널 ")); Serial.print(c); Serial.println(F(" 로 바꿈 (힘 뺀 상태). z 로 움직여 보고 save"));
    return;
  }
#endif
  if (s[0] == 'g' && (s[1] == ' ' || (s[1] >= '0' && s[1] <= '9') || s[1] == '-')) {   // 바로 이동 (출력 글 없음)
    float tgt = atof(s + 1);
    clampDeg(i, tgt);
    writeDeg(tgt);
    return;
  }
  if (!strcmp_P(s, PSTR("z"))) { moveTo(0); printJoint(i); return; }
  if (!strcmp_P(s, PSTR("c"))) { moveTo(mid(i)); printJoint(i); return; }
  if (!strcmp_P(s, PSTR("lo"))) { moveTo(J[i].lo); printJoint(i); return; }
  if (!strcmp_P(s, PSTR("hi"))) { moveTo(J[i].hi); printJoint(i); return; }
  if (!strcmp_P(s, PSTR("sw"))) {
    Serial.println(F("왕복: 아래 제한 → 위 제한 → 0°"));
    if (moveTo(J[i].lo) && moveTo(J[i].hi)) moveTo(0);
    printJoint(i); return;
  }
  if (!strcmp_P(s, PSTR("r"))) {
    sgn[i] = -sgn[i];
    Serial.print(F("방향 뒤집음 → ")); Serial.println(sgn[i] > 0 ? F("+") : F("-"));
    if (!isnan(cur)) writeDeg(cur);
    Serial.println(F("  save 로 저장"));
    return;
  }
  if (!strcmp_P(s, PSTR("+")) || !strcmp_P(s, PSTR("-")) || !strcmp_P(s, PSTR("++")) || !strcmp_P(s, PSTR("--"))) {
    if (isnan(cur)) { Serial.println(F("먼저 z 로 0° 로 보내세요")); return; }
    float d = (s[1] ? 10.0 : 1.0) * (s[0] == '+' ? 1 : -1);
    float tgt = cur + d;
    if (clampDeg(i, tgt)) Serial.println(F("  URDF 제한 끝"));
    moveTo(tgt);
    Serial.print(F("  ")); Serial.print(cur, 1); Serial.print(F("° = ")); Serial.print(usOf(i, cur)); Serial.print(F(" us"));
    printDir(i); Serial.println(F(" 반대로 움직였으면 r"));
    return;
  }
  if (s[0] == 'a' && (s[1] == ' ' || (s[1] >= '0' && s[1] <= '9') || s[1] == '-')) {
    float tgt = atof(s + 1);
    if (clampDeg(i, tgt)) { Serial.print(F("  URDF 제한 밖이라 ")); Serial.print(tgt, 0); Serial.println(F("° 에서 멈춤")); }
    moveTo(tgt); printJoint(i); return;
  }
  if (s[0] == 't') {
    if (!strcmp_P(s, PSTR("t+"))) trim[i] += 5;
    else if (!strcmp_P(s, PSTR("t-"))) trim[i] -= 5;
    else trim[i] = (int16_t)atoi(s + 1);
    if (trim[i] > 300) trim[i] = 300;
    if (trim[i] < -300) trim[i] = -300;
    if (!isnan(cur)) writeDeg(cur);
    Serial.print(F("보정 ")); Serial.print(trim[i]); Serial.print(F(" us (약 ")); Serial.print(trim[i] / US_PER_DEG, 1);
    Serial.println(F("°). save 로 저장"));
    return;
  }
  if (s[0] == 'u' && s[1] == 's') {
    int us = atoi(s + 2);
    if (us < US_MIN || us > US_MAX) { Serial.println(F("500~2500 사이로")); return; }
    outUs(us); cur = NAN;
    Serial.print(F("펄스 ")); Serial.print(us); Serial.println(F(" us (관절각 모름 상태, + / - 전에 z)"));
    return;
  }
  Serial.print(F("모르는 명령: ")); Serial.print(s); Serial.println(F("  (help)"));
}

// ---------------------------------------------------------------- 시작·루프
char buf[80];
uint8_t n = 0;

void setup() {
  stackPaint();
  Serial.begin(115200);
  Serial.println(F("\nservo_zero_assembly 시작 (" BOARD ")"));
  Serial.flush();                                      // 다 내보낸 뒤 I2C 시작 (우노에서 안 기다리면 켜지다 멈췄음, 12-05)
  outBegin();
  seedIfBlank();
  loadEe();
#if HAS_SENS
  bool held = pcaHeld();                               // 메가만 다시 켜짐 (USB 꽂기 · 업로드): PCA 가 쥐고 있던 자세를 읽고 그대로 (안 움직임)
  if (!held) { outAllOff(); for (int k = 0; k < 8; k++) allq[k] = NAN; }
#else
  outAllOff();                                         // 켜자마자 서보가 튀지 않게 전부 힘 뺀 채 시작
#endif
#if HAS_SENS
  sensBegin();                                         // 바퀴는 멈춘 채, 초음파 · 스위치 핀, 블루투스 Serial3 9600 (HC-06 TXD → 15, RXD ← 14)
#endif
  help();
  Serial.println();
  if (seeded) Serial.println(F("EEPROM 이 비어 있어 우노에서 맞춘 값 (firmware_values.txt, PCA 주기 17213 us) 으로 채움."));
  for (int i = 0; i < 8; i++) printJoint(i);
#if USE_PCA9685
  Serial.println();
  i2cScan();
  if (pcaFound()) Serial.println(F("PCA9685 찾음 (I2C 0x40)."));
  else Serial.println(F("!! PCA9685 가 0x40 에 안 보입니다: " I2C_PINS ", VCC 5V (V+ 와 따로), GND 연결을 확인하고 scan"));
  if (pcaCal) { Serial.print(F("PCA9685 펄스 보정됨: 주기 ")); Serial.print(pcaPeriod, 0); Serial.println(F(" us")); }
  else Serial.println(F("!! PCA9685 펄스 보정 안 됨: 이대로면 D9 때와 영점·각도가 다름. 15 번 채널 신호 → D8 점퍼 꽂고 cal"));
#endif
  Serial.println(F("\n관절을 고르세요 (예: fhr)."));
  dump();
#if HAS_SENS
  msnBegin();
  Serial.println(held ? F("다리: PCA 가 쥐고 있던 자세 그대로 (rise 나 앱 주행이면 여기서 2 초에 넘어감)") : F("다리: 힘 빠짐 (rise = 누운 자세에서 2 초에 일어나기)"));
  if (held) reportQ();
#endif
  st();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n) {
        buf[n] = 0;
        bool wh = buf[0] == 'w' && (buf[1] == 'h' || (buf[1] == 'k' && buf[3] != 'o'));   // wh·wk 숫자                       // 바퀴는 누르는 동안 0.1 초마다 와서 조용히
        if (buf[0] != 'g' && buf[0] != 'q' && !wh) { Serial.print(F("> ")); Serial.println(buf); }   // g·q 는 GUI 가 자주 보내서 되풀이 안 함
        n = 0;
        handle(buf);
        if (!wh) st();
      }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }
#if HAS_SENS
  sensPoll();
  wkPoll();
  msnPoll();
  lvPoll();
  rigPoll();
#endif
}

