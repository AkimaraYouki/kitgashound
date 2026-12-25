#include <Arduino.h>
#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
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

struct Joint {
  const char *urdf;  // URDF 관절 이름
  const char *ab;    // 약자 (앞 f / 뒤 t, 고관절 h / 무릎 k, 오른 r / 왼 l)
  const char *ko;
  int8_t side;       // 오른쪽 +1, 왼쪽 -1 (펌웨어 관절각 = side × URDF 각)
  bool knee;
  int16_t lo, hi;    // URDF 제한 [deg]
};

// 순서 = 펌웨어 관절 순서 (FL 고관절·무릎, FR, BL, BR)
const Joint J[8] = {
  {"front_hip_left",   "fhl", "앞왼 고관절",   -1, false, -90, 90},
  {"front_knee_left",  "fkl", "앞왼 무릎",     -1, true, -180, 0},
  {"front_hip_right",  "fhr", "앞오른 고관절", +1, false, -90, 90},
  {"front_knee_right", "fkr", "앞오른 무릎",   +1, true, -45, 135},
  {"tail_hip_left",    "thl", "뒤왼 고관절",   -1, false, -90, 90},   // URDF 에는 front_hip_left 로 이름이 겹쳐 있음
  {"tail_knee_left",   "tkl", "뒤왼 무릎",     -1, true, -180, 0},    // URDF 에는 front_knee_left 로 이름이 겹쳐 있음
  {"tail_hip_right",   "thr", "뒤오른 고관절", +1, false, -90, 90},
  {"tail_knee_right",  "tkr", "뒤오른 무릎",   +1, true, 0, 180},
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
#line 68 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void pcaWrite(uint8_t reg, uint8_t v);
#line 69 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void outBegin();
#line 84 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
bool pcaFound();
#line 85 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void i2cScan();
#line 94 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void chUs(uint8_t ch, int us);
#line 100 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void chOff(uint8_t ch);
#line 105 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void outUs(int us);
#line 106 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void outOff();
#line 107 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void outAllOff();
#line 109 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
float measurePeriod();
#line 138 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void saveEe();
#line 147 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void defaults();
#line 154 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void seedIfBlank();
#line 163 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void loadEe();
#line 180 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
float mid(int i);
#line 181 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
int usOf(int i, float deg);
#line 187 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void writeDeg(float deg);
#line 188 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void off();
#line 190 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
bool clampDeg(int i, float &deg);
#line 197 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
bool moveTo(float target);
#line 211 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void printDir(int i);
#line 218 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void printJoint(int i);
#line 232 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void help();
#line 274 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void printFirmware();
#line 293 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void st();
#line 301 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void dump();
#line 310 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
int findJoint(const char *s);
#line 322 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void select(int n);
#line 334 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
bool needSel();
#line 341 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void handle(char *s);
#line 485 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void setup();
#line 512 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void loop();
#line 68 "/home/parksuho/.claude/jobs/9d937131/tmp/sza_dbg/sza_dbg.ino"
void pcaWrite(uint8_t reg, uint8_t v) { Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.write(v); Wire.endTransmission(); }
void outBegin() {
  Serial.println(F("DBG Wire.begin")); Serial.flush();
  Wire.begin();
  Wire.setWireTimeout(25000, true);   // I2C 선이 잘못돼도 여기서 멈춰 버리지 않게 (25 ms 넘으면 포기, AVR 코어 1.8.3+)
  Serial.println(F("DBG 잠재우기")); Serial.flush();
  pcaWrite(0x00, 0x10); Serial.println(F("DBG 분주")); Serial.flush(); pcaWrite(0xFE, 121);                     // 50 Hz: 25 MHz / (4096 · 50) − 1
  Serial.println(F("DBG 깨우기")); Serial.flush();
  pcaWrite(0x00, 0x20); delay(1); Serial.println(F("DBG 재시작")); Serial.flush(); pcaWrite(0x00, 0xA0); Serial.println(F("DBG MODE2")); Serial.flush(); pcaWrite(0x01, 0x04);
  Serial.println(F("DBG PCA 설정 끝")); Serial.flush();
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
  Serial.print(J[i].ab); Serial.print(F(" ")); Serial.print(J[i].urdf); Serial.print(F(" (")); Serial.print(J[i].ko); Serial.print(F(")"));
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
  Serial.print(J[sel].ab); Serial.print(',');
  if (isnan(cur)) Serial.print(F("nan")); else Serial.print(cur, 1);
  Serial.print(','); Serial.print(isnan(cur) ? -1 : usOf(sel, cur));
  Serial.print(','); Serial.print(sgn[sel]); Serial.print(','); Serial.println(trim[sel]);
}
void dump() {
  Serial.println(USE_PCA9685 ? F("@M,PCA") : F("@M,D9"));   // GUI: 출력 방식
  for (int i = 0; i < 8; i++) {
    Serial.print(F("@J,")); Serial.print(i); Serial.print(','); Serial.print(J[i].ab); Serial.print(',');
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
    for (int i = 0; i < 8; i++) if (!strcmp(ab, J[i].ab)) return i;
  }
  for (int i = 0; i < 8; i++) if (!strcmp(s, J[i].urdf)) return i;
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

// ---------------------------------------------------------------- 명령
void handle(char *s) {
  while (*s == ' ') s++;
  for (char *p = s; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
  if (!*s) return;

  if (!strcmp(s, "help") || !strcmp(s, "?") || !strcmp(s, "h")) { help(); return; }
  if (!strcmp(s, "list") || !strcmp(s, "l")) { for (int i = 0; i < 8; i++) printJoint(i); return; }
  int n = findJoint(s);
  if (n >= 0) { select(n); return; }
  if (!strcmp(s, "off")) { off(); Serial.println(F("출력 끔 (서보 빼도 됨)")); return; }
#if USE_PCA9685
  if (!strcmp(s, "cal") || (s[0] == 'c' && s[1] == 'a' && s[2] == 'l' && s[3] == ' ')) {   // PCA9685 펄스 보정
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
  if (!strcmp(s, "scan")) { i2cScan(); Serial.println(pcaFound() ? F("PCA9685 찾음 (0x40)") : F("!! PCA9685 0x40 없음")); if (pcaFound()) outBegin(); return; }
#endif
  if (!strcmp(s, "alloff")) { outAllOff(); cur = NAN; for (int k = 0; k < 8; k++) allq[k] = NAN; Serial.println(F("전부 힘 뺌")); return; }
#if USE_PCA9685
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
  if (!strcmp(s, "all")) {                                            // 8 개 모두 0° (조립 확인)
    for (int k = 0; k < 8; k++) { chUs(chn[k], usOf(k, 0)); allq[k] = 0; delay(120); }
    if (sel >= 0) cur = 0;
    Serial.println(F("8 개 모두 0° (다리 편 상태)"));
    return;
  }
#endif
  if (!strcmp(s, "reset")) { defaults(); saveEe(); Serial.println(F("전부 기본값으로 되돌리고 저장함")); return; }
  if (!strcmp(s, "p")) { printFirmware(); return; }
  if (!strcmp(s, "dump")) { dump(); return; }

  if (!needSel()) return;
  int i = sel;
  if (!strcmp(s, "save")) { saveEe(); Serial.print(J[i].ab); Serial.println(F(" 방향·보정·채널 저장함")); return; }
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
  if (!strcmp(s, "z")) { moveTo(0); printJoint(i); return; }
  if (!strcmp(s, "c")) { moveTo(mid(i)); printJoint(i); return; }
  if (!strcmp(s, "lo")) { moveTo(J[i].lo); printJoint(i); return; }
  if (!strcmp(s, "hi")) { moveTo(J[i].hi); printJoint(i); return; }
  if (!strcmp(s, "sw")) {
    Serial.println(F("왕복: 아래 제한 → 위 제한 → 0°"));
    if (moveTo(J[i].lo) && moveTo(J[i].hi)) moveTo(0);
    printJoint(i); return;
  }
  if (!strcmp(s, "r")) {
    sgn[i] = -sgn[i];
    Serial.print(F("방향 뒤집음 → ")); Serial.println(sgn[i] > 0 ? F("+") : F("-"));
    if (!isnan(cur)) writeDeg(cur);
    Serial.println(F("  save 로 저장"));
    return;
  }
  if (!strcmp(s, "+") || !strcmp(s, "-") || !strcmp(s, "++") || !strcmp(s, "--")) {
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
    if (!strcmp(s, "t+")) trim[i] += 5;
    else if (!strcmp(s, "t-")) trim[i] -= 5;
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
  Serial.begin(115200);
  Serial.println(F("\nDBG 시작")); Serial.flush();
  outBegin();
  Serial.println(F("DBG outBegin 끝")); Serial.flush();
  seedIfBlank();
  loadEe();
  Serial.println(F("DBG EEPROM 끝, 전부 끔 시작")); Serial.flush();
  outAllOff();
  Serial.println(F("DBG 전부 끔 끝")); Serial.flush();                                         // 켜자마자 서보가 튀지 않게 전부 힘 뺀 채 시작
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
  st();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n) {
        buf[n] = 0;
        if (buf[0] != 'g' && buf[0] != 'q') { Serial.print(F("> ")); Serial.println(buf); }   // g·q 는 GUI 가 자주 보내서 되풀이 안 함
        n = 0;
        handle(buf);
        st();
      }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }
}

