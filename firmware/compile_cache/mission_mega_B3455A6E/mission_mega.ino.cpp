#line 1 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
// mission_mega — 아두이노 메가 2560 + 블루투스 모듈 (HC-05 / HC-06) 펌웨어. 제어는 qc_*.h (ESP32 판·PC SIL 과 같은 코드, 심볼릭 링크).
//   모드: 대기 / 수동 (바퀴·걷기, 4 방향) / 코스 (벽 따라가기·문 가스 측정·장애물 회피·턱 넘기, 바퀴·걷기) / 미로 (칸 단위 오른손 법칙)
//   주기: IMU 200 Hz, 다리 50 Hz, 판단 15 Hz (초음파 5 개를 13 ms 씩 차례로), 상태 줄 5 Hz.
//   통신: 블루투스 모듈 하나로 명령·상태 줄·설정·가스 경보 전부 (Serial3). USB 시리얼 115200 에도 같은 명령·출력.
//   다리 (12-17): 켤 땐 절대 안 움직임. PCA 채널을 읽어 서보가 이미 힘을 받고 있으면 그 자세를 기억만 하고, 꺼져 있으면 끈 채로 기다림.
//     rise = 누운 자세 (사진, 고관절 −49.5° · 무릎 151°) 에서 2 초에 목표 자세로. sit = 대기로 바꾸고 90 mm 까지 2 초 → 다리 신호 끊음.
//     다리가 꺼져 있으면 코스 · 미로 · 수동 모드는 거부, 바퀴는 멈춤.
//   명령·상태 줄 형식은 README "ESP32 펌웨어" 절과 같음. B 는 통신 상태 (LINK,...).
// 하드웨어: PCA9685 (서보 8 + L298N 바퀴 6 채널, I2C 0x40) + MPU6050 (I2C 0x68) + HC-SR04 ×5 + 앞 정강이 리밋 스위치 ×2 + MQ2 ×2 + HC-06.
//   정강이 리밋 스위치 (12-02, IR 수광부 자리): 눌림을 제어 코어에 IR 포화값 10 으로 넘김 → 턱 발견·턱 면 맞추기·턱 높이 재기 로직 그대로.
// 실기 전에 맞출 것: '보정' 블록 (서보는 servo_zero_assembly 의 p 출력, IMU 축, MQ2 원시값, 모터 방향).
#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include "qc_robot.h"

using namespace qc;

// ============================== 핀 (메가 2560) ==============================
// I2C: SDA 20, SCL 21. 5 V 보드라 초음파·MQ2 는 분압 없이 바로 (블루투스 모듈 RX 가 3.3 V 면 1 kΩ / 2 kΩ 분압).
// 12-17 실기 배선 (바탕화면 메가_배선_핀표.txt, 조립 도구와 같음)
const uint8_t W_EN[2] = {8, 13}, W_IN1[2] = {9, 12}, W_IN2[2] = {10, 11};   // L298N 은 PCA9685 채널 [왼, 오른], + = IN1 켬 = 앞 (12-17 실기로 방향 · 좌우 맞춤)
const uint8_t TRIG[5] = {47, 51, 43, 35, 39};                          // 초음파 F FL FR L R
const uint8_t ECHO[5] = {49, 53, 45, 37, 41};                          // 인터럽트 없는 핀이라 Timer2 로 50 us 마다 지금 쏜 것 하나만 읽음
const uint8_t SW_PIN[2] = {A2, A3};                                    // 앞 정강이 리밋 스위치 왼·오 (아직 안 꽂음, 안 꽂으면 풀업이라 안 눌림): COM → 핀, NO → GND
const uint8_t MQ_PIN[2] = {A0, A1};                                    // MQ2 1번 · 2번 (12-17)
#define BT Serial3                                                    // HC-06: 메가 TX3 (14) → 모듈 RXD, 메가 RX3 (15) ← 모듈 TXD
const long BT_BAUD = 9600;                                             // HC-05 / HC-06 기본값. AT 명령으로 115200 으로 올렸으면 여기도 바꿈
const int8_t BT_STATE_PIN = -1;                                        // HC-05 STATE 핀을 연결했으면 번호 (연결되는 순간 설정 보냄), 안 했으면 -1

// ============================== 보정 (실기에서 맞춤) ==============================
const uint8_t PCA_ADDR = 0x40, MPU_ADDR = 0x68;
const int MOTOR_SIGN[2] = {+1, +1};                                    // 전진 PWM 이 앞으로 가게 (채널을 이미 실기에 맞춰 둠)
// 서보: servo_zero_assembly (URDF 영점 조립 도구) 의 p 출력을 그대로 붙여 넣음. 12-17 메가 EEPROM 의 p 출력과 같음 확인.
const uint8_t SERVO_CH[8] = {0, 1, 2, 3, 4, 5, 6, 7};                  // FL 고관절·무릎, FR, BL, BR
const int SERVO_SIGN[8] = {-1, -1, +1, +1, -1, -1, +1, +1};            // 도구의 방향 × 좌우 (관절각 q = 좌우 × URDF 각이라 펄스 식이 도구와 같아짐)
const int SERVO_CENTER_US[8] = {1515, 1405, 1455, 1490, 1520, 1470, 1515, 1500};
const float ZERO_DEG[8] = {0, 90, 0, 45, 0, 90, 0, 90};                // 서보 가운데일 때 관절각 = URDF 제한 가운데
const float US_PER_DEG = 2000.0f / 180.0f;
const float PCA_PERIOD_US = 17213.0f;                                  // PCA9685 실제 PWM 주기 (발진기 오차). 12-02 조립 도구 cal 로 잰 값 (보드 바꾸면 다시 재기)
// IMU → 몸통 (x 오른쪽, y 앞, z 위). 시뮬 모델처럼 IMU 가 z −90° 로 붙었으면 몸통 x = IMU y, y = −IMU x.
#define IMU_TO_BODY(ix, iy, iz, bx, by, bz) { bx = (iy); by = -(ix); bz = (iz); }
// 정강이 스위치: 같은 값이 SW_STABLE 번 (50 Hz 라 2 번 = 40 ms) 이어져야 바뀜 — 접점 떨림에 턱 높이 재기가 일찍 끝나지 않게
const uint8_t SW_STABLE = 2;
const float SW_ON = 10.0f;                                             // 눌림 = IR '면에 붙음' 포화값 (qc_climb IR_SAT)
// MQ2: 모듈 5 V, 출력을 바로 아날로그 핀에. RL 5 kΩ, 깨끗한 공기 Rs/R0 = 9.83.
// LPG 곡선 log10(Rs/R0) = −0.47·log10(ppm) + 1.31 로 ppm 추정 (데이터시트 근사, 시뮬 문턱 150 ppm 과 같은 눈금).
const float MQ_RL = 5.0f, MQ_CLEAN = 9.83f, MQ_VC = 5.0f;

// ============================== 장치 ==============================
Robot robot;

// 보낼 줄 큐: 블루투스 9600 bps 는 한 글자 1 ms 라 그냥 print 하면 상태 줄 하나에 루프가 90 ms 멈춤
//   → 큐에 넣고 송신 버퍼가 비는 만큼만 매 루프 조금씩 (넘치면 그 줄은 버리고 개수만 셈)
template <int N> struct TxQ {
  char b[N]; uint16_t h = 0, t = 0; uint16_t drop = 0;
  uint16_t room() const { return (uint16_t)((t + N - h - 1) % N); }
  void line(const char *s) {
    uint16_t n = strlen(s) + 1;
    if (n > room()) { drop++; return; }
    while (*s) { b[h] = *s++; h = (h + 1) % N; }
    b[h] = '\n'; h = (h + 1) % N;
  }
  void pump(HardwareSerial &p) {
    int k = p.availableForWrite();
    while (k-- > 0 && t != h) { p.write(b[t]); t = (t + 1) % N; }
  }
};
TxQ<400> btQ;                                                          // 상태 줄 4 개쯤
TxQ<200> usbQ;
uint32_t btRx = 0, loopMaxUs = 0;

#line 73 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void say(const char *s);
#line 75 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void pcaWrite(uint8_t reg, uint8_t v);
#line 76 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void pcaBegin();
#line 80 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void servosWrite(const float q[8]);
#line 97 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void legsOff();
#line 101 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
uint8_t pcaRead(uint8_t reg);
#line 102 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
bool pcaReadLegs(float q[8]);
#line 115 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void rampStart(uint8_t k, float t);
#line 116 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void legsTick(float t);
#line 135 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
bool legsReady();
#line 137 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void mpuWrite(uint8_t reg, uint8_t v);
#line 138 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void mpuBegin();
#line 139 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
bool mpuRead(float acc[3], float gyr[3]);
#line 149 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void pcaDuty(uint8_t ch, uint16_t d);
#line 158 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void wheelsWrite(float uL, float uR, bool lock);
#line 171 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
float swRead(int k);
#line 178 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
float mqRs(int k);
#line 179 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
float mqPpm(int k);
#line 194 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void echoBegin();
#line 200 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void usFire(int k);
#line 204 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
float usResult(int k);
#line 217 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void loadCfg();
#line 222 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void saveCfg();
#line 228 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
float usBlocking(int k);
#line 229 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void interferenceTest();
#line 249 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void handle(const char *p);
#line 277 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void pollLines(Stream &s, int idx);
#line 289 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void setup();
#line 318 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void loop();
#line 73 "/home/parksuho/arduino_quad/arduino/mission_mega/mission_mega.ino"
void say(const char *s) { usbQ.line(s); btQ.line(s); }

void pcaWrite(uint8_t reg, uint8_t v) { Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.write(v); Wire.endTransmission(); }
void pcaBegin() {
  pcaWrite(0x00, 0x10); pcaWrite(0xFE, 121);                           // 잠자며 50 Hz (25 MHz / (4096·50) − 1)
  pcaWrite(0x00, 0x20); delay(1); pcaWrite(0x00, 0xA0); pcaWrite(0x01, 0x04);   // 깨움 + 자동 증가, 출력 토템폴
}
void servosWrite(const float q[8]) {                                   // 8 채널. 메가 Wire 버퍼 32 B 라 채널 하나씩
  for (int c = 0; c < 8; c++) {
    float us = SERVO_CENTER_US[c] + SERVO_SIGN[c] * (q[c] / DEG - ZERO_DEG[c]) * US_PER_DEG;
    us = clampf(us, 500, 2500);
    uint16_t t = (uint16_t)(us * 4096.0f / PCA_PERIOD_US + 0.5f);
    Wire.beginTransmission(PCA_ADDR);
    Wire.write(0x06 + 4 * SERVO_CH[c]); Wire.write(0); Wire.write(0); Wire.write(t & 0xFF); Wire.write(t >> 8);
    Wire.endTransmission();
  }
}
// ---------- 다리 켜기 · 끄기 (12-17): 엔코더가 없어서 켤 때 자세를 모름 → 정해진 누운 자세에서만 켬 ----------
const float QH_REST = -49.5f, QK_REST = 151.0f;                        // 바닥에 놓고 힘 뺀 자세 (12-17 사진), 관절각 deg (네 다리 같음)
const float RAMP_S = 2.0f;                                             // 일어나기 · 앉기 · 켤 때 넘어가기 2 초
const float SIT_H = 0.090f;                                            // 앉기: 이 높이까지 내려간 뒤 신호 끊음
enum Ramp : uint8_t { R_NONE, R_UP, R_SIT, R_HOLD };                   // R_HOLD = 켤 때 PCA 가 쥐고 있던 자세 그대로 (아무것도 안 씀)
bool legsOn = false;
Ramp ramp = R_NONE; float rampT0 = 0, qFrom[8], qOut[8];
void legsOff() {
  for (int c = 0; c < 8; c++) pcaDuty(SERVO_CH[c], 0);
  legsOn = false; ramp = R_NONE;
}
uint8_t pcaRead(uint8_t reg) { Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.endTransmission(); Wire.requestFrom((int)PCA_ADDR, 1); return Wire.available() ? Wire.read() : 0; }
bool pcaReadLegs(float q[8]) {                                         // 켤 때: 8 채널이 모두 서보 펄스를 내고 있으면 그 관절각 [rad]
  for (int c = 0; c < 8; c++) {
    uint8_t r = 0x06 + 4 * SERVO_CH[c];
    uint8_t onH = pcaRead(r + 1), offL = pcaRead(r + 2), offH = pcaRead(r + 3);
    if ((onH & 0x10) || (offH & 0x10)) return false;
    uint16_t n = offL | ((offH & 0x0F) << 8);
    if (n == 0) return false;
    float us = n * PCA_PERIOD_US / 4096.0f;
    if (us < 450 || us > 2550) return false;
    q[c] = ((us - SERVO_CENTER_US[c]) / (SERVO_SIGN[c] * US_PER_DEG) + ZERO_DEG[c]) * DEG;
  }
  return true;
}
void rampStart(uint8_t k, float t) { for (int c = 0; c < 8; c++) qFrom[c] = qOut[c]; ramp = (Ramp)k; rampT0 = t; }
void legsTick(float t) {                                               // 50 Hz, robot.tick50 뒤
  if (ramp == R_HOLD) return;
  if (ramp != R_NONE) {
    float a = clampf((t - rampT0) / RAMP_S, 0, 1);
    float tg[8];
    if (ramp == R_SIT) { float qk = 2 * acosf(SIT_H / 0.2f); for (int l = 0; l < 4; l++) { tg[2 * l] = -qk / 2; tg[2 * l + 1] = qk; } }
    else for (int c = 0; c < 8; c++) tg[c] = robot.q[c];
    for (int c = 0; c < 8; c++) qOut[c] = qFrom[c] + a * (tg[c] - qFrom[c]);
    servosWrite(qOut);
    if (a >= 1) {
      if (ramp == R_SIT) { legsOff(); say("LEGS,0"); } else say("LEGS,1");
      ramp = R_NONE;
    }
    return;
  }
  if (!legsOn) return;
  for (int c = 0; c < 8; c++) qOut[c] = robot.q[c];
  servosWrite(qOut);
}
bool legsReady() { return legsOn && ramp == R_NONE; }

void mpuWrite(uint8_t reg, uint8_t v) { Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(v); Wire.endTransmission(); }
void mpuBegin() { mpuWrite(0x6B, 0); mpuWrite(0x1A, 3); mpuWrite(0x1B, 0); mpuWrite(0x1C, 0); }   // 깨움, DLPF 44 Hz, ±250 °/s, ±2 g
bool mpuRead(float acc[3], float gyr[3]) {                             // 몸통 좌표 [g], [rad/s]
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t r[7]; for (int i = 0; i < 7; i++) { int hi = Wire.read(); r[i] = (int16_t)((hi << 8) | Wire.read()); }
  IMU_TO_BODY(r[0] / 16384.0f, r[1] / 16384.0f, r[2] / 16384.0f, acc[0], acc[1], acc[2]);
  const float g = DEG / 131.0f;
  IMU_TO_BODY(r[4] * g, r[5] * g, r[6] * g, gyr[0], gyr[1], gyr[2]);
  return true;
}
void pcaDuty(uint8_t ch, uint16_t d) {                                 // 0 = 완전 끔 … 4096 = 완전 켬
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);
  if (d >= 4096) { Wire.write(0); Wire.write(0x10); Wire.write(0); Wire.write(0); }
  else if (d == 0) { Wire.write(0); Wire.write(0); Wire.write(0); Wire.write(0x10); }
  else { Wire.write(0); Wire.write(0); Wire.write(d & 0xFF); Wire.write(d >> 8); }
  Wire.endTransmission();
}
int16_t wLast[2] = {-9999, -9999};
void wheelsWrite(float uL, float uR, bool lock) {                     // PWM −1…1. 0 이나 잠금 = 브레이크 (IN1 = IN2 = 켬, EN 켬). 바뀔 때만 I2C
  float u[2] = {uL * MOTOR_SIGN[0], uR * MOTOR_SIGN[1]};
  for (int i = 0; i < 2; i++) {
    bool brake = lock || fabsf(u[i]) < 0.02f;
    int16_t code = brake ? 0 : (int16_t)lroundf(clampf(u[i], -1, 1) * 4095);
    if (code == wLast[i]) continue;
    wLast[i] = code;
    pcaDuty(W_IN1[i], (brake || code > 0) ? 4096 : 0);
    pcaDuty(W_IN2[i], (brake || code < 0) ? 4096 : 0);
    pcaDuty(W_EN[i], brake ? 4096 : (uint16_t)abs(code));
  }
}
bool swState[2] = {false, false}; uint8_t swCnt[2] = {0, 0};
float swRead(int k) {                                                  // 떨림 거른 눌림 → 제어 코어 값 (눌림 10, 안 눌림 0)
  bool raw = digitalRead(SW_PIN[k]) == LOW;
  if (raw != swState[k]) { if (++swCnt[k] >= SW_STABLE) { swState[k] = raw; swCnt[k] = 0; } }
  else swCnt[k] = 0;
  return swState[k] ? SW_ON : 0.0f;
}
float mqR0[2] = {1, 1};
float mqRs(int k) { float v = analogRead(MQ_PIN[k]) * (MQ_VC / 1023.0f); v = clampf(v, 0.01f, MQ_VC - 0.01f); return MQ_RL * (MQ_VC - v) / v; }
float mqPpm(int k) { float ratio = mqRs(k) / mqR0[k]; return powf(10.0f, (1.31f - log10f(ratio)) / 0.47f); }

// ---------- 초음파: 13 ms 마다 하나씩 쏘고 (15 Hz 에 5 개), Timer2 50 us 인터럽트가 그 센서 ECHO 핀 하나만 봄 ----------
//   ECHO 핀 (49 53 45 37 41) 이 핀 변화 인터럽트를 못 써서 이렇게 함. 해상도 50 us = 0.86 cm. Timer2 는 다른 데 안 씀 (바퀴는 PCA).
volatile uint8_t *echoReg[5]; uint8_t echoMask[5];
volatile uint8_t echoK = 0, echoSt = 0;                                // 0 = 안 봄, 1 = 올라가길 기다림, 2 = 내려가길 기다림, 3 = 끝
volatile uint16_t echoTick = 0, echoRiseT = 0, echoLen = 0;
ISR(TIMER2_COMPA_vect) {
  echoTick++;
  uint8_t st = echoSt;
  if (st == 0 || st == 3) return;
  bool hi = *echoReg[echoK] & echoMask[echoK];
  if (st == 1) { if (hi) { echoRiseT = echoTick; echoSt = 2; } }
  else if (!hi) { echoLen = echoTick - echoRiseT; echoSt = 3; }
}
void echoBegin() {
  for (int k = 0; k < 5; k++) { pinMode(ECHO[k], INPUT); echoReg[k] = portInputRegister(digitalPinToPort(ECHO[k])); echoMask[k] = digitalPinToBitMask(ECHO[k]); }
  TCCR2A = _BV(WGM21); TCCR2B = _BV(CS21); OCR2A = 99; TIMSK2 = _BV(OCIE2A);   // CTC, 16 MHz / 8 / 100 = 20 kHz
}
int usK = 0;
float usVal[5] = {NONE, NONE, NONE, NONE, NONE};
void usFire(int k) {
  noInterrupts(); echoK = k; echoSt = 1; interrupts();
  digitalWrite(TRIG[k], HIGH); delayMicroseconds(10); digitalWrite(TRIG[k], LOW);
}
float usResult(int k) {                                               // [m], 없으면 NONE (2 cm 아래·2 m 넘음·메아리 없음)
  noInterrupts();
  bool done = echoK == k && echoSt == 3; uint16_t n = echoLen;
  echoSt = 0;
  interrupts();
  if (!done) return NONE;
  float d = n * 50 * 1.715e-4f;
  return (d < 0.02f || d > 2.0f) ? NONE : d;
}

// ---------- 설정 저장 (EEPROM) ----------
struct Saved { uint8_t magic; float gas, dref, vfwd, h; uint8_t walk; };
const uint8_t EE_MAGIC = 0x51;
void loadCfg() {
  Saved s; EEPROM.get(0, s);
  if (s.magic != EE_MAGIC) return;
  robot.cfg.gasAlarm = s.gas; robot.cfg.dRef = s.dref; robot.cfg.vFwd = s.vfwd; robot.cfg.bodyH = s.h; robot.cfg.walk = s.walk;
}
void saveCfg() {
  Saved s{EE_MAGIC, robot.cfg.gasAlarm, robot.cfg.dRef, robot.cfg.vFwd, robot.cfg.bodyH, (uint8_t)robot.cfg.walk};
  EEPROM.put(0, s);
}

// ---------- 센서 간섭 점검 (대기 모드에서만): 혼자 쏠 때와 옆 센서 바로 뒤에 쏠 때 비교 ----------
float usBlocking(int k) { usFire(k); uint32_t t0 = micros(); while (echoSt != 3 && micros() - t0 < 12000) {} return usResult(k); }
void interferenceTest() {
  char line[96];
  for (int k = 0; k < 5; k++) {
    float a[7], b[7]; int na = 0, nb = 0;
    for (int n = 0; n < 7; n++) { delay(30); float v = usBlocking(k); if (!isNone(v)) a[na++] = v; }
    for (int n = 0; n < 7; n++) {                                     // 옆 센서를 쏘고 1.5 ms 뒤 이 센서 (옆 메아리가 섞이는지)
      delay(30); int j = (k + 1) % 5;
      digitalWrite(TRIG[j], HIGH); delayMicroseconds(10); digitalWrite(TRIG[j], LOW); delayMicroseconds(1500);
      float v = usBlocking(k); if (!isNone(v)) b[nb++] = v;
    }
    float ma = na ? median(a, na) : NONE, mb = nb ? median(b, nb) : NONE;
    fmt(line, sizeof line, QC_F("XT,%d,alone_cm=%d,miss=%d/7,after_cm=%d,miss=%d/7,%s"), k, isNone(ma) ? -1 : (int)lroundf(ma * 100), 7 - na,
        isNone(mb) ? -1 : (int)lroundf(mb * 100), 7 - nb, (!isNone(ma) && !isNone(mb) && fabsf(ma - mb) > 0.05f) ? "INTERFERE" : "OK");
    say(line);
    while (btQ.t != btQ.h || usbQ.t != usbQ.h) { btQ.pump(BT); usbQ.pump(Serial); }   // 점검 중엔 루프가 멈춰 있어서 여기서 보냄
  }
}

// ---------- 명령 ----------
char lineBuf[2][48]; uint8_t lineN[2] = {0, 0};
void handle(const char *p) {
  char buf[112];
  if (p[0] == 'T') {                                                   // 원시값: 초음파 cm ×5, 정강이 스위치 ×2 (1 = 눌림), MQ2 ppm ×2, 가속도 g, 자이로 °/s
    float a[3] = {0, 0, 0}, g[3] = {0, 0, 0}; mpuRead(a, g);
    auto cm = [](float v) { return isNone(v) ? -1 : (int)lroundf(v * 100); };
    fmt(buf, sizeof buf, QC_F("RAW,%d,%d,%d,%d,%d,%d,%d,%.0f,%.0f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f"), cm(usVal[0]), cm(usVal[1]), cm(usVal[2]), cm(usVal[3]),
        cm(usVal[4]), digitalRead(SW_PIN[0]) == LOW, digitalRead(SW_PIN[1]) == LOW, mqPpm(0), mqPpm(1), a[0], a[1], a[2], g[0] / DEG, g[1] / DEG, g[2] / DEG);
    say(buf); return;
  }
  if (p[0] == 'X') { if (robot.mode == MODE_IDLE) interferenceTest(); else say("ERR,X,idle_only"); return; }
  if (p[0] == 'B') {                                                   // 통신 상태
    fmt(buf, sizeof buf, QC_F("LINK,bt_baud=%ld,bt_rx=%lu,bt_drop=%u,usb_drop=%u,loop_max_us=%lu"), BT_BAUD, btRx, btQ.drop, usbQ.drop, loopMaxUs);
    loopMaxUs = 0;
    say(buf); return;
  }
  if (p[0] == 'C' && (p[2] == 'S' || p[1] == 'S')) { saveCfg(); say("ACK,C,S"); return; }
  if (!strcmp(p, "rise")) {                                            // 누운 자세 (힘 빠진 다리) 또는 지금 자세에서 2 초에 목표 자세로
    if (!legsOn) for (int l = 0; l < 4; l++) { qOut[2 * l] = QH_REST * DEG; qOut[2 * l + 1] = QK_REST * DEG; }
    legsOn = true; rampStart(R_UP, robot.t); say("ACK,rise"); return;
  }
  if (!strcmp(p, "sit")) {                                             // 대기로 바꾸고 90 mm 까지 2 초 → 다리 신호 끊음
    if (!legsOn) { say("LEGS,0"); return; }
    robot.cmd("M,I"); rampStart(R_SIT, robot.t); say("ACK,sit"); return;
  }
  if (!legsReady() && (p[0] == 'D' || (p[0] == 'M' && (p[1] == ',' ? p[2] : p[1]) != 'I'))) { say("ERR,legs_off (먼저 rise)"); return; }
  if (p[0] == 'C' && (p[1] == ',' ? p[2] : p[1]) == 'A') { char l[8]; fmt(l, sizeof l, QC_F("LEGS,%d"), legsReady() ? 1 : 0); say(l); }
  if (!robot.cmd(p)) { fmt(buf, sizeof buf, QC_F("ERR,unknown,%c"), p[0]); say(buf); }
}
void pollLines(Stream &s, int idx) {
  while (s.available()) {
    char c = s.read();
    if (idx == 1) btRx++;
    if (c == '\n' || c == '\r') { if (lineN[idx]) { lineBuf[idx][lineN[idx]] = 0; handle(lineBuf[idx]); lineN[idx] = 0; } }
    else if (lineN[idx] < 47) lineBuf[idx][lineN[idx]++] = c;
  }
}

// ============================== 시작 ==============================
uint32_t tImu, tLeg, tUs, tCtl, tTel, t0us;
bool btWas = false;
void setup() {
  Serial.begin(115200);
  BT.begin(BT_BAUD);
  Wire.begin();
  Wire.setClock(400000);
  float q0[8];
  bool held = pcaRead(0xFE) == 121 && !(pcaRead(0x00) & 0x10) && pcaReadLegs(q0);   // 메가만 다시 켜짐 (USB 꽂기 등): PCA 는 그 자세를 쥐고 있음
  if (!held) pcaBegin();
  wheelsWrite(0, 0, true);
  for (int k = 0; k < 5; k++) { pinMode(TRIG[k], OUTPUT); digitalWrite(TRIG[k], LOW); }
  echoBegin();
  for (int k = 0; k < 2; k++) pinMode(SW_PIN[k], INPUT_PULLUP);
  if (BT_STATE_PIN >= 0) pinMode(BT_STATE_PIN, INPUT);
  mpuBegin();
  robot.begin(false);
  loadCfg();
  robot.cfg.walk = false;                                              // 켤 땐 주행 자세 (앱이 W,1 로 걷기)
  if (held) { for (int c = 0; c < 8; c++) qOut[c] = q0[c]; legsOn = true; ramp = R_HOLD; }   // 켤 땐 절대 안 움직임: 쥐고 있던 자세 그대로, rise · sit 가 여기서 출발
  else legsOff();                                                      // 힘 빠진 채 기다림 (앱 · USB 의 rise 로 일어남)
  delay(500);
  for (int k = 0; k < 2; k++) {                                        // MQ2 R0 (깨끗한 공기에서 켬, 예열 뒤가 좋음)
    float s = 0; for (int n = 0; n < 50; n++) { s += mqRs(k); delay(10); }
    mqR0[k] = s / 50 / MQ_CLEAN;
  }
  say(held ? "READY,QUAD-MEGA (다리 쥐고 있던 자세 유지: rise 로 주행 자세, 1 s 가만히: IMU 보정)" : "READY,QUAD-MEGA (다리 꺼짐: rise 로 일어나기, 1 s 가만히: IMU 보정)");
  t0us = tImu = tLeg = tUs = tCtl = tTel = micros();
}

// ============================== 루프 ==============================
void loop() {
  uint32_t now = micros();
  float t = (now - t0us) * 1e-6f;
  pollLines(Serial, 0);
  pollLines(BT, 1);
  if (BT_STATE_PIN >= 0) {
    bool c = digitalRead(BT_STATE_PIN);
    if (c != btWas) { btWas = c; if (c) robot.sendCfg(); }               // 폰이 붙는 순간 지금 설정 보내기
  }
  if (now - tImu >= 5000) {                                            // 200 Hz IMU
    float dt = (now - tImu) * 1e-6f; tImu = now;
    float a[3], g[3]; if (mpuRead(a, g)) robot.imuStep(g, a, dt);
  }
  if (now - tUs >= 13333) {                                            // 초음파 하나씩
    tUs = now;
    usVal[usK] = usResult(usK);
    usK = (usK + 1) % 5; usFire(usK);
  }
  if (now - tLeg >= 20000) {                                           // 50 Hz 다리
    float dt = (now - tLeg) * 1e-6f; tLeg = now;
    robot.ir[0] = swRead(0); robot.ir[1] = swRead(1);
    robot.tick50(t, dt);
    legsTick(t);
    if (legsReady()) wheelsWrite(robot.wheelL(), robot.wheelR(), robot.lock); else wheelsWrite(0, 0, true);
  }
  if (now - tCtl >= 66667) {                                           // 15 Hz 판단
    float dt = (now - tCtl) * 1e-6f; tCtl = now;
    for (int k = 0; k < 5; k++) robot.us[k] = usVal[k];
    robot.mq2 = maxf(mqPpm(0), mqPpm(1));
    robot.tick15(t, dt);
    if (legsReady()) wheelsWrite(robot.wheelL(), robot.wheelR(), robot.lock); else wheelsWrite(0, 0, true);
  }
  if (now - tTel >= 200000) {                                          // 5 Hz 상태 줄
    tTel = now; char buf[160]; robot.telemetry(buf, sizeof buf); say(buf);
  }
  for (const char *s; (s = out.pop());) say(s);
  btQ.pump(BT);
  usbQ.pump(Serial);
  uint32_t dur = micros() - now;
  if (dur > loopMaxUs) loopMaxUs = dur;
}

