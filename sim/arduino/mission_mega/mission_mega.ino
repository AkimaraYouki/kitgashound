// mission_mega — 아두이노 메가 2560 + 블루투스 모듈 (HC-05 / HC-06) 펌웨어. 제어는 qc_*.h (ESP32 판·PC SIL 과 같은 코드, 심볼릭 링크).
//   모드: 대기 / 수동 (바퀴·걷기, 4 방향) / 코스 (벽 따라가기·문 가스 측정·장애물 회피·턱 넘기, 바퀴·걷기) / 미로 (칸 단위 오른손 법칙)
//   주기: IMU 200 Hz, 다리 50 Hz, 판단 15 Hz (초음파 5 개를 13 ms 씩 차례로), 상태 줄 5 Hz.
//   통신: 블루투스 모듈 하나로 명령·상태 줄·설정·가스 경보 전부 (Serial2). USB 시리얼 115200 에도 같은 명령·출력.
//   명령·상태 줄 형식은 README "ESP32 펌웨어" 절과 같음. B 는 통신 상태 (LINK,...).
// 하드웨어: PCA9685 (서보 8, I2C 0x40) + MPU6050 (I2C 0x68) + L298N + HC-SR04 ×5 + 앞 정강이 리밋 스위치 ×2 + MQ2 ×2 + HC-05/06.
//   정강이 리밋 스위치 (12-02, IR 수광부 자리): 눌림을 제어 코어에 IR 포화값 10 으로 넘김 → 턱 발견·턱 면 맞추기·턱 높이 재기 로직 그대로.
// 실기 전에 맞출 것: '보정' 블록 (서보는 servo_zero_assembly 의 p 출력, IMU 축, MQ2 원시값, 모터 방향).
#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include "qc_robot.h"

using namespace qc;

// ============================== 핀 (메가 2560) ==============================
// I2C: SDA 20, SCL 21. 5 V 보드라 초음파·MQ2 는 분압 없이 바로 (블루투스 모듈 RX 가 3.3 V 면 1 kΩ / 2 kΩ 분압).
const uint8_t EN[2] = {5, 6}, IN1[2] = {22, 24}, IN2[2] = {23, 25};   // L298N 왼쪽 (FL·BL: ENA IN1 IN2) / 오른쪽 (FR·BR: ENB IN3 IN4)
const uint8_t TRIG[5] = {30, 32, 34, 36, 38};                          // 초음파 F FL FR L R
// 초음파 ECHO = A8 A9 A10 A11 A12 (포트 K 0–4 비트, 핀 변화 인터럽트 PCINT16–20) — 순서 F FL FR L R
const uint8_t SW_PIN[2] = {A0, A1};                                    // 앞 정강이 리밋 스위치 왼·오: 스위치 COM → 핀, NO → GND (내부 풀업, 눌림 = LOW)
const uint8_t MQ_PIN[2] = {A2, A3};
#define BT Serial2                                                    // 블루투스 모듈: 메가 TX2 (16) → 모듈 RXD, 메가 RX2 (17) ← 모듈 TXD
const long BT_BAUD = 9600;                                             // HC-05 / HC-06 기본값. AT 명령으로 115200 으로 올렸으면 여기도 바꿈
const int8_t BT_STATE_PIN = -1;                                        // HC-05 STATE 핀을 연결했으면 번호 (연결되는 순간 설정 보냄), 안 했으면 -1

// ============================== 보정 (실기에서 맞춤) ==============================
const uint8_t PCA_ADDR = 0x40, MPU_ADDR = 0x68;
const int MOTOR_SIGN[2] = {+1, +1};                                    // 전진 PWM 이 앞으로 가게
// 서보: servo_zero_assembly (URDF 영점 조립 도구) 의 p 출력을 그대로 붙여 넣음. 아래는 12-02 firmware_values.txt (D9 로 맞춘 영점, 진짜 us).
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
void wheelsWrite(float uL, float uR, bool lock) {                     // PWM −1…1. 0 이나 잠금 = 브레이크 (IN1 = IN2 = HIGH)
  float u[2] = {uL * MOTOR_SIGN[0], uR * MOTOR_SIGN[1]};
  for (int i = 0; i < 2; i++) {
    bool brake = lock || fabsf(u[i]) < 0.02f;
    digitalWrite(IN1[i], brake || u[i] > 0); digitalWrite(IN2[i], brake || u[i] <= 0);
    analogWrite(EN[i], brake ? 255 : (int)(clampf(fabsf(u[i]), 0, 1) * 255));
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

// ---------- 초음파: 포트 K 핀 변화 인터럽트로 메아리 시간, 13 ms 마다 하나씩 (15 Hz 에 5 개) ----------
volatile uint32_t echoRise[5], echoFall[5];
volatile uint8_t echoDone = 0, pinkPrev = 0;
ISR(PCINT2_vect) {
  uint8_t now = PINK & 0x1F, ch = now ^ pinkPrev;
  pinkPrev = now;
  uint32_t t = micros();
  for (uint8_t k = 0; k < 5; k++)
    if (ch & (1 << k)) { if (now & (1 << k)) echoRise[k] = t; else { echoFall[k] = t; echoDone |= (1 << k); } }
}
void echoBegin() { DDRK &= ~0x1F; PORTK &= ~0x1F; pinkPrev = PINK & 0x1F; PCMSK2 |= 0x1F; PCICR |= _BV(PCIE2); }
int usK = 0;
float usVal[5] = {NONE, NONE, NONE, NONE, NONE};
void usFire(int k) {
  noInterrupts(); echoDone &= ~(1 << k); interrupts();
  digitalWrite(TRIG[k], HIGH); delayMicroseconds(10); digitalWrite(TRIG[k], LOW);
}
float usResult(int k) {                                               // [m], 없으면 NONE (2 cm 아래·2 m 넘음·메아리 없음)
  noInterrupts();
  bool done = echoDone & (1 << k); uint32_t r = echoRise[k], f = echoFall[k];
  interrupts();
  if (!done) return NONE;
  float d = (f - r) * 1.715e-4f;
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
float usBlocking(int k) { usFire(k); uint32_t t0 = micros(); while (!(echoDone & (1 << k)) && micros() - t0 < 12000) {} return usResult(k); }
void interferenceTest() {
  char line[96];
  for (int k = 0; k < 5; k++) {
    float a[7], b[7]; int na = 0, nb = 0;
    for (int n = 0; n < 7; n++) { delay(30); float v = usBlocking(k); if (!isNone(v)) a[na++] = v; }
    for (int n = 0; n < 7; n++) { delay(30); usFire((k + 1) % 5); delayMicroseconds(1500); float v = usBlocking(k); if (!isNone(v)) b[nb++] = v; }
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
  for (int i = 0; i < 2; i++) { pinMode(IN1[i], OUTPUT); pinMode(IN2[i], OUTPUT); pinMode(EN[i], OUTPUT); }
  wheelsWrite(0, 0, true);
  for (int k = 0; k < 5; k++) { pinMode(TRIG[k], OUTPUT); digitalWrite(TRIG[k], LOW); }
  echoBegin();
  for (int k = 0; k < 2; k++) pinMode(SW_PIN[k], INPUT_PULLUP);
  if (BT_STATE_PIN >= 0) pinMode(BT_STATE_PIN, INPUT);
  pcaBegin(); mpuBegin();
  robot.begin(false);
  loadCfg();
  robot.cfg.walk = false;                                              // 켤 땐 주행 자세 (앱이 W,1 로 걷기)
  servosWrite(robot.q);
  delay(500);
  for (int k = 0; k < 2; k++) {                                        // MQ2 R0 (깨끗한 공기에서 켬, 예열 뒤가 좋음)
    float s = 0; for (int n = 0; n < 50; n++) { s += mqRs(k); delay(10); }
    mqR0[k] = s / 50 / MQ_CLEAN;
  }
  say("READY,QUAD-MEGA (1 s 가만히: IMU 보정)");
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
    servosWrite(robot.q);
    wheelsWrite(robot.wheelL(), robot.wheelR(), robot.lock);
  }
  if (now - tCtl >= 66667) {                                           // 15 Hz 판단
    float dt = (now - tCtl) * 1e-6f; tCtl = now;
    for (int k = 0; k < 5; k++) robot.us[k] = usVal[k];
    robot.mq2 = maxf(mqPpm(0), mqPpm(1));
    robot.tick15(t, dt);
    wheelsWrite(robot.wheelL(), robot.wheelR(), robot.lock);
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
