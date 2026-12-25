#line 1 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
// mission_esp32 — ESP32 (DevKitC, WROOM-32) 펌웨어. 제어는 qc_*.h (PC SIL 과 같은 코드), 여기는 하드웨어와 앱 연결만.
//   모드: 대기 / 수동 (바퀴·걷기, 4 방향) / 코스 (벽 따라가기·문 가스 측정·장애물 회피·턱 넘기, 바퀴·걷기) / 미로 (칸 단위 오른손 법칙)
//   주기: IMU 200 Hz, 다리 50 Hz, 판단 15 Hz (초음파 5 개를 13 ms 씩 차례로), 상태 줄 5 Hz.
//   Wi-Fi: 명령·상태 줄·설정 (TCP 포트 3333, 한 줄씩). 기본은 로봇이 AP "QUAD-ESP32" (192.168.4.1), STA_SSID 를 채우면 그 공유기에 붙음.
//   블루투스 (내장 Classic SPP "QUAD-ESP32-ALARM"): 가스 경보만 보냄, 받는 명령 없음. USB 시리얼 115200 에는 모든 명령·출력.
//   빌드: Wi-Fi 와 블루투스를 같이 쓰면 기본 앱 영역(1.25 MB)을 넘음 → 파티션 Huge APP (3 MB). arduino-cli 는 sketch.yaml 로 자동,
//         Arduino IDE 는 도구 > Partition Scheme > Huge APP.
// 하드웨어: PCA9685 (서보 8, I2C 0x40) + MPU6050 (I2C 0x68) + L298N + HC-SR04 ×5 + IR ×2 + MQ2 ×2.
// 실기 전에 맞출 것: '보정' 블록 (서보 중심·방향, IMU 축, IR·MQ2 원시값, 모터 방향). 핀 배치와 배선 주의는 README.
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <WiFi.h>
#include "BluetoothSerial.h"
#include "qc_robot.h"

using namespace qc;

// ============================== 핀 (ESP32 DevKitC) ==============================
// I2C: SDA 21, SCL 22.  ADC 는 ADC1 (32–39) 만: ADC2 는 Wi-Fi·블루투스와 같이 못 씀.
// HC-SR04 ECHO·IR·MQ2 출력이 5 V 면 분압 (예: 10 kΩ / 20 kΩ) 해서 3.3 V 아래로 — ESP32 핀은 5 V 를 못 견딤.
const int PIN_SDA = 21, PIN_SCL = 22;
const int EN[2] = {25, 14}, IN1[2] = {26, 32}, IN2[2] = {27, 33};   // L298N 왼쪽(FL·BL: ENA IN1 IN2) / 오른쪽(FR·BR: ENB IN3 IN4)
const int TRIG[5] = {4, 16, 17, 2, 15};                                // 초음파 F FL FR L R
const int ECHO[5] = {18, 19, 23, 13, 5};
const int IR_PIN[2] = {36, 39}, MQ_PIN[2] = {34, 35};

// ============================== 보정 (실기에서 맞춤) ==============================
const uint8_t PCA_ADDR = 0x40, MPU_ADDR = 0x68;
const int MOTOR_SIGN[2] = {+1, +1};                                    // 전진 PWM 이 앞으로 가게
const uint8_t SERVO_CH[8] = {0, 1, 2, 3, 4, 5, 6, 7};                  // FL 고관절·무릎, FR, BL, BR
const int SERVO_SIGN[8] = {+1, +1, -1, -1, +1, +1, -1, -1};
const int SERVO_CENTER_US[8] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
const float ZERO_DEG[8] = {45, -75, 45, -75, -55, 80, -55, 80};       // 서보 중심일 때 관절각 [deg]
const float US_PER_DEG = 2000.0f / 180.0f;
const float PCA_PERIOD_US = 20000.0f;                                  // PCA9685 실제 PWM 주기 (발진기 오차). servo_zero_assembly 의 cal → p 출력 값
// IMU → 몸통 (x 오른쪽, y 앞, z 위). 시뮬 모델처럼 IMU 가 z −90° 로 붙었으면 몸통 x = IMU y, y = −IMU x.
#define IMU_TO_BODY(ix, iy, iz, bx, by, bz) { bx = (iy); by = -(ix); bz = (iz); }
// IR 반사 세기 → 시뮬 눈금 (0 = 바닥만, 1 = 50 mm 턱 면 2.5 cm 앞, 10 이상 = 면에 붙음). 12 비트 원시값 두 점으로.
const int IR_RAW_NONE = 3600, IR_RAW_TOUCH = 1200;
// MQ2: RL 5 kΩ, 모듈 5 V 전원, 분압 비 MQ_DIV (ADC 핀 전압 = 출력 × MQ_DIV). 깨끗한 공기 Rs/R0 = 9.83.
// LPG 곡선 log10(Rs/R0) = −0.47·log10(ppm) + 1.31 로 ppm 추정 (데이터시트 근사, 시뮬 문턱 150 ppm 과 같은 눈금).
const float MQ_RL = 5.0f, MQ_CLEAN = 9.83f, MQ_DIV = 2.0f / 3.0f, MQ_VC = 5.0f;

// ============================== 통신 ==============================
const char *AP_SSID = "QUAD-ESP32", *AP_PASS = "quad1234";               // 로봇이 만드는 Wi-Fi (비밀번호 8 자 이상)
const char *STA_SSID = "", *STA_PASS = "";                                // 채우면 AP 대신 이 공유기에 붙음 (IP 는 USB 시리얼 NET 줄)
const uint16_t TCP_PORT = 3333;
const char *BT_NAME = "QUAD-ESP32-ALARM";
const char *ALARM_PREFIX[] = {"GAS_ALERT"};                               // 블루투스로 보낼 줄 (앞부분이 같으면)

// ============================== 장치 ==============================
WiFiServer server(TCP_PORT);
WiFiClient cli;
BluetoothSerial BT;
Preferences prefs;
Robot robot;
uint32_t netRx = 0, netTx = 0, btTx = 0;
char alarmPending[96] = "";

#line 61 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
bool isAlarm(const char *s);
#line 65 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void say(const char *s);
#line 73 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void pcaWrite(uint8_t reg, uint8_t v);
#line 74 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void pcaBegin();
#line 78 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void servosWrite(const float q[8]);
#line 88 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void mpuWrite(uint8_t reg, uint8_t v);
#line 89 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void mpuBegin();
#line 90 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
bool mpuRead(float acc[3], float gyr[3]);
#line 100 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void wheelsWrite(float uL, float uR, bool lock);
#line 108 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
float irRead(int k);
#line 110 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
float mqRs(int k);
#line 111 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
float mqPpm(int k);
#line 118 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void usFire(int k);
#line 119 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
float usResult(int k);
#line 126 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void loadCfg();
#line 132 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void saveCfg();
#line 140 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
float usBlocking(int k);
#line 141 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void interferenceTest();
#line 156 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void handle(const char *p);
#line 175 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void pollLines(Stream &s, int idx);
#line 187 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void setup();
#line 215 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
void loop();
#line 61 "/home/parksuho/arduino_quad/arduino/mission_esp32/mission_esp32.ino"
bool isAlarm(const char *s) {
  for (const char *a : ALARM_PREFIX) if (strncmp(s, a, strlen(a)) == 0) return true;
  return false;
}
void say(const char *s) {                                              // USB·Wi-Fi 에는 전부, 블루투스에는 경보만
  Serial.println(s);
  if (cli && cli.connected()) { cli.println(s); netTx++; }
  if (!isAlarm(s)) return;
  if (BT.hasClient()) { BT.println(s); btTx++; alarmPending[0] = 0; }
  else snprintf(alarmPending, sizeof alarmPending, "%s", s);           // 연결되면 보냄
}

void pcaWrite(uint8_t reg, uint8_t v) { Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.write(v); Wire.endTransmission(); }
void pcaBegin() {
  pcaWrite(0x00, 0x10); pcaWrite(0xFE, 121);                           // 잠자며 50 Hz (25 MHz / (4096·50) − 1)
  pcaWrite(0x00, 0x20); delay(1); pcaWrite(0x00, 0xA0); pcaWrite(0x01, 0x04);   // 깨움 + 자동 증가, 출력 토템폴
}
void servosWrite(const float q[8]) {                                   // 8 채널 한 번에 (자동 증가)
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x06);
  for (int c = 0; c < 8; c++) {
    float us = SERVO_CENTER_US[c] + SERVO_SIGN[c] * (q[c] / DEG - ZERO_DEG[c]) * US_PER_DEG;
    us = clampf(us, 500, 2500);
    uint16_t t = (uint16_t)(us * 4096.0f / PCA_PERIOD_US + 0.5f);
    Wire.write(0); Wire.write(0); Wire.write(t & 0xFF); Wire.write(t >> 8);
  }
  Wire.endTransmission();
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
    ledcWrite(EN[i], brake ? 1023 : (uint32_t)(clampf(fabsf(u[i]), 0, 1) * 1023));
  }
}
float irRead(int k) { return (float)(IR_RAW_NONE - analogRead(IR_PIN[k])) / (IR_RAW_NONE - IR_RAW_TOUCH); }
float mqR0[2] = {1, 1};
float mqRs(int k) { float v = analogReadMilliVolts(MQ_PIN[k]) * 0.001f / MQ_DIV; v = clampf(v, 0.01f, MQ_VC - 0.01f); return MQ_RL * (MQ_VC - v) / v; }
float mqPpm(int k) { float ratio = mqRs(k) / mqR0[k]; return powf(10.0f, (1.31f - log10f(ratio)) / 0.47f); }

// ---------- 초음파: 인터럽트로 메아리 시간, 13 ms 마다 하나씩 (15 Hz 에 5 개) ----------
volatile uint32_t echoRise[5], echoFall[5]; volatile bool echoDone[5];
void IRAM_ATTR echoISR(void *arg) { int k = (int)(intptr_t)arg; uint32_t t = micros(); if (digitalRead(ECHO[k])) echoRise[k] = t; else { echoFall[k] = t; echoDone[k] = true; } }
int usK = 0; uint32_t usFireT = 0;
float usVal[5] = {NONE, NONE, NONE, NONE, NONE};
void usFire(int k) { echoDone[k] = false; digitalWrite(TRIG[k], HIGH); delayMicroseconds(10); digitalWrite(TRIG[k], LOW); usFireT = micros(); }
float usResult(int k) {                                               // [m], 없으면 NONE (2 cm 아래·2 m 넘음·메아리 없음)
  if (!echoDone[k]) return NONE;
  float d = (echoFall[k] - echoRise[k]) * 1.715e-4f;
  return (d < 0.02f || d > 2.0f) ? NONE : d;
}

// ---------- 설정 저장 ----------
void loadCfg() {
  prefs.begin("quad", true);
  robot.cfg.gasAlarm = prefs.getFloat("gas", 150.0f); robot.cfg.dRef = prefs.getFloat("dref", 0.19f);
  robot.cfg.vFwd = prefs.getFloat("vfwd", 0.65f); robot.cfg.walk = prefs.getBool("walk", false); robot.cfg.bodyH = prefs.getFloat("h", RIDE_H);
  prefs.end();
}
void saveCfg() {
  prefs.begin("quad", false);
  prefs.putFloat("gas", robot.cfg.gasAlarm); prefs.putFloat("dref", robot.cfg.dRef); prefs.putFloat("vfwd", robot.cfg.vFwd);
  prefs.putBool("walk", robot.cfg.walk); prefs.putFloat("h", robot.cfg.bodyH);
  prefs.end();
}

// ---------- 센서 간섭 점검 (대기 모드에서만): 혼자 쏠 때와 옆 센서 바로 뒤에 쏠 때 비교 ----------
float usBlocking(int k) { usFire(k); uint32_t t0 = micros(); while (!echoDone[k] && micros() - t0 < 12000) {} return usResult(k); }
void interferenceTest() {
  char line[96];
  for (int k = 0; k < 5; k++) {
    float a[7], b[7]; int na = 0, nb = 0;
    for (int n = 0; n < 7; n++) { delay(30); float v = usBlocking(k); if (!isNone(v)) a[na++] = v; }
    for (int n = 0; n < 7; n++) { delay(30); usFire((k + 1) % 5); delayMicroseconds(1500); float v = usBlocking(k); if (!isNone(v)) b[nb++] = v; }
    float ma = na ? median(a, na) : NONE, mb = nb ? median(b, nb) : NONE;
    snprintf(line, sizeof line, "XT,%d,alone_cm=%d,miss=%d/7,after_cm=%d,miss=%d/7,%s", k, isNone(ma) ? -1 : (int)lroundf(ma * 100), 7 - na,
             isNone(mb) ? -1 : (int)lroundf(mb * 100), 7 - nb, (!isNone(ma) && !isNone(mb) && fabsf(ma - mb) > 0.05f) ? "INTERFERE" : "OK");
    say(line);
  }
}

// ---------- 명령 ----------
char lineBuf[2][48]; int lineN[2] = {0, 0};
void handle(const char *p) {
  char buf[96];
  if (p[0] == 'T') {                                                   // 원시값: 초음파 cm ×5, IR 원시 ×2, MQ2 ppm ×2, 가속도 g, 자이로 °/s
    float a[3] = {0, 0, 0}, g[3] = {0, 0, 0}; mpuRead(a, g);
    auto cm = [](float v) { return isNone(v) ? -1 : (int)lroundf(v * 100); };
    snprintf(buf, sizeof buf, "RAW,%d,%d,%d,%d,%d,%d,%d,%.0f,%.0f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f", cm(usVal[0]), cm(usVal[1]), cm(usVal[2]), cm(usVal[3]), cm(usVal[4]),
             analogRead(IR_PIN[0]), analogRead(IR_PIN[1]), mqPpm(0), mqPpm(1), a[0], a[1], a[2], g[0] / DEG, g[1] / DEG, g[2] / DEG);
    say(buf); return;
  }
  if (p[0] == 'X') { if (robot.mode == MODE_IDLE) interferenceTest(); else say("ERR,X,idle_only"); return; }
  if (p[0] == 'B') {                                                   // 통신 상태
    snprintf(buf, sizeof buf, "NET,ip=%s,wifi_client=%d,rx=%lu,tx=%lu,bt_client=%d,bt_alarm_tx=%lu,pending=%d",
             (STA_SSID[0] ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str(), cli && cli.connected() ? 1 : 0,
             (unsigned long)netRx, (unsigned long)netTx, BT.hasClient() ? 1 : 0, (unsigned long)btTx, alarmPending[0] ? 1 : 0);
    say(buf); return;
  }
  if (p[0] == 'C' && (p[2] == 'S' || p[1] == 'S')) { saveCfg(); say("ACK,C,S"); return; }
  if (!robot.cmd(p)) { snprintf(buf, sizeof buf, "ERR,unknown,%c", p[0]); say(buf); }
}
void pollLines(Stream &s, int idx) {
  while (s.available()) {
    char c = s.read();
    if (idx == 1) netRx++;
    if (c == '\n' || c == '\r') { if (lineN[idx]) { lineBuf[idx][lineN[idx]] = 0; handle(lineBuf[idx]); lineN[idx] = 0; } }
    else if (lineN[idx] < 47) lineBuf[idx][lineN[idx]++] = c;
  }
}

// ============================== 시작 ==============================
uint32_t tImu, tLeg, tUs, tCtl, tTel, t0us;
bool staWas = false;
void setup() {
  Serial.begin(115200);
  if (STA_SSID[0]) { WiFi.mode(WIFI_STA); WiFi.begin(STA_SSID, STA_PASS); }
  else { WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS); }
  server.begin(); server.setNoDelay(true);
  BT.begin(BT_NAME);                                                   // Wi-Fi 와 같이 켜면 모뎀 절전은 켠 채로 둬야 함 (setSleep(false) 금지)
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  for (int i = 0; i < 2; i++) { pinMode(IN1[i], OUTPUT); pinMode(IN2[i], OUTPUT); ledcAttach(EN[i], 20000, 10); }
  wheelsWrite(0, 0, true);
  for (int k = 0; k < 5; k++) { pinMode(TRIG[k], OUTPUT); digitalWrite(TRIG[k], LOW); pinMode(ECHO[k], INPUT); attachInterruptArg(ECHO[k], echoISR, (void *)(intptr_t)k, CHANGE); }
  analogReadResolution(12);
  for (int k = 0; k < 2; k++) { analogSetPinAttenuation(IR_PIN[k], ADC_11db); analogSetPinAttenuation(MQ_PIN[k], ADC_11db); }
  pcaBegin(); mpuBegin();
  loadCfg();
  robot.begin(false);
  robot.cfg.walk = false;                                              // 켤 땐 주행 자세 (앱이 W,1 로 걷기)
  servosWrite(robot.q);
  delay(500);
  for (int k = 0; k < 2; k++) {                                        // MQ2 R0 (깨끗한 공기에서 켬, 예열 뒤가 좋음)
    float s = 0; for (int n = 0; n < 50; n++) { s += mqRs(k); delay(10); }
    mqR0[k] = s / 50 / MQ_CLEAN;
  }
  say("READY,QUAD-ESP32 (1 s 가만히: IMU 보정)");
  if (!STA_SSID[0]) { char b[80]; snprintf(b, sizeof b, "NET,ap=%s,ip=%s,port=%u", AP_SSID, WiFi.softAPIP().toString().c_str(), TCP_PORT); say(b); }
  t0us = tImu = tLeg = tUs = tCtl = tTel = micros();
}

// ============================== 루프 ==============================
void loop() {
  uint32_t now = micros();
  float t = (now - t0us) * 1e-6f;
  pollLines(Serial, 0);
  if (server.hasClient()) {                                            // 새 Wi-Fi 연결이 오면 그쪽으로 바꿈 → 지금 설정 보내기
    WiFiClient c = server.accept();
    if (cli) cli.stop();
    cli = c; cli.setNoDelay(true); robot.sendCfg();
  }
  if (cli && cli.connected()) pollLines(cli, 1);
  while (BT.available()) BT.read();                                    // 블루투스로는 명령 안 받음
  if (alarmPending[0] && BT.hasClient()) { BT.println(alarmPending); btTx++; alarmPending[0] = 0; }
  if (STA_SSID[0] && (WiFi.status() == WL_CONNECTED) != staWas) {
    staWas = !staWas; char b[80];
    if (staWas) snprintf(b, sizeof b, "NET,sta=%s,ip=%s,port=%u", STA_SSID, WiFi.localIP().toString().c_str(), TCP_PORT);
    else snprintf(b, sizeof b, "NET,sta=%s,lost", STA_SSID);
    say(b);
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
    robot.ir[0] = irRead(0); robot.ir[1] = irRead(1);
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
    tTel = now; char buf[192]; robot.telemetry(buf, sizeof buf); say(buf);
  }
  for (const char *s; (s = out.pop());) say(s);
}

