#include <Arduino.h>
#line 1 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
/*
  QUAD 메가 배선 확인 — 아두이노 메가 2560
  핀은 펌웨어 arduino/mission_mega 와 같습니다. 한 덩어리 꽂을 때마다 해당 명령으로 확인하세요.
  시리얼 모니터: 115200 bps, 줄 끝 "새 줄" (블루투스 모드 때문에)

  명령
    i   I2C 찾기 (PCA9685 0x40, MPU6050 0x68)       — 1 단계
    a   IMU 값 계속 (가속도 g, 자이로 °/s)
    s   정강이 리밋 스위치 계속 (A0 왼, A1 오른)     — 2 단계
    u   초음파 5 개 차례로 계속 (F FL FR L R)         — 3 단계
    m   MQ2 두 개 원시값 계속 (A2, A3)                — 4 단계
    b   블루투스 다리 놓기 (Serial2, 9600)            — 5 단계. 점(.) 한 줄 입력하면 끝
    p   PCA9685 주기 재기: 15 번 채널 신호선(노랑) → 메가 D8 점퍼. 보드를 바꿨을 때만 (지금 보드는 17213 us 로 잼)
        0–14 번 채널은 끔(펄스 없음 = 서보 힘 빠짐, 움직이지 않음), 15 번에는 서보를 꽂지 마세요
    1 2 왼쪽 바퀴 앞 / 뒤 1 초 (PWM 50 %)            — 6 단계, 바퀴를 바닥에서 띄우고
    3 4 오른쪽 바퀴 앞 / 뒤 1 초
    x   계속 모드 멈춤 + 바퀴 정지
    h   도움말
  서보는 이 스케치에서 움직이지 않습니다 (PCA9685 는 응답만 확인). 서보는 조립 도구로 확인하세요.
*/
#include <Wire.h>

// ---- 펌웨어와 같은 핀 ----
const uint8_t EN[2] = {5, 6}, IN1[2] = {22, 24}, IN2[2] = {23, 25};   // L298N 왼쪽 (ENA IN1 IN2) / 오른쪽 (ENB IN3 IN4)
const uint8_t TRIG[5] = {30, 32, 34, 36, 38};
const uint8_t ECHO[5] = {A8, A9, A10, A11, A12};
const char *const US_NAME[5] = {"F", "FL", "FR", "L", "R"};
const uint8_t SW_PIN[2] = {A0, A1};
const uint8_t MQ_PIN[2] = {A2, A3};
const long BT_BAUD = 9600;
const uint8_t PCA_ADDR = 0x40, MPU_ADDR = 0x68;
const uint8_t CAL_CH = 15, CAL_PIN = 8;          // PCA9685 주기 재기: 15 번 채널 신호 → D8 (조립 도구 우노와 같은 번호)

const unsigned long ECHO_TIMEOUT_US = 25000UL;   // 약 4.3 m
const float US_PER_CM = 58.3f;
const uint8_t MOTOR_PWM = 128;                   // 50 %

char mode = 0;                 // 계속 모드: 'a' 's' 'u' 'm', 0 = 없음
unsigned long lastMs = 0;
uint8_t usIdx = 0;
float usCm[5];
bool swPrev[2] = {false, false};

#line 44 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void help();
#line 53 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
bool i2cHas(uint8_t a);
#line 58 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
int i2cRead8(uint8_t a, uint8_t reg);
#line 66 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void i2cScan();
#line 103 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void imuLine();
#line 135 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void pcaWrite(uint8_t reg, uint8_t v);
#line 142 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void pcaCh(uint8_t ch, uint16_t on, uint16_t off);
#line 152 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
bool waitRise(uint32_t t0);
#line 158 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void pcaPeriod();
#line 194 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void swLine(bool force);
#line 206 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
unsigned long ping(uint8_t k);
#line 215 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void usStep();
#line 231 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void mqLine();
#line 245 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void btBridge();
#line 272 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void wheelsStop();
#line 280 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void wheelTest(uint8_t side, bool fwd);
#line 293 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void setup();
#line 313 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void loop();
#line 44 "/home/parksuho/Desktop/mega_wiring_check/mega_wiring_check.ino"
void help() {
  Serial.println();
  Serial.println(F("=== QUAD 메가 배선 확인 ==="));
  Serial.println(F("i I2C 찾기 | a IMU | s 리밋 스위치 | u 초음파 | m MQ2 | b 블루투스 (. 으로 끝)"));
  Serial.println(F("p PCA9685 주기 재기 (15 번 채널 신호 → D8, 보드 바꿨을 때만)"));
  Serial.println(F("1 2 왼쪽 바퀴 앞/뒤 1 초 | 3 4 오른쪽 바퀴 앞/뒤 1 초 (바퀴 띄우고) | x 멈춤 | h 도움말"));
}

// ---------- 1 단계: I2C ----------
bool i2cHas(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

int i2cRead8(uint8_t a, uint8_t reg) {
  Wire.beginTransmission(a);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(a, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

void i2cScan() {
  Serial.println(F("I2C 찾기 (SDA 20, SCL 21):"));
  uint8_t n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (!i2cHas(a)) continue;
    n++;
    Serial.print(F("  0x"));
    if (a < 16) Serial.print('0');
    Serial.print(a, HEX);
    if (a == PCA_ADDR) Serial.print(F("  PCA9685"));
    else if (a == 0x70) Serial.print(F("  PCA9685 전체 호출 주소 (정상)"));
    else if (a == MPU_ADDR) Serial.print(F("  MPU6050"));
    else if (a == 0x69) Serial.print(F("  MPU6050 (AD0 가 HIGH, 펌웨어는 0x68 이라 AD0 를 GND 로)"));
    Serial.println();
  }
  if (Wire.getWireTimeoutFlag()) {
    Serial.println(F("  I2C 가 멈춤 — SDA/SCL 이 바뀌었거나 GND·전원이 빠졌을 수 있음"));
    Wire.clearWireTimeoutFlag();
  }
  Serial.print(F("  찾은 장치 "));
  Serial.println(n);
  Serial.print(F("  PCA9685: "));
  if (i2cHas(PCA_ADDR)) {
    Serial.print(F("응답 있음, MODE1 = 0x"));
    Serial.println(i2cRead8(PCA_ADDR, 0x00), HEX);
  } else {
    Serial.println(F("없음 — VCC(5V)·GND·SDA·SCL 확인 (V+ 서보 전원과는 별개)"));
  }
  Serial.print(F("  MPU6050: "));
  if (i2cHas(MPU_ADDR)) {
    Serial.print(F("응답 있음, WHO_AM_I = 0x"));
    Serial.println(i2cRead8(MPU_ADDR, 0x75), HEX);
  } else {
    Serial.println(F("없음 — VCC·GND·SDA·SCL 확인"));
  }
}

void imuLine() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);                       // 잠에서 깨움
  if (Wire.endTransmission() != 0) {
    Serial.println(F("MPU6050 응답 없음"));
    return;
  }
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) {
    Serial.println(F("MPU6050 읽기 실패"));
    return;
  }
  int16_t v[7];
  for (uint8_t i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
  Serial.print(F("가속도 g  x "));
  Serial.print(v[0] / 16384.0f, 2);
  Serial.print(F("  y "));
  Serial.print(v[1] / 16384.0f, 2);
  Serial.print(F("  z "));
  Serial.print(v[2] / 16384.0f, 2);
  Serial.print(F("   자이로 °/s  x "));
  Serial.print(v[4] / 131.0f, 1);
  Serial.print(F("  y "));
  Serial.print(v[5] / 131.0f, 1);
  Serial.print(F("  z "));
  Serial.println(v[6] / 131.0f, 1);
}

// ---------- PCA9685 주기 (발진기 오차) ----------
void pcaWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  Wire.write(v);
  Wire.endTransmission();
}

void pcaCh(uint8_t ch, uint16_t on, uint16_t off) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);
  Wire.write(on & 0xFF);
  Wire.write(on >> 8);
  Wire.write(off & 0xFF);
  Wire.write(off >> 8);
  Wire.endTransmission();
}

bool waitRise(uint32_t t0) {
  while (digitalRead(CAL_PIN)) if (micros() - t0 > 400000UL) return false;
  while (!digitalRead(CAL_PIN)) if (micros() - t0 > 400000UL) return false;
  return true;
}

void pcaPeriod() {
  if (!i2cHas(PCA_ADDR)) {
    Serial.println(F("PCA9685 응답 없음 — 1 단계 (i) 부터"));
    return;
  }
  for (uint8_t c = 0; c < 15; c++) pcaCh(c, 0, 0x1000);                 // 0–14 끔 (완전 꺼짐, 펄스 없음)
  pcaWrite(0x00, 0x10);                                                  // 잠자며 분주 설정 — 펌웨어와 같은 121 (이론 50 Hz)
  pcaWrite(0xFE, 121);
  pcaWrite(0x00, 0x20);
  delay(1);
  pcaWrite(0x00, 0xA0);
  pcaWrite(0x01, 0x04);
  pcaCh(CAL_CH, 0, 307);                                                 // 15 번에 약 1.5 ms 펄스
  delay(60);
  pinMode(CAL_PIN, INPUT);
  uint32_t t0 = micros();
  float P = 0;
  if (waitRise(t0)) {
    uint32_t a = micros();
    uint8_t k = 0;
    while (k < 10 && waitRise(t0)) k++;
    if (k == 10) P = (micros() - a) / 10.0f;
  }
  pcaCh(CAL_CH, 0, 0x1000);
  if (P <= 0) {
    Serial.println(F("D8 에 펄스가 안 들어옴: PCA9685 15 번 채널의 신호 핀(노랑) → 메가 D8 점퍼 확인"));
    return;
  }
  Serial.print(F("PCA9685 실제 주기 "));
  Serial.print(P, 0);
  Serial.print(F(" us (이론 20000, 지금 보드 기록 17213)  →  펌웨어: const float PCA_PERIOD_US = "));
  Serial.print(P, 0);
  Serial.println(F(".0f;"));
}

// ---------- 2 단계: 리밋 스위치 ----------
void swLine(bool force) {
  bool now[2] = {digitalRead(SW_PIN[0]) == LOW, digitalRead(SW_PIN[1]) == LOW};
  if (!force && now[0] == swPrev[0] && now[1] == swPrev[1]) return;
  swPrev[0] = now[0];
  swPrev[1] = now[1];
  Serial.print(F("스위치  왼(A0) "));
  Serial.print(now[0] ? F("눌림") : F("안 눌림"));
  Serial.print(F("   오른(A1) "));
  Serial.println(now[1] ? F("눌림") : F("안 눌림"));
}

// ---------- 3 단계: 초음파 ----------
unsigned long ping(uint8_t k) {
  digitalWrite(TRIG[k], LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG[k], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG[k], LOW);
  return pulseIn(ECHO[k], HIGH, ECHO_TIMEOUT_US);
}

void usStep() {                        // 한 번에 하나씩 쏨 (60 ms 간격), 다섯 개 모이면 한 줄
  unsigned long us = ping(usIdx);
  usCm[usIdx] = us ? us / US_PER_CM : -1;
  if (++usIdx < 5) return;
  usIdx = 0;
  Serial.print(F("초음파 cm  "));
  for (uint8_t k = 0; k < 5; k++) {
    Serial.print(US_NAME[k]);
    Serial.print(' ');
    if (usCm[k] < 0) Serial.print('-');
    else Serial.print(usCm[k], 1);
    Serial.print(k < 4 ? F(" | ") : F("   (- = 응답 없음)\n"));
  }
}

// ---------- 4 단계: MQ2 ----------
void mqLine() {
  Serial.print(F("MQ2  A2 "));
  for (uint8_t k = 0; k < 2; k++) {
    int r = analogRead(MQ_PIN[k]);
    if (k) Serial.print(F("   A3 "));
    Serial.print(r);
    Serial.print(F(" ("));
    Serial.print(r * 5.0f / 1023.0f, 2);
    Serial.print(F(" V)"));
  }
  Serial.println(F("   (켠 뒤 몇 분 예열하면 낮아지며 안정)"));
}

// ---------- 5 단계: 블루투스 ----------
void btBridge() {
  Serial.println(F("블루투스 다리: 휴대폰 블루투스 터미널 앱으로 HC-05/06 에 연결 (PIN 보통 1234 또는 0000)."));
  Serial.println(F("여기서 입력한 줄 → 휴대폰, 휴대폰에서 보낸 글 → 여기. 점(.) 한 줄을 보내면 끝."));
  Serial2.println(F("QUAD 메가 배선 확인: 블루투스 연결됨"));
  String line;
  while (true) {
    while (Serial2.available()) Serial.write(Serial2.read());
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') continue;
      if (c != '\n') {
        line += c;
        continue;
      }
      if (line == ".") {
        Serial.println(F("\n블루투스 다리 끝"));
        return;
      }
      Serial2.println(line);
      Serial.print(F("  (보냄) "));
      Serial.println(line);
      line = "";
    }
  }
}

// ---------- 6 단계: 바퀴 ----------
void wheelsStop() {
  for (uint8_t i = 0; i < 2; i++) {
    analogWrite(EN[i], 0);
    digitalWrite(IN1[i], LOW);
    digitalWrite(IN2[i], LOW);
  }
}

void wheelTest(uint8_t side, bool fwd) {
  Serial.print(side == 0 ? F("왼쪽 (FL·BL) ") : F("오른쪽 (FR·BR) "));
  Serial.print(fwd ? F("앞으로") : F("뒤로"));
  Serial.println(F(" 1 초 ..."));
  digitalWrite(IN1[side], fwd ? HIGH : LOW);   // 펌웨어와 같음: 앞 = IN1 HIGH, IN2 LOW
  digitalWrite(IN2[side], fwd ? LOW : HIGH);
  analogWrite(EN[side], MOTOR_PWM);
  delay(1000);
  wheelsStop();
  Serial.println(F("  멈춤. 앞으로 명령에 바퀴가 로봇 앞쪽으로 굴렀으면 MOTOR_SIGN +1, 반대면 −1."));
  Serial.println(F("  안 돌면: L298N 의 ENA/ENB 점퍼 뺐는지, 배터리, GND 공통 확인."));
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(BT_BAUD);
  Wire.begin();
  Wire.setWireTimeout(25000, true);           // 선이 잘못돼도 멈춰 버리지 않게
  for (uint8_t i = 0; i < 2; i++) {
    pinMode(EN[i], OUTPUT);
    pinMode(IN1[i], OUTPUT);
    pinMode(IN2[i], OUTPUT);
  }
  wheelsStop();
  for (uint8_t k = 0; k < 5; k++) {
    pinMode(TRIG[k], OUTPUT);
    digitalWrite(TRIG[k], LOW);
    pinMode(ECHO[k], INPUT_PULLUP);           // 빠져 있으면 '응답 없음' 으로 보이게
  }
  for (uint8_t k = 0; k < 2; k++) pinMode(SW_PIN[k], INPUT_PULLUP);
  help();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;
    mode = 0;
    wheelsStop();
    switch (c) {
      case 'i': i2cScan(); break;
      case 'a': case 's': case 'u': case 'm':
        mode = c;
        usIdx = 0;
        if (c == 's') swLine(true);
        Serial.println(F("(x 로 멈춤)"));
        break;
      case 'b': btBridge(); break;
      case 'p': pcaPeriod(); break;
      case '1': wheelTest(0, true); break;
      case '2': wheelTest(0, false); break;
      case '3': wheelTest(1, true); break;
      case '4': wheelTest(1, false); break;
      case 'x': Serial.println(F("멈춤")); break;
      default: help();
    }
  }
  unsigned long gap = mode == 'u' ? 60 : (mode == 's' ? 20 : 300);
  if (!mode || millis() - lastMs < gap) return;
  lastMs = millis();
  if (mode == 'a') imuLine();
  else if (mode == 's') swLine(false);
  else if (mode == 'u') usStep();
  else if (mode == 'm') mqLine();
}

