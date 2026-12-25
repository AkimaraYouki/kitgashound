// footloop_test — 가변 높이 보행 메모리·시간 확인용 (Uno). 발끝 표 + 2 링크 IK + PCA9685 + L298N PWM.
// 명령(시리얼 한 글자): W S A D 보행, I K J L 바퀴(앞 뒤 좌 우), R F 높이 ±5 mm, X 정지.
// 매 프레임 IK 시간[us] 을 1 초마다 시리얼로 보냄 → 실기에서 50 Hz(20 ms) 안에 들어가는지 확인.
// 상태머신(FSM)은 사용자 작성 예정 — 여기선 메모리 판단용 최소 골격만.
#include <Arduino.h>
#include <Wire.h>
#include "foot_tables.h"

// ---- TUNE
const float L_LINK = 0.100f, D_MAX = 0.198f;
const int8_t KNEE[4] = {-1, -1, +1, +1};                 // FL FR BL BR: 앞다리 무릎 앞, 뒷다리 무릎 뒤
const uint8_t SERVO_CH[8] = {0, 1, 2, 3, 4, 5, 6, 7};
const int8_t SERVO_SIGN[8] = {+1, +1, -1, -1, +1, +1, -1, -1};
const int16_t SERVO_CENTER_US[8] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
const float ZERO_DEG[8] = {45, -75, 45, -75, -55, 80, -55, 80};   // 서보 장착 중심 (관절각) — 실기 보정
const float US_PER_DEG = 2000.0f / 180.0f;
const uint8_t PCA_ADDR = 0x40;
const uint8_t EN[2] = {5, 6}, IN1[2] = {7, 8}, IN2[2] = {9, 10};   // L298N 왼쪽/오른쪽 (배선에 맞게)
const float H_MIN = 0.090f, H_MAX = 0.170f;

float h = 0.150f;
int8_t walk = -1;          // 0 fwd 1 bwd 2 left 3 right, -1 없음
int8_t driveL = 0, driveR = 0;
uint16_t frame = 0;
uint32_t next_us = 0, ik_us_max = 0, last_print = 0;

void pcaWrite(uint8_t reg, uint8_t val) { Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission(); }
void pcaBegin() {
  Wire.begin(); Wire.setClock(400000);
  pcaWrite(0x00, 0x10); pcaWrite(0xFE, 121); pcaWrite(0x00, 0x20); delay(1); pcaWrite(0x00, 0xA0); pcaWrite(0x01, 0x04);
}
void pcaSetUs(uint8_t ch, int16_t us) {
  us = constrain(us, 500, 2500);
  uint16_t t = (uint32_t)us * 4096UL / 20000UL;
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x06 + 4 * ch); Wire.write(0); Wire.write(0); Wire.write(t & 0xFF); Wire.write(t >> 8);
  Wire.endTransmission();
}

void legIK(float y, float z, int8_t knee, float &qh, float &qk) {
  float d = sqrtf(y * y + z * z);
  if (d > D_MAX) { y *= D_MAX / d; z *= D_MAX / d; d = D_MAX; }
  qk = knee * 2.0f * acosf(d / (2.0f * L_LINK));
  qh = atan2f(y, -z) - 0.5f * qk;
}

void footAt(int8_t cmd, uint16_t f, uint8_t leg, float &y, float &z) {
  const int16_t (*tab)[4][2] = FOOT_TABLES[cmd];
  y = (int16_t)pgm_read_word(&tab[f][leg][0]) * 1e-4f;
  z = (int16_t)pgm_read_word(&tab[f][leg][1]) * 1e-4f;
}

void wheels(int8_t l, int8_t r) {                   // -1 / 0 / +1, 0 = 브레이크
  int8_t v[2] = {l, r};
  for (uint8_t i = 0; i < 2; i++) {
    digitalWrite(IN1[i], v[i] >= 0 ? HIGH : LOW);
    digitalWrite(IN2[i], v[i] <= 0 ? HIGH : LOW);
    analogWrite(EN[i], v[i] ? 204 : 255);             // 주행 80 %, 0 이면 IN1=IN2=HIGH + EN 켬 = 브레이크
  }
}

void step() {
  float q[8];
  uint32_t t0 = micros();
  for (uint8_t leg = 0; leg < 4; leg++) {
    float y = 0, z = -h;
    if (walk >= 0) {
      footAt(walk, frame, leg, y, z);
      z -= h - FOOT_HNOM[walk] * 1e-4f;
    }
    legIK(y, z, KNEE[leg], q[2 * leg], q[2 * leg + 1]);
  }
  uint32_t dt = micros() - t0;
  if (dt > ik_us_max) ik_us_max = dt;
  for (uint8_t j = 0; j < 8; j++)
    pcaSetUs(SERVO_CH[j], SERVO_CENTER_US[j] + SERVO_SIGN[j] * (q[j] * 57.29578f - ZERO_DEG[j]) * US_PER_DEG);
  if (walk >= 0 && ++frame >= FOOT_LEN[walk]) frame = 0;
}

void setup() {
  Serial.begin(9600);
  for (uint8_t i = 0; i < 2; i++) { pinMode(EN[i], OUTPUT); pinMode(IN1[i], OUTPUT); pinMode(IN2[i], OUTPUT); }
  wheels(0, 0);
  pcaBegin();
  next_us = micros();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    int8_t w = -2;
    switch (c) {
      case 'W': case 'w': w = 0; break; case 'S': case 's': w = 1; break;
      case 'A': case 'a': w = 2; break; case 'D': case 'd': w = 3; break;
      case 'I': driveL = driveR = 1; walk = -1; break;  case 'K': driveL = driveR = -1; walk = -1; break;
      case 'J': driveL = -1; driveR = 1; walk = -1; break; case 'L': driveL = 1; driveR = -1; walk = -1; break;
      case 'R': case 'r': h = min(H_MAX, h + 0.005f); break; case 'F': case 'f': h = max(H_MIN, h - 0.005f); break;
      case 'X': case 'x': walk = -1; driveL = driveR = 0; break;
    }
    if (w >= -1) { if (w != walk) frame = 0; walk = w; driveL = driveR = 0; }
    wheels(driveL, driveR);
  }
  uint32_t now = micros();
  if ((int32_t)(now - next_us) >= 0) { next_us += 1000000UL / FOOT_RATE_HZ; step(); }
  if (millis() - last_print > 1000) { last_print = millis(); Serial.print(F("IK us max ")); Serial.println(ik_us_max); ik_us_max = 0; }
}
