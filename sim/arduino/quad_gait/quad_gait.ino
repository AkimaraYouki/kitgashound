// quad_gait — placo 로 만든 4방향 crawl 루프를 50 Hz 로 반복 재생 (Arduino Uno + PCA9685 + MG996R 8 개)
//
// 명령 (USB 시리얼 / HC-06, 9600 bps, 한 글자):
//   F 전진   B 후진   L 좌회전   R 우회전   S 정지(현재 루프 끝에서 멈춤)
//   H 장착 기준 자세 = 모든 서보 중심 펄스 (관절각 GAIT_ZERO_CDEG). 이 자세에서 서보 혼을 끼운다. 로봇을 들고 할 것
// 명령은 루프 경계(네 발 모두 바닥)에서만 바뀌고, 다른 루프로 갈 땐 BLEND_MS 동안 관절각을 보간한다.
// 걷는 동안 L298N 은 브레이크(EN=HIGH, IN1=IN2=HIGH)로 바퀴를 잡는다.
//
// 테이블: gait_tables.h (python3 export_arduino.py 로 생성).  여기 TUNE 만 고치면 테이블은 그대로 쓴다.

#include <Arduino.h>
#include <Wire.h>
#include "gait_tables.h"

// ============================== TUNE ==============================
// 관절 순서 = 테이블 열 순서: FL_hip FL_knee FR_hip FR_knee BL_hip BL_knee BR_hip BR_knee
const uint8_t  SERVO_CH[GAIT_JOINTS]     = {0, 1, 2, 3, 4, 5, 6, 7};          // PCA9685 채널
const int8_t   SERVO_SIGN[GAIT_JOINTS]   = {+1, +1, -1, -1, +1, +1, -1, -1};  // 좌우 거울 장착 가정 — H 로 확인
const int16_t  SERVO_CENTER_US[GAIT_JOINTS] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500}; // 관절각 = GAIT_ZERO 일 때 펄스 (미세 보정)
const float    US_PER_DEG = 2000.0f / 180.0f;   // MG996R 500~2500 us ≈ 180° 가정 (개체차 있음)
const int16_t  US_MIN = 500, US_MAX = 2500;    // 펄스 안전 한계
const uint32_t PCA_OSC_HZ = 25000000UL;         // PCA9685 내부 발진기 (개체차 ±10 % — 실측 50 Hz 안 맞으면 보정)
const uint8_t  PCA_ADDR = 0x40;
const uint16_t BLEND_MS = 600;                  // 루프 사이 전환 시간
const float    PLAY_SPEED = 0.6f;               // 재생 속도 배율. 1.0 = 시뮬 그대로 (관절 최대 6.5 rad/s). 첫 실기는 0.6 부터 올릴 것

// L298N 2 개 (바퀴 4 개). 핀은 배선에 맞게. EN 을 점퍼로 묶어 뒀으면 255.
const uint8_t L298_EN[4]  = {5, 6, 9, 10};     // FL FR BL BR 모터의 ENA/ENB
const uint8_t L298_IN1[4] = {2, 4, 7, 12};
const uint8_t L298_IN2[4] = {3, 8, 11, 13};
// ==================================================================

enum Mode : uint8_t { M_FWD = 0, M_BWD, M_LEFT, M_RIGHT, M_STOP, M_HOME };

Mode mode = M_STOP;          // 지금 재생 중
Mode pending = M_STOP;       // 루프 끝에서 바꿀 명령
uint16_t frame = 0;
uint32_t next_us = 0;
int16_t cur[GAIT_JOINTS];    // 현재 출력 각 [centideg]
int16_t blend_from[GAIT_JOINTS];
uint16_t blend_left = 0;     // 남은 전환 프레임

// ---------------- PCA9685 (Wire 직접) ----------------
void pcaWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void pcaBegin() {
  Wire.begin();
  Wire.setClock(400000);
  uint8_t prescale = (uint8_t)((float)PCA_OSC_HZ / (4096.0f * 50.0f) + 0.5f) - 1;
  pcaWrite(0x00, 0x10);        // MODE1: sleep
  pcaWrite(0xFE, prescale);    // PRE_SCALE
  pcaWrite(0x00, 0x20);        // MODE1: auto-increment, wake
  delay(1);
  pcaWrite(0x00, 0xA0);        // restart + AI
  pcaWrite(0x01, 0x04);        // MODE2: totem pole
}

void pcaSetUs(uint8_t ch, int16_t us) {
  if (us < US_MIN) us = US_MIN;
  if (us > US_MAX) us = US_MAX;
  uint32_t ticks = (uint32_t)us * 4096UL / 20000UL;   // 50 Hz 주기 20 ms
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);   // LEDn_ON_L
  Wire.write(0);
  Wire.write(0);
  Wire.write(ticks & 0xFF);
  Wire.write(ticks >> 8);
  Wire.endTransmission();
}

void writeJoints(const int16_t *cdeg) {
  for (uint8_t j = 0; j < GAIT_JOINTS; j++) {
    float us = SERVO_CENTER_US[j] + SERVO_SIGN[j] * ((cdeg[j] - GAIT_ZERO_CDEG[j]) * 0.01f) * US_PER_DEG;
    pcaSetUs(SERVO_CH[j], (int16_t)(us + 0.5f));
  }
}

// ---------------- L298N 브레이크 ----------------
void wheelsBrake() {
  for (uint8_t i = 0; i < 4; i++) {
    if (L298_EN[i] != 255) { pinMode(L298_EN[i], OUTPUT); digitalWrite(L298_EN[i], HIGH); }
    pinMode(L298_IN1[i], OUTPUT); digitalWrite(L298_IN1[i], HIGH);
    pinMode(L298_IN2[i], OUTPUT); digitalWrite(L298_IN2[i], HIGH);
  }
}

// ---------------- 재생 ----------------
void readFrame(Mode m, uint16_t f, int16_t *out) {
  const int16_t (*tab)[GAIT_JOINTS] = GAIT_TABLES[m];
  for (uint8_t j = 0; j < GAIT_JOINTS; j++) out[j] = (int16_t)pgm_read_word(&tab[f][j]);
}

void startBlendTo(Mode m) {           // 현재 자세 → m 의 0 프레임
  memcpy(blend_from, cur, sizeof(cur));
  blend_left = (uint16_t)((uint32_t)BLEND_MS * GAIT_RATE_HZ / 1000UL);
  if (blend_left == 0) blend_left = 1;
  mode = m;
  frame = 0;
}

void step() {
  int16_t target[GAIT_JOINTS];
  if (mode == M_HOME) {
    memcpy(target, GAIT_ZERO_CDEG, sizeof(target));
  } else if (mode == M_STOP) {
    memcpy(target, cur, sizeof(cur));
  } else {
    readFrame(mode, frame, target);
  }
  if (blend_left > 0) {                // 루프 0 프레임으로 이동 중
    uint16_t total = (uint16_t)((uint32_t)BLEND_MS * GAIT_RATE_HZ / 1000UL);
    if (total == 0) total = 1;
    float a = 1.0f - (float)(blend_left - 1) / total;
    int16_t tgt0[GAIT_JOINTS];
    if (mode <= M_RIGHT) readFrame(mode, 0, tgt0); else memcpy(tgt0, target, sizeof(tgt0));
    for (uint8_t j = 0; j < GAIT_JOINTS; j++) cur[j] = blend_from[j] + (int16_t)((tgt0[j] - blend_from[j]) * a);
    blend_left--;
    writeJoints(cur);
    return;                              // 보간 끝난 다음 틱부터 frame 0 재생
  }
  memcpy(cur, target, sizeof(cur));
  writeJoints(cur);
  if (mode <= M_RIGHT) {
    frame++;
    if (frame >= GAIT_LEN[mode]) {     // 루프 경계: 여기서만 명령 바꿈
      frame = 0;
      if (pending != mode) {
        if (pending <= M_RIGHT) startBlendTo(pending);
        else mode = pending;           // 정지: 지금 자세(0 프레임 = 네 발 지지) 유지
      }
    }
  }
}

void handleCmd(char c) {
  Mode m;
  switch (c) {
    case 'F': case 'f': m = M_FWD; break;
    case 'B': case 'b': m = M_BWD; break;
    case 'L': case 'l': m = M_LEFT; break;
    case 'R': case 'r': m = M_RIGHT; break;
    case 'S': case 's': m = M_STOP; break;
    case 'H': case 'h': m = M_HOME; break;
    default: return;
  }
  pending = m;
  if (mode == M_STOP || mode == M_HOME || m == M_HOME) {   // 걷는 중이 아니면 바로 전환
    if (m <= M_RIGHT) startBlendTo(m);
    else { mode = m; if (m == M_HOME) { memcpy(blend_from, cur, sizeof(cur)); blend_left = (uint16_t)((uint32_t)BLEND_MS * GAIT_RATE_HZ / 1000UL); } }
  }
  Serial.print(F("cmd ")); Serial.println(c);
}

void setup() {
  Serial.begin(9600);
  wheelsBrake();
  pcaBegin();
  readFrame(M_FWD, 0, cur);            // 시작 자세 = 전진 루프 0 프레임
  writeJoints(cur);
  next_us = micros();
  Serial.println(F("quad_gait: F B L R S H"));
}

void loop() {
  while (Serial.available()) handleCmd((char)Serial.read());
  uint32_t now = micros();
  if ((int32_t)(now - next_us) >= 0) {
    next_us += (uint32_t)(1000000.0f / (GAIT_RATE_HZ * PLAY_SPEED));
    step();
  }
}
