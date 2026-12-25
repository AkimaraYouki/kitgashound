#include <Arduino.h>
#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/quad_patrol.ino"
// quad_patrol — 바퀴 달린 4족 순찰 로봇 (모빌리티기초설계2 4조)
//   아두이노 메가 2560 + PCA9685 (서보 8 개 · L298N 바퀴) + 초음파 5 개 + MPU6050 + 리밋 스위치 2 개 + MQ-2 2 개 + HC-06
//
// FSM 파일 (강의 21-22차시 방식: enum 으로 상태 정의, switch-case 로 전이, 상태별 출력은 따로)
//   fsm_mode.h     모드 FSM     대기 IDLE / 수동 MANUAL / 코스 COURSE  ×  이동 방식 (바퀴 · 4족)
//   fsm_course.h   코스 주행 FSM  벽 따라가기 (PID) · 문 감지 · 가스 측정 · 장애물 회피 · 모서리 회전
//   fsm_climb.h    턱 넘기 FSM   턱 면까지 붙이기 → climb_rig.h 가 손으로 잰 관절 각도 표 재생
//   fsm_walk.h     4족 보행     명령 (좌우 보폭) 에 따라 정해진 걸음 루프 (walk_table.h) 재생
//   fsm_posture.h  자세 바꾸기 FSM  일어나기 · 앉기 · 4족 ↔ 바퀴
//
// 하드웨어 · 연결
//   hw_servo.h  서보 출력 · 영점 보정     hw_sensors.h  센서 · 바퀴 · 블루투스     hw_imu.h  자세 추정     hw_legs.h  다리 기구학
//   robot_io.h  제어 코어 ↔ 하드웨어      app_link.h    앱 명령 · 주기 실행         tool_usb.h  USB 조립 도구 (servo_gui.py)
//
// 안전 (fail-safe): E 긴급 정지 · 수동 명령 0.5 s 끊기면 정지 · 턱 넘기 중 50° 넘게 기울면 중단 · I2C 25 ms 타임아웃

#include <EEPROM.h>
#include <Wire.h>
#include "hw_servo.h"
#include "hw_sensors.h"
#include "walk_tool.h"
#include "robot_io.h"
#include "climb_rig.h"
#include "fsm_posture.h"
#include "app_link.h"
#include "tool_usb.h"

char buf[80];
uint8_t n = 0;

#line 31 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/quad_patrol.ino"
void setup();
#line 59 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/quad_patrol.ino"
void loop();
#line 31 "/home/parksuho/.claude/jobs/9d937131/tmp/submit_before_human/아두이노/quad_patrol/quad_patrol.ino"
void setup() {
  Serial.begin(115200);
  Serial.println(F("\nquad_patrol 시작 (메가)"));
  Serial.flush();                                      // 다 내보낸 뒤 I2C 시작 (우노에서 안 기다리면 켜지다 멈췄음)
  outBegin();
  seedIfBlank();
  loadEe();
  bool held = pcaHeld();                               // 메가만 다시 켜짐 (USB 꽂기 · 업로드): PCA 가 쥐고 있던 자세를 읽고 그대로 (안 움직임)
  if (!held) { outAllOff(); for (int k = 0; k < 8; k++) allq[k] = NAN; }
  sensBegin();                                         // 바퀴는 멈춘 채, 초음파 · 스위치 핀, 블루투스 Serial3 9600 (HC-06 TXD → 15, RXD ← 14)
  help();
  Serial.println();
  if (seeded) Serial.println(F("EEPROM 이 비어 있어 우노에서 맞춘 값 (firmware_values.txt, PCA 주기 17213 us) 으로 채움."));
  for (int i = 0; i < 8; i++) printJoint(i);
  Serial.println();
  i2cScan();
  if (pcaFound()) Serial.println(F("PCA9685 찾음 (I2C 0x40)."));
  else Serial.println(F("!! PCA9685 가 0x40 에 안 보입니다: " I2C_PINS ", VCC 5V (V+ 와 따로), GND 연결을 확인하고 scan"));
  if (pcaCal) { Serial.print(F("PCA9685 펄스 보정됨: 주기 ")); Serial.print(pcaPeriod, 0); Serial.println(F(" us")); }
  else Serial.println(F("!! PCA9685 펄스 보정 안 됨: 이대로면 D9 때와 영점·각도가 다름. 15 번 채널 신호 → D8 점퍼 꽂고 cal"));
  Serial.println(F("\n관절을 고르세요 (예: fhr)."));
  dump();
  msnBegin();
  Serial.println(held ? F("다리: PCA 가 쥐고 있던 자세 그대로 (rise 나 앱 주행이면 여기서 2 초에 넘어감)") : F("다리: 힘 빠짐 (rise = 누운 자세에서 2 초에 일어나기)"));
  if (held) reportQ();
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
  sensPoll();
  wkPoll();
  msnPoll();
  lvPoll();
  rigPoll();
}

