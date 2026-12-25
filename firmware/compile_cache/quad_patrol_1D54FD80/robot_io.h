#line 1 "/home/parksuho/Desktop/교수님제출_코드/아두이노/quad_patrol/robot_io.h"
// robot_io.h: 제어 코어 (fsm_mode.h 의 qc::Robot) 와 실제 하드웨어 연결
//   블루투스 송신 큐, 앱 설정 저장 (EEPROM), 관절각 -> 서보 출력, 바퀴 PWM 출력
#pragma once
// ---------------------------------------------------------------- 미션 (블루투스 앱): mission_mega 의 제어 코어 qc::Robot 을 USB 조립 도구와 같이 돌림
// 블루투스 (HC-06) = 앱 프로토콜, 상태 줄 T 5 Hz + 관절각 J 5 Hz
// 서보 주인은 하나: USB 로 서보, 바퀴를 움직이는 명령이 오면 도구, rise 나 앱 주행이 오면 미션
// rise, sit 은 루프 안에서 20 ms 씩
#include "fsm_mode.h"
#include "climb_table.h"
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
