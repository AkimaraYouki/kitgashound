#line 1 "/home/parksuho/Desktop/교수님제출_코드/아두이노/quad_patrol/fsm_climb.h"
// fsm_climb.h: 턱 넘기 FSM (앞부분: 턱 면까지 붙이기)
//
//   상태        출력 (바퀴)                     전이 조건                                   다음 상태
//   C_IDLE      정지                             start() (리밋 스위치가 눌림)                C_CREEP
//   C_CREEP     좌우 따로 천천히 전진            양쪽 리밋 스위치 눌림                       C_PUSH
//                                                25 cm 를 가도 안 눌림                       C_FAIL (NO_FACE)
//   C_PUSH      양쪽 약하게 밀기 0.6 s           0.6 s 지남 (자동 턱이면)                    C_BACK0
//                                                0.6 s 지남 (수동 K 명령이면)                C_SHIFT_B
//   C_BACK0     턱 면에서 살짝 후진              후진 거리 (앱 C,K, 기본 20 mm) 도달          C_SHIFT_B
//   C_SHIFT_B   바퀴 풀림                        여기서 메가가 관절 각도 표 재생으로 넘김     (climb_rig.h)
//   C_ABORT     0.6 s 후진 후 주행 자세          자세가 자리 잡음                            C_FAIL
//   어느 상태든  50° 넘게 기울면 C_FAIL (TIPPED), 60 s 넘으면 C_ABORT (TIMEOUT)
//
//   턱을 올라가는 관절 동작은 손으로 잰 각도 표 (climb_table.h) 를 climb_rig.h 가 재생합니다.
#pragma once
#include "hw_legs.h"
#include "hw_imu.h"

namespace qc {

constexpr float CREEP_PWM = 0.40f, IR_TOUCH = 1.0f, CREEP_MAX = 0.25f, PUSH_PWM = 0.30f, PUSH_T = 0.6f;
constexpr float SHIFT_FRONT = -0.02f, H_CLIMB = 0.17f;  // 표 재생 직전 발 위치, 몸 높이 [m]
constexpr float K_LEVEL_CLIMB = 0.12f;
constexpr float CLIMB_TMAX = 60.0f, BACKOFF_PWM = 0.30f, PWM_SLEW = 2.5f;

enum CState : uint8_t { C_IDLE, C_CREEP, C_PUSH, C_BACK0, C_SHIFT_B, C_ABORT, C_DONE, C_FAIL };
inline const char *cName(CState s) {
  static const char n[][8] QC_PROGMEM = {"IDLE",    "CREEP", "PUSH", "BACK0",
                                         "SHIFT_B", "ABORT", "DONE", "FAIL"};
  return pstr(n[s]);
}

struct Climber {
  Legs *lg = nullptr;
  Ahrs *imu = nullptr;
  CState st = C_IDLE;
  float tNow = 0, tSt = 0, tStart = 0, odo = 0, mark = 0, u[2] = {0, 0};
  bool creepStop[2] = {false, false};
  float autoBackD = 0.020f;  // 자동 턱 감지 후 후진 거리 [m] (앱 C,K)
  float failVal = 0;
  const char *why = nullptr;
  bool manual = false;  // 수동 K 명령: 이미 턱 앞에 대 놓았으므로 후진 없이 바로

  void attach(Legs *l, Ahrs *i) {
    lg = l;
    imu = i;
  }
  void go(CState s) {  // 상태 들어가기
    if (s == C_DONE || s == C_FAIL)
      lg->climbMode(false);
    else if (s == C_ABORT)
      lg->k = K_LEVEL_CLIMB;
    st = s;
    tSt = tNow;
    mark = odo;
  }
  void start(float t) {
    tNow = t;
    tStart = t;
    odo = 0;
    why = nullptr;
    failVal = 0;
    manual = false;
    creepStop[0] = creepStop[1] = false;
    u[0] = u[1] = 0;
    lg->climbMode(true);
    go(C_CREEP);
  }
  void startManual(float t) {
    start(t);
    manual = true;
    creepStop[0] = creepStop[1] = true;
    for (int i = 0; i < 4; i++) lg->o[i] = 0;  // 앞 시도의 다리 길이 보정 지우기
    go(C_PUSH);
  }
  bool done() const { return st == C_DONE || st == C_FAIL; }
  bool coast() const { return st == C_SHIFT_B; }  // 표 재생 넘기는 동안 바퀴 풀어 둠
  void fail(const char *w, float v, CState next) {
    why = w;
    failVal = v;
    go(next);
  }
  void toShift() {
    lg->setY(SHIFT_FRONT);
    lg->hLowTgt = H_CLIMB;
    go(C_SHIFT_B);
  }

  // 50 Hz 마다 호출. ir = 리밋 스위치 (눌림 10, 뗌 0)
  void step(float t, float dt, const float ir[2]) {
    tNow = t;
    float um = (u[0] + u[1]) * 0.5f, out[2] = {0, 0};
    // 바퀴 세기로 어림한 거리
    if (fabsf(um) > 0.05f && (u[0] > 0) == (u[1] > 0)) odo += (V_A * um + (um > 0 ? V_B : -V_B)) * dt;
    lg->sense(imu->up);
    // 안전 검사 (모든 상태 공통)
    if (!done() && st != C_ABORT && st != C_IDLE && tNow - tStart > CLIMB_TMAX) {
      fail("TIMEOUT", CLIMB_TMAX, C_ABORT);
      lg->setY(0);
      lg->hLowTgt = RIDE_H;
    }
    if (!done() && st != C_IDLE && imu->up[2] < 0.64f) {
      fail("TIPPED", acosf(clampf(imu->up[2], -1, 1)) * 57.3f, C_FAIL);
      u[0] = u[1] = 0;
    }

    switch (st) {
      case C_CREEP:
        for (int k = 0; k < 2; k++)
          if (ir[k] >= IR_TOUCH) creepStop[k] = true;
        if (creepStop[0] && creepStop[1])
          go(C_PUSH);
        else if (odo - mark > CREEP_MAX)
          fail("NO_FACE", 0, C_FAIL);
        else {
          out[0] = creepStop[0] ? 0 : CREEP_PWM;
          out[1] = creepStop[1] ? 0 : CREEP_PWM;
        }
        break;
      case C_PUSH:
        out[0] = out[1] = PUSH_PWM;
        if (tNow - tSt > PUSH_T) {
          if (!manual && autoBackD > 0.001f) {
            out[0] = out[1] = 0;
            go(C_BACK0);
          } else
            toShift();
        }
        break;
      case C_BACK0:
        out[0] = out[1] = -BACKOFF_PWM;
        if (mark - odo >= autoBackD || tNow - tSt > 0.4f + 20.0f * autoBackD) {
          out[0] = out[1] = 0;
          toShift();
        }
        break;
      case C_ABORT:
        if (tNow - tSt < 0.6f) out[0] = out[1] = -0.4f;
        if (lg->settled() && tNow - tSt > 1.0f) go(C_FAIL);
        break;
      default:
        break;  // C_IDLE, C_SHIFT_B, C_DONE, C_FAIL: 바퀴 0
    }
    lg->update(dt);
    u[0] = toward(u[0], clampf(out[0], -1, 1), PWM_SLEW * dt);
    u[1] = toward(u[1], clampf(out[1], -1, 1), PWM_SLEW * dt);
  }
};

}  // namespace qc
