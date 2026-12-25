#line 1 "/home/parksuho/Desktop/servo_zero_assembly/qc_robot.h"
// qc_robot.h — 로봇 전체: 모드 (대기·수동·코스·미로) × 이동 방식 (바퀴·걷기) + 앱 명령 + 상태 줄.
//   주기: imu() 200 Hz, tick50() 50 Hz (다리·턱 넘기·걷기 → 관절·바퀴), tick15() 15 Hz (코스·미로 판단).
//   코스 걷기의 턱: 걸음 멈춤 → 주행 자세 → 바퀴 섞는 턱 넘기 → 판 위·판 끝은 바퀴로 → 내려와 평평하면 걷는 자세 (mission.run 과 같음).
#pragma once
#include "qc_climb.h"
#include "qc_walk.h"
#include "qc_mission.h"
#include "qc_maze.h"

namespace qc {

enum Mode : uint8_t { MODE_IDLE, MODE_MANUAL, MODE_COURSE, MODE_MAZE };
inline const char *modeName(Mode m) { static const char n[][7] QC_PROGMEM = {"IDLE", "MANUAL", "COURSE", "MAZE"}; return pstr(n[m]); }
enum Xfer : uint8_t { X_NONE, X_STOP, X_TO_RIDE, X_RIDE_TOP, X_TO_WALK, X_WK_IN };   // X_WK_IN: 수동 걷기 시작 = 조립 GUI wk on 과 같은 표 자세로 천천히 (12-19)
constexpr float APP_STRIDE = 0.5f;                       // 앱 수동 걷기 보폭 = 조립 GUI 기본 50 % (조이스틱 100 % → 보폭 50 %)
constexpr float COURSE_STRIDE = 0.5f;                    // 12-20 코스 걷기 보폭 = 미션 명령 × 0.5 (실기: 보폭 100 % 보다 50–60 % 에서 잘 걸음). 좌우 비율은 그대로라 도는 반경은 같음
constexpr float COURSE_CORNER_ADD = 0.06f;               // 보폭 50 % 면 모서리 회전 때 덜 밀려 6 cm 일찍 돎 (SIL doors 유턴 뒤 벽 0.11 m) → 모서리 전진 0.155 → 0.215 m
constexpr float WK_IN_RATE = 1.5708f;                    // 걷기 자세로 옮기는 관절 속도 rad/s (조립 GUI 90 °/s)
inline const char *xferName(Xfer x) { static const char n[][9] QC_PROGMEM = {"-", "STOP", "TO_RIDE", "RIDE_TOP", "TO_WALK"}; return pstr(n[x]); }

struct Settings {                                       // 앱이 바꾸는 값 (펌웨어가 플래시에 저장)
  float gasAlarm = 150.0f;                              // 가스 경보 문턱 (펌웨어 가스 눈금과 같은 단위)
  float dRef = 0.19f, vFwd = 0.65f;                     // 벽 거리 [m], 직진 PWM
  float mazeCell = 0.50f;                               // 미로 칸 폭 [m] (12-19, C,Z,mm)
  bool wallLeft = false;                                // 코스: 왼쪽 벽 따라가기 (12-19, C,L,1). 센서 · 바퀴 · 방향을 좌우로 뒤집어 같은 미션 코드
  // 코스 파라미터 (12-19 앱에서 C,<키>,값): 문 깊이 mm · 열린 곳 mm · 문 확인 mm · 문 지나 멈춤 mm · 문 대기 0.1 s · 장애물 감지 mm · 턱 감지 후 후진 mm
  //   · 피하기 전 후진 mm (0 = 기본: 바퀴 140 / 걷기 220) · 옆으로 비킨 뒤 더 가기 mm · 장애물 지나 더 가기 mm · 좁은 길 판단 폭 mm (0 = 안 씀) · 좁은 길 맞은편 벽 거리 mm
  //   · 대각 최소 거리 mm (0 = 안 씀)
  //   · 좌우 기울기 보정 0.1° (오른쪽 내림 +, 메가 출력에서 씀, 바로 적용)
  int16_t par[14] = {50, 550, 80, 300, 40, 400, 20, 0, 220, 280, 800, 90, 130, 110};
  bool walk = false;                                    // 이동 방식: 걷기
  float bodyH = RIDE_H;                                 // 수동 바퀴 몸 높이 [m]
  float walkH = WK_H;                                   // 수동 걷는 높이 [m] (130–160 mm, 코스는 160 고정)
  bool level = false;                                    // 바퀴 주행 수평 유지 (IMU)
};

// 코스 파라미터 (Cfg::par) 앱 키 · 범위 (12-19)
constexpr int NPAR = 14;
constexpr char PAR_KEYS[] = "DOFPTBKUEXNWJY";          // Y: 좌우 기울기 보정 0.1° (12-19 실기: GUI 좌우 기울기 오른쪽 11° 에서 수평)           // J: 대각 최소 거리 (12-19)            // K: 자동 턱 감지 후 후진 mm (지금 바로 적용) · U E X N W: 장애물 피하기 (12-19, 다음 코스부터)
constexpr int16_t PAR_LO[NPAR] = {20, 250, 0, 0, 5, 150, 0, 0, 100, 100, 0, 50, 0, -200}, PAR_HI[NPAR] = {200, 2000, 400, 800, 300, 1000, 60, 400, 500, 600, 1500, 200, 250, 200};
struct Robot {
  Ahrs imu; Legs legs; Climber climber; Walk wk; Mission ms; Maze mz;
  Settings cfg; Mode mode = MODE_IDLE;
  bool walk = false, climbing = false; Xfer xfer = X_NONE; float xferT = 0; bool xferClimb = false;
  bool rigHold = false; float extU[2] = {0, 0};          // 12-19 메가: 턱 넘기를 밖 (리깅 표 재생) 이 맡음 → climber 멈춤, 바퀴 = extU (−1…1, 0 = 풀림)
  MTune walkT; float pitchF = 0, t = 0, yaw0 = 0, t0 = 0; bool courseLeft = false; uint8_t gasN = 0; bool gasOn = false;   // 코스 시작 때 정한 따라갈 벽 (주행 중 바뀌지 않게)
  float qIn[8], inDur = 0;                              // X_WK_IN 시작 관절각 · 걸리는 시간
  float us[5] = {NONE, NONE, NONE, NONE, NONE}, ir[2] = {0, 0}, mq2 = 0;
  float q[8], uL = 0, uR = 0; bool lock = false, estop = false, coast = false;   // coast: 세기 0 인 바퀴를 브레이크 대신 풀어 둠
  float manU[2] = {0, 0}, manT = -1;
  bool saveReq = false;
  bool manClimb = false; float climbYaw = 0; bool swArmed = true;   // swArmed: 리밋 스위치가 한 번 떼져야 다음 자동 턱 (12-19)            // 수동 턱 넘기 (K 명령)

  // ---------- 시작 ----------
  void begin(bool walkStance) {                          // walkStance: 걷는 자세로 서서 시작 (SIL 이 시뮬과 같게)
    legs.init(RIDE_H); climber.attach(&legs, &imu); wk.reset();
    walk = walkStance; xfer = X_NONE; climbing = false;
    imu.reset(walk ? 1.0f : 0.0f, walk ? 2.0f : 1.0f);
    if (walk) wk.joints(q); else legs.q(q);
  }
  // 미션이 다리를 쥐지 않은 동안 (도구가 쥠 · 힘 빠짐 · 넘어가는 중) 매 틱: 바퀴 다리 상태를 깨끗한 주행 자세로.
  // 다리가 안 따라오는데 수평 유지가 기울기를 쌓으면 넘어갈 때 한쪽 다리만 끝까지 펴진 자세가 됨 (12-18 실기)
  void legsIdle() {
    if (walk || xfer != X_NONE || climbing) return;
    legs.init(cfg.bodyH); legs.k = cfg.level ? K_LEVEL : 0.0f; legs.q(q);
  }
  void abortClimb() {                                    // 턱 넘기 중간에 끊으면 든 다리는 내려 짚고 보통 다리 자세로
    if (climbing) { for (int i = 0; i < 4; i++) if (legs.sw[i]) legs.join(i); legs.climbMode(false); legs.setY(0); legs.hLowTgt = cfg.bodyH; }
    climbing = false; manClimb = false;
  }
  void walkHeight() { wk.setHeight(mode == MODE_COURSE ? WK_H : cfg.walkH); }
  float relYaw() const { return wrapf(imu.yaw - yaw0); }
  void startCourse(float tNow) {                         // 앱 '코스 시작': 지금 방향 = 0, 미션 처음부터
    MTune T; if (walk) { T.walkPreset(); T.corner_fwd += COURSE_CORNER_ADD; }
    T.mq2_alarm = cfg.gasAlarm; T.d_ref = cfg.dRef; T.v_fwd = cfg.vFwd;
    T.jump = cfg.par[0] * 1e-3f; T.recess_max = cfg.par[1] * 1e-3f; T.door_confirm = cfg.par[2] * 1e-3f;
    T.door_stop_after = cfg.par[3] * 1e-3f; T.door_dwell = cfg.par[4] * 0.1f; T.obst_see = cfg.par[5] * 1e-3f;
    if (cfg.par[7] > 0) T.backup_to = cfg.par[7] * 1e-3f;   // 0 = 기본 (바퀴 0.14 · 걷기 walkPreset 0.22)
    T.side_clear = cfg.par[8] * 1e-3f; T.pass_clear = cfg.par[9] * 1e-3f; T.sq_w = cfg.par[10] * 1e-3f; T.sq_d = cfg.par[11] * 1e-3f;
    T.diag_near = cfg.par[12] * 1e-3f;
    ms.reset(T); ms.tSt = tNow - t0; walkT = T;
    yaw0 = imu.yaw; mode = MODE_COURSE; climbing = false; estop = false; courseLeft = cfg.wallLeft;
  }
  void startMaze(float tNow) {
    ZTune Z; Z.mq2_alarm = cfg.gasAlarm; Z.setCell(cfg.mazeCell); if (walk) Z.walkPreset(); mz.reset(Z); mz.tSt = tNow - t0;
    yaw0 = imu.yaw; mode = MODE_MAZE; climbing = false; estop = false;   // 12-19: 걷기면 걸어서 미로 (예전엔 바퀴로 바꿈)
  }
  void setWalkNow(bool on) {                             // 앉은 자세에서 바로 바꿈 (메가: 앉기 → 바꾸기 → 일어나기, 12-19). 관절 목표 q 만 새 자세로
    cfg.walk = on; walk = on; xfer = X_NONE; climbing = false;
    if (on) { wk.reset(); walkHeight(); wk.joints(q); } else { legs.init(cfg.bodyH); legs.k = cfg.level ? K_LEVEL : 0.0f; legs.q(q); }
  }
  void setWalk(bool on) {                                // 이동 방식 바꾸기: 걷는 자세 ↔ 주행 자세 (발 안 미끄러지게 천천히)
    if (on == walk && xfer == X_NONE) return;
    if (on) { float y[4]; walkHeight(); for (int i = 0; i < 4; i++) y[i] = wk.ymEffT(i); legs.climbMode(false); legs.setYs(y); legs.hLowTgt = wk.hT; xfer = X_TO_WALK; xferT = t; walk = true; }
    else { xfer = X_STOP; xferT = t; xferClimb = false; }
  }

  // ---------- 200 Hz: 자세 추정 ----------
  void imuStep(const float g[3], const float a[3], float dt) {
    bool still = (walk && xfer == X_NONE ? !wk.moving : (uL == 0 && uR == 0)) && !climbing;
    imu.update(g, a, dt, still);
  }

  // 12-19 코스 · 미로 중 끼어들기: D 명령 (앱 조이스틱 · 리모컨) 이 0.5 s 안에 왔으면 미션은 그 자리에 멈추고 사람 조종, 끊기면 미션이 이어감 (턱 넘는 중 · 자세 바꾸는 중은 안 함)
  bool takeover() const { return (mode == MODE_COURSE || mode == MODE_MAZE) && manT >= 0 && t - manT <= 0.5f && !climbing && xfer == X_NONE; }

  void endManual() {                                   // 사람 조종 끝: 코스 · 미로면 미션에 바로 넘김
    if (manT < 0) return;
    if ((mode == MODE_COURSE || mode == MODE_MAZE) && !climbing && xfer == X_NONE) {
      ev(t - t0, QC_F("TAKEOVER_END"));
      if (mode == MODE_COURSE) ms.manualDone(t - t0, courseLeft ? -relYaw() : relYaw());
    }
    manU[0] = manU[1] = 0; manT = -1;
  }

  // ---------- 50 Hz: 다리 ----------
  void tick50(float tNow, float dt) {
    t = tNow;
    pitchF += minf(1.0f, dt / 0.5f) * (imu.pitchDeg - pitchF);     // 걸음 흔들림 거른 피치 (판 끝 판단용)
    float qx[8]; bool haveQx = false;
    if (manT >= 0 && t - manT > 0.5f) endManual();      // 수동: 명령 끊기면 정지 · 코스/미로 끼어들기: 미션이 이어감 (리모컨이 끊겼을 때 안전장치)
    if (climbing && rigHold) {
      uL = extU[0]; uR = extU[1];
    } else if (climbing) {
      // 목표 방향: 수동 = 시작 방향, 미로 = 미로 격자, 코스 = 미션 격자 (왼쪽 벽은 미션이 거울 좌표라 부호 되돌림, 12-19)
      climber.autoBackD = cfg.par[6] * 1e-3f;          // 앱 C,K (턱 감지 후 후진 mm)
      float yT = manClimb ? climbYaw : (mode == MODE_MAZE ? mz.yawT() : (courseLeft ? -ms.yawT() : ms.yawT()));
      climber.step(t, dt, ir, wrapf(yT - relYaw()));
      uL = climber.u[0]; uR = climber.u[1];
      if (climber.done() && manClimb) {
        out.put(QC_F("CLIMB,%s,%s,%.1f,%d"), climber.st == C_DONE ? "OK" : "FAIL", climber.why ? climber.why : "-", t - climber.tStart,
                (int)lroundf(climber.failVal * 1000));   // 끝 = 실패 판정 값 mm (TOO_HIGH_* = 잰 높이, TREAD_SHORT = 더 들린 높이)
        climbing = false; manClimb = false; uL = uR = 0; manU[0] = manU[1] = 0;
      } else if (climber.done() && mode == MODE_MAZE) {    // 12-19 미로 자동 턱
        mz.climbDone(t - t0, climber.st == C_DONE, climber.odo, us[0]);
        out.put(QC_F("CLIMB,%s,%s,%.1f,%d"), climber.st == C_DONE ? "OK" : "FAIL", climber.why ? climber.why : "-", t - climber.tStart, (int)lroundf(climber.failVal * 1000));
        if (walk) { float y[4]; walkHeight(); for (int i = 0; i < 4; i++) y[i] = wk.ymEffT(i); legs.setYs(y); legs.hLowTgt = wk.hT; legs.climbMode(false); xfer = X_TO_WALK; xferT = t; }
        climbing = false; uL = uR = 0;
      } else if (climber.done()) {
        ms.climbDone(t - t0, climber.st == C_DONE, climber.odo, climber.why);
        if (walk && ms.onStep) {                         // 판 위·판 끝은 바퀴로
          legs.climbMode(false); walkT = ms.T; ms.T.v_top = NONE; xfer = X_RIDE_TOP; xferT = t;
        } else if (walk) {
          float y[4]; walkHeight(); for (int i = 0; i < 4; i++) y[i] = wk.ymEffT(i);
          legs.setYs(y); legs.hLowTgt = wk.hT; legs.climbMode(false); xfer = X_TO_WALK; xferT = t;
        }
        climbing = false; uL = uR = 0;
      }
    } else if (xfer == X_STOP) {                         // 걸음 멈춤 → 발 그대로 다리 자세로 → 주행 자세 (바퀴 풂)
      wk.command(0, 0); wk.step(dt, qx); haveQx = true;
      float smax = 0; for (int i = 0; i < 4; i++) smax = maxf(smax, fabsf(wk.s[i]));
      if (!wk.moving && smax < 0.02f) {
        float y[4], L[4]; wk.stanceFeet(y, L);
        legs.init(wk.h); legs.setLegs(y, L); legs.setY(0); legs.hLowTgt = RIDE_H;
        xfer = X_TO_RIDE; xferT = t;
      }
    } else if (xfer == X_RIDE_TOP) {
      legs.sense(imu.up); legs.update(dt);
      if (!ms.onStep || ms.st == M_ALERT || ms.st == M_END) {
        ms.T = walkT;
        float y[4]; walkHeight(); for (int i = 0; i < 4; i++) y[i] = wk.ymEffT(i);
        legs.setYs(y); legs.hLowTgt = wk.hT; uL = uR = 0; xfer = X_TO_WALK; xferT = t;
      }
    } else if (xfer == X_TO_RIDE || xfer == X_TO_WALK) {
      legs.sense(imu.up); legs.update(dt);
      if (legs.settled() && t - xferT > 0.5f) {
        if (xfer == X_TO_RIDE) {
          if (xferClimb) { climber.start(t); climbing = true; }   // 코스 걷기 중 턱 (walk 는 그대로: 다 넘으면 다시 걷기)
          else walk = false;                             // 수동·미로: 바퀴로
          xfer = X_NONE;
        } else if (mode == MODE_MANUAL) {                // 수동: GUI wk on 처럼 표 걷기 자세 (발 오차 안 물려받음)
          wk.reset(); float qt[8], mx = 0; wk.joints(qt);
          for (int k = 0; k < 8; k++) { qIn[k] = q[k]; mx = maxf(mx, fabsf(qt[k] - q[k])); }
          inDur = maxf(0.2f, mx / WK_IN_RATE); xfer = X_WK_IN; xferT = t; walk = true;
        } else { wk.setStance(legs.y, legs.L); walk = true; xfer = X_NONE; }
        xferClimb = false;
      }
    } else if (xfer == X_WK_IN) {
      float a = minf(1.0f, (t - xferT) / inDur), qt[8]; wk.joints(qt);
      for (int k = 0; k < 8; k++) qx[k] = qIn[k] + a * (qt[k] - qIn[k]);
      haveQx = true; uL = uR = 0;
      if (a >= 1.0f) xfer = X_NONE;
    } else if (!walk) {
      if (mode == MODE_MANUAL || mode == MODE_IDLE) legs.hLowTgt = cfg.bodyH;
      legs.k = cfg.level ? K_LEVEL : 0.0f;                // 바퀴 주행 수평 유지 켬/끔
      legs.sense(imu.up); legs.update(dt);
      if (mode == MODE_MANUAL || takeover()) { uL = manU[0]; uR = manU[1]; } else if (mode == MODE_IDLE) uL = uR = 0;
    }
    walkHeight();
    // 관절 출력
    if (haveQx) for (int i = 0; i < 8; i++) q[i] = qx[i];
    else if (walk && !climbing && xfer == X_NONE) {
      if (mode == MODE_MANUAL || takeover()) wk.command(manU[0] * WK_U_FULL * APP_STRIDE, manU[1] * WK_U_FULL * APP_STRIDE);   // GUI wk 와 같은 꼴
      else if (mode == MODE_COURSE) wk.command(uL * COURSE_STRIDE, uR * COURSE_STRIDE);
      else if (mode == MODE_MAZE) wk.command(uL, uR);   // 12-19: 예전엔 위 줄 주석이 이 분기를 삼켜 코스 걷기가 명령을 못 받음
      else wk.command(0, 0);
      wk.level(imu.up, dt); wk.step(dt, q);
    } else legs.q(q);
    if (estop) uL = uR = 0;
    coast = climbing && (rigHold || climber.coast()) && !estop;
    lock = (walk && !climbing && (xfer == X_NONE || xfer == X_STOP || xfer == X_WK_IN)) || (climbing && climber.brake);
  }
  // 바퀴 PWM (걷기 중이면 0 + 잠금)
  float wheelL() const { return (walk && !climbing && xfer != X_RIDE_TOP) ? 0 : uL; }
  float wheelR() const { return (walk && !climbing && xfer != X_RIDE_TOP) ? 0 : uR; }

  // ---------- 15 Hz: 판단 ----------
  void tick15(float tNow, float dt) {
    t = tNow;
    if (mode != MODE_COURSE && mode != MODE_MAZE) {      // 12-19 가스 경보는 로봇이 판단 (코스 · 미로는 미션이 따로, 끼어든 뒤 미션이 다시 봄) (코스 · 미로는 미션이 따로): 문턱 넘은 채 0.2 s, 80 % 아래로 내려가면 다시
      if (mq2 > cfg.gasAlarm) { if (gasN < 3) gasN++; if (gasN == 3 && !gasOn) { gasOn = true; out.put(QC_F("GAS_ALERT,t=%.1f,door=0,gas=%.0f,mode=%s"), t, mq2, modeName(mode)); } }
      else { gasN = 0; if (mq2 < 0.8f * cfg.gasAlarm) gasOn = false; }
    }
    if (!imu.calibrated() || estop) return;
    float tr = t - t0;
    // 12-19 자동 턱 (미로 · 수동): 리밋 스위치 (한쪽만 눌려도) + 앞 초음파가 높은 벽을 안 봄 (없음 또는 20 cm 넘게) = 빔 아래 낮은 턱
    if (maxf(ir[0], ir[1]) < 0.5f) swArmed = true;
    const bool fClear = isNone(us[0]) || us[0] > 0.20f;
    if (mode == MODE_MANUAL && !walk && !climbing && xfer == X_NONE && swArmed && fClear && maxf(ir[0], ir[1]) > 0.5f && manU[0] > 0.1f && manU[1] > 0.1f) {
      swArmed = false; climber.start(t); climbing = true; manClimb = true; climbYaw = relYaw(); manU[0] = manU[1] = 0; uL = uR = 0;
      out.put(QC_F("CLIMB_AUTO,t=%.1f,mode=MANUAL"), tr); return;   // 끝나면 CLIMB,OK|FAIL (K 와 같음), 수동 그대로
    }
    if (takeover()) {                                    // 사람이 조종 중: 미션은 멈춰 둠 (바퀴 · 걷기 출력은 tick50 이 manU 로)
      return;
    }
    if (mode == MODE_COURSE && !climbing && (xfer == X_NONE || xfer == X_RIDE_TOP)) {
      bool wk_ = walk && xfer == X_NONE;
      float irc[2] = {ir[0], ir[1]};
      if (wk_) for (int i = 0; i < 2; i++) if (!wk.irOk(i)) irc[i] = 0;
      float v = NONE, w;
      if (wk_) wk.velocity(v, w);
      const bool m = courseLeft;                         // 왼쪽 벽: 거울 (FL↔FR, L↔R, IR 좌우, 방향 부호, 바퀴 좌우)
      if (m) { float x = irc[0]; irc[0] = irc[1]; irc[1] = x; }
      ms.step(tr, dt, us[0], us[m ? 2 : 1], us[m ? 1 : 2], us[m ? 4 : 3], us[m ? 3 : 4], m ? -relYaw() : relYaw(), irc, mq2, imu.tiltDeg, xfer == X_RIDE_TOP ? imu.pitchDeg : pitchF, v);
      uL = ms.u[m ? 1 : 0]; uR = ms.u[m ? 0 : 1];
      if (ms.st == M_STEP) {
        if (walk) { xfer = X_STOP; xferT = t; xferClimb = true; }   // 걷기 미션도 턱은 바퀴 섞어서
        else { climber.start(t); climbing = true; }
        uL = uR = 0;
      }
    } else if (mode == MODE_MAZE && !climbing && xfer == X_NONE) {
      float i0 = ir[0], i1 = ir[1];
      if (walk) { if (!wk.irOk(0)) i0 = 0; if (!wk.irOk(1)) i1 = 0; }   // 걷는 중 스윙 위상은 스위치를 안 믿음
      if (mz.st == Z_MOVE && !mz.gasHold && swArmed && fClear && maxf(i0, i1) > 0.5f) {
        swArmed = false; ev(tr, QC_F("STEP"), maxf(i0, i1)); out.put(QC_F("CLIMB_AUTO,t=%.1f,mode=MAZE"), tr); uL = uR = 0;
        if (walk) { xfer = X_STOP; xferT = t; xferClimb = true; } else { climber.start(t); climbing = true; }   // 걸어서 미로도 턱은 바퀴로
        return;
      }
      mz.step(tr, dt, us[0], us[1], us[2], us[3], us[4], relYaw(), mq2);
      uL = mz.u[0]; uR = mz.u[1];
    }
    if (estop) uL = uR = 0;
  }

  // ---------- 앱 명령 (한 줄, 블루투스 프로토콜) ----------
  static int num(const char *&p) { if (*p == ',') p++; bool neg = *p == '-'; if (neg) p++; int v = 0; while (*p >= '0' && *p <= '9') v = v * 10 + (*p++ - '0'); return neg ? -v : v; }
  // 반환: 코어가 처리했으면 true (펌웨어 전용 명령 T·X·B·C,S 는 false → 펌웨어가 처리)
  bool cmd(const char *p) {
    char c = *p++;
    switch (c) {
      case 'M': {                                         // M,C 코스 / M,Z 미로 / M,M 수동 / M,I 대기
        char k = p[0] == ',' ? p[1] : p[0];
        manU[0] = manU[1] = 0; abortClimb(); estop = false;
        if (k == 'C') startCourse(t); else if (k == 'Z') startMaze(t); else if (k == 'M') mode = MODE_MANUAL; else mode = MODE_IDLE;
        if (mode != MODE_COURSE && mode != MODE_MAZE) { uL = uR = 0; }
        out.put(QC_F("ACK,M,%s"), modeName(mode)); return true;
      }
      case 'W': { bool on = num(p) != 0; cfg.walk = on; setWalk(on); out.put(QC_F("ACK,W,%d"), on); return true; }   // 걷기 1 / 바퀴 0
      case 'D': {                                         // D,F,60 수동 (0.5 s 안에 다시 와야 계속): F B L R S, D,A,왼%,오% 조이스틱
        char d = p[0] == ',' ? p[1] : p[0]; p += (p[0] == ',' ? 2 : 1); float v = num(p) * 0.01f;
        if ((mode == MODE_COURSE || mode == MODE_MAZE) && d == 'S') { endManual(); return true; }   // 12-20 버튼 뗌 = 바로 미션으로 (0.5 s 안 기다림)
        if ((mode == MODE_COURSE || mode == MODE_MAZE) && manT < 0 && !climbing && xfer == X_NONE) ev(t - t0, QC_F("TAKEOVER"));   // 코스 · 미로 중 끼어들기 시작
        if (d == 'A') { manU[0] = clampf(v, -1, 1); manU[1] = clampf(num(p) * 0.01f, -1, 1); manT = t; return true; }   // D,A,왼%,오% 조이스틱 (12-18)
        manU[0] = d == 'F' ? v : d == 'B' ? -v : d == 'L' ? -v : d == 'R' ? v : 0;
        manU[1] = d == 'F' ? v : d == 'B' ? -v : d == 'L' ? v : d == 'R' ? -v : 0;
        manT = t; return true;
      }
      case 'G': { cfg.walkH = clampWalkH(num(p) * 0.001f); out.put(QC_F("ACK,G,%d"), (int)lroundf(cfg.walkH * 1000)); return true; }   // 걷는 높이 mm
      case 'L': { cfg.level = num(p) != 0; out.put(QC_F("ACK,L,%d"), cfg.level); return true; }   // 바퀴 주행 수평 유지 1/0
      case 'K': {                                         // K,80 수동 턱 넘기 (턱 높이 mm): 수동 · 바퀴 · 서 있을 때, 앞바퀴를 턱 앞에 대 놓고
        int mm = num(p), sp = num(p); bool hasMs = *p == ','; int ms = num(p); bool hasSp = *p == ','; int ms2 = num(p);
        // K,75,120,2000,400 = 턱 75 mm · 바퀴 세기 120 % · 앞다리 올린 뒤 앞으로 2.0 s (0 = 안 감) · 뒷다리 들 때 바퀴 0.4 s
        if (mode != MODE_MANUAL || walk || xfer != X_NONE || climbing || estop) { out.put(QC_F("ERR,climb (수동 바퀴 모드에서만)")); return true; }
        climber.startManual(t, clampf(mm * 0.001f, 0.02f, 0.12f)); climbing = true; manClimb = true; climbYaw = relYaw();
        climber.spd = sp > 0 ? clampf(sp * 0.01f, 0.3f, 2.0f) : 1.0f;
        climber.driveT = hasMs ? clampf(ms * 0.001f, 0.0f, 6.0f) : -1.0f;   // 0 = 앞으로 안 감, 생략 = 거리 기준 (앱)
        if (hasSp) climber.spinT = clampf(ms2 * 0.001f, 0.0f, 5.0f);       // 0 = 안 돌림
        manU[0] = manU[1] = 0; out.put(QC_F("ACK,K,%d,%d,%d,%d"), mm, (int)lroundf(climber.spd * 100), (int)lroundf(climber.driveT * 1000), (int)lroundf(climber.spinT * 1000));   // 주행 −1000 = 거리 기준
        return true;                                      // 12-19: 예전엔 윗줄 주석이 return 을 삼켜 'H' 로 떨어짐 (턱 넘기마다 바퀴 높이 92 mm 로)
      }
      case 'H': { cfg.bodyH = clampf(num(p) * 0.001f, RIDE_H, H_CLIMB); out.put(QC_F("ACK,H,%d"), (int)lroundf(cfg.bodyH * 1000)); return true; }
      case 'C': {                                         // C,G,150 가스 문턱 / C,R,190 벽 거리 mm / C,V,65 직진 % / C,Z,500 미로 칸 mm / C,L,1 왼쪽 벽 / C,A 설정 보내기
        char k = p[0] == ',' ? p[1] : p[0]; p += (p[0] == ',' ? 2 : 1);
        if (k == 'S') return false;                       // 저장은 펌웨어
        if (k == 'A') { sendCfg(); return true; }
        int v = num(p);
        if (k == 'G') cfg.gasAlarm = (float)v; else if (k == 'R') cfg.dRef = v * 0.001f; else if (k == 'V') cfg.vFwd = v * 0.01f;
        else if (k == 'L') cfg.wallLeft = v != 0;         // 코스 따라갈 벽: 1 왼쪽 / 0 오른쪽 (다음 코스 시작부터)
        else if (const char *pk = strchr(PAR_KEYS, k)) {    // 코스 파라미터 D O F P T B (다음 코스 시작부터)
          int i = pk - PAR_KEYS; v = v < PAR_LO[i] ? PAR_LO[i] : (v > PAR_HI[i] ? PAR_HI[i] : v); cfg.par[i] = (int16_t)v;
        }
        else if (k == 'Z') { cfg.mazeCell = clampf(v * 0.001f, 0.30f, 1.20f); v = (int)lroundf(cfg.mazeCell * 1000); }   // 미로 칸 폭 mm (다음 미로 시작부터)
        if (mode == MODE_COURSE) { ms.T.mq2_alarm = cfg.gasAlarm; ms.T.d_ref = cfg.dRef; ms.T.v_fwd = cfg.vFwd; }
        else if (mode == MODE_MAZE) mz.T.mq2_alarm = cfg.gasAlarm;   // 12-19 미로 중 가스 문턱도 바로
        out.put(QC_F("ACK,C,%c,%d"), k, v); return true;
      }
      case 'Z': { imu.reset(0.0f, 1.0f); imu.t = 0; t0 = t; out.put(QC_F("ACK,Z")); return true; }   // IMU 보정 (가만히·수평에서 1 s)
      case 'P': { out.put(QC_F("PONG,%d"), num(p)); return true; }
      case 'R': {                                         // 12-19 가스 경보 확인: 코스 · 미로가 멈춘 자리에서 이어감
        bool ok = mode == MODE_COURSE ? ms.resume() : (mode == MODE_MAZE ? mz.resume(t - t0) : false);
        out.put(QC_F("ACK,R,%d"), ok); return true;
      }   // 블루투스 왕복·손실 확인
      case 'E': { mode = MODE_IDLE; estop = true; abortClimb(); manU[0] = manU[1] = 0; uL = uR = 0; out.put(QC_F("ACK,E")); return true; }
      case 'S': status(); return true;
      default: return false;
    }
  }
  void sendCfg() { out.put(QC_F("CFG,gas=%.0f,dref=%d,v=%d,walk=%d,h=%d,wh=%d,lv=%d,mz=%d,side=%c"), cfg.gasAlarm, (int)lroundf(cfg.dRef * 1000), (int)lroundf(cfg.vFwd * 100), cfg.walk, (int)lroundf(cfg.bodyH * 1000), (int)lroundf(cfg.walkH * 1000), cfg.level, (int)lroundf(cfg.mazeCell * 1000), cfg.wallLeft ? 'L' : 'R');
    out.put(QC_F("CFG2,dj=%d,op=%d,dc=%d,dp=%d,dw=%d,ob=%d,bk=%d"), cfg.par[0], cfg.par[1], cfg.par[2], cfg.par[3], cfg.par[4], cfg.par[5], cfg.par[6]);
    out.put(QC_F("CFG3,bu=%d,sc=%d,pc=%d,nw=%d,nd=%d,dg=%d,rt=%d"), cfg.par[7], cfg.par[8], cfg.par[9], cfg.par[10], cfg.par[11], cfg.par[12], cfg.par[13]);   // 80 자 넘지 않게 나눔
  }
  const char *stateName() const {
    if (climbing) return cName(climber.st);
    if (mode == MODE_COURSE) return climbing ? cName(climber.st) : (xfer != X_NONE ? xferName(xfer) : mName(ms.st));
    if (mode == MODE_MAZE) return mz.gasHold ? "ALERT" : zName(mz.st);   // 가스로 멈춤 = 앱 '가스 경보'

    return xfer != X_NONE ? xferName(xfer) : "-";
  }
  void status() {
    out.put(QC_F("ST,t=%.1f,mode=%s,walk=%d,state=%s,climb=%s,door=%d,gas=%.0f"), t, modeName(mode), walk, stateName(),
            climbing ? cName(climber.st) : "-", ms.doorN, mq2);
  }
  // 5 Hz 상태 줄: T,시간×10,모드,걷기,상태,문,방향°,앞cm,오른cm,IR×100,가스,몸높이mm,기울기°×10
  //   (11-30 앱 모니터링용으로 뒤에 덧붙임) ,앞왼cm,앞오른cm,왼cm,IR왼×100,IR오×100,피치°×10 (코 들림 +),롤°×10 (오른쪽 내려감 +),바퀴왼×100,바퀴오×100
  void telemetry(char *buf, int n) const {
    auto cm = [](float v) { return isNone(v) ? -1 : (int)lroundf(v * 100); };
    float rollDeg = asinf(clampf(-imu.up[0], -1, 1)) / DEG;
    fmt(buf, n, QC_F("T,%ld,%s,%d,%s,%d,%d,%d,%d,%d,%.0f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d"), lroundf(t * 10), modeName(mode), walk, stateName(), ms.doorN,
             (int)lroundf(relYaw() / DEG), cm(us[0]), cm(us[4]), (int)lroundf(maxf(ir[0], ir[1]) * 100), mq2,
             (int)lroundf((walk && xfer == X_NONE && !climbing ? wk.h : legs.hLow) * 1000), (int)lroundf(imu.tiltDeg * 10),
             cm(us[1]), cm(us[2]), cm(us[3]), (int)lroundf(ir[0] * 100), (int)lroundf(ir[1] * 100),
             (int)lroundf(imu.pitchDeg * 10), (int)lroundf(rollDeg * 10), (int)lroundf(wheelL() * 100), (int)lroundf(wheelR() * 100));
  }
};

}  // namespace qc
