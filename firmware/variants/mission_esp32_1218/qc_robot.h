#line 1 "/home/parksuho/arduino_quad/arduino/mission_esp32/qc_robot.h"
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
inline const char *modeName(Mode m) { static const char *n[] = {"IDLE", "MANUAL", "COURSE", "MAZE"}; return n[m]; }
enum Xfer : uint8_t { X_NONE, X_STOP, X_TO_RIDE, X_RIDE_TOP, X_TO_WALK };
inline const char *xferName(Xfer x) { static const char *n[] = {"-", "STOP", "TO_RIDE", "RIDE_TOP", "TO_WALK"}; return n[x]; }

struct Settings {                                       // 앱이 바꾸는 값 (펌웨어가 플래시에 저장)
  float gasAlarm = 150.0f;                              // 가스 경보 문턱 (펌웨어 가스 눈금과 같은 단위)
  float dRef = 0.19f, vFwd = 0.65f;                     // 벽 거리 [m], 직진 PWM
  bool walk = false;                                    // 이동 방식: 걷기
  float bodyH = RIDE_H;                                 // 수동 바퀴 몸 높이 [m]
  float walkH = WK_H;                                   // 수동 걷는 높이 [m] (130–160 mm, 코스는 160 고정)
};

struct Robot {
  Ahrs imu; Legs legs; Climber climber; Walk wk; Mission ms; Maze mz;
  Settings cfg; Mode mode = MODE_IDLE;
  bool walk = false, climbing = false; Xfer xfer = X_NONE; float xferT = 0; bool xferClimb = false;
  MTune walkT; float pitchF = 0, t = 0, yaw0 = 0, t0 = 0;
  float us[5] = {NONE, NONE, NONE, NONE, NONE}, ir[2] = {0, 0}, mq2 = 0;
  float q[8], uL = 0, uR = 0; bool lock = false, estop = false;
  float manU[2] = {0, 0}, manT = -1;
  bool saveReq = false;

  // ---------- 시작 ----------
  void begin(bool walkStance) {                          // walkStance: 걷는 자세로 서서 시작 (SIL 이 시뮬과 같게)
    legs.init(RIDE_H); climber.attach(&legs, &imu); wk.reset();
    walk = walkStance; xfer = X_NONE; climbing = false;
    imu.reset(walk ? 1.0f : 0.0f, walk ? 2.0f : 1.0f);
    if (walk) wk.joints(q); else legs.q(q);
  }
  void walkHeight() { wk.setHeight(mode == MODE_COURSE ? WK_H : cfg.walkH); }
  float relYaw() const { return wrapf(imu.yaw - yaw0); }
  void startCourse(float tNow) {                         // 앱 '코스 시작': 지금 방향 = 0, 미션 처음부터
    MTune T; if (walk) T.walkPreset();
    T.mq2_alarm = cfg.gasAlarm; T.d_ref = cfg.dRef; T.v_fwd = cfg.vFwd;
    ms.reset(T); ms.tSt = tNow - t0; walkT = T;
    yaw0 = imu.yaw; mode = MODE_COURSE; climbing = false; estop = false;
  }
  void startMaze(float tNow) {
    ZTune Z; Z.mq2_alarm = cfg.gasAlarm; mz.reset(Z); mz.tSt = tNow - t0;
    yaw0 = imu.yaw; mode = MODE_MAZE; climbing = false; estop = false;
    if (walk) setWalk(false);                            // 미로는 바퀴 (칸 단위 회전)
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

  // ---------- 50 Hz: 다리 ----------
  void tick50(float tNow, float dt) {
    t = tNow;
    pitchF += minf(1.0f, dt / 0.5f) * (imu.pitchDeg - pitchF);     // 걸음 흔들림 거른 피치 (판 끝 판단용)
    float qx[8]; bool haveQx = false;
    if (mode == MODE_MANUAL && manT >= 0 && t - manT > 0.5f) { manU[0] = manU[1] = 0; manT = -1; }   // 수동: 명령 끊기면 정지
    if (climbing) {
      climber.step(t, dt, ir, wrapf(ms.yawT() - relYaw()));
      uL = climber.u[0]; uR = climber.u[1];
      if (climber.done()) {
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
        } else { wk.setStance(legs.y, legs.L); walk = true; }
        xfer = X_NONE; xferClimb = false;
      }
    } else if (!walk) {
      if (mode == MODE_MANUAL || mode == MODE_IDLE) legs.hLowTgt = cfg.bodyH;
      legs.sense(imu.up); legs.update(dt);
      if (mode == MODE_MANUAL) { uL = manU[0]; uR = manU[1]; } else if (mode == MODE_IDLE) uL = uR = 0;
    }
    walkHeight();
    // 관절 출력
    if (haveQx) for (int i = 0; i < 8; i++) q[i] = qx[i];
    else if (walk && !climbing && xfer == X_NONE) {
      if (mode == MODE_MANUAL) wk.command(manU[0], manU[1]); else if (mode != MODE_COURSE) wk.command(0, 0); else wk.command(uL, uR);
      wk.step(dt, q);
    } else legs.q(q);
    if (estop) uL = uR = 0;
    lock = walk && !climbing && (xfer == X_NONE || xfer == X_STOP);
  }
  // 바퀴 PWM (걷기 중이면 0 + 잠금)
  float wheelL() const { return (walk && !climbing && xfer != X_RIDE_TOP) ? 0 : uL; }
  float wheelR() const { return (walk && !climbing && xfer != X_RIDE_TOP) ? 0 : uR; }

  // ---------- 15 Hz: 판단 ----------
  void tick15(float tNow, float dt) {
    t = tNow;
    if (!imu.calibrated() || estop) return;
    float tr = t - t0;
    if (mode == MODE_COURSE && !climbing && (xfer == X_NONE || xfer == X_RIDE_TOP)) {
      bool wk_ = walk && xfer == X_NONE;
      float irc[2] = {ir[0], ir[1]};
      if (wk_) for (int i = 0; i < 2; i++) if (!wk.irOk(i)) irc[i] = 0;
      float v = NONE, w;
      if (wk_) wk.velocity(v, w);
      ms.step(tr, dt, us[0], us[1], us[2], us[3], us[4], relYaw(), irc, mq2, imu.tiltDeg, xfer == X_RIDE_TOP ? imu.pitchDeg : pitchF, v);
      uL = ms.u[0]; uR = ms.u[1];
      if (ms.st == M_STEP) {
        if (walk) { xfer = X_STOP; xferT = t; xferClimb = true; }   // 걷기 미션도 턱은 바퀴 섞어서
        else { climber.start(t); climbing = true; }
        uL = uR = 0;
      }
    } else if (mode == MODE_MAZE && !climbing && xfer == X_NONE && !walk) {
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
        manU[0] = manU[1] = 0; climbing = false; estop = false;
        if (k == 'C') startCourse(t); else if (k == 'Z') startMaze(t); else if (k == 'M') mode = MODE_MANUAL; else mode = MODE_IDLE;
        if (mode != MODE_COURSE && mode != MODE_MAZE) { uL = uR = 0; }
        out.put(QC_F("ACK,M,%s"), modeName(mode)); return true;
      }
      case 'W': { bool on = num(p) != 0; cfg.walk = on; setWalk(on); out.put(QC_F("ACK,W,%d"), on); return true; }   // 걷기 1 / 바퀴 0
      case 'D': {                                         // D,F,60 수동 (0.5 s 안에 다시 와야 계속): F B L R S
        char d = p[0] == ',' ? p[1] : p[0]; p += (p[0] == ',' ? 2 : 1); float v = num(p) * 0.01f;
        manU[0] = d == 'F' ? v : d == 'B' ? -v : d == 'L' ? -v : d == 'R' ? v : 0;
        manU[1] = d == 'F' ? v : d == 'B' ? -v : d == 'L' ? v : d == 'R' ? -v : 0;
        manT = t; return true;
      }
      case 'G': { cfg.walkH = clampWalkH(num(p) * 0.001f); out.put(QC_F("ACK,G,%d"), (int)lroundf(cfg.walkH * 1000)); return true; }   // 걷는 높이 mm
      case 'H': { cfg.bodyH = clampf(num(p) * 0.001f, RIDE_H, H_CLIMB); out.put(QC_F("ACK,H,%d"), (int)lroundf(cfg.bodyH * 1000)); return true; }
      case 'C': {                                         // C,G,150 가스 문턱 / C,R,190 벽 거리 mm / C,V,65 직진 % / C,A 설정 보내기
        char k = p[0] == ',' ? p[1] : p[0]; p += (p[0] == ',' ? 2 : 1);
        if (k == 'S') return false;                       // 저장은 펌웨어
        if (k == 'A') { sendCfg(); return true; }
        int v = num(p);
        if (k == 'G') cfg.gasAlarm = (float)v; else if (k == 'R') cfg.dRef = v * 0.001f; else if (k == 'V') cfg.vFwd = v * 0.01f;
        if (mode == MODE_COURSE) { ms.T.mq2_alarm = cfg.gasAlarm; ms.T.d_ref = cfg.dRef; ms.T.v_fwd = cfg.vFwd; }
        out.put(QC_F("ACK,C,%c,%d"), k, v); return true;
      }
      case 'Z': { imu.reset(0.0f, 1.0f); imu.t = 0; t0 = t; out.put(QC_F("ACK,Z")); return true; }   // IMU 보정 (가만히·수평에서 1 s)
      case 'P': { out.put(QC_F("PONG,%d"), num(p)); return true; }   // 블루투스 왕복·손실 확인
      case 'E': { mode = MODE_IDLE; estop = true; climbing = false; manU[0] = manU[1] = 0; uL = uR = 0; out.put(QC_F("ACK,E")); return true; }
      case 'S': status(); return true;
      default: return false;
    }
  }
  void sendCfg() { out.put(QC_F("CFG,gas=%.0f,dref=%d,v=%d,walk=%d,h=%d,wh=%d"), cfg.gasAlarm, (int)lroundf(cfg.dRef * 1000), (int)lroundf(cfg.vFwd * 100), cfg.walk, (int)lroundf(cfg.bodyH * 1000), (int)lroundf(cfg.walkH * 1000)); }
  const char *stateName() const {
    if (mode == MODE_COURSE) return climbing ? cName(climber.st) : (xfer != X_NONE ? xferName(xfer) : mName(ms.st));
    if (mode == MODE_MAZE) return zName(mz.st);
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
