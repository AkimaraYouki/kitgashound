// mission — 시험장 임무 아두이노 우노 이식 (mission.py / climb.py / maze_nav.ImuYaw 와 같은 식, 2026-11-24)
//   오른쪽 벽 따라가기 → 문 홈(오른쪽 초음파 거리 점프) 정지·MQ2 측정 → 장애물 회피·복귀 → IR 로 턱 → 다리로 턱 넘기
//   (수평 유지 끔, 높이는 IMU 피치) → 못 넘으면 되돌아 나와 돌아가기 → 가스 경보 시 정지 + 블루투스(HC-05, Serial).
// 하드웨어: 우노 + PCA9685(서보 8, I2C 0x40) + MPU6050(I2C 0x68) + L298N(좌/우) + HC-SR04 ×5 (TRIG·ECHO 한 핀) + IR ×2 + MQ2 ×2.
// 루프: 50 Hz 틱마다 IMU·초음파 하나·다리(수평 유지/턱 넘기)·서보. 미션 상태머신은 초음파 5 개가 다 갱신되는 10 Hz.
// 실기 전에 맞출 것: 맨 위 '보정' 블록 (서보 중심, IMU 축, IR·MQ2 원시값, 모터 방향).
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ============================== 보정 (실기에서 맞춤) ==============================
const uint8_t PCA_ADDR = 0x40, MPU_ADDR = 0x68;
const uint8_t EN[2] = {5, 6}, IN1[2] = {7, 8}, IN2[2] = {9, 10};     // L298N 왼쪽(FL·BL) / 오른쪽(FR·BR)
const int8_t MOTOR_SIGN[2] = {+1, +1};                                 // 전진 PWM 이 앞으로 가게
const uint8_t US_PIN[5] = {2, 3, 4, 11, 12};                           // 초음파 F FL FR L R (TRIG·ECHO 묶음, NewPing 한 핀 방식)
const uint8_t IR_PIN[2] = {A0, A1}, MQ_PIN[2] = {A2, A3};
const uint8_t SERVO_CH[8] = {0, 1, 2, 3, 4, 5, 6, 7};                  // FL 고관절·무릎, FR, BL, BR
const int8_t SERVO_SIGN[8] = {+1, +1, -1, -1, +1, +1, -1, -1};
const int16_t SERVO_CENTER_US[8] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
const float ZERO_DEG[8] = {45, -75, 45, -75, -55, 80, -55, 80};      // 서보 장착 중심 (관절각)
const float US_PER_DEG = 2000.0f / 180.0f;
// IMU → 몸통 (x 오른쪽, y 앞, z 위). IMU 프레임 x = 로봇 뒤, z = 위 라면 몸통 x = imu y, y = −imu x.
#define IMU_TO_BODY(ix, iy, iz, bx, by, bz) { bx = (iy); by = -(ix); bz = (iz); }
// IR 반사 세기 → 시뮬 단위 (0 = 아무것도 없음, 1 = 턱 면 2.5 cm). 원시값: 바닥만 볼 때 / 50 mm 턱 면 2.5 cm 앞에서.
const int16_t IR_RAW_NONE = 900, IR_RAW_TOUCH = 300;
// MQ2: RL 5 kΩ, 깨끗한 공기 Rs/R0 = 9.83, LPG 곡선 log(ppm) = (log(Rs/R0) − 1.31) / −0.47 (데이터시트 근사, 실기 보정)
const float MQ_RL = 5.0f, MQ_CLEAN = 9.83f, MQ_M = -0.47f, MQ_B = 1.31f;

// ============================== 미션 TUNE (mission.py TUNE 과 같음) ==============================
const float D_REF = 0.19f, V_FWD = 0.65f, V_SLOW = 0.45f, V_SIDE = 0.50f, V_A = 0.613f, V_B = -0.0566f;
const float WALL_NEAR = 0.27f, JUMP = 0.08f, RECESS_SURE = 0.31f, RECESS_MAX = 0.55f;
const float DOOR_CONFIRM = 0.08f, DOOR_STOP_AFTER = 0.30f, DOOR_DWELL = 4.0f, MQ2_ALARM = 150.0f;
const uint8_t OPEN_CONFIRM = 4;
const float MISSION_DT = 0.10f;                                       // 10 Hz (초음파 5 개 한 바퀴)
const float CORNER_FWD = 0.20f - OPEN_CONFIRM * 0.34f * MISSION_DT;   // 벽 끝 확인까지 간 거리 빼고 0.20
const float OBST_SEE = 0.40f, OBST_TALL = 0.12f, CORNER_FL = 0.35f, BACKUP_TO = 0.22f;
const float SIDE_CLEAR = 0.22f, PASS_CLEAR = 0.28f, AV_FRONT_STOP = 0.15f, IR_STEP = 0.10f;
const bool STEP_DETOUR = true;
const float DT_LAT = 0.60f, DT_PASS = 1.50f, DT_FRONT_STOP = 0.12f;
const float TILT_ROUGH = 3.0f, V_ROUGH = 0.45f, ROUGH_HOLD = 1.0f;
const float K_YAW = 4.0f, K_C = 12.0f, K_STEER = 0.30f, STEER_MAX = 0.35f, K_ALIGN = 1.0f, ALIGN_EMAX = 0.04f;
const float B_MAX = 10.0f * DEG_TO_RAD;
const float V_TURN = 0.80f, TURN_MIN = 0.50f, TURN_SLOW = 25.0f * DEG_TO_RAD, TURN_TOL = 3.0f * DEG_TO_RAD, TURN_TMAX = 6.0f;
const float ICR_Y = -0.059f, SETTLE_T = 0.25f;

// ============================== 다리·턱 넘기 TUNE (climb.py CT 와 같음) ==============================
const float RIDE_H = 0.09228f, L_LINK = 0.100f;
const float H_MIN = 0.0915f, H_MAX = 0.185f, D_SAFE = 0.094f, D_REACH = 0.190f;
const float K_LEVEL = 0.40f, LEVEL_DB = 0.0005f, V_LEN = 0.25f, V_Y = 0.06f, V_H = 0.04f, V_LEN_CLIMB = 0.08f;
const float H_MAX_NOLEVEL = 0.085f;
const float CREEP_PWM = 0.40f, IR_TOUCH = 1.0f, CREEP_MAX = 0.25f, PUSH_PWM = 0.30f, PUSH_T = 0.6f;
const float SHIFT_FRONT = 0.03f, SHIFT_REAR = -0.10f, H_CLIMB = 0.17f, H_MID = 0.095f, OFF_D = 0.10f;
const float CLIMB_TMAX = 60.0f, TREAD_DH = 0.004f, UNDO_PWM = 0.40f, UNDO_EXTRA = 0.15f, UNDO_ALL = 0.32f;
const float SWING_FWD = 0.065f, SWING_FWD_REAR = 0.055f, V_LIFT = 0.08f, V_LOWER = 0.03f;
const float TD_DZ = 0.003f, TD_BACK = 0.004f, CLR_REAR = 0.015f, H_FLAT = 0.006f;
const float DRIVE_PWM = 0.45f, DRIVE_EXTRA = 0.03f, SETTLE_SW = 0.3f, MARGIN = 0.018f, MARGIN_MIN = 0.010f;
const float WHEEL_R = 0.03f;
const float COM_Y0 = -0.0334f, COM_K = 0.075f;
const float HIP_Y[4] = {0.07f, 0.07f, -0.10f, -0.10f};
const float WHEEL_X[4] = {-0.0695f, 0.0695f, -0.0695f, 0.0695f};
const float PX[4] = {-0.05f, 0.05f, -0.05f, 0.05f}, PY[4] = {0.085f, 0.085f, -0.085f, -0.085f};   // 고관절 − 네 고관절 가운데
const float TAU_ACC = 0.5f;                                            // 상보 필터: 가속도계 쪽 시간상수
const float TICK = 0.02f;                                              // 50 Hz

// ============================== 공통 ==============================
static inline float wrapf(float a) { a = fmodf(a + PI, TWO_PI); if (a < 0) a += TWO_PI; return a - PI; }
static inline float toward(float x, float t, float s) { return fabsf(t - x) <= s ? t : x + (t > x ? s : -s); }
static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline float liftLen(float y) { float v = D_SAFE * D_SAFE - y * y; return v > 0 ? sqrtf(v) : 0; }
static inline float reachLen(float y) { float v = D_REACH * D_REACH - y * y; return v > 0 ? sqrtf(v) : 0; }
float tNow = 0;                                                        // s, 미션 시계

// ============================== 장치 ==============================
void pcaWrite(uint8_t reg, uint8_t val) { Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission(); }
void pcaBegin() { pcaWrite(0x00, 0x10); pcaWrite(0xFE, 121); pcaWrite(0x00, 0x20); delay(1); pcaWrite(0x00, 0xA0); pcaWrite(0x01, 0x04); }
void pcaSetUs(uint8_t ch, float us) {
  us = clampf(us, 500, 2500);
  uint16_t t = (uint32_t)us * 4096UL / 20000UL;
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x06 + 4 * ch); Wire.write(0); Wire.write(0); Wire.write(t & 0xFF); Wire.write(t >> 8);
  Wire.endTransmission();
}
void mpuBegin() {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0); Wire.endTransmission();      // 깨움
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(3); Wire.endTransmission();      // DLPF 44 Hz
}
bool mpuRead(float acc[3], float gyr[3]) {                             // 몸통 좌표 [g], [rad/s]
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
  int16_t r[7];
  for (uint8_t i = 0; i < 7; i++) r[i] = (int16_t)((Wire.read() << 8) | Wire.read());
  IMU_TO_BODY(r[0] / 16384.0f, r[1] / 16384.0f, r[2] / 16384.0f, acc[0], acc[1], acc[2]);
  const float g = DEG_TO_RAD / 131.0f;
  IMU_TO_BODY(r[4] * g, r[5] * g, r[6] * g, gyr[0], gyr[1], gyr[2]);
  return true;
}
float usRead(uint8_t pin, uint16_t timeout_us) {                       // [m], 없으면 NAN
  pinMode(pin, OUTPUT); digitalWrite(pin, LOW); delayMicroseconds(2);
  digitalWrite(pin, HIGH); delayMicroseconds(10); digitalWrite(pin, LOW);
  pinMode(pin, INPUT);
  uint32_t us = pulseIn(pin, HIGH, timeout_us);
  if (!us) return NAN;
  float d = us * 1.715e-4f;
  return d < 0.02f ? NAN : d;
}
float irIntensity(uint8_t k) { return (float)(IR_RAW_NONE - analogRead(IR_PIN[k])) / (IR_RAW_NONE - IR_RAW_TOUCH); }
float mqR0[2] = {1, 1};
float mqRs(uint8_t k) { int16_t a = analogRead(MQ_PIN[k]); if (a < 1) a = 1; return MQ_RL * (1023.0f - a) / a; }
float mqPpm(uint8_t k) { return powf(10.0f, (log10f(mqRs(k) / mqR0[k]) - MQ_B) / MQ_M); }
void wheels(float uL, float uR) {                                      // PWM −1..1, 0 = 브레이크 (IN1 = IN2 = HIGH)
  float u[2] = {uL * MOTOR_SIGN[0], uR * MOTOR_SIGN[1]};
  for (uint8_t i = 0; i < 2; i++) {
    if (fabsf(u[i]) < 0.02f) { digitalWrite(IN1[i], HIGH); digitalWrite(IN2[i], HIGH); analogWrite(EN[i], 255); continue; }
    digitalWrite(IN1[i], u[i] > 0 ? HIGH : LOW); digitalWrite(IN2[i], u[i] > 0 ? LOW : HIGH);
    analogWrite(EN[i], (uint8_t)(clampf(fabsf(u[i]), 0, 1) * 255));
  }
}

// ============================== IMU: 요 (자이로 + 멈춤 때 바이어스), '위' 방향 (상보 필터) ==============================
struct Imu {
  float yaw = 0, bias = 0, still = 0, up[3] = {0, 0, 1}, tilt = 0;
  void calib() {                                                       // 출발 전 1 s 서 있는 동안 자이로 평균
    float s = 0, a[3], g[3]; uint16_t n = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < 1000) { if (mpuRead(a, g)) { s += g[2]; n++; } delay(5); }
    bias = n ? s / n : 0;
  }
  void update(const float a[3], const float g[3], float dt, bool wheelsZero) {
    still = wheelsZero ? still + dt : 0;
    if (still > 0.3f) bias += 0.02f * (g[2] - bias);
    yaw = wrapf(yaw + (g[2] - bias) * dt);
    float p[3] = {up[0] - (g[1] * up[2] - g[2] * up[1]) * dt,          // d(up)/dt = −ω × up
                  up[1] - (g[2] * up[0] - g[0] * up[2]) * dt,
                  up[2] - (g[0] * up[1] - g[1] * up[0]) * dt};
    float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]), k = dt / TAU_ACC;
    if (an > 0.5f && an < 1.5f) for (uint8_t i = 0; i < 3; i++) p[i] = (1 - k) * p[i] + k * a[i] / an;
    float n = sqrtf(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
    for (uint8_t i = 0; i < 3; i++) up[i] = p[i] / n;
    tilt = acosf(clampf(up[2], -1, 1)) * RAD_TO_DEG;
  }
} imu;

// ============================== 다리: 수평 유지 + 스윙 (climb.Legs) ==============================
struct Legs {
  float y[4] = {0}, yt[4] = {0}, o[4] = {0}, L[4], Lt[4], swL[4], dz[4] = {0};
  bool sw[4] = {false, false, false, false};
  float hLow = RIDE_H, hLowTgt = RIDE_H, hEff = RIDE_H, k = K_LEVEL, vLen = V_LEN;
  bool levelOn = true;
  Legs() { for (uint8_t i = 0; i < 4; i++) L[i] = Lt[i] = RIDE_H; }
  void climbMode(bool on) { k = on ? 0.0f : K_LEVEL; vLen = on ? V_LEN_CLIMB : V_LEN; }   // 턱 넘을 땐 수평 유지 안 함
  void sense(const float up[3]) { for (uint8_t i = 0; i < 4; i++) dz[i] = PX[i] * up[0] + PY[i] * up[1]; }
  float omin() { float m = 1; for (uint8_t i = 0; i < 4; i++) if (!sw[i] && o[i] < m) m = o[i]; return m; }
  void lift(uint8_t i) { float m0 = omin(); sw[i] = true; swL[i] = L[i]; float d = omin() - m0; hLow += d; hLowTgt += d; }
  void join(uint8_t i) {
    sw[i] = true; float m = omin();
    o[i] = L[i] - hLow + m;
    if (o[i] < m) hLow -= m - o[i];
    sw[i] = false;
  }
  void update(float dt) {
    uint8_t ns = 0; for (uint8_t i = 0; i < 4; i++) ns += !sw[i];
    if (levelOn && ns >= 3) for (uint8_t i = 0; i < 4; i++) if (!sw[i] && fabsf(dz[i]) > LEVEL_DB) o[i] -= k * dz[i];
    float m = omin(), span = H_MAX - H_MIN, cap = 1;
    for (uint8_t i = 0; i < 4; i++) if (!sw[i]) { if (o[i] > m + span) o[i] = m + span; float c = reachLen(y[i]) - (o[i] - m); if (c < cap) cap = c; }
    hEff = min(hLowTgt, max(cap - 0.003f, H_MIN));
    hLow = toward(hLow, hEff, V_H * dt);
    for (uint8_t i = 0; i < 4; i++) {
      float t = sw[i] ? swL[i] : hLow + o[i] - m;
      float hi = min(H_MAX, reachLen(y[i]));
      t = clampf(t, H_MIN - 0.03f, hi);
      if (!sw[i]) o[i] = t - hLow + m;
      Lt[i] = t;
      L[i] = toward(L[i], t, vLen * dt);
      y[i] = toward(y[i], yt[i], V_Y * dt);
    }
  }
  bool settled() {
    for (uint8_t i = 0; i < 4; i++) if (fabsf(y[i] - yt[i]) > 1e-4f || fabsf(L[i] - Lt[i]) > 5e-4f) return false;
    return fabsf(hLow - hEff) < 1e-4f;
  }
  void setY(float v) { for (uint8_t i = 0; i < 4; i++) yt[i] = v; }
  void write() {                                                        // IK (무릎 뒤로) → 서보
    for (uint8_t i = 0; i < 4; i++) {
      float yy = y[i], zz = -L[i], d = sqrtf(yy * yy + zz * zz);
      if (d < D_SAFE - 0.004f) { float s = (D_SAFE - 0.004f) / d; yy *= s; zz *= s; d = D_SAFE - 0.004f; }
      if (d > 0.198f) { yy *= 0.198f / d; zz *= 0.198f / d; d = 0.198f; }
      float qk = 2.0f * acosf(d / (2.0f * L_LINK)), qh = atan2f(yy, -zz) - 0.5f * qk;
      float q[2] = {qh, qk};
      for (uint8_t j = 0; j < 2; j++) {
        uint8_t c = 2 * i + j;
        pcaSetUs(SERVO_CH[c], SERVO_CENTER_US[c] + SERVO_SIGN[c] * (q[j] * RAD_TO_DEG - ZERO_DEG[c]) * US_PER_DEG);
      }
    }
  }
} legs;

// 무게중심 여유 (climb.com_margin): 다리 is 를 들어 yland 로 옮길 때 나머지 셋 삼각형 안 여유 [m]
float comMargin(const float y[4], uint8_t is, float yland) {
  float worst = 1;
  for (uint8_t pass = 0; pass < 2; pass++) {
    float sum = 0, px[3], py[3]; uint8_t n = 0;
    for (uint8_t j = 0; j < 4; j++) sum += (j == is) ? (pass ? yland : y[j]) : y[j];
    float cy = COM_Y0 + COM_K * sum;
    for (uint8_t j = 0; j < 4; j++) if (j != is) { px[n] = WHEEL_X[j]; py[n] = HIP_Y[j] + y[j]; n++; }
    float area = (px[1] - px[0]) * (py[2] - py[0]) - (py[1] - py[0]) * (px[2] - px[0]), sg = area >= 0 ? 1 : -1;
    for (uint8_t a = 0; a < 3; a++) {
      uint8_t b = (a + 1) % 3;
      float ex = px[b] - px[a], ey = py[b] - py[a];
      float dist = (ex * (cy - py[a]) - ey * (0 - px[a])) / sqrtf(ex * ex + ey * ey) * sg;
      if (dist < worst) worst = dist;
    }
  }
  return worst;
}
// 발 전체를 D 만큼 옮겨 여유 ≥ need 인 가장 작은 |D| (climb.pre_shift). 반환 여유, D 는 out
float preShift(const float y[4], uint8_t is, float swing, float &Dout) {
  float best = 0, bestM = -1, yy[4];
  for (uint8_t k = 0; k <= 40; k++) for (int8_t s = -1; s <= 1; s += 2) {
    if (k == 0 && s > 0) continue;
    float D = s * k * 0.002f, lo = 1, hi = -1;
    for (uint8_t j = 0; j < 4; j++) { yy[j] = y[j] + D; lo = min(lo, yy[j]); hi = max(hi, yy[j]); }
    if (lo < -0.105f || hi > 0.10f || yy[is] + swing > 0.11f) continue;
    float m = comMargin(yy, is, yy[is] + swing);
    if (m >= MARGIN) { Dout = D; return m; }
    if (m > bestM) { best = D; bestM = m; }
  }
  Dout = best; return bestM;
}

// ============================== 턱 넘기 상태머신 (climb.Climber, level_climb=False · stair_mode=undo) ==============================
enum CState : uint8_t { C_IDLE, C_CREEP, C_PUSH, C_SHIFT_B, C_SWING, C_DRIVE, C_PUSH2, C_SHIFT_F, C_STAIR, C_UNDO, C_DRIVE_OFF, C_CENTER, C_ABORT, C_DONE, C_FAIL };
enum SwPh : uint8_t { SW_NONE, SW_PRE, SW_LIFT, SW_FWD, SW_LOWER, SW_SETTLE };
struct Climber {
  CState st = C_IDLE; float tSt = 0, tStart = 0, odo = 0, mark = 0, u[2] = {0, 0};
  bool creepStop[2]; uint8_t q[2], qn = 0, qi = 0; bool qRear = false;
  SwPh ph = SW_NONE; uint8_t si = 0; float yLand = 0, Llift = 0, L0 = 0, dz0 = 0, t0 = 0, preT = 0, preD = 0, Hf[2] = {0, 0};
  float Hlvl = 0, odoFront = 0, driveD = 0, undoD = 0, dhT = -1, failVal = 0;
  const __FlashStringHelper *why = nullptr;
  void go(CState s) { if (s == C_DONE || s == C_FAIL) legs.climbMode(false); st = s; tSt = tNow; mark = odo; }
  void start() { tStart = tNow; legs.climbMode(true); creepStop[0] = creepStop[1] = false; odo = 0; why = nullptr; go(C_CREEP); }
  void drv(float v, float yawErr, float out[2]) { float d = clampf(K_STEER * K_YAW * yawErr, -STEER_MAX, STEER_MAX); out[0] = v - d; out[1] = v + d; }
  float hdiff() {                                                        // 앞바퀴가 뒷바퀴보다 높은 만큼 (피치 × 앞뒤 바퀴 거리)
    float wb = 0.17f + (legs.y[0] + legs.y[1] - legs.y[2] - legs.y[3]) * 0.5f;
    return wb * tanf(asinf(clampf(imu.up[1], -1, 1))) + (legs.L[2] + legs.L[3] - legs.L[0] - legs.L[1]) * 0.5f;
  }
  void fail(const __FlashStringHelper *w, float v, CState next) { why = w; failVal = v; go(next); }
  void toUndo(const __FlashStringHelper *w, float v, float d) { undoD = d; fail(w, v, C_UNDO); }
  void toAbort() { for (uint8_t i = 0; i < 4; i++) if (legs.sw[i]) legs.join(i); legs.setY(0); legs.hLowTgt = RIDE_H; ph = SW_NONE; qn = 0; go(C_ABORT); }
  bool treadShort() {
    float dH = hdiff() - Hlvl;
    if (dH > TREAD_DH && tNow - tSt > 0.3f) { if (dhT < 0) dhT = tNow; } else dhT = -1;
    if (dhT >= 0 && tNow - dhT > 0.15f) { dhT = -1; toUndo(F("next step right behind (tread shorter than robot)"), dH, odo - odoFront + UNDO_EXTRA); return true; }
    return false;
  }
  void beginSwing(uint8_t i, bool rear) {
    si = i; L0 = legs.L[i];
    float y0 = legs.y[i]; yLand = y0 + (rear ? SWING_FWD_REAR : SWING_FWD);
    Llift = rear ? max(min(legs.L[0], legs.L[1]) - CLR_REAR, liftLen(yLand)) : max(liftLen(y0), liftLen(yLand));
    legs.lift(i); ph = SW_LIFT;
  }
  bool swingStep(float dt) {                                               // true = 이 다리 끝
    uint8_t i = si;
    if (ph == SW_LIFT) { legs.swL[i] = toward(legs.swL[i], Llift, V_LIFT * dt); if (fabsf(legs.L[i] - Llift) < 1e-3f) { ph = SW_FWD; legs.yt[i] = yLand; } }
    else if (ph == SW_FWD) { if (fabsf(legs.y[i] - yLand) < 1e-3f) { ph = SW_LOWER; dz0 = legs.dz[i]; t0 = tNow; legs.levelOn = false; } }
    else if (ph == SW_LOWER) {
      if (tNow - t0 < 0.15f) { dz0 = legs.dz[i]; return false; }
      float bottom = min(L0 + 0.004f, reachLen(legs.y[i]));
      legs.swL[i] = min(legs.swL[i] + V_LOWER * dt, bottom);
      bool touched = legs.dz[i] - dz0 > TD_DZ;
      bool floor = legs.L[i] >= bottom - 0.001f || tNow - t0 > (bottom - Llift) / V_LOWER + 2.0f;
      if (touched || floor) {
        float H = touched ? L0 - legs.L[i] : 0;
        if (i < 2) Hf[i] = H;
        if (touched) legs.L[i] -= TD_BACK;
        legs.swL[i] = legs.L[i]; legs.join(i);
        if (i == 0) legs.hLowTgt = legs.hLow; else if (i == 1 && H > H_FLAT) legs.hLowTgt = H_MID;
        legs.levelOn = true; ph = SW_SETTLE; t0 = tNow;
        if (i < 2 && !touched) { fail(F("front wheel cannot reach top (step too high)"), 0, C_ABORT); toAbort(); return false; }
      }
    } else if (ph == SW_SETTLE) {
      float el = tNow - t0, mx = 0;
      for (uint8_t j = 0; j < 4; j++) mx = max(mx, fabsf(legs.dz[j]));
      return el > SETTLE_SW && (mx < 0.001f || el > 1.5f);
    }
    return false;
  }
  void step(float dt, const float ir[2], float yawErr) {
    float um = (u[0] + u[1]) * 0.5f, out[2] = {0, 0};
    if (fabsf(um) > 0.05f && (u[0] > 0) == (u[1] > 0)) odo += (V_A * um + (um > 0 ? V_B : -V_B)) * dt;
    legs.sense(imu.up);
    if (st != C_DONE && st != C_FAIL && st != C_ABORT && st != C_UNDO && st != C_IDLE && tNow - tStart > CLIMB_TMAX) { fail(F("climb timeout"), CLIMB_TMAX, C_ABORT); toAbort(); }
    switch (st) {
      case C_CREEP:
        for (uint8_t k = 0; k < 2; k++) if (ir[k] >= IR_TOUCH) creepStop[k] = true;
        if (creepStop[0] && creepStop[1]) go(C_PUSH);
        else if (odo - mark > CREEP_MAX) fail(F("step face not found"), 0, C_FAIL);
        else { out[0] = creepStop[0] ? 0 : CREEP_PWM; out[1] = creepStop[1] ? 0 : CREEP_PWM; }
        break;
      case C_PUSH:
        out[0] = out[1] = PUSH_PWM;
        if (tNow - tSt > PUSH_T) { legs.setY(SHIFT_FRONT); legs.hLowTgt = H_CLIMB; go(C_SHIFT_B); }
        break;
      case C_SHIFT_B:
        if (legs.settled() && tNow - tSt > 0.5f) { q[0] = 0; q[1] = 1; qn = 2; qi = 0; qRear = false; ph = SW_NONE; go(C_SWING); }
        break;
      case C_SWING:
        if (ph == SW_NONE) {                                              // 다음 다리: 무게중심 여유 맞춰 발 전체 옮김
          uint8_t i = q[qi]; float D;
          float m = preShift(legs.yt, i, qRear ? SWING_FWD_REAR : SWING_FWD, D);
          if (m < MARGIN_MIN) { qn = 0; toUndo(F("CoM margin too small to lift leg"), m, odo + UNDO_EXTRA); break; }
          for (uint8_t j = 0; j < 4; j++) legs.yt[j] += D;
          preT = tNow; preD = D; ph = SW_PRE;
        } else if (ph == SW_PRE) {
          if (legs.settled() && tNow - preT > (fabsf(preD) > 1e-4f ? 0.4f : 0)) beginSwing(q[qi], qRear);
        } else if (swingStep(dt)) {
          ph = SW_NONE;
          if (++qi < qn) break;
          if (!qRear) {
            if (max(Hf[0], Hf[1]) < H_FLAT) { fail(F("front landed on floor (step too high)"), 0, C_ABORT); toAbort(); break; }
            float yf = (legs.y[0] + legs.y[1]) * 0.5f, yr = (legs.y[2] + legs.y[3]) * 0.5f;
            float frontC = -WHEEL_R + SWING_FWD;
            driveD = -(frontC - (0.17f + yf - yr) + WHEEL_R) + DRIVE_EXTRA;
            go(C_DRIVE);
          } else if (max(ir[0], ir[1]) >= IR_TOUCH) go(C_STAIR);
          else go(C_DRIVE_OFF);
        }
        break;
      case C_DRIVE:
        if (tNow - tSt < 0.05f) {
          Hlvl = hdiff(); odoFront = odo;
          if (Hlvl > H_MAX_NOLEVEL) { toUndo(F("step higher than limit (pitch) - backing off"), Hlvl, odo + UNDO_EXTRA); break; }
        }
        drv(DRIVE_PWM, yawErr, out);
        if (treadShort()) { out[0] = out[1] = 0; break; }
        if (odo - mark >= driveD) go(C_PUSH2);
        break;
      case C_PUSH2:
        out[0] = out[1] = PUSH_PWM;
        if (treadShort()) { out[0] = out[1] = 0; break; }
        if (tNow - tSt > PUSH_T) { legs.setY(SHIFT_REAR); go(C_SHIFT_F); }
        break;
      case C_SHIFT_F:
        if (legs.settled() && tNow - tSt > 0.5f) { q[0] = 2; q[1] = 3; qn = 2; qi = 0; qRear = true; ph = SW_NONE; go(C_SWING); }
        break;
      case C_STAIR:
        toUndo(F("next step right ahead after climbing - backing down"), 0, UNDO_ALL);
        break;
      case C_UNDO:
        drv(-UNDO_PWM, yawErr, out);
        if (mark - odo >= undoD) { legs.setY(0); legs.hLowTgt = RIDE_H; out[0] = out[1] = 0; go(C_ABORT); }
        break;
      case C_DRIVE_OFF:
        drv(DRIVE_PWM, yawErr, out);
        if (max(ir[0], ir[1]) >= IR_TOUCH) { out[0] = out[1] = 0; go(C_STAIR); }
        else if (odo - mark >= OFF_D) { legs.setY(0); legs.hLowTgt = RIDE_H; go(C_CENTER); }
        break;
      case C_CENTER:
        if (legs.settled() && tNow - tSt > 0.5f) {
          float spread = fabsf(hdiff()) + 0.17f * fabsf(imu.up[0]);
          if (spread > max(0.012f, 0.5f * Hlvl)) fail(F("wheels at different heights - rear did not climb"), spread, C_FAIL);
          else go(why ? C_FAIL : C_DONE);
        }
        break;
      case C_ABORT:
        if (tNow - tSt < 0.6f) out[0] = out[1] = -0.4f;
        if (legs.settled() && tNow - tSt > 1.0f) go(C_FAIL);
        break;
      default: break;
    }
    legs.update(dt);
    u[0] = out[0]; u[1] = out[1];
  }
} climber;

// ============================== 미션 상태머신 (mission.MissionController) ==============================
enum MState : uint8_t { M_SETTLE, M_FOLLOW, M_DOOR_GO, M_DOOR_WAIT, M_CORNER_GO, M_REACQ, M_PRE, M_TURN0, M_TURN, M_APPROACH,
                        M_AV_BACK, M_AV_SIDE, M_AV_PASS, M_AV_RET, M_AV_DONE, M_DT_SIDE, M_DT_PASS, M_DT_RET, M_DT_DONE, M_STEP, M_ALERT, M_END };
enum Side : uint8_t { S_WALL, S_RECESS, S_OPEN, S_RECESS_PLUS, S_NONE };
struct Mission {
  MState st = M_SETTLE, after = M_FOLLOW, turnThen = M_FOLLOW; float tSt = 0;
  float yaw = 0, yawGrid = 0, b = 0, odo = 0, mark = 0, u[2] = {0, 0}, turnAng = 0; int8_t turnSign = 1;
  Side side = S_WALL, prevSide = S_WALL, cand = S_NONE; uint8_t candN = 0; float rRef = NAN;
  float doorS0 = NAN; bool doorDone = false; uint8_t doorN = 0, wallsEnded = 0;
  float roughUntil = -1, mq2Max = 0, appLost = NAN;
  float avLat = 0, avSeenEnd = NAN, avPassEnd = NAN; bool avSaw = false; uint8_t avFarN = 0;
  float yawT() { return wrapf(yawGrid + b); }
  void go(MState s) { st = s; tSt = tNow; mark = odo; }
  void goAfter(MState s, MState a) { after = a; go(s); }
  void turn(float ang, MState then, bool pre) { turnAng = ang; turnThen = then; go(pre ? M_PRE : M_TURN0); }
  void ev(const __FlashStringHelper *k, float v) { Serial.print(F("EV,t=")); Serial.print(tNow, 1); Serial.print(','); Serial.print(k); Serial.print(','); Serial.println(v, 3); }
  bool sideClass(float R) {
    if (!isnan(R) && isnan(rRef)) rRef = R;
    Side c;
    if (isnan(R) || R >= RECESS_MAX) c = S_OPEN;
    else if (side == S_OPEN) c = R < WALL_NEAR ? S_WALL : S_RECESS;
    else if (R - rRef > JUMP) c = side == S_RECESS ? S_RECESS_PLUS : S_RECESS;
    else if (rRef - R > JUMP) c = S_WALL;
    else c = side;
    if (c == side) { cand = S_NONE; candN = 0; if (!isnan(R)) rRef = isnan(rRef) ? R : 0.7f * rRef + 0.3f * R; return false; }
    if (c == cand) candN++; else { cand = c; candN = 1; }
    if (candN >= (c == S_OPEN ? OPEN_CONFIRM : 2)) {
      if (c == S_RECESS_PLUS) { prevSide = S_WALL; side = S_RECESS; } else { prevSide = side; side = c; }
      rRef = R; cand = S_NONE; candN = 0; return true;
    }
    return false;
  }
  Side absClass(float R) { return isnan(R) ? S_OPEN : (R < WALL_NEAR ? S_WALL : (R < RECESS_MAX ? S_RECESS : S_OPEN)); }
  void drive(float v, float R, bool follow, float out[2]) {
    if (v > 0 && tNow < roughUntil) v = min(v, V_ROUGH);
    float w = K_YAW * wrapf(yawT() - yaw);
    if (follow && !isnan(R) && side == S_WALL) {
      float e = D_REF - R; w += K_C * e;
      if (fabsf(e) < ALIGN_EMAX) b = clampf(b + K_ALIGN * e * MISSION_DT, -B_MAX, B_MAX);
    }
    float d = clampf(K_STEER * w, -STEER_MAX, STEER_MAX);
    out[0] = v - d; out[1] = v + d;
  }
  bool doorCheck() {
    if (side == S_RECESS && !isnan(doorS0) && !doorDone && odo - doorS0 >= DOOR_CONFIRM) { doorN++; doorDone = true; ev(F("DOOR"), doorN); go(M_DOOR_GO); return true; }
    return false;
  }
  void climbDone(bool ok, float dist) {
    odo += dist; mark = odo;
    if (ok) { ev(F("CLIMB_DONE"), dist); go(M_FOLLOW); return; }
    ev(F("CLIMB_FAIL"), climber.failVal);
    Serial.print(STEP_DETOUR ? F("STEP_SKIP,t=") : F("STEP_FAIL,t=")); Serial.print(tNow, 1); Serial.print(','); Serial.println(climber.why ? climber.why : F("?"));
    if (STEP_DETOUR) turn(HALF_PI, M_DT_SIDE, true); else go(M_END);
  }
  void step(float dt, float F, float FL, float R, const float ir[2], float mq2) {
    float out[2] = {0, 0};
    yaw = imu.yaw;
    if (imu.tilt > TILT_ROUGH) roughUntil = tNow + ROUGH_HOLD;
    float um = (u[0] + u[1]) * 0.5f;
    if ((u[0] > 0) == (u[1] > 0) && fabsf(u[0] + u[1]) > 0.1f) odo += clampf(V_A * um + (um > 0.05f ? V_B : (um < -0.05f ? -V_B : 0)), -0.6f, 0.6f) * dt;
    bool changed = sideClass(R);
    if (changed && st != M_DOOR_GO && st != M_DOOR_WAIT) {
      if (side == S_WALL) { doorS0 = NAN; doorDone = false; }
      else if (side == S_RECESS && prevSide == S_WALL) { doorS0 = odo; doorDone = false; }
    }
    if (st != M_ALERT && st != M_END && st != M_STEP && mq2 > MQ2_ALARM) {
      bool atDoor = st == M_DOOR_GO || st == M_DOOR_WAIT || side == S_RECESS;
      if (side == S_RECESS && st != M_DOOR_GO && st != M_DOOR_WAIT && !doorDone) { doorN++; doorDone = true; }
      ev(F("GAS"), mq2);
      Serial.print(F("GAS_ALERT,t=")); Serial.print(tNow, 1); Serial.print(F(",door=")); Serial.print(atDoor ? doorN : 0);
      Serial.print(F(",after_door=")); Serial.print(doorN); Serial.print(F(",ppm=")); Serial.println(mq2, 0);
      go(M_ALERT);
    }
    switch (st) {
      case M_SETTLE: if (tNow - tSt >= SETTLE_T) go(after); break;
      case M_FOLLOW:
        if (changed && side == S_OPEN && (prevSide == S_WALL || prevSide == S_RECESS)) {
          wallsEnded++; ev(F("WALL_END"), wallsEnded);
          go(wallsEnded >= 2 ? M_END : M_CORNER_GO); break;
        }
        if (doorCheck()) { drive(V_SLOW, R, false, out); break; }
        if (!isnan(F) && F < OBST_SEE) { go(M_APPROACH); drive(V_SLOW, R, true, out); break; }
        if (max(ir[0], ir[1]) > IR_STEP) { ev(F("STEP"), max(ir[0], ir[1])); go(M_STEP); break; }
        drive(V_FWD, R, true, out);
        break;
      case M_DOOR_GO:
        drive(V_SLOW, R, false, out);
        if (odo - doorS0 >= DOOR_STOP_AFTER) { ev(F("DOOR_STOP"), doorN); mq2Max = 0; go(M_DOOR_WAIT); out[0] = out[1] = 0; }
        break;
      case M_DOOR_WAIT:
        mq2Max = max(mq2Max, mq2);
        if (tNow - tSt >= DOOR_DWELL) {
          Serial.print(F("DOOR,t=")); Serial.print(tNow, 1); Serial.print(F(",door=")); Serial.print(doorN);
          Serial.print(F(",ppm=")); Serial.print(mq2Max, 0); Serial.println(F(",gas=0"));
          go(M_FOLLOW);
        }
        break;
      case M_CORNER_GO: drive(V_SLOW, R, false, out); if (odo - mark >= CORNER_FWD) turn(-HALF_PI, M_REACQ, true); break;
      case M_REACQ:
        drive(V_SLOW, R, false, out);
        if (side == S_WALL || side == S_RECESS) go(M_FOLLOW);
        else if (odo - mark > 1.2f) { ev(F("END_NO_WALL"), 0); go(M_END); }
        break;
      case M_PRE: drive(0.45f, R, false, out); if (odo - mark >= fabsf(ICR_Y) - 0.01f) go(M_TURN0); break;
      case M_TURN0: yawGrid = wrapf(yawGrid + turnAng); turnSign = turnAng > 0 ? 1 : -1; go(M_TURN); break;
      case M_TURN: {
        float err = wrapf(yawT() - yaw);
        if (fabsf(err) > 170 * DEG_TO_RAD) err = turnSign * fabsf(err);
        if (fabsf(err) < TURN_TOL || err * turnSign < 0 || tNow - tSt > TURN_TMAX) goAfter(M_SETTLE, turnThen);
        else { float mag = fabsf(err) > TURN_SLOW ? V_TURN : max(TURN_MIN, V_TURN * fabsf(err) / TURN_SLOW); float uu = err > 0 ? mag : -mag; out[0] = -uu; out[1] = uu; }
        break;
      }
      case M_APPROACH:
        if ((isnan(F) || F >= OBST_TALL) && doorCheck()) { drive(V_SLOW, R, false, out); break; }
        if (!isnan(F) && F < OBST_TALL) {
          if (!isnan(FL) && FL < CORNER_FL) { ev(F("INNER_CORNER"), FL); turn(HALF_PI, M_FOLLOW, false); }
          else { ev(F("OBSTACLE"), F); avLat = 0; avSeenEnd = avPassEnd = NAN; avSaw = false; avFarN = 0; go(M_AV_BACK); }
          break;
        }
        if (max(ir[0], ir[1]) > IR_STEP && (isnan(F) || F > OBST_TALL + 0.08f)) { ev(F("STEP"), max(ir[0], ir[1])); go(M_STEP); break; }
        if (isnan(F) || F > OBST_SEE + 0.15f) { if (isnan(appLost)) appLost = odo; if (odo - appLost > 0.35f) { appLost = NAN; go(M_FOLLOW); } }
        else appLost = NAN;
        drive(V_SLOW, R, true, out);
        break;
      case M_AV_BACK:
        if (!isnan(F) && F >= BACKUP_TO) turn(HALF_PI, M_AV_SIDE, false); else out[0] = out[1] = -V_SIDE;
        break;
      case M_AV_SIDE:
        if (isnan(avSeenEnd) && side == S_OPEN && odo - mark > 0.05f) avSeenEnd = odo;
        if ((!isnan(avSeenEnd) && odo - avSeenEnd >= SIDE_CLEAR) || odo - mark > 1.0f) { avLat = odo - mark; avSeenEnd = NAN; turn(-HALF_PI, M_AV_PASS, false); }
        else drive(V_SIDE, R, false, out);
        break;
      case M_AV_PASS: {
        float thr = max(0.30f, avLat + D_REF - 0.12f); bool near = !isnan(R) && R < thr;
        if (near) avSaw = true;
        avFarN = near ? 0 : avFarN + 1;
        if (avSaw && avFarN >= 3 && isnan(avPassEnd)) avPassEnd = odo;
        if ((!isnan(avPassEnd) && odo - avPassEnd >= PASS_CLEAR) || odo - mark > 1.5f) turn(-HALF_PI, M_AV_RET, false);
        else drive(V_SIDE, R, false, out);
        break;
      }
      case M_AV_RET:
        if (odo - mark >= avLat || (!isnan(F) && F < AV_FRONT_STOP)) turn(HALF_PI, M_AV_DONE, false); else drive(V_SIDE, R, false, out);
        break;
      case M_AV_DONE:
        ev(F("AVOID_DONE"), avLat);
        side = absClass(R); cand = S_NONE; candN = 0; rRef = R;
        if (side == S_RECESS && R >= RECESS_SURE) { doorS0 = odo - DOOR_STOP_AFTER; doorN++; doorDone = true; ev(F("DOOR"), doorN); go(M_DOOR_GO); }
        else go(M_FOLLOW);
        break;
      case M_DT_SIDE: case M_DT_PASS: case M_DT_RET: {
        float d = st == M_DT_PASS ? DT_PASS : DT_LAT;
        MState nx = st == M_DT_SIDE ? M_DT_PASS : (st == M_DT_PASS ? M_DT_RET : M_DT_DONE);
        float ang = st == M_DT_RET ? HALF_PI : -HALF_PI;
        if (odo - mark >= d || (st == M_DT_RET && !isnan(F) && F < DT_FRONT_STOP)) turn(ang, nx, true);
        else drive(V_SIDE, R, false, out);
        break;
      }
      case M_DT_DONE:
        ev(F("DETOUR_DONE"), 0);
        side = absClass(R); cand = S_NONE; candN = 0; rRef = R; doorS0 = NAN; doorDone = false;
        if (side == S_RECESS && R >= RECESS_SURE) doorS0 = odo - DOOR_CONFIRM;
        go(M_FOLLOW);
        break;
      default: break;                                                 // M_STEP (턱 넘기가 바퀴를 씀), M_ALERT, M_END
    }
    u[0] = out[0]; u[1] = out[1];
  }
} mission;

// ============================== 메인 루프 ==============================
float usVal[5] = {NAN, NAN, NAN, NAN, NAN}, irVal[2] = {0, 0}, mqVal = 0;
uint8_t tick = 0;
uint32_t nextUs = 0, loopMax = 0, lastPrint = 0;
bool climbing = false;
const uint16_t US_TIMEOUT[5] = {4000, 4000, 4000, 4500, 4500};       // μs: 앞 0.6 m, 옆 0.7 m 까지

void setup() {
  Serial.begin(9600);                                                  // HC-05 (업로드할 땐 HC-05 빼기)
  for (uint8_t i = 0; i < 2; i++) { pinMode(EN[i], OUTPUT); pinMode(IN1[i], OUTPUT); pinMode(IN2[i], OUTPUT); }
  wheels(0, 0);
  Wire.begin(); Wire.setClock(400000);
  pcaBegin(); mpuBegin();
  legs.write();
  delay(500);
  for (uint8_t k = 0; k < 2; k++) {                                    // MQ2 R0 (깨끗한 공기에서 켬, 예열 뒤가 좋음)
    float s = 0; for (uint8_t n = 0; n < 50; n++) { s += mqRs(k); delay(10); }
    mqR0[k] = s / 50 / MQ_CLEAN;
  }
  imu.calib();
  Serial.println(F("READY"));
  nextUs = micros();
}

void loop() {
  uint32_t now = micros();
  if ((int32_t)(now - nextUs) < 0) return;
  nextUs += 20000UL;
  tNow += TICK;
  float a[3], g[3];
  if (mpuRead(a, g)) imu.update(a, g, TICK, !climbing && mission.u[0] == 0 && mission.u[1] == 0);
  uint8_t k = tick % 5;                                                // 초음파 하나씩 (핑 사이 20 ms)
  usVal[k] = usRead(US_PIN[k], US_TIMEOUT[k]);
  irVal[0] = irIntensity(0); irVal[1] = irIntensity(1);
  float uL, uR;
  if (climbing) {
    climber.step(TICK, irVal, wrapf(mission.yawT() - imu.yaw));
    uL = climber.u[0]; uR = climber.u[1];
    if (climber.st == C_DONE || climber.st == C_FAIL) { climbing = false; mission.climbDone(climber.st == C_DONE, climber.odo); uL = uR = 0; }
  } else {
    if (k == 4) {                                                       // 10 Hz 미션 (초음파 다 갱신)
      mqVal = max(mqPpm(0), mqPpm(1));
      mission.step(MISSION_DT, usVal[0], usVal[1], usVal[4], irVal, mqVal);
      if (mission.st == M_STEP) { climber.start(); climbing = true; mission.u[0] = mission.u[1] = 0; }
    }
    legs.sense(imu.up);
    legs.update(TICK);
    uL = mission.u[0]; uR = mission.u[1];
  }
  wheels(uL, uR);
  legs.write();
  tick++;
  uint32_t dt = micros() - now;
  if (dt > loopMax) loopMax = dt;
  if (millis() - lastPrint > 2000) {                                   // 루프 시간 (20 ms 안이어야)
    lastPrint = millis();
    Serial.print(F("DBG,loop_us_max=")); Serial.print(loopMax); Serial.print(F(",st=")); Serial.print(mission.st);
    Serial.print(F(",cl=")); Serial.print(climber.st); Serial.print(F(",ram=")); extern int __heap_start, *__brkval; int v;
    Serial.println((int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval));
    loopMax = 0;
  }
}
