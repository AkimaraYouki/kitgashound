// qc_base.h — 제어 코어 공통 (하드웨어 무관: ESP32 펌웨어와 PC SIL 이 같은 코드를 씀)
// 좌표: 몸통 x 오른쪽, y 앞, z 위. 각도 rad (반시계 +). 거리 m. 바퀴 PWM −1…1 (전진 +).
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

namespace qc {

constexpr float PI_F = 3.14159265f, HALF_PI_F = 1.57079633f, TWO_PI_F = 6.28318531f;
constexpr float DEG = PI_F / 180.0f;
constexpr float NONE = -1e9f;                         // '값 없음' (초음파 메아리 없음 등)
inline bool isNone(float x) { return x < -1e8f; }
inline float wrapf(float a) { while (a > PI_F) a -= TWO_PI_F; while (a < -PI_F) a += TWO_PI_F; return a; }
inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float minf(float a, float b) { return a < b ? a : b; }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline float toward(float x, float t, float s) { return fabsf(t - x) <= s ? t : x + (t > x ? s : -s); }
// 가속도 제한 추종 (사다리꼴 속도) — climb._smooth 와 같음
inline float smooth(float x, float &v, float tgt, float vmax, float amax, float dt) {
  float e = tgt - x;
  if (fabsf(e) < 1e-6f && fabsf(v) <= amax * dt) { v = 0; return tgt; }
  float vd = minf(vmax, sqrtf(2 * amax * fabsf(e)));
  v = toward(v, e > 0 ? vd : -vd, amax * dt);
  float dx = v * dt;
  if ((e > 0 && dx >= e) || (e < 0 && dx <= e)) { v = 0; return tgt; }
  return x + dx;
}
// 작은 배열 중앙값 (n ≤ 16)
inline float median(const float *v, int n) {
  float s[16]; if (n > 16) n = 16;
  for (int i = 0; i < n; i++) s[i] = v[i];
  for (int i = 1; i < n; i++) { float x = s[i]; int j = i - 1; while (j >= 0 && s[j] > x) { s[j + 1] = s[j]; j--; } s[j + 1] = x; }
  return n % 2 ? s[n / 2] : 0.5f * (s[n / 2 - 1] + s[n / 2]);   // numpy.median 과 같게 (짝수면 가운데 둘 평균)
}

// ---------------- 메시지 줄 버퍼: 블루투스로 보낼 줄 (GAS_ALERT, DOOR, EV ...) ----------------
// 펌웨어는 loop 에서 pop 해 블루투스·USB 로, SIL 은 파이썬이 꺼내 기록.
struct Lines {
  static constexpr int N = 32, W = 96;
  char buf[N][W]; int head = 0, tail = 0;
  bool events = true;                                  // EV 줄 (상태 사건) 도 보낼지
  void put(const char *fmt, ...) {
    int n = (head + 1) % N; if (n == tail) tail = (tail + 1) % N;   // 가득 차면 오래된 것 버림
    va_list ap; va_start(ap, fmt); vsnprintf(buf[head], W, fmt, ap); va_end(ap);
    head = n;
  }
  const char *pop() { if (tail == head) return nullptr; const char *s = buf[tail]; tail = (tail + 1) % N; return s; }
};
extern Lines out;                                      // qc_robot.h 에서 정의
inline void ev(float t, const char *name, float v = 0) { if (out.events) out.put("EV,%.2f,%s,%.3f", t, name, v); }

// ---------------- 몸통·다리 기하 (climb.py, footloop.py 와 같음) ----------------
constexpr float L_LINK = 0.100f;                       // 허벅지·정강이 길이 (평면 RR 다리)
constexpr float D_SAFE = 0.094f, D_REACH = 0.190f, D_MAXK = 0.198f;
constexpr float H_MIN = 0.0915f, H_MAX = 0.185f;
constexpr float RIDE_H = 0.09228f;                     // 주행 (강아지 자세, IMU 지면 100 mm)
constexpr float WHEEL_R = 0.03f;
constexpr float HIP_Y[4] = {0.07f, 0.07f, -0.10f, -0.10f};
constexpr float WHEEL_X[4] = {-0.0695f, 0.0695f, -0.0695f, 0.0695f};
constexpr float PX[4] = {-0.05f, 0.05f, -0.05f, 0.05f}, PY[4] = {0.085f, 0.085f, -0.085f, -0.085f};   // 고관절 − 네 고관절 가운데
constexpr float COM_Y0 = -0.0334f, COM_K = 0.075f;
constexpr float V_A = 0.613f, V_B = -0.0566f;          // 바퀴 속도 추정 v = a·PWM + b (강아지 자세 실측)
inline float liftLen(float y) { float v = D_SAFE * D_SAFE - y * y; return v > 0 ? sqrtf(v) : 0; }
inline float reachLen(float y) { float v = D_REACH * D_REACH - y * y; return v > 0 ? sqrtf(v) : 0; }
// 평면 2 링크 역기구학 (footloop.ik, 무릎 뒤로 knee=+1): 발끝 (y, z) → (고관절, 무릎)
inline void ik(float y, float z, float &qh, float &qk) {
  float d = sqrtf(y * y + z * z);
  if (d > D_MAXK) { y *= D_MAXK / d; z *= D_MAXK / d; d = D_MAXK; }
  qk = 2.0f * acosf(clampf(d / (2.0f * L_LINK), -1.0f, 1.0f));
  qh = atan2f(y, -z) - 0.5f * qk;
}

}  // namespace qc
