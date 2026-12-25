#line 1 "/home/parksuho/Desktop/servo_zero_assembly_리모컨전/servo_zero_assembly/qc_base.h"
// qc_base.h — 제어 코어 공통 (하드웨어 무관: 메가·ESP32 펌웨어와 PC SIL 이 같은 코드를 씀)
// 좌표: 몸통 x 오른쪽, y 앞, z 위. 각도 rad (반시계 +). 거리 m. 바퀴 PWM −1…1 (전진 +).
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <new>                                        // 12-19: reset 을 제자리 생성으로 (임시 객체가 메가 스택을 넘침)
#if defined(__AVR__)
#include <avr/pgmspace.h>
#define QC_PROGMEM PROGMEM                                  // 메가: 큰 상수 표는 플래시에
#define QC_F(s) (reinterpret_cast<const qc::PStr *>(PSTR(s)))   // 서식 문자열도 플래시에 (RAM 8 KB)
#else
#define QC_PROGMEM
#define QC_F(s) (reinterpret_cast<const qc::PStr *>(s))
#endif

namespace qc {

struct PStr;                                            // QC_F 로 만든 서식 문자열 (AVR 은 플래시 주소)
#if defined(__AVR__)
inline float pgmF(const float *p) { return pgm_read_float(p); }
inline char pgmC(const char *p) { return (char)pgm_read_byte(p); }
inline const char *pstr(const char *p) {                // 플래시 이름 → RAM 복사 (돌려 쓰는 칸 3 개: 한 줄에 이름 3 개까지, 12-19 RAM)
  static char b[3][12]; static uint8_t k = 0; k = (k + 1) % 3; strncpy_P(b[k], p, 11); b[k][11] = 0; return b[k];
}
#else
inline float pgmF(const float *p) { return *p; }
inline char pgmC(const char *p) { return *p; }
inline const char *pstr(const char *p) { return p; }
#endif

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

inline float medianN(const float *v, int n) {             // 긴 배열 (n ≤ 160) 중앙값
  float s[160]; if (n > 160) n = 160; if (n <= 0) return 0;
  for (int i = 0; i < n; i++) s[i] = v[i];
  for (int i = 1; i < n; i++) { float x = s[i]; int j = i - 1; while (j >= 0 && s[j] > x) { s[j + 1] = s[j]; j--; } s[j + 1] = x; }
  return n % 2 ? s[n / 2] : 0.5f * (s[n / 2 - 1] + s[n / 2]);
}

// ---------------- 한 줄 서식: AVR (아두이노 메가) 의 printf 는 %f 를 못 써서 여기서 직접 (%d %i %u %ld %lu %s %c %.Nf %%) ----------------
inline int vfmtx(char *b, int n, const char *f, va_list ap, bool pgm) {   // pgm: 서식 문자열이 플래시에 있음 (QC_F)
#if defined(__AVR__) || defined(QC_MINIFMT)   // QC_MINIFMT: PC 에서 이 서식기 시험용
  int k = 0;
  auto rd = [&](const char *p) -> char { return pgm ? pgmC(p) : *p; };
  auto put = [&](char c) { if (k < n - 1) b[k] = c; k++; };
  auto putu = [&](unsigned long v) { char t[12]; int m = 0; do { t[m++] = '0' + v % 10; v /= 10; } while (v); while (m) put(t[--m]); };
  for (; rd(f); f++) {
    if (rd(f) != '%') { put(rd(f)); continue; }
    f++;
    int prec = -1;
    if (rd(f) == '.') { prec = 0; f++; while (rd(f) >= '0' && rd(f) <= '9') { prec = prec * 10 + (rd(f) - '0'); f++; } }
    bool lng = false;
    if (rd(f) == 'l') { lng = true; f++; }
    switch (rd(f)) {
      case 'd': case 'i': { long v = lng ? va_arg(ap, long) : va_arg(ap, int); if (v < 0) { put('-'); v = -v; } putu((unsigned long)v); break; }
      case 'u': putu(lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned int)); break;
      case 's': { const char *s = va_arg(ap, const char *); while (s && *s) put(*s++); break; }
      case 'S': { const char *s = va_arg(ap, const char *); while (s && pgmC(s)) put(pgmC(s++)); break; }   // 플래시 문자열 (AVR 만)
      case 'c': put((char)va_arg(ap, int)); break;
      case 'f': {
        double v = va_arg(ap, double);
        if (prec < 0) prec = 6;
        if (prec > 6) prec = 6;
        if (v != v) { put('n'); put('a'); put('n'); break; }
        if (v < 0) { put('-'); v = -v; }
        unsigned long sc = 1; for (int i = 0; i < prec; i++) sc *= 10;
        unsigned long r = (unsigned long)(v * sc + 0.5);
        putu(r / sc);
        if (prec) { put('.'); unsigned long fr = r % sc; for (unsigned long d = sc / 10; d; d /= 10) { put('0' + fr / d); fr %= d; } }
        break;
      }
      case '%': put('%'); break;
      default: put('%'); put(rd(f)); break;
    }
    if (!rd(f)) break;
  }
  if (n > 0) b[k < n ? k : n - 1] = 0;
  return k;
#else
  (void)pgm;
  return vsnprintf(b, n, f, ap);
#endif
}
inline int vfmt(char *b, int n, const char *f, va_list ap) { return vfmtx(b, n, f, ap, false); }
inline int fmt(char *b, int n, const char *f, ...) { va_list ap; va_start(ap, f); int r = vfmtx(b, n, f, ap, false); va_end(ap); return r; }
inline int fmt(char *b, int n, const PStr *f, ...) { va_list ap; va_start(ap, f); int r = vfmtx(b, n, (const char *)f, ap, true); va_end(ap); return r; }

// ---------------- 메시지 줄 버퍼: 블루투스로 보낼 줄 (GAS_ALERT, DOOR, EV ...) ----------------
// 펌웨어는 loop 에서 pop 해 블루투스·USB 로, SIL 은 파이썬이 꺼내 기록. 메가는 RAM 8 KB 라 줄 수를 줄임.
struct Lines {
#if defined(__AVR__)
  static constexpr int N = 6, W = 80;                  // 12-19: 8 → 6 (스택 넘침으로 head · tail 이 깨짐, RAM 확보)
#else
  static constexpr int N = 32, W = 96;
#endif
  char buf[N][W]; int head = 0, tail = 0;
  bool events = true;                                  // EV 줄 (상태 사건) 도 보낼지
  void put(const char *f, ...) { va_list ap; va_start(ap, f); vput(f, ap, false); va_end(ap); }
  void put(const PStr *f, ...) { va_list ap; va_start(ap, f); vput((const char *)f, ap, true); va_end(ap); }
  void vput(const char *f, va_list ap, bool pgm) {
    int n = (head + 1) % N; if (n == tail) tail = (tail + 1) % N;   // 가득 차면 오래된 것 버림
    vfmtx(buf[head], W, f, ap, pgm);
    head = n;
  }
  const char *pop() { if (tail == head) return nullptr; const char *s = buf[tail]; tail = (tail + 1) % N; return s; }
};
// 펌웨어·SIL 에 하나뿐인 버퍼. C++11 에서도 되게 (AVR 기본 gnu++11 은 inline 변수 X): 템플릿 정적 멤버 + 파일마다 같은 것을 가리키는 참조
template <class T> struct OutHolder { static Lines v; };
template <class T> Lines OutHolder<T>::v;
static Lines &out = OutHolder<void>::v;
inline void ev(float t, const char *name, float v = 0) { if (out.events) out.put(QC_F("EV,%.2f,%s,%.3f"), t, name, v); }
inline void ev(float t, const PStr *name, float v = 0) {   // 이름이 QC_F (메가는 플래시)
#if defined(__AVR__)
  if (out.events) out.put(QC_F("EV,%.2f,%S,%.3f"), t, name, v);
#else
  ev(t, (const char *)name, v);
#endif
}

// ---------------- 몸통·다리 기하 (climb.py, footloop.py 와 같음) ----------------
constexpr float L_LINK = 0.100f;                       // 허벅지·정강이 길이 (평면 RR 다리)
constexpr float D_SAFE = 0.094f, D_REACH = 0.196f, D_MAXK = 0.198f;   // D_REACH 0.190 → 0.196 (12-18 뒷다리 쭉 펴기)
constexpr float H_MIN = 0.0915f, H_MAX = 0.185f;
constexpr float RIDE_H = 0.09228f;                     // 주행 (강아지 자세, IMU 지면 100 mm)
constexpr float WHEEL_R = 0.03f;
constexpr float HIP_Y[4] = {0.07f, 0.07f, -0.10f, -0.10f};
constexpr float WHEEL_X[4] = {-0.0695f, 0.0695f, -0.0695f, 0.0695f};
constexpr float PX[4] = {-0.05f, 0.05f, -0.05f, 0.05f}, PY[4] = {0.085f, 0.085f, -0.085f, -0.085f};   // 고관절 − 네 고관절 가운데
constexpr float COM_Y0 = -0.045f, COM_K = 0.0475f;   // 12-18: −60 은 실기 앞다리 들 때 대각선 앞으로 넘어짐, −33 은 시뮬 뒷다리 실패 → −45 (원래 −33.4 = 1.0 kg 시뮬)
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
