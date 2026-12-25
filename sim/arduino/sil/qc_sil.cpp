// SIL: ESP32 제어 코어를 PC 공유 라이브러리로 (파이썬 ctypes → MuJoCo). 펌웨어와 같은 qc_*.h 를 그대로 씀.
#include "../../../firmware/servo_zero_assembly/qc_robot.h"
using namespace qc;
static float f(double x) { return x != x ? NONE : (float)x; }   // NaN = 값 없음
extern "C" {
void *qc_new(int walk) { Robot *r = new Robot(); r->begin(walk != 0); return r; }
void qc_free(void *p) { delete (Robot *)p; }
void qc_start(void *p, int mode, double t) { Robot *r = (Robot *)p; r->t = (float)t; if (mode == 2) r->startMaze((float)t); else r->startCourse((float)t); }
void qc_imu(void *p, const double *g, const double *a, double dt) { float gg[3] = {(float)g[0], (float)g[1], (float)g[2]}, aa[3] = {(float)a[0], (float)a[1], (float)a[2]}; ((Robot *)p)->imuStep(gg, aa, (float)dt); }
void qc_tick50(void *p, double t, double dt, const double *ir, double *q, double *w) {
  Robot *r = (Robot *)p; r->ir[0] = (float)ir[0]; r->ir[1] = (float)ir[1];
  r->tick50((float)t, (float)dt);
  for (int i = 0; i < 8; i++) q[i] = r->q[i];
  w[0] = r->wheelL(); w[1] = r->wheelR(); w[2] = r->lock;
}
void qc_tick15(void *p, double t, double dt, const double *us, const double *ir, double mq2, double *w) {
  Robot *r = (Robot *)p;
  for (int i = 0; i < 5; i++) r->us[i] = f(us[i]);
  r->ir[0] = (float)ir[0]; r->ir[1] = (float)ir[1]; r->mq2 = (float)mq2;
  r->tick15((float)t, (float)dt);
  w[0] = r->wheelL(); w[1] = r->wheelR(); w[2] = r->lock;
}
int qc_pop(char *buf, int n) { const char *s = out.pop(); if (!s) return 0; snprintf(buf, n, "%s", s); return 1; }
const char *qc_state(void *p) { return ((Robot *)p)->stateName(); }
int qc_cmd(void *p, const char *line) { return ((Robot *)p)->cmd(line); }
double qc_get(void *p, int k) {
  Robot *r = (Robot *)p;
  switch (k) { case 0: return r->ms.odo; case 1: return r->ms.doorN; case 2: return r->climbing; case 3: return r->relYaw();
               case 4: return r->imu.pitchDeg; case 5: return r->walk; case 6: return r->xfer; case 7: return r->ms.st; case 8: return r->mz.cells;
               case 9: return r->ms.side; default: return 0; }
}
}
