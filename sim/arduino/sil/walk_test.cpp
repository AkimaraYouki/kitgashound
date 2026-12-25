// walk 이식 확인: walk_ref.json 과 같은 명령 순서 → 관절각·속도·IR 위상 (stdout)
#include "../../../firmware/servo_zero_assembly/qc_walk.h"
namespace qc { Lines out; }
int main() {
  qc::Walk W; float q[8];
  for (int k = 0; k < 600; k++) {
    float t = k * 0.02f, uL = 0, uR = 0;
    if (t < 0.5f) {} else if (t < 4.0f) { uL = uR = 0.65f; } else if (t < 7.0f) { uL = 0.3f; uR = -0.3f; } else if (t < 10.0f) { uL = 0.5f; uR = 0.2f; }
    W.command(uL, uR); W.step(0.02f, q);
    float v, w; W.velocity(v, w);
    for (int i = 0; i < 8; i++) printf("%.6f ", q[i]);
    printf("%.5f %.5f %d %d %d\n", v, w, W.irOk(0), W.irOk(1), W.moving);
  }
}
