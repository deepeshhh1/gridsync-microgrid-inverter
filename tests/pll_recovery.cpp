#include <assert.h>
#include <math.h>
#include "../sogi_pll.h"

int main() {
  SogiPll pll;
  const float dt = 0.0001f;
  for (int trial = 0; trial < 4; ++trial) {
    for (int i = 0; i < 30000; ++i)
      pll.step(20.0f * cosf(2 * PI * 50 * i * dt) + 0.1f, dt);
    assert(pll.locked && fabsf(pll.frequency() - 50) < 0.1f);
    assert(pll.lockTimer <= pll.lockTimeSec + dt);
    if (trial == 0) pll.step(NAN, dt);
    if (trial == 1) pll.step(0, 0);
    if (trial == 2) pll.step(0, INFINITY);
    if (trial == 3) pll.step(0, 0.1f);
    assert(!pll.locked && pll.lockTimer == 0);
    assert(isfinite(pll.theta) && isfinite(pll.frequency()));
  }
  pll.dcEst = 3;
  pll.dcReject = false;
  pll.step(1, dt);
  assert(pll.u1 == 1);
}
