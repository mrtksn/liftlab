/* Host regression for the camera interval crossing the Pi/ESP32 UART. */
#include "rt_flow.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
  rt_flow_history h = {0};
  for (int k = 0; k <= 400; k++) {
    float t = k * 0.001f, w[3] = {t, 2*t, -3*t};
    rt_flow_gyro(&h, t, w);
  }
  rt_flow_frame f = {.stamp = 0.37f, .duration = 0.04f, .range_stamp = 0.31f,
    .range = 0.8f, .rate = {1, -2}, .offset = {0, 0.04f, 0}, .quality = 0.8f};
  rt_flow_sample s;
  assert(rt_flow_sample_at(&h, &f, 0.40f, &s));
  assert(fabsf(s.gyro[0] - 0.35f) < 1e-5f && fabsf(s.gyro[2] + 1.05f) < 1e-5f);
  assert(s.offset[1] == f.offset[1] && s.range == f.range && s.rate[1] == -2);
  assert(!rt_flow_sample_at(&h, &f, 0.48f, &s));  /* queued/replayed image */
  assert(!rt_flow_sample_at(&h, &f, 0.36f, &s));  /* timestamp in the future */
  f.range_stamp = 0.01f;
  assert(!rt_flow_sample_at(&h, &f, 0.40f, &s));
  f.range_stamp = 0.31f; f.rate[1] = NAN;
  assert(!rt_flow_sample_at(&h, &f, 0.40f, &s));
  f.rate[1] = -2; f.range = -1;
  assert(!rt_flow_sample_at(&h, &f, 0.40f, &s));
  f.range = 0.8f; f.quality = 0;
  assert(rt_flow_sample_at(&h, &f, 0.40f, &s) && s.quality == 0);
  float w[3] = {0};
  rt_flow_gyro(&h, 0.44f, w);
  f.stamp = 0.44f;
  assert(!rt_flow_sample_at(&h, &f, 0.45f, &s)); /* missing gyro during exposure */
  puts("runtime camera timing, gyro alignment, stale data and quality: ok");
}
