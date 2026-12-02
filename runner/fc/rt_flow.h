/* A camera interval, timestamped on the runtime clock by echoing its most recent telemetry.
 * The Pi rotates image rates into forward/left for a downward camera, using the design mount.
 * The program's two-pose calibration converts the accompanying chip gyro into the same axes. */
#ifndef RT_FLOW_H
#define RT_FLOW_H
#if defined(__wasm__)   /* (the simulator's build: no C library) */
static inline int rt_isfinite(float x) { return (x - x) == 0; }
static inline float rt_fmaxf(float a, float b) { return a > b ? a : b; }
static inline float rt_fminf(float a, float b) { return a < b ? a : b; }
#else
#include <math.h>
#define rt_isfinite isfinite
#define rt_fmaxf fmaxf
#define rt_fminf fminf
#endif

typedef struct {
  float stamp, duration, rate[2], quality, range, range_stamp, offset[3];
} rt_flow_frame;

typedef struct {
  float stamp, rate[2], gyro[3], offset[3], range, quality;
} rt_flow_sample;

#define RT_FLOW_MAX_AGE 0.1f
#define RT_FLOW_HISTORY 64
typedef struct {
  struct { float t, w[3]; } samples[RT_FLOW_HISTORY];
  int next, count;
} rt_flow_history;

/* Retain a little over 0.2 s, even at a 1 kHz loop. Discontinuities invalidate the interval. */
static inline void rt_flow_gyro(rt_flow_history *h, float t, const float w[3]) {
  int last = (h->next + RT_FLOW_HISTORY - 1) % RT_FLOW_HISTORY;
  float dt = t - h->samples[last].t;
  if (h->count && (dt < 0 || dt > 0.02f)) h->count = 0;
  if (h->count && dt < 0.003f) return;
  for (int j = 0; j < 3; j++) if (!rt_isfinite(w[j])) { h->count = 0; return; }
  h->samples[h->next].t = t;
  for (int j = 0; j < 3; j++) h->samples[h->next].w[j] = w[j];
  h->next = (h->next + 1) % RT_FLOW_HISTORY;
  if (h->count < RT_FLOW_HISTORY) h->count++;
}

/* Called once per camera frame. Integrate the gyro over the same two image timestamps. */
static inline int rt_flow_sample_at(const rt_flow_history *h, const rt_flow_frame *f, float now, rt_flow_sample *s) {
  float age = now - f->stamp;
  if (!(age >= 0 && age < RT_FLOW_MAX_AGE && f->duration >= 0.004f && f->duration <= 0.10f &&
        f->quality >= 0 && f->quality <= 1 && f->range > 0 && rt_isfinite(f->range) &&
        now >= f->range_stamp && now - f->range_stamp < 0.30f)) return 0;
  float start = f->stamp - f->duration, integral[3] = {0};
  int a = (h->next + RT_FLOW_HISTORY - h->count) % RT_FLOW_HISTORY;
  int last = (h->next + RT_FLOW_HISTORY - 1) % RT_FLOW_HISTORY;
  if (h->count < 2 || h->samples[a].t > start || h->samples[last].t < f->stamp) return 0;
  for (int j = 0; j < 2; j++) if (!rt_isfinite(f->rate[j])) return 0;
  for (int j = 0; j < 3; j++) if (!rt_isfinite(f->offset[j])) return 0;
  while (a != last && h->samples[a].t < f->stamp) {
    int b = (a + 1) % RT_FLOW_HISTORY;
    float ta = h->samples[a].t, tb = h->samples[b].t;
    float lo = rt_fmaxf(start, ta), hi = rt_fminf(f->stamp, tb);
    if (hi > lo) {
      float mid = ((lo - ta) + (hi - ta)) / (2 * (tb - ta));
      for (int j = 0; j < 3; j++)
        integral[j] += (hi - lo) * (h->samples[a].w[j] + mid * (h->samples[b].w[j] - h->samples[a].w[j]));
    }
    a = b;
  }
  s->stamp = f->stamp; s->range = f->range; s->quality = f->quality;
  for (int j = 0; j < 2; j++) s->rate[j] = f->rate[j];
  for (int j = 0; j < 3; j++) { s->gyro[j] = integral[j] / f->duration; s->offset[j] = f->offset[j]; }
  return 1;
}
#endif
