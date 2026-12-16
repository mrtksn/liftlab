/* A chip that stops answering must cost next to nothing: the sensor task is above the link's on the same core, and the
 * runtime's loop takes its pace from it. On 2026-12-16 a loose IMU took 5 ms a try, 1000 tries a second: the loop fell
 * from 1000 to 200 a second and the Pi's frames were lost. Times are in µs; no ESP-IDF here (tools/test_bus_gate.c). */
#ifndef LIFTLAB_BUS_GATE_H
#define LIFTLAB_BUS_GATE_H
#include <stdint.h>

/* One chip's: after BUS_GATE_MISSES failures in a row it's tried again only after 10 ms, then 20, 40… up to cap. */
#define BUS_GATE_MISSES 3
#define BUS_GATE_FIRST 10000
typedef struct { int misses; int64_t wait, cap, next; } bus_gate;
static inline int bus_gate_open(const bus_gate *g, int64_t now) { return g->misses < BUS_GATE_MISSES || now >= g->next; }
static inline void bus_gate_reset(bus_gate *g) { g->misses = 0; g->wait = 0; g->next = 0; }
static inline void bus_gate_said(bus_gate *g, int64_t now, int ok) {   /* what a try gave (now: after it) */
  if (ok) { bus_gate_reset(g); return; }
  if (g->misses < BUS_GATE_MISSES) g->misses++;
  if (g->misses < BUS_GATE_MISSES) return;
  g->wait = g->wait ? 2 * g->wait : BUS_GATE_FIRST;
  if (g->wait > g->cap) g->wait = g->cap;
  g->next = now + g->wait;
}

/* When to set the IMU up again (hw_imu_recover). Silent: after 10 ms, then less and less often, to every 2 s; its
 * readings are tried all along (the gate's pace). Answering with nothing in it, it lost its power for a moment and
 * sleeps: its settings are all it needs, so at once, and every 20 ms until it reads. */
enum { IMU_READS, IMU_SILENT, IMU_ASLEEP };
typedef struct { int64_t since, next, last; int tries; } imu_watch;
static inline int imu_watch_due(imu_watch *w, int64_t now, int state) {   /* 1: set it up again now */
  static const int wait_ms[] = { 40, 100, 250, 500, 1000, 2000 };
  if (state == IMU_READS) { w->since = w->next = w->last = 0; w->tries = 0; return 0; }
  if (!w->since) { w->since = now; w->next = now + 10000; }
  if (state == IMU_ASLEEP ? w->last && now - w->last < 20000 : now < w->next) return 0;
  w->last = now;
  w->next = now + 1000 * (int64_t)wait_ms[w->tries < 5 ? w->tries : 5]; w->tries++;
  return 1;
}
#endif
