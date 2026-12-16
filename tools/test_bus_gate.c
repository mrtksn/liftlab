// The ESP32's sensor bus with a chip that doesn't answer (runner/fc/esp32/main/bus_gate.h): the passes of the sensor
// task (flight.c) over a pretend bus whose transfers take the time the real ones do. A dead IMU leaves the link's task
// its time and the runtime its pace; one that comes back is read again within a blink.
#include <stdio.h>
#include <string.h>
#include "../runner/fc/esp32/main/bus_gate.h"
static int fails;
#define CHECK(c, ...) do { printf("%s ", (c) ? "ok  " : "FAIL"); printf(__VA_ARGS__); printf("\n"); if (!(c)) fails++; } while (0)

enum { OK, DEAD, STUCK, ASLEEP };   /* answers; no answer (NACK: 0.3 ms with the bus's reset); holds the bus (the 2 ms timeout); answers, but not set up */
typedef struct { int state; bus_gate g; int tries; } chip;
static int64_t now, busy;
static void spend(int64_t us) { now += us; busy += us; }
static int xfer(chip *c, int us) {
  if (!bus_gate_open(&c->g, now)) return -1;
  c->tries++; const int ok = c->state == OK || c->state == ASLEEP;
  spend(ok ? us : c->state == DEAD ? 300 : 2300);
  bus_gate_said(&c->g, now, ok); return ok ? 0 : -1;
}
/* The task for `for_us`: at most one pass a ms, the passes missed left out. Returns when the IMU first read (µs from the start), -1 never. */
typedef struct { int64_t busy, longest, first_read; int passes, recovers; } run;
static chip imu, baro, mag; static imu_watch watch;
static run task(int64_t for_us) {
  const int64_t start = now, end = now + for_us; int64_t last = now / 1000; run r = { 0, 0, -1, 0, 0 }; busy = 0;
  while (now < end) {
    if (now / 1000 - last > 1) last = now / 1000;
    last++; if (last * 1000 > now) now = last * 1000;
    const int64_t t = now; r.passes++;
    const int ok = !xfer(&imu, 450); const int st = !ok ? IMU_SILENT : imu.state == ASLEEP ? IMU_ASLEEP : IMU_READS;
    if (st == IMU_READS && r.first_read < 0) r.first_read = t - start;
    if (imu_watch_due(&watch, t, st)) {
      r.recovers++; spend(200); bus_gate_reset(&imu.g); bus_gate_reset(&baro.g); bus_gate_reset(&mag.g);
      if (!xfer(&imu, 100)) { for (int i = 0; i < 12; i++) xfer(&imu, 100); if (imu.state == ASLEEP) imu.state = OK; }
    }
    xfer(&baro, 100); if (r.passes % 10 == 0) xfer(&mag, 200);
    spend(100);                                            /* the power monitor, the arithmetic */
    if (now - t > r.longest) r.longest = now - t;
  }
  r.busy = busy; return r;
}
static void fresh(int i, int b, int m) {
  now = 1000000; memset(&watch, 0, sizeof watch);
  imu = (chip){ i, { .cap = 20000 }, 0 }; baro = (chip){ b, { .cap = 160000 }, 0 }; mag = (chip){ m, { .cap = 160000 }, 0 };
}
int main(void) {
  bus_gate g = { .cap = 40000 };
  bus_gate_said(&g, 0, 0); bus_gate_said(&g, 0, 0); CHECK(bus_gate_open(&g, 1), "two misses: still asked every time");
  bus_gate_said(&g, 0, 0); CHECK(!bus_gate_open(&g, 9999) && bus_gate_open(&g, 10000), "the third shuts it for 10 ms");
  bus_gate_said(&g, 10000, 0); bus_gate_said(&g, 30000, 0); bus_gate_said(&g, 70000, 0);
  CHECK(!bus_gate_open(&g, 109999) && bus_gate_open(&g, 110000), "then longer, up to its cap");
  bus_gate_said(&g, 110000, 1); bus_gate_said(&g, 111000, 0); CHECK(bus_gate_open(&g, 111001), "one answer opens it");

  fresh(OK, OK, OK); run r = task(5000000);
  CHECK(r.passes >= 4990 && !r.recovers, "all answer: %d passes in 5 s", r.passes);
  fresh(DEAD, DEAD, DEAD); r = task(5000000);
  CHECK(r.passes > 4700 && r.busy < 1000000, "the IMU's board dead: %d passes in 5 s (before, as flown: 200 a second), the bus busy %.0f%%", r.passes, r.busy / 50000.0);
  fresh(STUCK, STUCK, STUCK); r = task(5000000);
  CHECK(r.passes > 3000 && r.busy < 2000000 && r.longest < 12000, "a chip holds the bus: %d passes, busy %.0f%%, the longest %.1f ms", r.passes, r.busy / 50000.0, r.longest / 1000.0);
  fresh(OK, DEAD, OK); r = task(5000000);
  CHECK(r.passes > 4900 && imu.tries > 4900, "only the barometer dead: the IMU still read every ms");

  // back after any time away: read again soon, its power lost or not
  int64_t worst = 0, worst_asleep = 0;
  for (int away = 1; away < 9000; away += 37) {
    fresh(DEAD, DEAD, DEAD); task(away * 1000LL); imu.state = baro.state = mag.state = OK; r = task(3000000); if (r.first_read < 0 || r.first_read > worst) worst = r.first_read < 0 ? 1 << 30 : r.first_read;
    fresh(DEAD, DEAD, DEAD); task(away * 1000LL); imu.state = ASLEEP; baro.state = mag.state = OK; r = task(3000000); if (r.first_read < 0 || r.first_read > worst_asleep) worst_asleep = r.first_read < 0 ? 1 << 30 : r.first_read;
  }
  CHECK(worst < 25000, "back: read within %.0f ms, however long it was away", worst / 1000.0);
  CHECK(worst_asleep < 45000, "back with its settings lost: within %.0f ms (the old code: up to 2 s)", worst_asleep / 1000.0);
  printf("%s\n", fails ? "FAILED" : "bus gate: ok"); return fails ? 1 : 0;
}
