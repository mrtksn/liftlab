/* The simulator's flight controller: the runtime (rt_core.c, docs/fc-runtime.md) the ESP32 runs the flight program on,
 * built to WebAssembly by fc/build_wasm.sh. js/boards.js makes one per simulated drone; js/software.js steps it. */
#include "rt_core.h"
#include <stddef.h>

#define IMG_CAP (64u << 10)
static uint8_t img[IMG_CAP]; static float fr[1024]; static char txt[512];
#define EXPORT(n) __attribute__((export_name(n)))
EXPORT("img_ptr") uint8_t *img_ptr(void) { return img; }
EXPORT("img_cap") uint32_t img_cap(void) { return IMG_CAP; }
EXPORT("fr_ptr") float *fr_ptr(void) { return fr; }
EXPORT("txt_ptr") char *txt_ptr(void) { return txt; }
/* This board runs the design's program as the ESP32 does,
 * the same C, with the largest size an ESP32 takes (fc/esp32/main/flight.c's RT_SIZES[0]; js/rt-program.js checks a
 * program against the drone's own when it's sent). Each loop the page writes the sensors in
 * rtio and calls rt_tick: rtio in t gyro[3] acc[3] imu_ok | have_mag mag[3] | have_baro baro baro_new | have_range
 * range | vbatt dt | have_flow stamp rate[2] gyro[3] offset[3] range quality | n_dev, out (from RTIO_OUT) the outputs as sent,
 * and (from RTIO_DEV) s.dev's n_dev floats in
 * [µs, or duty]. The program's image goes in img (rt_load; its words in txt); knobs in fr (rt_knobs); the telemetry,
 * the log lines and traces as the ESP32 sends them (rt_tel into fr, rt_logs into rt_buf, rt_trace into rt_buf). */
#define RT_SIM_ARENA 2048
#define RT_SIM_CODE 7168
#define RTIO_OUT 40
#define RTIO_DEV (RTIO_OUT + RT_OUT_MAX)   /* s.dev's floats (rtio[31]: how many), after the outputs */
static rt_core RTC; static float rt_ar[2][RT_SIM_ARENA]; static int32_t rt_co[2][RT_SIM_CODE];
static float rtio[RTIO_DEV + RT_DEV_MAX]; static uint8_t rt_buf[RT_TRACE_CAP]; static uint32_t rt_seq;
EXPORT("rtio_ptr") float *rtio_ptr(void) { return rtio; }
EXPORT("rt_buf_ptr") uint8_t *rt_buf_ptr(void) { return rt_buf; }
EXPORT("rt_why_ptr") char *rt_why_ptr(void) { return RTC.why; }
EXPORT("rt_why_n") int rt_why_n(void) { return (int)RTC.why_n; }
/* n outputs, each its safe value, lowest and highest in fr (3 a channel); the link watch [s]; the loop's period [s] */
/* The devices' bus: the page's simulated chips (js/sensor-models.js simChipXfer): addr, reg (−1: none), the bytes to send, where
 * the read's go. 0 when the chip answered. */
__attribute__((import_module("env"), import_name("i2c_xfer"))) int i2c_xfer(int addr, int reg, const uint8_t *wr, int nw, uint8_t *rd, int nr);
static int sim_bus(void *ctx, int addr, int reg, const uint8_t *wr, int nw, uint8_t *rd, int nr) { (void)ctx; return i2c_xfer(addr, reg, wr, nw, rd, nr); }
EXPORT("rt_setup") int rt_setup(int n_out, float hb, float period) {
  float *ar[2] = { rt_ar[0], rt_ar[1] }; int32_t *co[2] = { rt_co[0], rt_co[1] };
  rt_init(&RTC, ar, RT_SIM_ARENA, co, RT_SIM_CODE);
  RTC.bus = sim_bus;
  if (n_out < 0) n_out = 0; if (n_out > RT_OUT_MAX) n_out = RT_OUT_MAX;
  RTC.n_out = n_out;
  for (int i = 0; i < n_out; i++) { RTC.safe[i] = fr[3 * i]; RTC.lo[i] = fr[3 * i + 1]; RTC.hi[i] = fr[3 * i + 2]; RTC.out[i] = RTC.safe[i]; }
  RTC.hb_s = hb; RTC.period_s = period > 0 ? period : 0.001f;
  return 0;
}
EXPORT("rt_load") int rt_load_(uint32_t len) { return rt_load(&RTC, img, len, txt, (int)sizeof txt); }
EXPORT("rt_knobs") void rt_knobs_(int n, double now) { rt_knobs(&RTC, ++rt_seq, fr, n, now); }
EXPORT("rt_ctl") void rt_ctl_(int cmd_, int arg) { rt_ctl(&RTC, cmd_, arg); }
EXPORT("rt_tick") void rt_tick(void) {
  const float *v = rtio; rt_sensors S = { 0 };
  S.t = v[0]; for (int i = 0; i < 3; i++) { S.gyro[i] = v[1 + i]; S.acc[i] = v[4 + i]; S.mag[i] = v[9 + i]; }
  S.imu_ok = v[7] > 0.5f; S.have_mag = v[8] > 0.5f;
  S.have_baro = v[12] > 0.5f; S.baro = v[13]; S.baro_new = v[14] > 0.5f;
  S.have_range = v[15] > 0.5f; S.range = v[16]; S.vbatt = v[17];
  S.have_flow = v[19] > 0.5f;
  if (S.have_flow) {
    S.flow.stamp = v[20]; S.flow.rate[0] = v[21]; S.flow.rate[1] = v[22];
    for (int i = 0; i < 3; i++) { S.flow.gyro[i] = v[23 + i]; S.flow.offset[i] = v[26 + i]; }
    S.flow.range = v[29]; S.flow.quality = v[30];
  }
  S.n_dev = (int)v[31]; if (S.n_dev < 0) S.n_dev = 0; if (S.n_dev > RT_DEV_MAX) S.n_dev = RT_DEV_MAX;
  for (int i = 0; i < S.n_dev; i++) S.dev[i] = v[RTIO_DEV + i];
  rt_step(&RTC, &S, v[18]);
  rt_took(&RTC, 0);
  for (int i = 0; i < RTC.n_out; i++) rtio[RTIO_OUT + i] = RTC.out[i];
}
EXPORT("rt_tel") int rt_tel_(void) { return rt_tel(&RTC, fr); }
EXPORT("rt_logs") int rt_logs_(void) { return (int)rt_log_take(&RTC, rt_buf, sizeof rt_buf); }
EXPORT("rt_trace") int rt_trace_(void) {
  const uint8_t *p; uint32_t n = rt_trace_take(&RTC, &p); if (!n) return 0;
  for (uint32_t i = 0; i < n; i++) rt_buf[i] = p[i];
  rt_trace_done(&RTC); return (int)n;
}

/* The few C library functions the code uses (there is no C library in this build). */
void *memcpy(void *d, const void *s, size_t n) { uint8_t *a = d; const uint8_t *b = s; while (n--) *a++ = *b++; return d; }
void *memmove(void *d, const void *s, size_t n) {
  uint8_t *a = d; const uint8_t *b = s;
  if (a < b) while (n--) *a++ = *b++; else { a += n; b += n; while (n--) *--a = *--b; }
  return d;
}
void *memset(void *d, int c, size_t n) { uint8_t *a = d; while (n--) *a++ = (uint8_t)c; return d; }
size_t strlen(const char *s) { size_t n = 0; while (s[n]) n++; return n; }
int strncmp(const char *a, const char *b, size_t n) { for (; n; n--, a++, b++) { if (*a != *b) return (unsigned char)*a - (unsigned char)*b; if (!*a) return 0; } return 0; }
