/* The runtime on the ESP32 (mode=runtime; docs/fc-runtime.md): the sensors, the program's tick (fc/rt_core.c) and the
 * outputs, and nothing about flying. Part of flight.c (included at its end, for its sensor task, its link's framing
 * and its events); app_main starts it instead of the flight firmware.
 *
 * Core 1: rt_task, woken by the sensor task with each IMU sample (the loop's rate, rate=): s from the newest readings,
 *   rt_step, the outputs as raw pulses (hw_outputs_raw), the telemetry box.
 * Core 0: the sensor task (flight.c's, unchanged), and rt_link_task: programs (RN_LINK_PROGRAM: rt_load), the IDE's
 *   knobs and commands (RN_LINK_RT_IN, RN_LINK_RT_CTL, passed to the loop), settings and status, and out: RT_TEL,
 *   RT_LOG, RT_TRACE and the events. */
#include "rt_core.h"

/* Sized for an ESP32-S3 whose heap is about 156 KB at start (its boot log says so): ~100 KB in all (the core 49 KB,
 * two program slots, a program's image as it comes), the rest for the tasks and the UARTs. js/rt-program.js
 * RT_ARENA_MAX, RT_CODE_MAX and RT_IMG_MAX check a program against these. (The starter: 76 floats, 142 words.) */
#define RT_ARENA_CAP 1024       /* [floats] a program's memory, inputs and working space */
#define RT_CODE_CAP 3072        /* [words] a program's steps (position hold on flow: ~2030) */
#define RT_IMG_CAP (16 * 1024)  /* [bytes] the largest program image */
#define RT_HEAP_SPARE 28000     /* [bytes] left for the three tasks' stacks and the rest, or it doesn't start */
static char rt_fail[160];       /* why the runtime didn't start (then the flight firmware runs, and says so) */
static rt_core *RT;
static portMUX_TYPE rt_mux = portMUX_INITIALIZER_UNLOCKED;
static float rt_knob_box[RT_KNOB_MAX]; static int rt_knob_n; static uint32_t rt_knob_seq; static volatile int rt_knob_new;
static int rt_ctl_q[8][2]; static volatile int rt_ctl_n;
static float rt_tel_box[RT_TEL_MAX]; static volatile int rt_tel_n;
static volatile int rt_out_failed;
static rt_flow_frame rt_flow_box;
static uint32_t rt_flow_seq;
static rt_flow_history rt_gyro_history;

static void rt_task(void *arg) {
  const float dt0 = 1.0f / HW.rate_hz;
  const int tel_hz = HW.link_baud >= 921600 ? 200 : HW.link_baud >= 460800 ? 100 : 50;
  int64_t last_us = esp_timer_get_time(), t_start = last_us; uint32_t last_seq = 0, why_n = RT->why_n; int tel_k = 0;
  uint32_t last_flow_seq = 0;
  rt_flow_sample flow = {0};
  float range_stamp = 0;
  int have_flow = 0;
  float alt = 0; int have_alt = 0;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));      /* the sensor task wakes us with a fresh sample */
    const int64_t t0 = esp_timer_get_time();
    fc_imu m; int64_t us, rng_us; uint32_t seq; int nb, ok; float a, rng;
    portENTER_CRITICAL(&imu_mux); m = imu_now; us = imu_us; seq = imu_seq; ok = imu_ok; nb = baro_new; baro_new = 0; a = baro_alt; rng = tof_range; rng_us = tof_us; portEXIT_CRITICAL(&imu_mux);
    const int fresh = seq != last_seq;
    if (!fresh) us = t0;
    float dt = (float)(us - last_us) * 1e-6f; last_us = us; last_seq = seq;
    dt = dt < 0.5f * dt0 ? 0.5f * dt0 : dt > 3 * dt0 ? 3 * dt0 : dt;
    if (nb) { alt = a; have_alt = 1; }
    rt_sensors S; memset(&S, 0, sizeof S);
    S.t = (float)((us - t_start) * 1e-6);
    memcpy(S.gyro, m.gyro, sizeof S.gyro); memcpy(S.acc, m.acc, sizeof S.acc); S.imu_ok = fresh && ok;
    S.have_mag = m.have_mag; memcpy(S.mag, m.mag, sizeof S.mag);
    S.have_baro = have_alt; S.baro = alt; S.baro_new = nb;
    if (HW.tof_addr && rng_us && t0 - rng_us < 300000 && rng != 0) { S.have_range = 1; S.range = rng; }
    S.vbatt = vbatt;
    if (S.imu_ok) rt_flow_gyro(&rt_gyro_history, S.t, S.gyro);
    rt_flow_frame frame;
    portENTER_CRITICAL(&rt_mux);
    uint32_t flow_seq = rt_flow_seq;
    if (flow_seq != last_flow_seq) frame = rt_flow_box;
    portEXIT_CRITICAL(&rt_mux);
    if (flow_seq != last_flow_seq) {
      last_flow_seq = flow_seq;
      have_flow = rt_flow_sample_at(&rt_gyro_history, &frame, S.t, &flow);
      range_stamp = frame.range_stamp;
    }
    if (have_flow && S.t - flow.stamp < RT_FLOW_MAX_AGE && S.t - range_stamp < 0.30f) {
      S.have_flow = 1; S.flow = flow;
    }
    /* the IDE's knobs and commands */
    if (rt_knob_new) {
      float k[RT_KNOB_MAX]; int n; uint32_t sq;
      portENTER_CRITICAL(&rt_mux); n = rt_knob_n; sq = rt_knob_seq; memcpy(k, rt_knob_box, sizeof k); rt_knob_new = 0; portEXIT_CRITICAL(&rt_mux);
      rt_knobs(RT, sq, k, n, S.t);
    }
    if (rt_ctl_n) {
      int q[8][2], n;
      portENTER_CRITICAL(&rt_mux); n = rt_ctl_n; memcpy(q, rt_ctl_q, sizeof q); rt_ctl_n = 0; portEXIT_CRITICAL(&rt_mux);
      for (int i = 0; i < n; i++) rt_ctl(RT, q[i][0], q[i][1]);
    }
    rt_step(RT, &S, dt);
    if (hw_outputs_raw(RT->out, RT->n_out) && !rt_out_failed) { rt_out_failed = 1; post("the outputs stopped after an error (check the wiring; a reboot starts them again)"); }
    if (RT->why_n != why_n) { why_n = RT->why_n; post(RT->why); }
    tel_k += tel_hz;
    if (tel_k >= HW.rate_hz) {
      tel_k -= HW.rate_hz;
      float t[RT_TEL_MAX]; const int n = rt_tel(RT, t);
      portENTER_CRITICAL(&rt_mux); memcpy(rt_tel_box, t, (size_t)n * 4); rt_tel_n = n; portEXIT_CRITICAL(&rt_mux);
    }
    const int64_t took = esp_timer_get_time() - t0;
    loop_us = took; if (took > loop_max) loop_max = took; if (took > 1000000 / HW.rate_hz) loop_late++;
    rt_took(RT, (float)took * 1e-6f);
  }
}

static uint8_t *rt_fr;                                 /* a frame being sent (the largest: a trace) */
static void rt_send(uint8_t type, const void *p, uint32_t n) {
  const uint32_t k = rn_link_frame(rt_fr, RT_TRACE_CAP + 64, type, p, n);
  if (!k) return;
  uart_write_bytes(link2 ? (uart_port_t)LB_LINK_UART : LINK, rt_fr, k);
  if (link2) uart_write_bytes(LINK, rt_fr, k);
}
static void rt_status(void) {
  char s[400];
  snprintf(s, sizeof s, "runtime: %s; %s; %s; step %lu, tick %ld steps, loop %lld us (over time %d); outputs %d; free heap %u",
           RT->panic ? "PANIC" : "running", RT->act < 0 ? "no program" : RT->stopped ? "the program stopped" : "a program runs", RT->why,
           (unsigned long)RT->step, (long)RT->steps, (long long)loop_us, loop_late, RT->n_out, (unsigned)esp_get_free_heap_size());
  report(s);
}
static void rt_setting(const char *line) {
  char s[800];
  if (!strcmp(line, "version")) { snprintf(s, sizeof s, "firmware %s %s runtime", esp_app_get_description()->version, CONFIG_IDF_TARGET); report(s); return; }
  if (!strcmp(line, "show")) {
    hw_describe(&HW, s, sizeof s); report(s);
    snprintf(s, sizeof s, "sensor profiles: imu=%d,%u baro=%d,%u mag=%d,%u", HW.imu_driver, HW.imu_addr, HW.baro_driver, HW.baro_addr, HW.mag_driver, HW.mag_addr); report(s);
    if (memcmp(&HW, &HW_next, sizeof HW)) { strcpy(s, "after a reboot: "); hw_describe(&HW_next, s + 16, sizeof s - 16); report(s); }
    snprintf(s, sizeof s, "IMU: %s; barometer: %s; compass: %s; the runtime (mode=runtime): %d outputs, rate %d Hz", SENS.imu ? SENS.imu_name : "none", SENS.baro ? SENS.baro_name : "none", SENS.mag ? SENS.mag_name : "none", RT->n_out, HW.rate_hz); report(s);
    rt_status(); return;
  }
  if (!strcmp(line, "scan")) { if (!RT->panic) { report("scan holds the I2C bus: panic first"); return; } hw_i2c_scan(s, sizeof s); report(s); return; }
  if (!strcmp(line, "save")) { report(hw_save(&HW_next) ? "couldn't save the settings" : "saved; reboot to use them"); return; }
  if (!strcmp(line, "reboot")) { report("rebooting"); vTaskDelay(pdMS_TO_TICKS(100)); hw_outputs_safe(); esp_restart(); }
  if (!strcmp(line, "defaults")) { hw_defaults(&HW_next); HW_next.rt_mode = 1; report("the defaults (still mode=runtime): no motors or servos wired; save and reboot to use them"); return; }
  char err[96];
  if (hw_set(&HW_next, line, err, sizeof err)) { report(err); return; }
  snprintf(s, sizeof s, "set %s (save, then reboot, to use it)", line); report(s);
}
static uint32_t rt_frame_limit(uint8_t type) {
  switch (type) {
    case RN_LINK_PROGRAM: return RT_IMG_CAP; case RN_LINK_STATUS: return 0; case RN_LINK_SETTING: return 127;
    case RN_LINK_RT_FLOW: return sizeof(rt_flow_frame);
    case RN_LINK_RT_IN: return 4 + 4 * RT_KNOB_MAX; case RN_LINK_RT_CTL: return 8;
    case RN_LINK_CMD: return 48; case RN_LINK_WANT: return 4;   /* (the Pi's flight frames: taken and dropped) */
  }
  return 0;
}
static void rt_frame(int type, const uint8_t *p, uint32_t len, int usb) {
  if (type == RN_LINK_PROGRAM) {
    if (usb) { say("programs come by the Pi's UART (link_uart), not the USB port"); return; }
    char why[128]; rt_load(RT, p, len, why, sizeof why); say(why);
  } else if (type == RN_LINK_STATUS) rt_status();
  else if (type == RN_LINK_SETTING) { char line[128]; uint32_t k = len < sizeof line - 1 ? len : sizeof line - 1; memcpy(line, p, k); line[k] = 0; rt_setting(line); }
  else if (type == RN_LINK_RT_IN && len >= 4 && len % 4 == 0) {
    uint32_t seq; memcpy(&seq, p, 4); const int n = (int)(len - 4) / 4;
    portENTER_CRITICAL(&rt_mux); memcpy(rt_knob_box, p + 4, (size_t)n * 4); rt_knob_n = n; rt_knob_seq = seq; rt_knob_new = 1; portEXIT_CRITICAL(&rt_mux);
  } else if (!usb && type == RN_LINK_RT_FLOW && len == sizeof(rt_flow_frame)) {
    portENTER_CRITICAL(&rt_mux); memcpy(&rt_flow_box, p, len); rt_flow_seq++; portEXIT_CRITICAL(&rt_mux);
  } else if (type == RN_LINK_RT_CTL && len >= 4) {
    uint32_t c[2] = { 0, 0 }; memcpy(c, p, len >= 8 ? 8 : 4);
    portENTER_CRITICAL(&rt_mux); if (rt_ctl_n < 8) { rt_ctl_q[rt_ctl_n][0] = (int)c[0]; rt_ctl_q[rt_ctl_n][1] = (int)c[1]; rt_ctl_n++; } portEXIT_CRITICAL(&rt_mux);
  } else if (type < 0) say("dropped a damaged or oversized frame");
}
static void rt_link_task(void *arg) {
  static rn_link L; rn_link_init(&L, img_buf, RT_IMG_CAP); L.limit = rt_frame_limit;
  const uart_port_t MAIN = link2 ? (uart_port_t)LB_LINK_UART : LINK;
  static rn_link L3; uint8_t *l3buf = link2 ? malloc(512) : 0; if (l3buf) { rn_link_init(&L3, l3buf, 512); L3.limit = rt_frame_limit; }
  static uint8_t rx[256], rx3[128], logs[1024];
  int64_t last_rx = 0, last_rx3 = 0, next_b = 0;
  for (;;) {
    { char ev[80]; while (take_event(ev)) say(ev); }
    const int n = uart_read_bytes(MAIN, rx, sizeof rx, pdMS_TO_TICKS(2));
    int64_t now = esp_timer_get_time();
    if (n > 0) last_rx = now;
    if (L.state != 0 && now - last_rx > 50000) { rn_link_reset(&L); say("dropped a frame that stopped halfway"); }
    for (int i = 0; i < n; i++) { const int type = rn_link_feed(&L, rx[i]); if (type) rt_frame(type, L.buf, L.len, 0); }
    if (l3buf) {
      const int n3 = uart_read_bytes(LINK, rx3, sizeof rx3, 0);
      if (n3 > 0) last_rx3 = now;
      if (L3.state != 0 && now - last_rx3 > 50000) rn_link_reset(&L3);
      for (int i = 0; i < n3; i++) { const int type = rn_link_feed(&L3, rx3[i]); if (type) rt_frame(type, L3.buf, L3.len, 1); }
    }
    now = esp_timer_get_time();
    if (now >= next_b) { next_b = now + 50000; vbatt = HW.batt_pin >= 0 ? hw_battery_read() : pmon_volts(1); }
    if (rt_tel_n) {
      float t[RT_TEL_MAX]; int k;
      portENTER_CRITICAL(&rt_mux); k = rt_tel_n; memcpy(t, rt_tel_box, (size_t)k * 4); rt_tel_n = 0; portEXIT_CRITICAL(&rt_mux);
      rt_send(RN_LINK_RT_TEL, t, (uint32_t)k * 4);
    }
    const uint32_t lb = rt_log_take(RT, logs, sizeof logs);
    if (lb) rt_send(RN_LINK_RT_LOG, logs, lb);
    const uint8_t *tp; const uint32_t tb = rt_trace_take(RT, &tp);
    if (tb) { rt_send(RN_LINK_RT_TRACE, tp, tb); rt_trace_done(RT); }
  }
}

/* app_main's runtime: no flight program, no airframe, no pilot's radio. 0 if it started; else −1 with why in rt_fail,
 * everything it took given back, and app_main goes on with the flight firmware (which posts rt_fail to the Pi). */
static int rt_main(void) {
  const unsigned heap0 = (unsigned)esp_get_free_heap_size(), big0 = (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  RT = calloc(1, sizeof *RT);
  float *a0 = heap_caps_malloc(RT_ARENA_CAP * 4, MALLOC_CAP_8BIT), *a1 = heap_caps_malloc(RT_ARENA_CAP * 4, MALLOC_CAP_8BIT);
  int32_t *c[2] = { heap_caps_malloc(RT_CODE_CAP * 4, MALLOC_CAP_8BIT | MALLOC_CAP_32BIT), heap_caps_malloc(RT_CODE_CAP * 4, MALLOC_CAP_8BIT | MALLOC_CAP_32BIT) };
  img_buf = heap_caps_malloc(RT_IMG_CAP, MALLOC_CAP_8BIT);
  rt_fr = heap_caps_malloc(RT_TRACE_CAP + 64, MALLOC_CAP_8BIT);
  const unsigned left = (unsigned)esp_get_free_heap_size();
  if (!RT || !a0 || !a1 || !c[0] || !c[1] || !img_buf || !rt_fr || left < RT_HEAP_SPARE) {
    snprintf(rt_fail, sizeof rt_fail, "the runtime (mode=runtime) didn't start: no memory (%u bytes free, %u in one piece, it needs about %u): the flight firmware runs instead",
             heap0, big0, (unsigned)(sizeof *RT + 2 * (RT_ARENA_CAP + RT_CODE_CAP) * 4 + RT_IMG_CAP + RT_TRACE_CAP + RT_HEAP_SPARE));
    printf("%s\n", rt_fail);
    free(RT); free(a0); free(a1); free(c[0]); free(c[1]); free(img_buf); free(rt_fr); RT = 0; img_buf = 0; rt_fr = 0;
    return -1;
  }
  float *arenas[2] = { a0, a1 };
  rt_init(RT, arenas, RT_ARENA_CAP, c, RT_CODE_CAP);
  RT->n_out = hw_outputs_raw_info(RT->safe, RT->lo, RT->hi, RT_OUT_MAX);
  RT->hb_s = HW.rt_hb_ms / 1000.0f; RT->period_s = 1.0f / HW.rate_hz;
  hw_outputs_raw(RT->safe, RT->n_out);
  printf("the runtime (mode=runtime): %d outputs at their safe pulses, panicked until the IDE clears it; loop %d Hz; link watch %.2f s; free heap %u bytes\n",
         RT->n_out, HW.rate_hz, (double)RT->hb_s, (unsigned)esp_get_free_heap_size());
  link_uart_setup();
  /* the link first: whatever happens next, the Pi hears it */
  if (xTaskCreatePinnedToCore(rt_link_task, "link", 6144, NULL, 5, &link_h, 0) != pdPASS) printf("no memory for the link task\n");
  if (xTaskCreatePinnedToCore(rt_task, "runtime", 6144, NULL, configMAX_PRIORITIES - 1, &flight_h, LB_FLIGHT_CPU) != pdPASS) { post("the runtime has no memory for its loop: every output stays at its safe pulse"); return 0; }
  if (xTaskCreatePinnedToCore(sensor_task, "sensors", 4096, NULL, configMAX_PRIORITIES - 2, &sensor_h, 0) != pdPASS) post("the runtime has no memory for the sensor task: no sensor readings");
  { char s[120]; snprintf(s, sizeof s, "the runtime started: %d outputs, loop %d Hz, %u bytes free", RT->n_out, HW.rate_hz, (unsigned)esp_get_free_heap_size()); post(s); }
  return 0;
}
