/*
 * LiftLab's flight controller firmware for the ESP32: the runtime (docs/fc-runtime.md). It reads the sensors, runs the
 * program's tick (fc/rt_core.c, the same C the simulator runs) and sends its outputs as raw pulses; it knows nothing
 * about flying. Arming, control, everything else is the program's, sent from the FC IDE through the Pi.
 *
 * Core 1: rt_task, woken by the sensor task with each IMU sample (the loop's rate, rate=): s from the newest readings,
 *   rt_step, the outputs (hw_outputs_raw), the telemetry box.
 * Core 0: the sensor task (the IMU at the loop's rate, the barometer, the compass, the rangefinder and the power monitor),
 *   and the link task: programs (RN_LINK_PROGRAM: rt_load), the IDE's knobs and commands (RN_LINK_RT_IN, RN_LINK_RT_CTL),
 *   the camera's flow from the Pi (RN_LINK_RT_FLOW), settings and status; out: RT_TEL, RT_LOG, RT_TRACE and the events.
 *   The Pi is on the USB port's UART (921600 baud by default: baud=), or on pins of its own (link_uart=TX,RX, a second
 *   UART, LB_LINK_UART): then programs come that way, and the USB port stays the console.
 *   On the S3 and C3 the chip's own USB port (USB Serial/JTAG) takes settings too, as the USB port's UART does.
 *
 * Safety as the firmware sees it:
 *   - from power-on every output is at its safe value: an ESC at its stop pulse (esc_us's third value, else its
 *     minimum), a MOSFET at zero duty, a servo centred; a fresh board drives no pin at all until the wiring (motors=,
 *     servos=) is set, saved and rebooted;
 *   - the runtime starts panicked (outputs at their safe values) until the IDE clears it; it panics again when the
 *     IDE's knobs stop coming (rt_hb=, 0.5 s by default), when the program asks, fails or runs too long (rt_core.h).
 * Take the props off for anything but flying.
 *
 * Text commands (RN_LINK_SETTING, over the link or the USB console): "version" says the build (firmware COMMIT CHIP
 * flight, as firmware/manifest.json records it); "show" the settings and the sensors; "scan" every address on the
 * sensors' I2C bus (while panicked); "accel" a fresh acceleration sample in sensor axes; "imucal" one still pose for the
 * IMU's calibration (a second's average as the chip reads it: LiftLab's Tune does the rest); "power" what the power
 * monitor (pmon=) reads on each channel; "sleep" a light sleep until something comes on the link (below: nap);
 * "key=value" a setting, then "save" and "reboot"; "defaults".
 * The flight firmware's own settings (radio=, level=, vref=, mode=, …) are gone with it: the board says so and takes
 * them as done (hw_retired), so an older page's wiring still installs.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "esp_partition.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "driver/gpio.h"
#include "esp_sleep.h"
#include "soc/uart_pins.h"
#include "soc/soc_caps.h"
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "driver/usb_serial_jtag.h"
#endif
#include "rn_link.h"
#include "rt_core.h"
#include "drv_core.h"
#include "hw.h"
#include "esp_board.h"
#include "accel_readout.h"
#include "gyro_zero.h"
#include "bus_gate.h"

/* How big a program the runtime takes (docs/fc-runtime.md, "How big a program can be"): at start it takes the largest
 * of these its heap allows with RT_SPARE left over (and room for a copy of an image, kept for the next start), and says
 * which ("runtime size: …", rt_status), so the pages check a program against this board (js/rt-program.js RT_SIZES,
 * rtTooBig). The running program (its steps and memory, both slots) is in internal RAM, where every loop reads it in
 * the same few cycles; an image as it comes, its copy for the flash and a trace frame are read only by the link task,
 * and go to PSRAM if the build has it on and the module has some (cold_alloc). Without Wi-Fi or Bluetooth an S3 has
 * ~300–350 KB free at start (its boot log's "memory:" line), a classic ESP32 less and in pieces: the first size takes
 * ~165 KB, the last ~100 KB.
 * An image is ~5 bytes a word of steps (the constants and the self-test with it); 40 KB is what the Pi passes on
 * (runner/pi/lab_tap.h LAB_IMG_MAX). */
typedef struct { uint32_t arena, code, img; } rt_size;   /* [floats] memory, [words] steps, [bytes] the largest image */
static const rt_size RT_SIZES[] = { { 2048, 7168, 40 * 1024 }, { 1536, 5120, 28 * 1024 }, { 1024, 3072, 16 * 1024 } };
#define RT_NSIZES (int)(sizeof RT_SIZES / sizeof RT_SIZES[0])
#define RT_SPARE (64 * 1024)    /* [bytes] internal heap left for what starts later: the UARTs' buffers, the tasks' stacks */
static rt_size LIM;              /* the size this board took */
static int psram;                /* PSRAM in the heap (the build has it on and the module has some) */
#define LINK UART_NUM_0
static int link2;          /* the Pi on its own UART (link_uart=): LB_LINK_UART */

static hw_config HW, HW_next;            /* the wiring in use, and as it will be after a reboot */
static hw_sensors SENS;
static TaskHandle_t rt_h, sensor_h, link_h;
static rt_core *RT;
static void keep_later(const uint8_t *img, uint32_t len, uint32_t id); static void keep_forget(void);   /* (the kept program: below) */

/* ── events: from either core to the link task ── */
#define NEV 16
static char ev_text[NEV][80]; static volatile uint32_t ev_w, ev_r;
static portMUX_TYPE ev_mux = portMUX_INITIALIZER_UNLOCKED;
static void post(const char *s) {
  portENTER_CRITICAL(&ev_mux);
  uint32_t i = ev_w % NEV; size_t n = strlen(s); if (n > 79) n = 79; memcpy(ev_text[i], s, n); ev_text[i][n] = 0; ev_w++;
  portEXIT_CRITICAL(&ev_mux);
}
static int take_event(char *out) {   /* the oldest event, copied under the lock; 0 if none */
  int got = 0; portENTER_CRITICAL(&ev_mux);
  if (ev_w - ev_r > NEV) ev_r = ev_w - NEV;                  /* overrun: skip what was overwritten */
  if (ev_r != ev_w) { memcpy(out, ev_text[ev_r % NEV], 80); ev_r++; got = 1; }
  portEXIT_CRITICAL(&ev_mux); return got;
}

/* ── sensor task → runtime loop (under imu_mux) ── */
static hw_imu imu_now; static int64_t imu_us; static uint32_t imu_seq; static int imu_ok; static float baro_alt; static int baro_new;
static float tof_range; static int64_t tof_us;   /* the rangefinder's last completed poll */
/* the power monitor (pmon=): each channel's volts, amps and the charge used since power-up [mAh]; when last read */
static float pm_v[3], pm_a[3], pm_mah[3]; static int64_t pm_us;
static portMUX_TYPE imu_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile float vbatt;   /* the motors' pack (battery=, else the power monitor's channel for it): 0 not wired */
/* The power monitor's latest, if it's fresh (read in the last half second): 1, else 0 (zeros). */
static int pmon_get(float v[3], float a[3], float mah[3]) {
  int64_t at; portENTER_CRITICAL(&imu_mux); at = pm_us; for (int k = 0; k < 3; k++) { v[k] = pm_v[k]; a[k] = pm_a[k]; mah[k] = pm_mah[k]; } portEXIT_CRITICAL(&imu_mux);
  if (at && esp_timer_get_time() - at < 500000) return 1;
  for (int k = 0; k < 3; k++) { v[k] = 0; a[k] = 0; }
  return 0;
}
/* The voltage of the channel that watches the motors' pack (pmon_use 1), 0 if none or not read. */
static float pmon_volts(void) {
  if (!HW.pmon_chip) return 0;
  float v[3], a[3], m[3]; pmon_get(v, a, m);
  for (int k = 0; k < 3; k++) if (HW.pmon_use[k] == 1) return v[k];
  return 0;
}
/* The accelerometer's reading lying still (acc, its average) is 1 g: its gain is set so (acc follows). Only for a
 * reading within 25% of 1 g (more is a wrong range or a moving drone: said, and left as it is). The message in t. */
static void acc_one_g(float acc[3], char *t, int n) {
  const float g0 = 9.80665f, a = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (!(a > 0.75f * g0 && a < 1.25f * g0)) { snprintf(t, n, "accelerometer: %.2f g lying still, not near 1 g (range wrong?): gain kept %.3f", (double)(a / g0), (double)hw_acc_gain()); return; }
  const float k = g0 / a; hw_acc_calibrate(k); for (int i = 0; i < 3; i++) acc[i] *= k;
  snprintf(t, n, "accelerometer: %.3f g lying still; gain now %.3f, so it reads 1 g", (double)(a / g0), (double)hw_acc_gain());
}
/* The gyro's offset: averaged over a second while the drone stands still (skipped if it's moving, or turning steadily:
 * gyro_zero.h). 1 if measured. (post takes 79 bytes.) */
static int gyro_offset(void) {
  for (int tries = 0; tries < 5; tries++) {
    double s[3] = { 0 }, s2[3] = { 0 }, sa[3] = { 0 }; int n = 0; hw_imu m;
    for (int k = 0; k < 500; k++) {
      if (!hw_imu_read(&m)) { float a[3], w[3]; hw_imu_uncal(&m, a, w); for (int i = 0; i < 3; i++) { s[i] += w[i]; s2[i] += (double)w[i] * w[i]; sa[i] += m.acc[i]; } n++; }
      vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (n < 400) { post("gyro offset not measured: the IMU missed readings"); return 0; }
    double var = 0; float b[3]; for (int i = 0; i < 3; i++) { b[i] = (float)(s[i] / n); var += s2[i] / n - (double)b[i] * b[i]; }
    const int is = gyro_zero_judge(b, var, HW.gyro_bias);
    char t[120];
    if (is == GYRO_ZERO_OK) {
      hw_gyro_calibrate(b); snprintf(t, sizeof t, "gyro offset measured: %.2f %.2f %.2f °/s", b[0] * 57.3, b[1] * 57.3, b[2] * 57.3); post(t);
      float acc[3]; for (int i = 0; i < 3; i++) acc[i] = (float)(sa[i] / n);
      if (!hw_acc_calibrated()) { acc_one_g(acc, t, sizeof t); post(t); }   /* (calibrated: its own numbers) */
      return 1;
    }
    if (is == GYRO_ZERO_TURNING) {
      snprintf(t, sizeof t, "gyro %.1f %.1f %.1f °/s off its calibration: turning? %s", (b[0] - HW.gyro_bias[0]) * 57.3, (b[1] - HW.gyro_bias[1]) * 57.3, (b[2] - HW.gyro_bias[2]) * 57.3, tries < 4 ? "measuring again" : "not taken"); post(t);
      if (tries == 4) post("(if it stood still: calibrate the IMU again in LiftLab)");
    } else post(tries < 4 ? "the drone is moving: measuring the gyro offset again" : "the drone kept moving: no measured gyro offset");
  }
  return 0;
}
/* Not measured (it was moving): the gyro's offset from the calibration (gyro_bias=), if it has one. */
static void gyro_offset_saved(void) {
  if (!gyro_zero_saved(HW.gyro_bias)) return;
  hw_gyro_calibrate(HW.gyro_bias); post("gyro offset: the calibrated one (gyro_bias=)");
}
static volatile int imu_recoveries;   /* times the IMU came back (the status line says) */
/* Light sleep (nap, in the link task): the other two tasks stop where nothing is half done, and go on after it. */
static volatile int nap_on, nap_sensor, nap_rt;
static volatile int pm_gap;      /* the power monitor's next set comes after a sleep: its charge counts over the gap */
/* ── the drivers in code (drv_core.h): they come with the program and run here, in the sensor task, in memory of their
 * own. The link task loads a program's drivers into the set the sensor task isn't running (drv_prepare, then drv_publish once the program loaded), and the sensor
 * task takes it at its next sample. The same drivers again: they run on as they are. */
static drv_set DRV[2]; static uint8_t *drv_img[2]; static float *drv_mem[2];
static volatile int drv_cur = -1;              /* the set the sensor task runs (−1: none) */
static volatile int drv_next = -2;             /* a set waiting for it, −1 none at all, −2 nothing new */
static float drv_dev[RT_DEV_MAX]; static int drv_dev_n;   /* the devices' readings, s.dev's floats (imu_mux) */
static int drv_none_said;
static const char *const DRV_ROLE[] = { "", "IMU", "barometer", "compass", "device" };
static int drv_ready = -3;   /* (the link task) loaded, waiting for its program: a set, −1 none, −2 the same as now, −3 nothing */
/* A program's drivers (n bytes; 0: none), loaded before the program is: drv_publish once it is. 0, or −1 and why. */
static int drv_prepare(const uint8_t *p, uint32_t n, char *why, int whyn) {
  drv_ready = -3;
  for (int w = 0; drv_next != -2 && w < 50; w++) vTaskDelay(pdMS_TO_TICKS(2));
  if (drv_next != -2) { snprintf(why, whyn, "drivers: the sensor task hasn't taken the last ones"); return -1; }
  const int cur = drv_cur;
  if (!n) { drv_ready = cur >= 0 ? -1 : -2; return 0; }
  const uint32_t id = rt_image_id(p, n);
  if (cur >= 0 && DRV[cur].id == id) { drv_ready = -2; return 0; }
  uint32_t asz; if (n < 12) { snprintf(why, whyn, "drivers: not an image"); return -1; }
  memcpy(&asz, p + 8, 4);
  if (n > DRV_IMG_MAX || asz > DRV_ARENA_MAX) { snprintf(why, whyn, "drivers: %lu bytes, %lu numbers of memory: more than the %d and %d they may have", (unsigned long)n, (unsigned long)asz, DRV_IMG_MAX, DRV_ARENA_MAX); return -1; }
  const int s = cur == 0 ? 1 : 0;
  free(drv_img[s]); free(drv_mem[s]); drv_img[s] = NULL; drv_mem[s] = NULL;
  drv_img[s] = heap_caps_malloc((n + 3) & ~3u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);   /* (read by bytes too: its checksum) */
  drv_mem[s] = heap_caps_malloc((asz ? asz : 1) * 4, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!drv_img[s] || !drv_mem[s]) { free(drv_img[s]); free(drv_mem[s]); drv_img[s] = NULL; drv_mem[s] = NULL; snprintf(why, whyn, "drivers: no memory for them"); return -1; }
  memcpy(drv_img[s], p, n);
  if (drv_load(&DRV[s], drv_img[s], n, drv_mem[s], asz, why, whyn)) { free(drv_img[s]); free(drv_mem[s]); drv_img[s] = NULL; drv_mem[s] = NULL; return -1; }
  DRV[s].id = id; drv_ready = s;
  return 0;
}
static void drv_publish(void) { if (drv_ready >= -1) { __sync_synchronize(); drv_next = drv_ready; } drv_ready = -3; }
/* (the sensor task) a staged set: from now on */
static void drv_take(void) {
  const int nx = drv_next; if (nx == -2) return;
  __sync_synchronize();
  drv_cur = nx; drv_next = -2; drv_none_said = 0;
  portENTER_CRITICAL(&imu_mux); memset(drv_dev, 0, sizeof drv_dev); drv_dev_n = nx >= 0 ? DRV[nx].dev_floats : 0; portEXIT_CRITICAL(&imu_mux);
  char t[96];
  if (nx < 0) post("drivers in code: none now");
  else { snprintf(t, sizeof t, "drivers in code: %d, %lu bytes (with the program)", DRV[nx].n, (unsigned long)DRV[nx].len); post(t); }
}
static void drv_said(int role, const char *why) { char t[120]; snprintf(t, sizeof t, "the %s's driver in code failed: %s (it starts again)", DRV_ROLE[role], why); post(t); }
/* hw.c's driver=4: the role's driver, when it's due (hw.h hw_drivers) */
static int drv_read(int role, float *out, int n) {
  const int c = drv_cur, i = c >= 0 ? drv_find(&DRV[c], role, 0) : -1;
  if (i < 0) {
    if (!drv_none_said) { drv_none_said = 1; char t[120]; snprintf(t, sizeof t, "the %s's driver is in code: it comes with the flight program (send one)", DRV_ROLE[role]); post(t); }
    return -2;
  }
  const int64_t now = esp_timer_get_time();
  if (!drv_due(&DRV[c], i, now)) return 0;
  float o[DRV_OUT_MAX]; const char *why;
  const int r = drv_run(&DRV[c], i, now, hw_dev_xfer, NULL, o, &why);
  if (why) drv_said(role, why);
  if (r == 1) memcpy(out, o, (size_t)(n < DRV[c].f[i].size ? n : DRV[c].f[i].size) * sizeof(float));
  return r;
}
static void drv_restart_role(int role) { const int c = drv_cur, i = c >= 0 ? drv_find(&DRV[c], role, 0) : -1; if (i >= 0) drv_restart(&DRV[c], i); }
/* (the sensor task, each sample) the devices' drivers that are due: their readings for s.dev */
static void drv_devices(void) {
  const int c = drv_cur; if (c < 0 || !DRV[c].dev_floats) return;
  const int64_t now = esp_timer_get_time(); int at = 0;
  for (int k = 0; k < DRV_N; k++) {
    const int i = drv_find(&DRV[c], DRV_DEV, k); if (i < 0) break;
    const int sz = DRV[c].f[i].size;
    if (drv_due(&DRV[c], i, now)) {
      float o[DRV_OUT_MAX]; const char *why;
      drv_run(&DRV[c], i, now, hw_dev_xfer, NULL, o, &why);
      if (why) drv_said(DRV_DEV, why);
      if (at + sz <= RT_DEV_MAX) { portENTER_CRITICAL(&imu_mux); memcpy(drv_dev + at, o, (size_t)sz * sizeof(float)); portEXIT_CRITICAL(&imu_mux); }
    }
    at += sz;
  }
}
static void sensor_task(void *arg) {
  int period = 1000 / HW.rate_hz; if (period < 1) period = 1;
  if ((SENS.imu == 1 || SENS.imu == 3) && !gyro_offset()) gyro_offset_saved();
  /* An IMU that stops answering (a voltage dip resets it, motor noise wedges the bus) is set up again: first after
   * 10 ms without a reading, then less and less often, to every 2 s; at once when it answers but sleeps (bus_gate.h).
   * What it found is said the first time and every 30 s while it lasts. */
  imu_watch watch = { 0 }; int64_t said_us = -60000000, said_up = -60000000;
  int code_imu_up = 0;   /* an IMU with its driver in code has read: its gyro offset is measured then (it may come later) */
  TickType_t last = xTaskGetTickCount(); int tb = 0, tm = 0; float mag[3] = { 0 }; int64_t mag_us = -1000000;
  for (;;) {
    /* Late by more than a period: the passes missed are gone. Made up for one after another, they'd leave the link's
     * task (below this one, on this core) no time at all. */
    { const TickType_t t = xTaskGetTickCount(); if (t - last > (TickType_t)period) last = t; }
    vTaskDelayUntil(&last, period);
    if (nap_on) {
      nap_sensor = 1; while (nap_on) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      nap_sensor = 0; last = xTaskGetTickCount(); continue;
    }
    drv_take();
    hw_imu m; memset(&m, 0, sizeof m);
    int64_t us = esp_timer_get_time();
    const int ir = hw_imu_read(&m); int ok = ir == 0;
    if (!ok) memset(&m, 0, sizeof m);          /* a failed read: no gyro this sample */
    if (ok) { if (SENS.imu == 4 && !code_imu_up) { code_imu_up = 1; if (RT && RT->panic && !gyro_offset()) { gyro_offset_saved(); } } imu_watch_due(&watch, us, IMU_READS); }
    else if (ir == HW_NONE) { }                 /* (a driver in code with no reading yet: not a failure) */
    else if (HW.imu_driver >= 0 && imu_watch_due(&watch, us, ir == HW_ASLEEP ? IMU_ASLEEP : IMU_SILENT)) {
      const int was = SENS.imu; char t[80];
      if (hw_imu_recover(&SENS, t, sizeof t) == 0) {
        imu_recoveries++; if (us - said_up > 1000000) { said_up = us; post(t); }   /* (a loose wire: many a second) */
        if (!was && (SENS.imu == 1 || SENS.imu == 3) && RT && RT->panic && !gyro_offset()) gyro_offset_saved();   /* (found only now: its offset, on the ground) */
      } else if (us - said_us > 30000000) { said_us = us; post(t); }
    }
    float a; int nb = 0;
    if (SENS.baro == 2 || SENS.baro == 3 || SENS.baro == 4) nb = hw_baro_read(&a); else if ((tb += period) >= 40) { tb = 0; nb = hw_baro_read(&a); }
    if ((tm += period) >= 10) { tm = 0; if (hw_mag_read(mag)) mag_us = us; }
    m.have_mag = us - mag_us < 100000; memcpy(m.mag, mag, sizeof mag);
    portENTER_CRITICAL(&imu_mux);
    imu_now = m; imu_us = us; imu_seq++; imu_ok = ok; if (nb) { baro_alt = a; baro_new = 1; }
    portEXIT_CRITICAL(&imu_mux);
    if (rt_h) xTaskNotifyGive(rt_h);
    drv_devices();
    if (HW.tof_addr) {
      float range;
      if (hw_tof_poll(esp_timer_get_time(), &range)) {
        const int64_t t = esp_timer_get_time();
        portENTER_CRITICAL(&imu_mux); tof_range = range; tof_us = t; portEXIT_CRITICAL(&imu_mux);
      }
    }
    if (HW.pmon_chip) {                                /* the power monitor: a register a call, a full set every 50 ms */
      float pv[3], pa[3]; const int64_t t = esp_timer_get_time(); const int r = hw_pmon_poll(t, pv, pa);
      if (r == 1) {
        portENTER_CRITICAL(&imu_mux);
        const int64_t dt = pm_us ? t - pm_us : 0;      /* the charge: amps over the time since the last set (not over a gap) */
        for (int k = 0; k < 3; k++) {
          if (dt > 0 && pm_gap) pm_mah[k] += 0.5f * (pm_a[k] + pa[k]) * (float)dt / 3.6e6f;   /* (asleep meanwhile: what it was before and is after) */
          else if (dt > 0 && dt < 1000000) pm_mah[k] += pa[k] * (float)dt / 3.6e6f;
          pm_v[k] = pv[k]; pm_a[k] = pa[k];
        }
        pm_us = t; pm_gap = 0;
        portEXIT_CRITICAL(&imu_mux);
      } else if (r < 0) { portENTER_CRITICAL(&imu_mux); pm_us = 0; portEXIT_CRITICAL(&imu_mux); }
    }
  }
}

/* ── the runtime's loop (core 1) ── */
static volatile int64_t loop_us, loop_max; static volatile int loop_late;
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
  float alt = 0; int have_alt = 0; int dev_mismatch = 0;
  for (;;) {
    /* The sensor task wakes us with a fresh sample. Held up, it doesn't hold us up: a step without one after 3 periods
     * (the most dt says, below). */
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(3000 / HW.rate_hz > 2 ? 3000 / HW.rate_hz : 2));
    if (nap_on) {                                    /* asleep: every line low; then the safe values again, at once */
      hw_outputs_hush(); nap_rt = 1;
      while (nap_on) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      nap_rt = 0; hw_outputs_raw(RT->safe, RT->n_out); last_us = esp_timer_get_time(); continue;
    }
    const int64_t t0 = esp_timer_get_time();
    hw_imu m; int64_t us, rng_us; uint32_t seq; int nb, ok; float a, rng;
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
    { /* s.dev: the devices' drivers' readings, if the program reads what they give */
      const int want = rt_dev_floats(RT); int dn;
      portENTER_CRITICAL(&imu_mux); dn = drv_dev_n; if (dn && dn == want) { memcpy(S.dev, drv_dev, (size_t)dn * sizeof(float)); } portEXIT_CRITICAL(&imu_mux);
      if (dn && dn == want) S.n_dev = dn;
      else if (want && dn != dev_mismatch) { dev_mismatch = dn; if (dn) post("s.dev: the program's devices aren't the drivers' (send the program from the design again): they read null"); }
    }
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
    loop_us = took; if (took > loop_max) loop_max = took; if (took > 1000000 / HW.rate_hz) loop_late++;   /* (loop_max: since the last status) */
    rt_took(RT, (float)took * 1e-6f);
  }
}

/* ── the link ── */
static uint8_t *img_buf, *rt_fr;                       /* a program as it comes; a frame being sent (the largest: a trace) */
/* What only the link task reads (an image as it comes, its copy for the flash, a frame being sent): PSRAM if there is
 * some, else internal RAM. Never the running program's: PSRAM is behind the cache, slower and uneven. */
static void *cold_alloc(size_t n) {
  void *p = psram ? heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) : NULL;
  return p ? p : heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}
/* The chip's own USB port (the S3's and C3's USB Serial/JTAG, the port a board is flashed by): the same as the USB
 * port's UART, for LiftLab's installer (settings, show, status; not programs). Written only while a computer listens. */
static int usbj;
static void link_out(const uint8_t *fr, uint32_t k) {
  uart_write_bytes(link2 ? (uart_port_t)LB_LINK_UART : LINK, fr, k);
  if (link2) uart_write_bytes(LINK, fr, k);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
  if (usbj && usb_serial_jtag_is_connected()) usb_serial_jtag_write_bytes(fr, k, 0);
#endif
}
static void rt_send(uint8_t type, const void *p, uint32_t n) {
  const uint32_t k = rn_link_frame(rt_fr, RT_TRACE_CAP + 64, type, p, n);
  if (k) link_out(rt_fr, k);
}
static void text_send(uint8_t type, const char *text) {   /* (the link task's own buffer for text) */
  static uint8_t fr[1024]; const uint32_t k = rn_link_frame(fr, sizeof fr, type, (const uint8_t *)text, (uint32_t)strlen(text));
  if (k) link_out(fr, k);
}
static void say(const char *text) { text_send(RN_LINK_EVENT, text); printf("%s\n", text); }   /* frame first: fly.py then skips the text copy */
static void report(const char *text) { text_send(RN_LINK_REPORT, text); }
/* The build as the installer compares it with firmware/manifest.json: "firmware COMMIT CHIP flight". */
static void fw_version(char *s, int n) { snprintf(s, (size_t)n, "firmware %s %s flight", esp_app_get_description()->version, CONFIG_IDF_TARGET); }
#define LB_STR_(...) #__VA_ARGS__
#define LB_STR(...) LB_STR_(__VA_ARGS__)
static void rt_status(void) {
  char s[400];
  const int64_t worst = loop_max; loop_max = 0;
  snprintf(s, sizeof s, "runtime: %s; %s; %s; step %lu, tick %ld steps, loop %lld us, worst %lld us since the last status (over time %d); outputs %d; free heap %u",
           RT->panic ? "PANIC" : "running", RT->act < 0 ? "no program" : RT->stopped ? "the program stopped" : "a program runs", RT->why,
           (unsigned long)RT->step, (long)RT->steps, (long long)loop_us, (long long)worst, loop_late, RT->n_out, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  report(s);
  /* (the pages read this line: js/rt-program.js rtSizeFrom) */
  snprintf(s, sizeof s, "runtime size: %lu words of steps, %lu numbers of memory, %lu-byte images; %d knobs; %s, PSRAM %u KB; drivers %d-byte images, %d numbers",
           (unsigned long)LIM.code, (unsigned long)LIM.arena, (unsigned long)LIM.img, RT_KNOB_MAX, CONFIG_IDF_TARGET,
           (unsigned)(heap_caps_get_total_size(MALLOC_CAP_SPIRAM) / 1024), DRV_IMG_MAX, DRV_ARENA_MAX);
  report(s);
  if (drv_cur >= 0) { const drv_set *D = &DRV[drv_cur]; snprintf(s, sizeof s, "drivers in code: %d, %lu bytes; %lu runs, %lu traps", D->n, (unsigned long)D->len, (unsigned long)D->runs, (unsigned long)D->traps); report(s); }
  #define HWM(h) ((h) ? (int)uxTaskGetStackHighWaterMark(h) : -1)
  snprintf(s, sizeof s, "stack never used (bytes): runtime %d of 6144, sensors %d of 6144, link %d of 6144; largest free block %u",
           HWM(rt_h), HWM(sensor_h), HWM(link_h), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  report(s);
}
/* Average still IMU readings for n × 5 ms: the acceleration and the gyro as read, or as the chip gives them (uncal).
 * The count of samples taken, and how much they moved (the variance of each). */
static int imu_average(int n, int uncal, double sa[3], double sg[3], double *va, double *vg) {
  double qa = 0, qg = 0; int k2 = 0; uint32_t seen = 0;
  for (int i = 0; i < 3; i++) sa[i] = sg[i] = 0;
  for (int k = 0; k < n; k++) {
    hw_imu m; uint32_t sq; int ok; portENTER_CRITICAL(&imu_mux); m = imu_now; sq = imu_seq; ok = imu_ok; portEXIT_CRITICAL(&imu_mux);
    if (ok && sq != seen && m.have_gyro) {
      float a[3], w[3]; seen = sq;
      if (uncal) hw_imu_uncal(&m, a, w); else { memcpy(a, m.acc, sizeof a); memcpy(w, m.gyro, sizeof w); }
      for (int i = 0; i < 3; i++) { sa[i] += a[i]; sg[i] += w[i]; qa += (double)a[i] * a[i]; qg += (double)w[i] * w[i]; } k2++;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  if (!k2) return 0;
  *va = qa / k2; *vg = qg / k2; for (int i = 0; i < 3; i++) { sa[i] /= k2; sg[i] /= k2; *va -= sa[i] * sa[i]; *vg -= sg[i] * sg[i]; }
  return k2;
}
static int nap_asked;   /* (the link task, once the frame in hand is done) */
static void setting(const char *line) {
  char s[800];
  if (!strcmp(line, "version")) { fw_version(s, sizeof s); report(s); return; }
  if (!strcmp(line, "show")) {
    hw_describe(&HW, s, sizeof s); report(s);
    snprintf(s, sizeof s, "sensor profiles: imu=%d,%u baro=%d,%u mag=%d,%u", HW.imu_driver, HW.imu_addr, HW.baro_driver, HW.baro_addr, HW.mag_driver, HW.mag_addr); report(s);
    if (memcmp(&HW, &HW_next, sizeof HW)) { strcpy(s, "after a reboot: "); hw_describe(&HW_next, s + 16, sizeof s - 16); report(s); }
    snprintf(s, sizeof s, "IMU: %s; barometer: %s; compass: %s; the runtime: %d outputs, rate %d Hz; accelerometer %s %.3f", SENS.imu ? SENS.imu_name : "none",
             SENS.baro ? SENS.baro_name : "none", SENS.mag ? SENS.mag_name : "none", RT->n_out, HW.rate_hz, hw_acc_calibrated() ? "calibrated (acc_bias, acc_scale), gain" : "gain", (double)hw_acc_gain());
    report(s);
    if (imu_recoveries) { snprintf(s, sizeof s, "IMU set up again %d times since start (it stopped answering: check its wiring and supply)", imu_recoveries); report(s); }
    rt_status(); return;
  }
  if (!strcmp(line, "power")) {                       /* the power monitor, a channel each */
    if (!HW.pmon_chip) { report("power: no power monitor (pmon=CHIP,ADDRESS,USE,SHUNT...)"); return; }
    float v[3], a[3], m[3]; int fresh = pmon_get(v, a, m); int k2 = snprintf(s, sizeof s, "power: INA%d at 0x%02x%s", HW.pmon_chip, HW.pmon_addr, fresh ? "" : " not answering (wired? pmon address?)");
    static const char *const what[] = { "", "motors' pack", "second pack", "other" };
    for (int k = 0; k < 3 && k2 < (int)sizeof s; k++) if (HW.pmon_use[k]) k2 += snprintf(s + k2, sizeof s - k2, "; channel %d (%s) %.2f V %.3f A %.0f mAh", k + 1, what[HW.pmon_use[k]], (double)v[k], (double)a[k], (double)m[k]);
    report(s); return;
  }
  if (!strcmp(line, "imucal")) {                      /* one still pose for the IMU's calibration (LiftLab's Tune) */
    /* A second's average as the chip reads it (its axes, before calibration and the gyro's offset), and whether it
     * held still: "imucal AX AY AZ GX GY GZ", acceleration in mm/s², rotation in 0.1 mrad/s (whole numbers: the
     * answer fits one radio message). LiftLab works out the mount, offsets and gains from several poses. */
    double sa[3], sg[3], va, vg;
    if (imu_average(200, 1, sa, sg, &va, &vg) < 60) { report("imucal: no IMU readings"); return; }
    if (va > 0.15 * 0.15 || vg > 0.03 * 0.03) { report("imucal: moving: keep it still and measure again"); return; }
    snprintf(s, sizeof s, "imucal %ld %ld %ld %ld %ld %ld", lround(sa[0] * 1000), lround(sa[1] * 1000), lround(sa[2] * 1000), lround(sg[0] * 1e4), lround(sg[1] * 1e4), lround(sg[2] * 1e4));
    report(s); return;
  }
  if (!strcmp(line, "accel")) {
    accel_readout sample;
    portENTER_CRITICAL(&imu_mux);
    memcpy(sample.acc, imu_now.acc, sizeof sample.acc);
    sample.us = imu_us; sample.seq = imu_seq; sample.valid = imu_ok;
    portEXIT_CRITICAL(&imu_mux);
    accel_readout_format(s, sizeof s, SENS.imu != 0, &sample, esp_timer_get_time());
    report(s); return;
  }
  if (!strcmp(line, "sleep")) { nap_asked = 1; return; }
  if (!strcmp(line, "scan")) { if (!RT->panic) { report("scan holds the I2C bus: panic first"); return; } hw_i2c_scan(s, sizeof s); report(s); return; }
  if (!strcmp(line, "save")) { report(hw_save(&HW_next) ? "couldn't save the settings" : "saved; reboot to use them"); return; }
  if (!strcmp(line, "reboot")) { report("rebooting"); vTaskDelay(pdMS_TO_TICKS(100)); hw_outputs_safe(); esp_restart(); }
  if (!strcmp(line, "forget")) { if (!RT->panic) { report("forget writes flash: panic first"); return; } keep_forget(); report("forgot the kept program: the next start has none"); return; }
  if (!strcmp(line, "defaults")) { hw_defaults(&HW_next); report("the defaults: no motors or servos wired; save and reboot to use them"); return; }
  if (hw_retired(line)) { snprintf(s, sizeof s, "set %s: not used any more (the flight firmware's: the runtime's program does what it did)", line); report(s); return; }
  char err[96];
  if (hw_set(&HW_next, line, err, sizeof err)) { report(err); return; }
  snprintf(s, sizeof s, "set %s (save, then reboot, to use it)", line); report(s);
}
/* The longest payload each frame type may have: a damaged header can't swallow the frames after it. */
static uint32_t frame_limit(uint8_t type) {
  switch (type) {
    case RN_LINK_PROGRAM: return LIM.img; case RN_LINK_STATUS: return 0; case RN_LINK_SETTING: return 127;
    case RN_LINK_RT_FLOW: return sizeof(rt_flow_frame);
    case RN_LINK_RT_IN: return 4 + 4 * RT_KNOB_MAX; case RN_LINK_RT_CTL: return 8;
  }
  return 0;
}
static void on_frame(int type, const uint8_t *p, uint32_t len, int usb) {
  if (type == RN_LINK_PROGRAM) {
    if (usb) { say("programs come by the Pi's UART (link_uart), not the USB port"); return; }
    const uint8_t *dp; uint32_t dn; const uint32_t pn = drv_split(p, len, DRV_MAGIC, &dp, &dn);   /* (the program, then its drivers) */
    char why[128], dwhy[128] = "";
    if (drv_prepare(dp, dn, dwhy, sizeof dwhy)) { snprintf(why, sizeof why, "rejected: %s", dwhy); say(why); return; }
    if (!rt_load(RT, p, pn, why, sizeof why)) { drv_publish(); keep_later(p, len, rt_image_id(p, pn)); }
    else drv_ready = -3;
    say(why);
  } else if (type == RN_LINK_STATUS) rt_status();
  else if (type == RN_LINK_SETTING) { char line[128]; uint32_t k = len < sizeof line - 1 ? len : sizeof line - 1; memcpy(line, p, k); line[k] = 0; setting(line); }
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
/* ── the program kept for the next start (the "prog" partition, partitions.csv) ──
 * [u32 KEEP_MAGIC][u32 bytes][u32 id: rt_image_id][the image]. A program that takes over is written there once the
 * outputs are held (panic: on the ground, as it starts after a send there): writing flash stalls both cores, which a
 * flying loop can't have. At power-on it loads like a sent one: panicked (Ready) until the IDE clears it. */
#define KEEP_MAGIC 0x504b4644u   /* "DFKP" */
static const esp_partition_t *keep_part(void) { return esp_partition_find_first((esp_partition_type_t)0x40, (esp_partition_subtype_t)0x00, "prog"); }
static uint8_t *keep_buf; static uint32_t keep_len, keep_id;   /* a loaded program waiting to be written (link task) */
static void keep_later(const uint8_t *img, uint32_t len, uint32_t id) {   /* (img: the program and its drivers; id: the program's) */
  free(keep_buf); keep_buf = cold_alloc(len); keep_len = len; keep_id = id;
  if (keep_buf) memcpy(keep_buf, img, len); else say("no memory to keep the program for the next start");
}
static int keep_write(const uint8_t *img, uint32_t len, uint32_t id) {
  const esp_partition_t *p = keep_part(); if (!p || 12 + len > p->size) return -1;
  const uint32_t h[3] = { KEEP_MAGIC, len, id };
  if (esp_partition_erase_range(p, 0, (12 + len + 4095) & ~4095u) != ESP_OK) return -1;
  if (esp_partition_write(p, 12, img, len) != ESP_OK) return -1;
  return esp_partition_write(p, 0, h, sizeof h) == ESP_OK ? 0 : -1;   /* (the header last: half a write isn't taken) */
}
/* each pass of the link task: write the waiting program once it runs and the outputs are held */
static void keep_poll(void) {
  if (!keep_buf || RT->pending || RT->cand >= 0) return;
  if (RT->prog_id != keep_id) { free(keep_buf); keep_buf = 0; return; }   /* (it didn't take over) */
  if (!RT->panic) return;
  if (RT->kept_id != keep_id) {
    if (keep_write(keep_buf, keep_len, keep_id)) say(keep_part() ? "couldn't keep the program in flash" : "can't keep the program: install the firmware again (its flash layout changed)");
    else RT->kept_id = keep_id;
  }
  free(keep_buf); keep_buf = 0;
}
static void keep_forget(void) {
  const esp_partition_t *p = keep_part(); free(keep_buf); keep_buf = 0;
  if (p) esp_partition_erase_range(p, 0, 4096);
  RT->kept_id = 0;
}
/* at power-on, before the tasks: the kept program into a slot (its words come once the link runs) */
static void keep_load(void) {
  const esp_partition_t *p = keep_part(); uint32_t h[3];
  if (!p) { printf("no flash for a kept program (the partition table is older than this firmware): install it again\n"); return; }
  if (esp_partition_read(p, 0, h, sizeof h) != ESP_OK || h[0] != KEEP_MAGIC) { printf("no kept program\n"); return; }
  char why[128];
  if (h[1] > LIM.img) { printf("the kept program (%lu bytes) is bigger than this board takes now (%lu): not loaded\n", (unsigned long)h[1], (unsigned long)LIM.img); return; }
  const uint8_t *dp; uint32_t dn, pn = 0;
  if (esp_partition_read(p, 12, img_buf, h[1]) != ESP_OK || rt_image_id(img_buf, pn = drv_split(img_buf, h[1], DRV_MAGIC, &dp, &dn)) != h[2]) {
    /* (kept by a firmware from before the drivers: its id was the whole image's) */
    if (rt_image_id(img_buf, h[1]) != h[2]) { printf("the kept program is damaged: not loaded\n"); return; }
    pn = h[1]; dn = 0;
  }
  if (rt_load(RT, img_buf, pn, why, sizeof why)) { printf("the kept program %s\n", why); post("the kept program no longer loads (a firmware update?): send it again"); return; }
  if (dn) { char dw[128]; if (drv_prepare(dp, dn, dw, sizeof dw)) printf("its %s\n", dw); else { drv_publish(); printf("its drivers in code: loaded (%lu bytes)\n", (unsigned long)dn); } }
  RT->kept_id = h[2];
  printf("the kept program: loaded (%lu bytes), panicked until the IDE clears it\n", (unsigned long)h[1]);
}
/* ── light sleep ──
 * The Pi asks for it ("sleep") while no program runs, and wakes it before it needs it (runner/pi/esp_sleep.h). Both
 * cores and the clocks stop (under 1 mA; memory, the program and its state stay); the sensors aren't read and nothing
 * is sent. The answer is an event: "asleep", the last thing sent; or "not sleeping: WHY".
 *   Waking: a low level on the link's RX pin (any byte: zeros are nearly all low). What came meanwhile is lost, so the
 * Pi sends zeros until it hears the telemetry again, and only then what it has to say. The USB port's UART wakes it too.
 * Every NAP_LOOK_US it also looks up for NAP_LISTEN_MS by itself, should a wake by the pin ever be missed.
 *   The outputs: every line low while it sleeps (hw_outputs_hush), the safe values again as it wakes. An ESC that arms
 * on its stop pulse arms again then. The runtime is panicked before and after. */
#define NAP_LOOK_US 2000000
#define NAP_LISTEN_MS 8
static void nap_resume(void) { nap_on = 0; if (sensor_h) xTaskNotifyGive(sensor_h); if (rt_h) xTaskNotifyGive(rt_h); }
static void nap(uart_port_t main_uart) {
  const int rx[2] = { link2 ? HW.link_rx : U0RXD_GPIO_NUM, link2 ? U0RXD_GPIO_NUM : -1 };
  const char *why = NULL;
#if SOC_USB_SERIAL_JTAG_SUPPORTED
  if (usbj && usb_serial_jtag_is_connected()) why = "a computer is on its USB port";   /* (that port goes with the clocks) */
#endif
  if (!RT->panic) why = "its program runs";
  else if (RT->pending || RT->cand >= 0 || keep_buf || rt_ctl_n) why = "a program is being taken";
  else if (!gpio_get_level(rx[0])) why = "the line from the Pi is low";
  if (!why) {
    nap_on = 1;
    for (int k = 0; k < 500 && !((nap_sensor || !sensor_h) && (nap_rt || !rt_h)); k++) vTaskDelay(1);
    if ((sensor_h && !nap_sensor) || (rt_h && !nap_rt)) why = "the sensors are busy";
    else if (!RT->panic) why = "its program runs";
  }
  char s[120];
  if (why) { nap_resume(); snprintf(s, sizeof s, "not sleeping: %s", why); say(s); return; }
  say("asleep");
  uart_wait_tx_done(main_uart, pdMS_TO_TICKS(200)); if (link2) uart_wait_tx_done(LINK, pdMS_TO_TICKS(200));
  hw_sleep_pins(&HW); gpio_sleep_sel_dis(U0RXD_GPIO_NUM); gpio_sleep_sel_dis(U0TXD_GPIO_NUM);
  for (int k = 0; k < 2; k++) if (rx[k] >= 0 && gpio_get_level(rx[k])) gpio_wakeup_enable(rx[k], GPIO_INTR_LOW_LEVEL);   /* (a USB port's line that hangs low would keep it up) */
  esp_sleep_enable_gpio_wakeup(); esp_sleep_enable_timer_wakeup(NAP_LOOK_US);
  const int64_t t0 = esp_timer_get_time(); const char *by = "the link";
  for (;;) {
    uart_flush_input(main_uart); if (link2) uart_flush_input(LINK);
    if (esp_light_sleep_start() != ESP_OK) break;                       /* (refused: a line is low already) */
    if (esp_sleep_get_wakeup_cause() != ESP_SLEEP_WAKEUP_TIMER) break;
    vTaskDelay(pdMS_TO_TICKS(NAP_LISTEN_MS));
    size_t a = 0, b = 0; uart_get_buffered_data_len(main_uart, &a); if (link2) uart_get_buffered_data_len(LINK, &b);
    if (a || b) { by = "the link, as it looked up"; break; }
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    if (usbj && usb_serial_jtag_is_connected()) { by = "its USB port"; break; }
#endif
  }
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO); esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
  for (int k = 0; k < 2; k++) if (rx[k] >= 0) gpio_wakeup_disable(rx[k]);
  pm_gap = 1; nap_resume();
  snprintf(s, sizeof s, "awake: slept %.1f s, woken by %s", (double)(esp_timer_get_time() - t0) * 1e-6, by); say(s);
}
static void link_task(void *arg) {
  static rn_link L; rn_link_init(&L, img_buf, LIM.img); L.limit = frame_limit;
  const uart_port_t MAIN = link2 ? (uart_port_t)LB_LINK_UART : LINK;
  static rn_link L3; uint8_t *l3buf = link2 ? malloc(512) : 0; if (l3buf) { rn_link_init(&L3, l3buf, 512); L3.limit = frame_limit; }   /* the USB port's own parser */
  static rn_link LJ; uint8_t *ljbuf = usbj ? malloc(512) : 0; if (ljbuf) { rn_link_init(&LJ, ljbuf, 512); LJ.limit = frame_limit; }   /* the chip's own USB port's */
  static uint8_t rx[256], rx3[128], logs[1024];
  int64_t last_rx = 0, last_rx3 = 0, next_b = 0;
  for (;;) {
    { char ev[80]; while (take_event(ev)) say(ev); }
    const int n = uart_read_bytes(MAIN, rx, sizeof rx, pdMS_TO_TICKS(2));
    int64_t now = esp_timer_get_time();
    if (n > 0) last_rx = now;
    /* a frame whose bytes stopped coming is dropped, so the next frame isn't taken as its payload */
    if (L.state != 0 && now - last_rx > 50000) { rn_link_reset(&L); say("dropped a frame that stopped halfway"); }
    for (int i = 0; i < n; i++) { const int type = rn_link_feed(&L, rx[i]); if (type) on_frame(type, L.buf, L.len, 0); }
    if (l3buf) {
      const int n3 = uart_read_bytes(LINK, rx3, sizeof rx3, 0);
      if (n3 > 0) last_rx3 = now;
      if (L3.state != 0 && now - last_rx3 > 50000) rn_link_reset(&L3);
      for (int i = 0; i < n3; i++) { const int type = rn_link_feed(&L3, rx3[i]); if (type) on_frame(type, L3.buf, L3.len, 1); }
    }
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    if (ljbuf) {
      static int64_t last_rxj; const int nj = usb_serial_jtag_read_bytes(rx3, sizeof rx3, 0);
      if (nj > 0) last_rxj = now;
      if (LJ.state != 0 && now - last_rxj > 50000) rn_link_reset(&LJ);
      for (int i = 0; i < nj; i++) { const int type = rn_link_feed(&LJ, rx3[i]); if (type) on_frame(type, LJ.buf, LJ.len, 1); }
    }
#endif
    now = esp_timer_get_time();
    if (now >= next_b) { next_b = now + 50000; vbatt = HW.batt_pin >= 0 ? hw_battery_read() : pmon_volts(); }
    if (rt_tel_n) {
      float t[RT_TEL_MAX]; int k;
      portENTER_CRITICAL(&rt_mux); k = rt_tel_n; memcpy(t, rt_tel_box, (size_t)k * 4); rt_tel_n = 0; portEXIT_CRITICAL(&rt_mux);
      rt_send(RN_LINK_RT_TEL, t, (uint32_t)k * 4);
    }
    const uint32_t lb = rt_log_take(RT, logs, sizeof logs);
    if (lb) rt_send(RN_LINK_RT_LOG, logs, lb);
    const uint8_t *tp; const uint32_t tb = rt_trace_take(RT, &tp);
    if (tb) { rt_send(RN_LINK_RT_TRACE, tp, tb); rt_trace_done(RT); }
    keep_poll();
    if (nap_asked) {
      nap_asked = 0; rt_tel_n = 0; nap(MAIN);
      rn_link_reset(&L); if (l3buf) rn_link_reset(&L3); last_rx = last_rx3 = esp_timer_get_time(); next_b = 0;
    }
  }
}

/* The link's UARTs: the USB port's, and the Pi's own (link_uart=). */
static void link_uart_setup(void) {
  printf("link: %ld baud from here on\n", (long)HW.link_baud); fflush(stdout); vTaskDelay(pdMS_TO_TICKS(20));
#if LB_LINK_UART >= 0
  const int own = HW.link_tx >= 0;
#else
  const int own = 0;
#endif
#if SOC_USB_SERIAL_JTAG_SUPPORTED
  { usb_serial_jtag_driver_config_t uj = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT(); uj.rx_buffer_size = 512; uj.tx_buffer_size = 4096;
    usbj = usb_serial_jtag_driver_install(&uj) == ESP_OK; }
#endif
  uart_driver_install(LINK, own ? 512 : 8192, own ? 1024 : 8192, 0, NULL, 0);
  uart_set_baudrate(LINK, (uint32_t)HW.link_baud);
  uart_vfs_dev_use_driver(LINK);
#if LB_LINK_UART >= 0
  if (HW.link_tx >= 0) {   /* the Pi on pins of its own */
    uart_config_t uc = { .baud_rate = HW.link_baud, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT };
    esp_err_t e = uart_driver_install(LB_LINK_UART, 2048, 2048, 0, NULL, 0);   /* (read every 2 ms: 184 bytes at 921600 baud) */
    if (e == ESP_OK) e = uart_param_config(LB_LINK_UART, &uc);
    if (e == ESP_OK) e = uart_set_pin(LB_LINK_UART, HW.link_tx, HW.link_rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (e == ESP_OK) { link2 = 1; printf("link: the Pi on GPIO %d (TX), GPIO %d (RX); the USB port keeps the console\n", HW.link_tx, HW.link_rx); }
    else printf("link_uart: %s; the Pi's link stays on the USB port's UART\n", esp_err_to_name(e));
  }
#endif
}

void app_main(void) {
  /* Outputs first: every one at its safe value from the start. */
  if (nvs_flash_init() != ESP_OK) { nvs_flash_erase(); nvs_flash_init(); }
  hw_load(&HW); HW_next = HW;
  char log[200];
  int oe = hw_outputs_init(&HW, log, sizeof log);
  { char v[80]; fw_version(v, sizeof v); printf("\n\nLiftLab flight controller: the runtime\n%s\n%s\n", v, log); }
  if (oe) printf("OUTPUTS DIDN'T START: motors stay off\n");
  if (!hw_outputs_wired(&HW)) printf("no motors or servos wired: no pin is driven until the wiring is sent (this chip's usual motor pins: motors=" LB_STR(LB_MOTOR_PINS) ")\n");

  hw_drivers(drv_read, drv_restart_role);   /* (driver=4: the program's drivers in code, from when one comes) */
  int se = hw_sensors_init(&HW, &SENS, log, sizeof log);
  printf("IMU: %s\nbarometer: %s\n%s%s", SENS.imu ? SENS.imu_name : "none", SENS.baro ? SENS.baro_name : "none", log, log[0] ? "\n" : "");
  printf("compass: %s\n", SENS.mag ? SENS.mag_name : "none");
  if (SENS.imu == 2) printf("The LIS3DH has no gyro: a program gets no rotation from it. Add an MPU-6050 (GY-521) for flying.\n");
  if (se) printf("no IMU: the program gets no IMU readings\n");
  if ((HW.batt_pin >= 0 || HW.batt2_pin >= 0) && hw_battery_init(&HW)) printf("battery: GPIO %d / %d isn't an ADC1 pin\n", HW.batt_pin, HW.batt2_pin);

  /* the runtime: two program slots, a program's image as it comes, a frame to send; the largest size that leaves
   * RT_SPARE (and, without PSRAM, room for a kept copy of an image) */
  psram = heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0;
  const unsigned heap0 = (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT), big0 = (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  printf("memory: %u bytes of internal RAM free (largest block %u), PSRAM %u KB%s\n", heap0, big0, (unsigned)(heap_caps_get_total_size(MALLOC_CAP_SPIRAM) / 1024),
         psram ? " (the images and traces there)" : "");
  const uint32_t INRAM = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  RT = heap_caps_calloc(1, sizeof *RT, INRAM);
  rt_fr = cold_alloc(RT_TRACE_CAP + 64);
  float *a0 = NULL, *a1 = NULL; int32_t *c[2] = { NULL, NULL };
  for (int k = 0; k < RT_NSIZES && RT && rt_fr; k++) {
    LIM = RT_SIZES[k];
    a0 = heap_caps_malloc(LIM.arena * 4, INRAM); a1 = heap_caps_malloc(LIM.arena * 4, INRAM);
    c[0] = heap_caps_malloc(LIM.code * 4, INRAM | MALLOC_CAP_32BIT); c[1] = heap_caps_malloc(LIM.code * 4, INRAM | MALLOC_CAP_32BIT);
    img_buf = cold_alloc(LIM.img);
    const int got = a0 && a1 && c[0] && c[1] && img_buf;
    const size_t left = heap_caps_get_free_size(INRAM), copy = psram ? 0 : LIM.img;   /* (the kept copy: keep_later) */
    if (got && (k == RT_NSIZES - 1 || (left >= RT_SPARE + copy && heap_caps_get_largest_free_block(INRAM) >= copy))) break;
    free(a0); free(a1); free(c[0]); free(c[1]); free(img_buf); a0 = a1 = NULL; c[0] = c[1] = NULL; img_buf = NULL;
  }
  if (!RT || !a0 || !a1 || !c[0] || !c[1] || !img_buf || !rt_fr) {
    printf("THE RUNTIME HAS NO MEMORY (%u bytes free): every output stays at its safe value\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL)); return;
  }
  printf("the runtime takes programs of up to %lu words of steps, %lu numbers of memory, %lu-byte images\n",
         (unsigned long)LIM.code, (unsigned long)LIM.arena, (unsigned long)LIM.img);
  float *arenas[2] = { a0, a1 };
  rt_init(RT, arenas, LIM.arena, c, LIM.code);
  RT->n_out = hw_outputs_raw_info(RT->safe, RT->lo, RT->hi, RT_OUT_MAX);
  RT->hb_s = HW.rt_hb_ms / 1000.0f; RT->period_s = 1.0f / HW.rate_hz;
  hw_outputs_raw(RT->safe, RT->n_out);
  printf("the runtime: %d outputs at their safe values, panicked until the IDE clears it; loop %d Hz; link watch %.2f s; free heap %u bytes\n",
         RT->n_out, HW.rate_hz, (double)RT->hb_s, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  keep_load();
  link_uart_setup();
  /* the link first: whatever happens next, the Pi hears it */
  if (xTaskCreatePinnedToCore(link_task, "link", 6144, NULL, 5, &link_h, 0) != pdPASS) printf("no memory for the link task\n");
  if (xTaskCreatePinnedToCore(rt_task, "runtime", 6144, NULL, configMAX_PRIORITIES - 1, &rt_h, LB_FLIGHT_CPU) != pdPASS) { post("the runtime has no memory for its loop: every output stays at its safe value"); return; }
  if (xTaskCreatePinnedToCore(sensor_task, "sensors", 6144, NULL, configMAX_PRIORITIES - 2, &sensor_h, 0) != pdPASS) post("the runtime has no memory for the sensor task: no sensor readings");
  { char s[120]; snprintf(s, sizeof s, "the runtime started: %d outputs, loop %d Hz, %u bytes free", RT->n_out, HW.rate_hz, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL)); post(s); }
}
