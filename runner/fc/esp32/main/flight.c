/*
 * LiftLab flight firmware for the ESP32.
 *
 * Core 1: the control loop (1 kHz by default): the newest IMU sample → fc_step (fc_core.c, the flight formulas
 *   through the program slots) → ESC and servo pulses.
 * Core 0: the sensor task (reads the IMU at the loop's rate and the barometer at 25 Hz, then wakes the control
 *   loop), and the link task (the Pi on the USB serial port, 921600 baud by default (setting baud): commands,
 *   programs, the airframe, settings, telemetry and events; the learning's and the supervisor's frames; see rn_link.h).
 *   link_uart=TX,RX puts the Pi on pins of its own (a second UART, LB_LINK_UART), at the same speed: then programs come
 *   that way, and the USB port stays the console (settings, the airframe, status; no programs). Both get every frame.
 *
 * Safety as the firmware sees it (the rest is in fc_core.h):
 *   - from power-on every ESC gets its minimum pulse (standard PWM ESCs arm on it and stay still);
 *   - it won't arm without a gyro, an airframe, or with fewer outputs wired than the airframe has motors/servos;
 *   - the airframe, the wiring and reboots are only accepted disarmed;
 *   - commands must keep coming (fly.py sends them 50 times a second): 0.5 s without one while flying → failsafe.
 * Take the props off for anything but flying: the motor test spins motors.
 *
 * While the Pi's navigation sends guided commands (12-float RN_LINK_CMD), it gets RN_LINK_NAV 100 times a second.
 * While the Pi runs the learning or the health supervisor (it sends RN_LINK_WANT), it gets RN_LINK_LTEL 200 times a
 * second (fewer at slower links), and takes their RN_LINK_EXC, RN_LINK_MODEL and RN_LINK_SET (fc_core.h).
 * The pilot's radio (radio_link.h): its channels fly the drone (rc_core.h): without the Pi's navigation, as the stick
 * command; with it, they go to the Pi (RN_LINK_RC). The telemetry task (tlm_core.h) sends what the flight core and the
 * Pi's tasks publish back down the radio as CRSF frames, within the link's budget. Without a radio, if the Pi runs the
 * telemetry task (it sends RN_LINK_WANT bit 2), the flight core's items go to the Pi instead (RN_LINK_TLM).
 * A fresh board drives no pin: no motors or servos until the wiring (motors=, servos=) is set, saved and rebooted.
 * "version" says the build (firmware COMMIT CHIP flight, as firmware/manifest.json records it); "scan" lists every
 * address that answers on the sensors' I2C bus (disarmed); "accel" reports a fresh acceleration sample in sensor axes;
 * "imucal" one still pose for the IMU's calibration: a second's average as the chip reads it (LiftLab's Tune does the rest);
 * "power" what the power monitor (pmon=) reads on each channel: volts, amps, the charge used since power-up.
 * Which radio (settings, as all the others: over the link, save, reboot; "show" lists them, the secrets masked):
 *   radio=elrs,250,4      an ExpressLRS (or Crossfire) receiver on a second UART, crsf=RX,TX (CRSF at 420000 baud);
 *                         the packet rate and telemetry ratio as set on the radio (the default)
 *   radio=espnow,6[,lr]   ESP-NOW, ESP32 to ESP32 on Wi-Fi channel 6 (1–13), no network, no receiver: the command
 *                         module is an ESP32 with the ground firmware set the same (radio=espnow,6). lr: Espressif's
 *                         long-range mode, slower and further: both ends lr, or neither
 *   radio=wifi,ap,6       Wi-Fi: the drone makes a network on channel 6 (LiftLab-XXXX, XXXX from its MAC address, as
 *                         it says at power-on; 192.168.4.1) and takes UDP on port 14570
 *   radio=wifi,sta        Wi-Fi: the drone joins wifi= (it says its address once joined)
 *   radio=serial,115200   a serial line on crsf=RX,TX (set those first) at that speed (19200 to 4000000 baud, the same
 *                         at both ends): whatever carries the UART's bytes to the command module, a laser or LED and a
 *                         photodiode, fibre transceivers, an infrared pair, a radio modem in transparent mode, a wire.
 *                         serial,57600,half: a line that goes one way at a time (most radio modems; 38400 and up):
 *                         the drone answers each packet. The packets are framed in the byte stream (pframe.h)
 *   radio=nrf24,1000      an nRF24L01 on SPI, nrf24=SCK,MOSI,MISO,CSN,CE (set those first; 3.3 V and a 10 µF capacitor
 *                         at the module): 250, 1000 or 2000 kbit/s (250 reaches furthest), the command module the same.
 *                         It hops over 8 channels from the binding phrase; the drone answers in the acknowledgements
 *   radio=ble             Bluetooth LE: the drone advertises LiftLab's service with the binding phrase's mark; a
 *                         command module ESP32 set radio=ble (or one on a laptop's USB) connects to it
 *   serial,BAUD,up / ,down  a line that goes one way only (a laser with no beam back, a 433 MHz transmitter and
 *                         receiver): the channels and commands up, or the telemetry down. Beside a two-way link
 *   radio2=nrf24,1000     a second link at once (any kind as radio=, but a different one: one UART link, ExpressLRS or
 *                         a serial line; ESP-NOW or Wi-Fi, not both; Bluetooth LE not beside them). Both carry
 *                         everything (fc/lmux.h): the channels come by the first while it has them, the second fills
 *                         in; commands and messages once. radio2=none: one link
 *   peers=6               the other drones (fc/peer.h): found by their beacons on Wi-Fi channel 6 over ESP-NOW (with
 *                         an ESP-NOW link, its channel; not beside a Wi-Fi or Bluetooth link), a session with each,
 *                         its state, battery and height (what each publishes), pings and messages. "peers" lists
 *                         them, "ping NODE" pings one. peers=off (the default): none. With a Pi running the
 *                         navigation, its fleet program (fc/fleet.h) gets the table (RN_LINK_PEER, 10 times a
 *                         second while it asks: RN_LINK_WANT bit 4) and says what to publish and send back
 *                         (RN_LINK_PEER_OUT)
 *   fleet=PHRASE          the other drones': 1–31 characters, the same on each drone of the fleet (only those hear
 *                         each other). The default (liftlab) is everyone's
 *   bind=PHRASE           1–31 characters, the same at both ends: it signs the packets, so nothing else flies the
 *                         drone. The default (liftlab) is everyone's: a warning says so at power-on. Set your own
 *   wifi=SSID,PASSWORD    the network: to join (sta), or the one it makes (ap; optional: LiftLab-XXXX by default,
 *                         its password then the binding phrase if it has 8+ characters, else liftlab1, with a warning).
 *                         wifi=SSID alone: that name, the default password. wifi= alone: the defaults
 * ESP-NOW and Wi-Fi need no crsf= wiring (crsf=-1 is fine): the ESP32's own radio is the receiver. The telemetry and
 * link statistics work as with ExpressLRS (plink.h does the receiver's part), the failsafe too, on a serial line as well.
 * Flying from a laptop over Wi-Fi: set radio=wifi,ap,6 and bind=YOUR PHRASE (8+ characters: it's also the network's
 * password), save, reboot. Join the laptop to LiftLab-XXXX with that password, then
 *   dfb_ground --radio wifi --drone 192.168.4.1 --bind "YOUR PHRASE" --keys
 * With two ESP32s over ESP-NOW: this one radio=espnow,6 bind=…; the command module (runner/ground/esp32) set radio=
 * espnow,6 and the same bind=. From a laptop over ESP-NOW: that command module on its USB port is the laptop's
 * transmitter module (dfb_ground --tx /dev/ttyUSB0 --baud 115200; see ground.c).
 * Telemetry (RN_LINK_TELEM), 36 floats: t, state, roll, pitch, yaw [deg], body rates [deg/s] ×3, height [m],
 * vertical speed [m/s], battery [V], loop [µs], longest loop [µs], flags (1 gyro, 2 barometer, 4 attitude
 * settled, 8 holding height, 16 airframe loaded), flying program slot, last formula error, 12 throttles, 8 servo
 * angles [deg].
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
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "rn_host.h"
#include "rn_link.h"
#include "fc_core.h"
#include "tlm_sources.h"
#include "tlm_crsf.h"
#include "radio_link.h"
#include "radio_elrs.h"
#include "esp_radio.h"
#include "radio_cfg.h"
#include "fleet.h"
#include "hw.h"
#include "esp_board.h"
#include "accel_readout.h"
#include "link_mqtt.h"

extern const uint8_t *const rn_builtin_img;
extern const uint32_t rn_builtin_len;

#define CODE_CAP 8192
#define POOL_CAP 512
#define IMG_CAP (40 * 1024)
#define AIRFRAME_CAP 4096       /* the largest airframe (12 motors on 2 joints each, 8 servos) is 3.6 KB */
#define LINK UART_NUM_0
static int link2;          /* the companion on its own UART (link_uart=): LB_LINK_UART */

static hw_config HW, HW_next;            /* the wiring in use, and as it will be after a reboot */
static hw_sensors SENS;
static rn_host H;
static fc_state F;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static void host_lock(void *c, int on) { if (on) { portENTER_CRITICAL(&mux); } else { portEXIT_CRITICAL(&mux); } }
static TaskHandle_t flight_h, sensor_h, link_h, radio_h;
static radio_io *RADIO_IO;                         /* the pilot's radio link's bytes (radio_io.h), 0: no radio */
static int outputs_ok; static char outputs_why[64] = "outputs not wired";   /* every motor and servo of the airframe has a working output */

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
static const char *EVN[] = { "", "program loaded, flying in the background", "program rejected", "program swapped in", "program fell back to the previous one", "the built-in program failed" };
static void host_event(void *ctx, int code, const char *what) {
  char s[80]; snprintf(s, sizeof s, "%s%s%s", EVN[code], what ? ": " : "", what ? what : ""); post(s);
}

/* ── sensor and link tasks → control loop: a level trim to take (1 the IMU's gravity reading and a yaw, NaN: the yaw
 * as it is; 2 roll, pitch and yaw; 3 none; 4 the yaw alone) and safety (1 off, 2 on); the control loop owns F ── */
static volatile int lvl_req, safety_req; static float lvl_val[4];
static portMUX_TYPE lvl_mux = portMUX_INITIALIZER_UNLOCKED;
static void level_ask(int kind, const float *v) { portENTER_CRITICAL(&lvl_mux); if (v) memcpy(lvl_val, v, sizeof lvl_val); lvl_req = kind; portEXIT_CRITICAL(&lvl_mux); }

/* ── sensor task → control loop ── */
static fc_imu imu_now; static int64_t imu_us; static uint32_t imu_seq; static int imu_ok; static float baro_alt; static int baro_new;   /* under imu_mux */
static float tof_range;
static int64_t tof_us;   /* last completed poll; under imu_mux */
/* the power monitor (pmon=): each channel's volts, amps and the charge used since power-up [mAh]; when last read */
static float pm_v[3], pm_a[3], pm_mah[3]; static int64_t pm_us;   /* under imu_mux */
static portMUX_TYPE imu_mux = portMUX_INITIALIZER_UNLOCKED;
/* The power monitor's latest, if it's fresh (read in the last half second): 1, else 0 (zeros). */
static int pmon_get(float v[3], float a[3], float mah[3]) {
  int64_t at; portENTER_CRITICAL(&imu_mux); at = pm_us; for (int k = 0; k < 3; k++) { v[k] = pm_v[k]; a[k] = pm_a[k]; mah[k] = pm_mah[k]; } portEXIT_CRITICAL(&imu_mux);
  if (at && esp_timer_get_time() - at < 500000) return 1;
  for (int k = 0; k < 3; k++) { v[k] = 0; a[k] = 0; }
  return 0;
}
/* The voltage of the channel that watches a pack (pmon_use 1 the motors', 2 a second), 0 if none or not read. */
static float pmon_volts(int use) {
  if (!HW.pmon_chip) return 0;
  float v[3], a[3], m[3]; pmon_get(v, a, m);
  for (int k = 0; k < 3; k++) if (HW.pmon_use[k] == use) return v[k];
  return 0;
}
static int pmon_watches(int use) {
  if (!HW.pmon_chip) return 0;
  for (int k = 0; k < 3; k++) if (HW.pmon_use[k] == use) return 1;
  return 0;
}
/* The item and the link frame: for each of the three channels what it watches (0 nothing), volts, amps, mAh. */
static void pmon_pack(float out[12]) {
  float v[3], a[3], m[3]; pmon_get(v, a, m);
  for (int k = 0; k < 3; k++) { out[4 * k] = HW.pmon_use[k]; out[4 * k + 1] = v[k]; out[4 * k + 2] = a[k]; out[4 * k + 3] = m[k]; }
}
/* The accelerometer's reading lying still (acc, its average) is 1 g: its gain is set so (acc follows). Only for a
 * reading within 25% of 1 g (more is a wrong range or a moving drone: said, and left as it is). The message in t. */
static void acc_one_g(float acc[3], char *t, int n) {
  const float g0 = 9.80665f, a = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (!(a > 0.75f * g0 && a < 1.25f * g0)) { snprintf(t, n, "accelerometer: %.2f g lying still, not near 1 g (range wrong?): gain kept %.3f", (double)(a / g0), (double)hw_acc_gain()); return; }
  const float k = g0 / a; hw_acc_calibrate(k); for (int i = 0; i < 3; i++) acc[i] *= k;
  snprintf(t, n, "accelerometer: %.3f g lying still; gain now %.3f, so it reads 1 g", (double)(a / g0), (double)hw_acc_gain());
}
/* The gyro's offset: averaged over a second while the drone stands still (skipped if it's moving). 1 if measured,
 * with the accelerometer's average in acc. */
static int gyro_offset(float acc[3]) {
  for (int tries = 0; tries < 5; tries++) {
    double s[3] = { 0 }, s2[3] = { 0 }, sa[3] = { 0 }; int n = 0; fc_imu m;
    for (int k = 0; k < 500; k++) { if (!hw_imu_read(&m)) { for (int i = 0; i < 3; i++) { s[i] += m.gyro[i]; s2[i] += m.gyro[i] * m.gyro[i]; sa[i] += m.acc[i]; } n++; } vTaskDelay(pdMS_TO_TICKS(2)); }
    if (n < 400) { post("gyro offset not measured: the IMU missed readings (the estimator learns it)"); return 0; }
    double var = 0; float b[3]; for (int i = 0; i < 3; i++) { b[i] = (float)(s[i] / n); var += s2[i] / n - (double)b[i] * b[i]; }
    if (var < 3e-4) {
      char t[120]; hw_gyro_calibrate(b); snprintf(t, sizeof t, "gyro offset measured: %.2f %.2f %.2f °/s", b[0] * 57.3, b[1] * 57.3, b[2] * 57.3); post(t);
      for (int i = 0; i < 3; i++) acc[i] = (float)(sa[i] / n);
      if (!hw_acc_calibrated()) { acc_one_g(acc, t, sizeof t); post(t); }   /* (calibrated: its own numbers) */
      return 1;
    }
    post(tries < 4 ? "the drone is moving: measuring the gyro offset again" : "the drone kept moving: flying without a measured gyro offset (the estimator learns it)");
  }
  return 0;
}
/* Not measured (it was moving): the gyro's offset from the calibration (gyro_bias=), if it has one. */
static void gyro_offset_saved(void) {
  if (!HW.gyro_bias[0] && !HW.gyro_bias[1] && !HW.gyro_bias[2]) return;
  hw_gyro_calibrate(HW.gyro_bias); post("gyro offset: the calibrated one (gyro_bias=)");
}
static volatile int imu_recoveries;   /* times the IMU came back (the status line says) */
static void sensor_task(void *arg) {
  int period = 1000 / HW.rate_hz; if (period < 1) period = 1; int level_done = 0;
  if (SENS.imu == 1 || SENS.imu == 3) {
    float acc[3];
    const int still = gyro_offset(acc); if (!still) gyro_offset_saved();
    if (still && HW.level_mode == 0) { float g[4] = { acc[0], acc[1], acc[2], HW.level_yaw }; level_ask(1, g); level_done = 1; }   /* (level=boot: as it sits now is level) */
  }
  if (HW.level_mode == 2) level_ask(2, (float[4]){ HW.level_deg[0], HW.level_deg[1], HW.level_yaw, 0 });
  else if (!level_done && HW.level_yaw != 0) level_ask(4, (float[4]){ HW.level_yaw, 0, 0, 0 });
  if (HW.level_mode == 0 && !level_done) post("level: not measured (it was moving, or no IMU): the IMU mount as the airframe says; `level` measures it when it's still");
  /* An IMU that stops answering (a voltage dip resets it, motor noise wedges the bus) is set up again: first after
   * 10 ms without a reading (in time, if that works at once, for the attitude to hold through it: 50 ms), then
   * less and less often, to every 2 s. What it found is said the first time and every 30 s while it lasts. */
  int fail_ms = 0, next_try_ms = 10, tries = 0; int64_t said_us = -60000000;
  TickType_t last = xTaskGetTickCount(); int tb = 0,tm=0; float mag[3]={0};int64_t mag_us=-1000000;
  for (;;) {
    vTaskDelayUntil(&last, period);
    fc_imu m; memset(&m, 0, sizeof m);
    int64_t us = esp_timer_get_time();
    int ok = hw_imu_read(&m) == 0;
    if (!ok) memset(&m, 0, sizeof m);          /* a failed read: no gyro this sample */
    if (ok) { fail_ms = 0; next_try_ms = 10; tries = 0; }
    else if (HW.imu_driver >= 0 && (fail_ms += period) >= next_try_ms) {
      const int was = SENS.imu; char t[80];
      const int back = hw_imu_recover(&SENS, t, sizeof t) == 0;
      if (back) {
        imu_recoveries++; post(t); fail_ms = 0; next_try_ms = 10; tries = 0;
        float acc[3];   /* found only now: its offset, if it's on the ground */
        if (!was && (SENS.imu == 1 || SENS.imu == 3) && F.state == FC_DISARMED) {
          if (!gyro_offset(acc)) gyro_offset_saved();
          else if (HW.level_mode == 0 && !level_done) { float g[4] = { acc[0], acc[1], acc[2], HW.level_yaw }; level_ask(1, g); level_done = 1; }
        }
        last = xTaskGetTickCount();
      } else {
        static const int wait_ms[] = { 40, 100, 250, 500, 1000, 2000 };
        next_try_ms = fail_ms + wait_ms[tries < 5 ? tries : 5]; tries++;
        if (us - said_us > 30000000) { said_us = us; post(t); }
      }
    }
    float a; int nb = 0;
    if(SENS.baro==2 || SENS.baro==3) nb=hw_baro_read(&a); else if ((tb += period) >= 40) { tb = 0; nb = hw_baro_read(&a); }
    if((tm+=period)>=10) { tm=0;if(hw_mag_read(mag)) mag_us=us; }
    m.have_mag=us-mag_us<100000;memcpy(m.mag,mag,sizeof mag);
    portENTER_CRITICAL(&imu_mux);
    imu_now = m; imu_us = us; imu_seq++; imu_ok = ok; if (nb) { baro_alt = a; baro_new = 1; }
    portEXIT_CRITICAL(&imu_mux);
    if (flight_h) xTaskNotifyGive(flight_h);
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
          if (dt > 0 && dt < 1000000) pm_mah[k] += pa[k] * (float)dt / 3.6e6f;
          pm_v[k] = pv[k]; pm_a[k] = pa[k];
        }
        pm_us = t;
        portEXIT_CRITICAL(&imu_mux);
      } else if (r < 0) { portENTER_CRITICAL(&imu_mux); pm_us = 0; portEXIT_CRITICAL(&imu_mux); }
    }
  }
}

/* ── link task → control loop: the newest command, an airframe to load ── */
static fc_cmd cmd_box; static volatile int cmd_new, keep_new;
static volatile int64_t guided_us = -10000000;   /* when the last guided command came (the Pi's navigation is flying) */
/* what the navigation flies on (RN_LINK_NAV), from the control loop at 100 Hz */
static float nav_box[16]; static volatile int nav_new;
static uint8_t af_box[AIRFRAME_CAP]; static volatile uint32_t af_len; static volatile int af_new, af_result;
static volatile float vbatt, vbatt2;   /* the motors' pack (battery=, else the power monitor's channel for it), a second pack (battery2=, else its channel): 0 not wired */

/* the learning's and the supervisor's frames (link task → control loop), and LTEL (control loop → link task) */
static float exc_box[8 + FC_MAX_MOTORS + FC_MAX_JOINTS], set_box[6 + 3 * FC_MAX_MOTORS + 2 * FC_MAX_JOINTS], model_box[FC_MODEL_MAX];
static volatile int exc_n, set_n, model_n;
static float tune_box[PID_FRAME];
static volatile int tune_n;
static volatile int64_t tune_want_us = -10000000;
static float ltel_box[FC_LTEL_MAX + 4 + PID_STATUS];
static volatile int ltel_n, ltel_tune;
static volatile int64_t want_us = -10000000;
/* the telemetry task's store (the radio task and the link task), and the radio's input */
static tlm_store TS; static tlm_watch TW; static rc_input RCI; static volatile int64_t tlm_want_us = -10000000;
static portMUX_TYPE tlm_mux = portMUX_INITIALIZER_UNLOCKED;
/* What the telemetry reads of the flight state, copied out by the flight task: the radio task runs on the other core,
 * and reading F there while fc_step writes it tears the values (a quaternion half old, a "why" half written). */
static fc_state F_tlm; static volatile int F_tlm_new; static portMUX_TYPE snap_mux = portMUX_INITIALIZER_UNLOCKED;
static void snap_fields(fc_state *d, const fc_state *f) {   /* (just those fields: the whole state is kilobytes) */
  memcpy(d->q, f->q, sizeof d->q); d->vbatt = f->vbatt; d->have_alt = f->have_alt; d->alt_e = f->alt_e; d->vz_e = f->vz_e;
  d->state = f->state; d->att_ok = f->att_ok; d->cmd.guided = f->cmd.guided; d->open_loop = f->open_loop;
  d->A.n_motors = f->A.n_motors; memcpy(d->last_out.motor, f->last_out.motor, sizeof d->last_out.motor); memcpy(d->why, f->why, sizeof d->why);
}
static void snap_put(const fc_state *f) { portENTER_CRITICAL(&snap_mux); snap_fields(&F_tlm, f); F_tlm_new = 1; portEXIT_CRITICAL(&snap_mux); }
static float tlm_in[TLM_PACK_MAX]; static volatile int tlm_in_n;
/* the fleet program on the Pi (fleet.h): what it says back (link task → radio task), and whether it wants the table */
static float peer_out_box[FLEET_OUT_MAX]; static volatile int peer_out_n; static volatile int64_t peer_want_us = -10000000;

/* ── the control loop ── */
static volatile int64_t loop_us, loop_max; static volatile int loop_late;
static fc_out OUT;
static void flight_task(void *arg) {
  const float dt0 = 1.0f / HW.rate_hz;
  int last_state = -1; char last_why[64] = ""; uint32_t last_seq = 0; int64_t last_us = esp_timer_get_time();
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));      /* the sensor task wakes us with a fresh sample */
    int64_t t0 = esp_timer_get_time();
    fc_imu m; int64_t us; uint32_t seq; int nb;
    portENTER_CRITICAL(&imu_mux); m = imu_now; us = imu_us; seq = imu_seq; nb = baro_new; baro_new = 0; m.baro_alt = baro_alt; portEXIT_CRITICAL(&imu_mux);
    if (seq == last_seq) { m.have_gyro = 0; us = t0; }  /* no new sample: none this step (5 ms of these in flight stops it) */
    m.have_baro = nb;                                  /* only a new barometer reading counts */
    if(seq==last_seq && !m.have_gyro) m.have_mag=0;
    /* the time since the last step, as measured (a late step integrates the time that really passed) */
    float dt = (float)(us - last_us) * 1e-6f; last_us = us; last_seq = seq;
    dt = dt < 0.5f * dt0 ? 0.5f * dt0 : dt > 3 * dt0 ? 3 * dt0 : dt;
    if (keep_new) { keep_new = 0; fc_keepalive(&F); }
    if (lvl_req) { int k; float v[4]; portENTER_CRITICAL(&lvl_mux); k = lvl_req; memcpy(v, lvl_val, sizeof v); lvl_req = 0; portEXIT_CRITICAL(&lvl_mux);
      char s[160]; int e = 0;
      if (k == 1) { if (v[3] == v[3]) fc_level_yaw(&F, v[3]); e = fc_level_imu(&F, v); }
      else if (k == 2) e = fc_level_deg(&F, v[0], v[1], v[2]);
      else if (k == 4) e = fc_level_yaw(&F, v[0]);
      else fc_level_none(&F);
      if (e) snprintf(s, sizeof s, "%s", F.why);
      else if (k == 3) snprintf(s, sizeof s, "level: none, the IMU mount as the airframe says");
      else if (k == 1 && !F.have_airframe) snprintf(s, sizeof s, "level: taken (the trim shows once an airframe is loaded)");
      else snprintf(s, sizeof s, "level: trim roll %.1f°, pitch %.1f°, yaw %.0f°%s", (double)F.level_deg[0], (double)F.level_deg[1], (double)F.level_deg[2], k == 1 ? " (to keep it, for a start on a slope: level=ROLL,PITCH, save)" : "");
      post(s); }
    if (safety_req) { int k = safety_req; safety_req = 0; fc_safety(&F, k == 1); }   /* (it says so: F.why) */
    if (cmd_new) { fc_cmd c; portENTER_CRITICAL(&mux); c = cmd_box; cmd_new = 0; portEXIT_CRITICAL(&mux);
      int refuse = !outputs_ok && (c.arm || c.test_motor >= 0);
      if (refuse) { c.arm = 0; c.test_motor = -1; }
      fc_command(&F, &c);
      if (refuse) { const char *w = !F.have_airframe ? "no airframe loaded" : outputs_why; int k = snprintf(F.why, sizeof F.why, "won't arm: ");
        for (int q = 0; w[q] && k < (int)sizeof F.why - 1; q++) F.why[k++] = w[q];
        F.why[k] = 0; } }
    if (af_new) {                                     /* a new airframe: only while disarmed */
      if (F.state != FC_DISARMED) { af_result = -2; }
      else {
        /* just what fc_airframe_load makes of it, as in the simulator (the old airframe's learned model and the
         * supervisor's settings go with it). It reads the whole file before it changes anything, so refused, nothing
         * changes; the outputs it needs are checked first, from its header (magic, version, motors, joints). (No
         * copy of the state to load it into: 8.5 KB the classic ESP32's heap doesn't have with the Pi's UART open.) */
        uint32_t hd[4] = { 0 }; int e = 0; char why[64];
        if (af_len >= 24) memcpy(hd, af_box, sizeof hd);
        if (hd[0] == 0x41424644u && hd[1] == 1 && /* ("DFBA", version 1: fc_core.c) */
            hd[2] >= 1 && hd[2] <= FC_MAX_MOTORS && hd[3] <= FC_MAX_JOINTS
            && !hw_outputs_ok((int)hd[2], (int)hd[3], why, sizeof why)) { snprintf(F.why, sizeof F.why, "%s", why); e = -3; }
        else if (!(e = fc_airframe_load(&F, af_box, af_len))) outputs_ok = 1;
        af_result = e;
      }
      af_new = 0;
    }
    if (exc_n || set_n || model_n) {                  /* the Pi's learning and supervisor */
      static float b[FC_MODEL_MAX]; int n;
      if ((n = exc_n)) { portENTER_CRITICAL(&mux); memcpy(b, exc_box, (size_t)n * 4); exc_n = 0; portEXIT_CRITICAL(&mux); fc_exc(&F, b, n); }
      if ((n = model_n)) { portENTER_CRITICAL(&mux); memcpy(b, model_box, (size_t)n * 4); model_n = 0; portEXIT_CRITICAL(&mux); if (fc_model(&F, b, n)) post("the learning's model doesn't fit this airframe"); }
      if ((n = set_n)) { portENTER_CRITICAL(&mux); memcpy(b, set_box, (size_t)n * 4); set_n = 0; portEXIT_CRITICAL(&mux); fc_set(&F, b, n); }
    }
    if (tune_n) {
      float b[PID_FRAME];
      int n;
      portENTER_CRITICAL(&mux);
      n = tune_n;
      memcpy(b, tune_box, sizeof b);
      tune_n = 0;
      portEXIT_CRITICAL(&mux);
      if (fc_tune(&F, b, n))
        post("tuning transaction rejected");
    }
    rn_host_tick(&H, dt);
    fc_step(&F, &m, dt, vbatt, &OUT);
    static int lt_k = 0;                               /* LTEL: 200 Hz at 921600 baud, 100 at 460800, 50 slower */
    lt_k += HW.link_baud >= 921600 ? 200 : HW.link_baud >= 460800 ? 100 : 50;
    int lt_due = lt_k >= HW.rate_hz; if (lt_due) lt_k -= HW.rate_hz;
    if (lt_due && F.have_airframe && esp_timer_get_time() - want_us < 1000000) {
      static float lt[FC_LTEL_MAX + 4 + PID_STATUS];
      int n = fc_ltel(&F, lt);
      int enhanced = esp_timer_get_time() - tune_want_us < 1000000;
      if (enhanced) {
        n += fc_tuning_sample(&F, lt + n);
        n += fc_tune_status(&F, lt + n);
      }
      portENTER_CRITICAL(&mux);
      memcpy(ltel_box, lt, (size_t)n * 4);
      ltel_n = n;
      ltel_tune = enhanced;
      portEXIT_CRITICAL(&mux);
    }
    static int nav_n = 0; nav_n += 100;
    int nav_due = nav_n >= HW.rate_hz; if (nav_due) nav_n -= HW.rate_hz;
    if (nav_due && m.have_gyro) {   /* 100 Hz: attitude, rates, specific force (body), height */
      float nb[16];
      nb[0] = (float)F.t; nb[1] = (float)F.state; for (int k = 0; k < 4; k++) nb[2 + k] = F.q[k]; for (int k = 0; k < 3; k++) nb[6 + k] = F.w[k];
      /* The estimator on the Pi expects acceleration at the hub, in the same
       * level-trimmed body axes as the attitude and rates from this step. */
      memcpy(nb + 9, F.have_imu && F.have_airframe ? F.fb : m.acc, 3 * sizeof(float));
      nb[12] = F.have_alt ? F.alt_e : 0; nb[13] = (float)F.have_alt; nb[14] = (float)F.att_ok; nb[15] = 0;
      portENTER_CRITICAL(&mux); memcpy(nav_box, nb, sizeof nb); nav_new = 1; portEXIT_CRITICAL(&mux);
    }
    if (F.have_airframe) hw_outputs_set(&OUT, F.A.n_motors, F.A.n_joints); else hw_outputs_safe();
    if(F.have_airframe && outputs_ok && !hw_outputs_ok(F.A.n_motors,F.A.n_joints,outputs_why,sizeof outputs_why)) {
      outputs_ok=0;F.state=FC_CRASHED;snprintf(F.why,sizeof F.why,"%s",outputs_why);memset(OUT.motor,0,sizeof OUT.motor);
    }
    if (F.state != last_state || strcmp(F.why, last_why)) {
      char s[80]; snprintf(s, sizeof s, "%s: %s", fc_state_name(F.state), F.why); post(s);
      last_state = F.state; strcpy(last_why, F.why);
    }
    if (!F_tlm_new) snap_put(&F);                     /* (taken by the radio task, at 100 Hz) */
    int64_t took = esp_timer_get_time() - t0;
    loop_us = took; if (took > loop_max) loop_max = took; if (took > 1000000 / HW.rate_hz) loop_late++;
  }
}

/* ── the link ── */
static uint8_t *img_buf;
static void link_send(uint8_t type, const void *p, uint32_t n) {
  static uint8_t fr[FC_MODEL_MAX * 4 + 16]; uint32_t k = rn_link_frame(fr, sizeof fr, type, p, n);
  if (k) uart_write_bytes(LINK, fr, k);
  if (k && link2) uart_write_bytes(LB_LINK_UART, fr, k);
  if (k && HW.link_mqtt) link_mqtt_send(fr, k);      /* (and over MQTT, when the companion is there) */
}
static void link_send2(uint8_t type, const void *p, uint32_t n) {   /* (the radio task's own buffer) */
  static uint8_t fr[FLEET_PACK_MAX * 4 + 16]; uint32_t k = rn_link_frame(fr, sizeof fr, type, p, n);
  if (k) uart_write_bytes(LINK, fr, k);
  if (k && link2) uart_write_bytes(LB_LINK_UART, fr, k);
  if (k && HW.link_mqtt) link_mqtt_send(fr, k);
}
static void say(const char *text) { link_send(RN_LINK_EVENT, text, (uint32_t)strlen(text)); printf("%s\n", text); }   /* frame first: fly.py then skips the text copy */
/* An answer: to the Pi (over the link), and down the radio when it answers the radio's own text (radio task only:
 * it owns the telemetry store). */
static void report(const char *text) { link_send(RN_LINK_REPORT, text, (uint32_t)strlen(text)); if (radio_h && xTaskGetCurrentTaskHandle() == radio_h) tlm_text(&TS, 6, text); }
static void telemetry(void) {
  float t[36] = { 0 }; const float *R = F.R;
  t[0] = F.t; t[1] = (float)F.state;
  t[2] = atan2f(R[7], R[8]) * 57.29578f; t[3] = -asinf(R[6] < -1 ? -1 : R[6] > 1 ? 1 : R[6]) * 57.29578f; t[4] = atan2f(R[3], R[0]) * 57.29578f;
  for (int k = 0; k < 3; k++) t[5 + k] = F.w[k] * 57.29578f;
  t[8] = F.have_alt ? F.alt_e : 0; t[9] = F.have_alt ? F.vz_e : F.vz_i; t[10] = vbatt;
  t[11] = (float)loop_us; t[12] = (float)loop_max; loop_max = 0;
  t[13] = (float)((SENS.imu == 1 ? 1 : 0) | (SENS.baro ? 2 : 0) | (F.att_ok ? 4 : 0) | (F.holding ? 8 : 0) | (F.have_airframe ? 16 : 0) | (F.safety_off ? 32 : 0) | (F.level_kind ? 64 : 0));
  t[14] = (float)H.act; t[15] = (float)F.trap;
  for (int i = 0; i < FC_MAX_MOTORS; i++) t[16 + i] = OUT.motor[i];
  for (int j = 0; j < FC_MAX_JOINTS; j++) t[28 + j] = OUT.servo[j] * 57.29578f;
  if (HW.tof_addr) {
    float range;
    int64_t sampled;
    portENTER_CRITICAL(&imu_mux); range = tof_range; sampled = tof_us; portEXIT_CRITICAL(&imu_mux);
    if (!sampled || esp_timer_get_time() - sampled > 300000) range = 0;
    link_send(RN_LINK_RANGE, &range, sizeof range);
  }
  if (HW.pmon_chip) { float pw[12]; pmon_pack(pw); link_send(RN_LINK_POWER, pw, sizeof pw); }
  link_send(RN_LINK_TELEM, t, sizeof t);
}
/* The build as the installer compares it with firmware/manifest.json: "firmware COMMIT CHIP flight". */
static void fw_version(char *s, int n) { snprintf(s, (size_t)n, "firmware %s %s flight", esp_app_get_description()->version, CONFIG_IDF_TARGET); }
#define LB_STR_(...) #__VA_ARGS__
#define LB_STR(...) LB_STR_(__VA_ARGS__)
static void setting(const char *line) {
  char s[800];
  if (!strcmp(line, "version")) { fw_version(s, sizeof s); report(s); return; }
  if (!strcmp(line, "show")) {
    hw_describe(&HW, s, sizeof s); report(s);
    snprintf(s,sizeof s,"sensor profiles: imu=%d,%u baro=%d,%u mag=%d,%u",HW.imu_driver,HW.imu_addr,HW.baro_driver,HW.baro_addr,HW.mag_driver,HW.mag_addr);report(s);
    if (memcmp(&HW, &HW_next, sizeof HW)) { strcpy(s, "after a reboot: "); hw_describe(&HW_next, s + 16, sizeof s - 16); report(s); }
    strcpy(s, "radio: "); esp_radio_status(RADIO_IO, s + 7, sizeof s - 7); report(s);   /* (the packet link's counts: read as they are, a count may be a step behind) */
    snprintf(s, sizeof s, "IMU: %s; barometer: %s; compass: %s; %s; flying program slot %d; level trim roll %.1f° pitch %.1f° yaw %.0f° (%s); accelerometer %s %.3f; safety %s", SENS.imu ? SENS.imu_name : "none", SENS.baro ? SENS.baro_name : "none", SENS.mag ? SENS.mag_name : "none", F.have_airframe ? F.why : "no airframe", H.act,
             (double)F.level_deg[0], (double)F.level_deg[1], (double)F.level_deg[2], F.level_kind == 1 ? "measured" : F.level_kind == 2 ? "set" : "none", hw_acc_calibrated() ? "calibrated (acc_bias, acc_scale), gain" : "gain", (double)hw_acc_gain(), F.safety_off ? "OFF" : "on");
    report(s);
    if (imu_recoveries) { snprintf(s, sizeof s, "IMU set up again %d times since start (it stopped answering: check its wiring and supply)", imu_recoveries); report(s); }
    return;
  }
  if (!strcmp(line, "power")) {                       /* the power monitor, a channel each */
    if (!HW.pmon_chip) { report("power: no power monitor (pmon=CHIP,ADDRESS,USE,SHUNT...)"); return; }
    float v[3], a[3], m[3]; int fresh = pmon_get(v, a, m); int k2 = snprintf(s, sizeof s, "power: INA%d at 0x%02x%s", HW.pmon_chip, HW.pmon_addr, fresh ? "" : " not answering (wired? pmon address?)");
    static const char *const what[] = { "", "motors' pack", "second pack", "other" };
    for (int k = 0; k < 3 && k2 < (int)sizeof s; k++) if (HW.pmon_use[k]) k2 += snprintf(s + k2, sizeof s - k2, "; channel %d (%s) %.2f V %.3f A %.0f mAh", k + 1, what[HW.pmon_use[k]], (double)v[k], (double)a[k], (double)m[k]);
    report(s); return;
  }
  if (!strcmp(line, "peers")) {                       /* the other drones: a line each */
    char *ps = malloc(1400); if (!ps) { report("no memory for the peer table"); return; }   /* (on the heap: static DRAM is short on the ESP32) */
    radio_peer_status(ps, 1400);
    for (char *a = ps, *b; a && *a; a = b) { b = strchr(a, '\n'); if (b) *b++ = 0; report(a); }
    free(ps); return;
  }
  if (!strncmp(line, "ping ", 5)) {                   /* ping NODE (its number as "peers" shows it) */
    uint32_t id = (uint32_t)strtoul(line + 5, 0, 16);
    report(radio_peer_ping(id) ? "no such drone (or peers=off): see peers" : "ping sent: its round trip shows in peers"); return;
  }
  if (!strcmp(line, "safety on")) { safety_req = 2; report("safety on"); return; }   /* (any time) */
  if (!strcmp(line, "safety")) { report(F.safety_off ? "safety off: no level check when arming, no crash cut-off (safety on, or a reboot, turns it back on)" : "safety on"); return; }
  if (F.state != FC_DISARMED) { report("disarm first"); return; }
  if (!strcmp(line, "safety off")) { safety_req = 1; report("safety off until safety on or a reboot: no level check when arming, no crash cut-off"); return; }
  if (!strcmp(line, "level none")) { level_ask(3, 0); report("level: none, the IMU mount as the airframe says (until a reboot; level=off keeps it)"); return; }
  { float v[4] = { 0, 0, F.level_deg[2], 0 }; char x;          /* level R,P[,Y], level yaw Y: a trim until a reboot */
    if (sscanf(line, "level yaw %f%c", &v[0], &x) == 1) { level_ask(4, v); report("level: yaw taken; the trim follows (until a reboot: level_yaw=DEG keeps it)"); return; }
    int m = sscanf(line, "level %f,%f,%f%c", &v[0], &v[1], &v[2], &x);
    if (!strncmp(line, "level ", 6) && (m == 2 || m == 3)) { level_ask(2, v); report("level: trim taken; it follows (until a reboot: level=ROLL,PITCH and level_yaw=DEG keep it)"); return; }
    if (!strncmp(line, "level ", 6)) { report("level, level none, level ROLL,PITCH[,YAW], or level yaw DEGREES"); return; } }
  if (!strcmp(line, "level")) {                       /* level now: as it sits is level (half a second, still) */
    double sa[3] = { 0 }, sg = 0; int n = 0; uint32_t seen = 0;
    for (int k = 0; k < 100; k++) {
      fc_imu m; uint32_t sq; int ok; portENTER_CRITICAL(&imu_mux); m = imu_now; sq = imu_seq; ok = imu_ok; portEXIT_CRITICAL(&imu_mux);
      if (ok && sq != seen) { seen = sq; for (int i = 0; i < 3; i++) { sa[i] += m.acc[i]; sg += (double)m.gyro[i] * m.gyro[i]; } n++; }
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (n < 30) { report("level: no IMU readings"); return; }
    if (sg / n > 0.05 * 0.05) { report("level: it's moving; keep it still and try again"); return; }
    float g[4] = { (float)(sa[0] / n), (float)(sa[1] / n), (float)(sa[2] / n), NAN };
    if (!hw_acc_calibrated()) { acc_one_g(g, s, sizeof s); report(s); }
    level_ask(1, g);
    report("level: measured; the trim follows (until a reboot: level=boot measures it at every start)"); return;
  }
  if (!strcmp(line, "imucal")) {                      /* one still pose for the IMU's calibration (LiftLab's Tune) */
    /* A second's average as the chip reads it (its axes, before calibration and the gyro's offset), and whether it
     * held still: "imucal AX AY AZ GX GY GZ", acceleration in mm/s², rotation in 0.1 mrad/s (whole numbers: the
     * answer fits one radio message). LiftLab works out the mount, offsets and gains from several poses. */
    double sa[3] = { 0 }, sg[3] = { 0 }, qa = 0, qg = 0; int n = 0; uint32_t seen = 0;
    for (int k = 0; k < 200; k++) {
      fc_imu m; uint32_t sq; int ok; portENTER_CRITICAL(&imu_mux); m = imu_now; sq = imu_seq; ok = imu_ok; portEXIT_CRITICAL(&imu_mux);
      if (ok && sq != seen && m.have_gyro) {
        float a[3], w[3]; seen = sq; hw_imu_uncal(&m, a, w);
        for (int i = 0; i < 3; i++) { sa[i] += a[i]; sg[i] += w[i]; qa += (double)a[i] * a[i]; qg += (double)w[i] * w[i]; } n++;
      }
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (n < 60) { report("imucal: no IMU readings"); return; }
    double va = qa / n, vg = qg / n; for (int i = 0; i < 3; i++) { sa[i] /= n; sg[i] /= n; va -= sa[i] * sa[i]; vg -= sg[i] * sg[i]; }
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
  if (!strcmp(line, "scan")) { hw_i2c_scan(s, sizeof s); report(s); return; }   /* (disarmed: the probes hold the bus for a moment) */
  if (!strcmp(line, "save")) { report(hw_save(&HW_next) ? "couldn't save the settings" : "saved; reboot to use them"); return; }
  if (!strcmp(line, "reboot")) { report("rebooting"); vTaskDelay(pdMS_TO_TICKS(100)); hw_outputs_safe(); esp_restart(); }
  if (!strcmp(line, "defaults")) { hw_defaults(&HW_next); report("the defaults: no motors or servos wired; save and reboot to use them"); return; }
  char err[96];
  if (hw_set(&HW_next, line, err, sizeof err)) { report(err); return; }
  snprintf(s, sizeof s, "set %s (save, then reboot, to use it)", line); report(s);
}
/* The longest payload each frame type may have: a damaged header can't swallow the frames after it. */
static uint32_t frame_limit(uint8_t type) {
  switch (type) { case RN_LINK_CMD: return 48; case RN_LINK_BENCH_TEST: return 4 * FC_MAX_MOTORS; case RN_LINK_STATUS: return 0; case RN_LINK_SETTING: return 127;
    case RN_LINK_AIRFRAME: return AIRFRAME_CAP; case RN_LINK_PROGRAM: return IMG_CAP;
    case RN_LINK_TUNE:
      return sizeof tune_box;
    case RN_LINK_EXC:
      return sizeof exc_box;
    case RN_LINK_SET:
      return sizeof set_box;
    case RN_LINK_MODEL:
      return sizeof model_box;
    case RN_LINK_WANT:
      return 4;
    case RN_LINK_TLM: return sizeof tlm_in; case RN_LINK_PEER_OUT: return sizeof peer_out_box; }
  return 0;
}
static void link_task(void *arg) {
  static rn_link L; rn_link_init(&L, img_buf, IMG_CAP); L.limit = frame_limit;
  /* The link over MQTT too (link=mqtt): its own parser beside the UART's; programs and airframes still come by UART. */
  static rn_link L2; uint8_t *l2buf = 0, *rx2 = 0; int mqtt = 0;   /* (its buffers on the heap, only when it's on: static DRAM is short on the ESP32) */
  if (HW.link_mqtt) {
    l2buf = malloc(4096); rx2 = malloc(512);
    if (!l2buf || !rx2) say("link=mqtt: no memory; the UART only");
    else if (link_mqtt_start(HW.wifi_ssid, HW.wifi_pass, HW.link_host, HW.link_port, HW.link_prefix, post)) say("link=mqtt didn't start: the UART only");
    else { rn_link_init(&L2, l2buf, 4096); L2.limit = frame_limit; mqtt = 1; }
  }
  /* The Pi on its own UART (link_uart=): it gets the main parser (programs, 40 KB); the USB port a small one of its own. */
  const uart_port_t MAIN = link2 ? (uart_port_t)LB_LINK_UART : LINK;
  static rn_link L3; uint8_t *l3buf = 0, *rx3 = 0; int usb2 = 0; int64_t last_rx3 = 0;
  if (link2) {
    l3buf = malloc(AIRFRAME_CAP); rx3 = malloc(256);
    if (!l3buf || !rx3) say("link_uart: no memory for the USB port's parser; the Pi's UART only");
    else { rn_link_init(&L3, l3buf, AIRFRAME_CAP); L3.limit = frame_limit; usb2 = 1; }
  }
  static uint8_t rx[256];
  int64_t next_t = 0, next_b = 0, telem_us = HW.telem_hz ? 1000000 / HW.telem_hz : 0, last_rx = 0, keep = 0, frame_t0 = 0;
  int prev_state = 0;
  for (;;) {
    { char ev[80]; while (take_event(ev)) say(ev); }
    int n = uart_read_bytes(MAIN, rx, sizeof rx, pdMS_TO_TICKS(5));
    int64_t now = esp_timer_get_time();
    if (n > 0) last_rx = now;
    /* a frame whose bytes stopped coming is dropped, so the next frame isn't taken as its payload */
    if (L.state != 0 && now - last_rx > 50000) { rn_link_reset(&L); prev_state = 0; say("dropped a frame that stopped halfway"); }
    /* a frame running well past the time its length takes at this speed is damaged (commands swallowed as payload) */
    if (L.state == 3 && now - frame_t0 > (int64_t)L.len * 10 * 1000000 / HW.link_baud + 1000000) { rn_link_reset(&L); prev_state = 0; say("dropped a frame that ran over its time"); }
    /* A program takes a while to arrive (40 KB: 3.5 s at 115200 baud), and no commands can come meanwhile: keep flying on
     * the last one while its bytes keep flowing, for as long as a frame that size takes at this speed. A link that
     * stops, or a frame that runs over, still ends in the failsafe; and this never takes it out of the failsafe. */
    if (L.state == 3 && L.type == RN_LINK_PROGRAM && now - last_rx < 50000 && now - frame_t0 < (int64_t)L.len * 10 * 1000000 / HW.link_baud + 500000 && now - keep > 100000) {
      keep = now; keep_new = 1;
    }
    int n2 = mqtt ? link_mqtt_read(rx2, 512) : 0;
    if (mqtt && link_mqtt_resync() && L2.state) rn_link_reset(&L2);   /* (reconnected: no half frame from before) */
    int n3 = usb2 ? uart_read_bytes(LINK, rx3, 256, 0) : 0;
    if (n3 > 0) last_rx3 = now;
    if (usb2 && L3.state != 0 && now - last_rx3 > 50000) rn_link_reset(&L3);   /* (a USB frame that stopped halfway) */
    for (int i = 0; i < n + n2 + n3; i++) {
      int src = i < n ? 0 : i < n + n2 ? 1 : 2; rn_link *Lp = src == 0 ? &L : src == 1 ? &L2 : &L3;
      int type = rn_link_feed(Lp, src == 0 ? rx[i] : src == 1 ? rx2[i - n] : rx3[i - n - n2]);
      if (!src) { if (L.state != 0 && prev_state == 0) frame_t0 = esp_timer_get_time(); prev_state = L.state; }
      if (src == 1 && (type == RN_LINK_PROGRAM || type == RN_LINK_AIRFRAME)) { say("programs and airframes come by the UART (USB), not MQTT"); continue; }
      if (src == 2 && type == RN_LINK_PROGRAM) { say("programs come by the Pi's UART (link_uart), not the USB port"); continue; }
      if (type == RN_LINK_CMD && (Lp->len == 28 || Lp->len == 48)) {   /* the pilot's sticks, or a guided command from the Pi */
        float v[12] = { 0 }; memcpy(v, Lp->buf, Lp->len);
        fc_cmd c = { v[0] > 0.5f, v[1], v[2], v[3], v[4], v[5] >= -0.5f && v[5] < FC_MAX_MOTORS - 0.5f ? (int)(v[5] + 0.5f) : -1, v[6],
                     v[7] > 0.5f, { v[8], v[9], v[10] }, v[11] };
        if (c.guided || Lp->len == 48) guided_us = now;
        portENTER_CRITICAL(&mux); cmd_box = c; cmd_new = 1; portEXIT_CRITICAL(&mux);
      } else if (type == RN_LINK_BENCH_TEST && Lp->len >= 4 && Lp->len % 4 == 0) {   /* several motors at once, each at its own (dfb_pi's motors), disarmed */
        fc_cmd c = { 0 }; c.test_motor = 0; c.test_multi = 1; memcpy(c.test_values, Lp->buf, Lp->len);
        guided_us = now;                                     /* (as a guided command: NAV samples go to the Pi, and a radio here doesn't override it) */
        portENTER_CRITICAL(&mux); cmd_box = c; cmd_new = 1; portEXIT_CRITICAL(&mux);
      } else if (type == RN_LINK_PROGRAM) {
        char s[96]; snprintf(s, sizeof s, "received a program: %u bytes; checking it", (unsigned)Lp->len); say(s);
        int64_t t0 = esp_timer_get_time();
        int e = rn_host_prepare(&H, img_buf, Lp->len);
        if (!e) { snprintf(s, sizeof s, "checked and self-tested in %lld ms", (long long)((esp_timer_get_time() - t0) / 1000)); say(s); }
      } else if (type == RN_LINK_AIRFRAME) {
        memcpy(af_box, Lp->buf, Lp->len); af_len = Lp->len; af_result = 1; af_new = 1;
        while (af_new) vTaskDelay(1);
        if (af_result == -2) say("airframe: disarm first");
        else if (af_result) { char s[96]; snprintf(s, sizeof s, "airframe refused: %s", F.why); say(s); }
        else say(hw_airframe_save(af_box, af_len) ? "airframe loaded, but it couldn't be saved to flash" : "airframe loaded and saved");
      } else if (type == RN_LINK_SETTING) {
        char line[128]; uint32_t k = Lp->len < sizeof line - 1 ? Lp->len : sizeof line - 1; memcpy(line, Lp->buf, k); line[k] = 0; setting(line);
      } else if (type == RN_LINK_STATUS) {
        char s[160]; snprintf(s, sizeof s, "%s: %s; flying slot %d (0 = built-in), candidate %d, phase %d; loop %lld us, over time %d; free heap %u",
                              fc_state_name(F.state), F.why, H.act, H.cand, H.phase, (long long)loop_us, loop_late, (unsigned)esp_get_free_heap_size());
        report(s);
        #define HWM(h) ((h) ? (int)uxTaskGetStackHighWaterMark(h) : -1)
        char m[224]; snprintf(m, sizeof m, "stack never used (bytes): flight %d of 12288, sensors %d of 4096, link %d of 8192, radio %d of 6144 (-1: not running); largest free block %u",
                 HWM(flight_h), HWM(sensor_h), HWM(link_h), HWM(radio_h), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        report(m);
      } else if (type == RN_LINK_EXC || type == RN_LINK_SET || type == RN_LINK_MODEL) {   /* the learning and the supervisor: to the control loop */
        float *box = type == RN_LINK_EXC ? exc_box : type == RN_LINK_SET ? set_box : model_box; volatile int *cnt = type == RN_LINK_EXC ? &exc_n : type == RN_LINK_SET ? &set_n : &model_n;
        portENTER_CRITICAL(&mux); memcpy(box, Lp->buf, Lp->len & ~3u); *cnt = (int)(Lp->len / 4); portEXIT_CRITICAL(&mux);
      } else if (type == RN_LINK_TUNE && Lp->len == sizeof tune_box) {
        portENTER_CRITICAL(&mux);
        memcpy(tune_box, Lp->buf, sizeof tune_box);
        tune_n = PID_FRAME;
        portEXIT_CRITICAL(&mux);
      } else if (type == RN_LINK_WANT) {
        float w = 1; if (Lp->len == 4) memcpy(&w, Lp->buf, 4);
        if (!isfinite(w) || w < 0 || w > 15)
          continue;
        if ((int)w & 1) want_us = now;
        if ((int)w & 2) tlm_want_us = now;
        if ((int)w & 4) peer_want_us = now;
        if (isfinite(w) && (int)w & 8)
          tune_want_us = now;
      } else if (type == RN_LINK_PEER_OUT) { /* the Pi's fleet program: what to
                                                publish and send */
        portENTER_CRITICAL(&tlm_mux); memcpy(peer_out_box, Lp->buf, Lp->len & ~3u); peer_out_n = (int)(Lp->len / 4); portEXIT_CRITICAL(&tlm_mux);
      } else if (type == RN_LINK_TLM) { /* the Pi's tasks' telemetry, for the radio */
        portENTER_CRITICAL(&tlm_mux); memcpy(tlm_in, Lp->buf, Lp->len & ~3u); tlm_in_n = (int)(Lp->len / 4); portEXIT_CRITICAL(&tlm_mux);
      } else if (type < 0)
        say("dropped a damaged or oversized frame");
    }
    now = esp_timer_get_time();
    if (now >= next_b) { next_b = now + 50000; vbatt = HW.batt_pin >= 0 ? hw_battery_read() : pmon_volts(1); vbatt2 = HW.batt2_pin >= 0 ? hw_battery2_read() : pmon_volts(2); }
    int guided = now - guided_us < 1000000;
    if (guided && nav_new) { float nb[16]; portENTER_CRITICAL(&mux); memcpy(nb, nav_box, sizeof nb); nav_new = 0; portEXIT_CRITICAL(&mux); link_send(RN_LINK_NAV, nb, sizeof nb); }
    if (ltel_n) {
      static float lt[FC_LTEL_MAX + 4 + PID_STATUS];
      int k, tt;
      portENTER_CRITICAL(&mux);
      k = ltel_n;
      tt = ltel_tune;
      memcpy(lt, ltel_box, (size_t)k * 4);
      ltel_n = 0;
      portEXIT_CRITICAL(&mux);
      link_send(tt ? RN_LINK_TUNE_LTEL : RN_LINK_LTEL, lt, (uint32_t)k * 4);
    }
    /* the full telemetry: at its rate, or twice a second while the Pi navigates (the link's room goes to RN_LINK_NAV) */
    if (telem_us && now >= next_t) { next_t = now + (guided ? 500000 : telem_us); telemetry(); }
  }
}

/* ── the pilot's radio and the telemetry task ── */
/* The battery's charge as the other drones see it [%], roughly, from the pack voltage (vref: the cells' count at
 * about 4 V each; 3.3–4.2 V a cell); −1: not wired. */
static float batt_pct(float v) {
  if (v <= 0.5f) return -1;
  int cells = (int)(HW.vref / 4.0f + 0.5f); if (cells < 1) cells = 1;
  float p = (v / cells - 3.3f) / 0.9f * 100; return p < 0 ? 0 : p > 100 ? 100 : (float)(int)(p + 0.5f);
}
static void radio_task(void *arg) {
  radio_io *R = RADIO_IO; int radio = R != 0;
  rlink_cfg RL; hw_radio(&HW, &RL);
  static crsf_parser P; static uint8_t rx[128], out[256]; static float pk[TLM_PACK_MAX];
  /* (the telemetry's copy of the flight state, on the heap: static DRAM is short with Wi-Fi. The start-up task's stack
   * comes back to the heap once app_main returns, a moment after this task starts: wait for it rather than give up.) */
  fc_state *Fs = 0;
  for (int k = 0; !Fs && k < 40; k++) { Fs = calloc(1, sizeof *Fs); if (!Fs) vTaskDelay(pdMS_TO_TICKS(50)); }
  if (!Fs) { post("no memory for the telemetry: no radio"); radio_h = 0; vTaskDelete(NULL); }
  tlm_init(&TS); tlm_watch_init(&TW);
  int64_t next_pub = 0, next_rc = 0, next_want = 0, next_pack = 0, next_peer = 0;
  for (;;) {
    int n = radio ? R->read(R, rx, sizeof rx, 2) : (vTaskDelay(pdMS_TO_TICKS(5)), 0); if (n < 0) n = 0;
    int64_t now = esp_timer_get_time(); double t = now * 1e-6;
    for (int i = 0; i < n; i++) tlm_crsf_input(&P, rx[i], &RCI, t);
    { static uint32_t text_seen; if (RCI.text_n != text_seen) { text_seen = RCI.text_n; setting(RCI.text); } }   /* the radio's text: a settings line, its answer down the radio (report) */
    int guided = now - guided_us < 1000000;                  /* the Pi's navigation flies it */
    if (radio && !guided) {                                  /* angle mode: the sticks, while the channels come */
      fc_cmd c; if (!rc_stick_cmd(&RCI, t, &c)) { portENTER_CRITICAL(&mux); cmd_box = c; cmd_new = 1; portEXIT_CRITICAL(&mux); }
    }
    if (radio && guided && now >= next_rc) { next_rc = now + 20000; float r[RC_PACK_N]; rc_pack(&RCI, t, r); link_send2(RN_LINK_RC, r, sizeof r); }
    if (tlm_in_n) { int k; portENTER_CRITICAL(&tlm_mux); k = tlm_in_n; memcpy(pk, tlm_in, (size_t)k * 4); tlm_in_n = 0; portEXIT_CRITICAL(&tlm_mux); tlm_unpack(&TS, pk, k, t); }
    if (now >= next_pub) { next_pub = now + 10000; if (F_tlm_new) { portENTER_CRITICAL(&snap_mux); snap_fields(Fs, &F_tlm); F_tlm_new = 0; portEXIT_CRITICAL(&snap_mux); } tlm_from_core(&TS, &TW, Fs, t); if (HW.batt2_pin >= 0 || pmon_watches(2)) { float pv2[1] = { vbatt2 }; tlm_put(&TS, TLM_PACKS, pv2, 1, t); } if (HW.pmon_chip) { float pw[12]; pmon_pack(pw); tlm_put(&TS, TLM_POWER, pw, 12, t); } if (radio) tlm_from_link(&TS, &RCI, t); }
    if (now >= next_peer) {                                  /* the other drones: what we publish, 10 times a second */
      float pv[3] = { (float)Fs->state, batt_pct(Fs->vbatt), Fs->have_alt ? Fs->alt_e : 0 };
      next_peer = now + 100000; radio_peer_poll(pv, 3);
      if (now - peer_want_us < 1000000) { static float pk[FLEET_PACK_MAX]; int k = radio_peer_pack(pv, pk); if (k) link_send2(RN_LINK_PEER, pk, (uint32_t)k * 4); }   /* the table, to the Pi's fleet program */
    } else radio_peer_poll(0, 0);
    if (peer_out_n) { static float po[FLEET_OUT_MAX]; int k; portENTER_CRITICAL(&tlm_mux); k = peer_out_n; memcpy(po, peer_out_box, (size_t)k * 4); peer_out_n = 0; portEXIT_CRITICAL(&tlm_mux); radio_peer_apply(po, k); }
    if (radio) {
      const rlink_cfg *Lnow = radio_mux_is(R) ? radio_mux_link(R) : &RL;   /* (two links: the room of the one it goes by now) */
      int m = tlm_service(&TS, &tlm_crsf, t, rlink_budget_now(Lnow, &RCI, t), out, sizeof out); if (m) R->write(R, out, m);
      if (now >= next_want) { next_want = now + 500000; float w = 2; link_send2(RN_LINK_WANT, &w, 4); }   /* the Pi's items, please */
    } else if (now - tlm_want_us < 1000000 && now >= next_pack) {   /* the Pi runs the telemetry: our items go there */
      next_pack = now + 50000; int k = tlm_pack(&TS, pk, TLM_PACK_MAX); if (k) link_send2(RN_LINK_TLM, pk, (uint32_t)k * 4);
    }
  }
}

/* One radio link as set (radio_io.h), started; 0: it didn't (said why). */
static radio_io *radio_start1(const rlink_cfg *L) {
  if (L->kind == RLINK_ELRS) return radio_elrs_start(&HW);
  return L->kind == RLINK_ESPNOW ? radio_espnow_start(L, PLINK_DRONE, HW.bind, post)
       : L->kind == RLINK_SERIAL ? radio_uart_start(L, PLINK_DRONE, HW.bind, LB_RADIO_UART, HW.crsf_tx, HW.crsf_rx, post)   /* (the receiver's pins: the line's) */
       : L->kind == RLINK_NRF24 ? radio_nrf24_start(L, PLINK_DRONE, HW.bind, HW.nrf_pin, post)
       : L->kind == RLINK_BLE ? radio_ble_start(L, PLINK_DRONE, HW.bind, post)
       : radio_wifi_start(L, PLINK_DRONE, HW.bind, HW.wifi_ssid, HW.wifi_pass, 0, post);
}
static double radio_now(void) { return esp_timer_get_time() * 1e-6; }
/* The radio the settings ask for, started (with radio2=, both, as one: fc/radio_mux.h); 0: none. */
static radio_io *radio_start(void) {
  rlink_cfg L, L2; hw_radio(&HW, &L); int two = !hw_radio2(&HW, &L2);
  if (L.kind != RLINK_BLE && !(two && L2.kind == RLINK_BLE)) radio_ble_release();   /* (Bluetooth's memory back to the heap: not this time) */
  int packets = L.kind != RLINK_ELRS || (two && L2.kind != RLINK_ELRS);
  if (packets && rcfg_bind_default(HW.bind)) printf("WARNING: the binding phrase is the default (liftlab): anyone who knows it can fly this drone. set bind=YOUR PHRASE (the same on the command module)\n");
  int uart = L.kind == RLINK_ELRS || L.kind == RLINK_SERIAL || (two && (L2.kind == RLINK_ELRS || L2.kind == RLINK_SERIAL));
  if (HW.crsf_rx >= 0 && !uart) printf("(crsf=%d,%d is set, but this radio is the ESP32's own: those pins stay free)\n", HW.crsf_rx, HW.crsf_tx);
  radio_io *R = radio_start1(&L), *R2 = two ? radio_start1(&L2) : 0;
  if (two && R && R2) {
    radio_io *M = radio_mux_open(R, &L, R2, &L2, LMUX_DRONE, radio_now);
    if (M) R = M; else printf("radio: no memory for two links: the first only\n");
  } else if (two && !R && R2) { printf("radio: the first link didn't start: the second alone\n"); R = R2; }
  else if (two && !R2) printf("radio: the second link didn't start: the first alone\n");
  printf("radio: %s; free heap %u bytes\n", R ? R->name : "DIDN'T START (see the next messages): no pilot's radio", (unsigned)esp_get_free_heap_size());
  return R;
}

/* The link's UARTs: the USB port's, and the Pi's own (link_uart=). */
static void link_uart_setup(void) {
  printf("link: %ld baud from here on\n", (long)HW.link_baud); fflush(stdout); vTaskDelay(pdMS_TO_TICKS(20));
  /* The UARTs' buffers come from the same ~50 KB of heap as the tasks below: the Pi's own UART (link_uart=) gets 2+2 KB
   * (the link task reads it every 5 ms); the USB port's then only carries settings, airframes and the console. */
#if LB_LINK_UART >= 0
  const int own = HW.link_tx >= 0;
#else
  const int own = 0;
#endif
  uart_driver_install(LINK, own ? 512 : 8192, own ? 1024 : 8192, 0, NULL, 0);
  uart_set_baudrate(LINK, (uint32_t)HW.link_baud);
  uart_vfs_dev_use_driver(LINK);
#if LB_LINK_UART >= 0
  if (HW.link_tx >= 0) {   /* the Pi on pins of its own */
    uart_config_t uc = { .baud_rate = HW.link_baud, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT };
    esp_err_t e = uart_driver_install(LB_LINK_UART, 2048, 2048, 0, NULL, 0);   /* (read every 5 ms: 460 bytes at 921600 baud) */
    if (e == ESP_OK) e = uart_param_config(LB_LINK_UART, &uc);
    if (e == ESP_OK) e = uart_set_pin(LB_LINK_UART, HW.link_tx, HW.link_rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (e == ESP_OK) { link2 = 1; printf("link: the Pi on GPIO %d (TX), GPIO %d (RX); the USB port keeps the console\n", HW.link_tx, HW.link_rx); }
    else printf("link_uart: %s; the Pi's link stays on the USB port's UART\n", esp_err_to_name(e));
  }
#endif
}
#include "rt_esp.inc"

void app_main(void) {
  /* Outputs first: every ESC at its minimum pulse from the start. */
  if (nvs_flash_init() != ESP_OK) { nvs_flash_erase(); nvs_flash_init(); }
  hw_load(&HW); HW_next = HW;
  char log[200];
  int oe = hw_outputs_init(&HW, log, sizeof log);
  { char v[80]; fw_version(v, sizeof v); printf("\n\nLiftLab flight controller\n%s\n%s\n", v, log); }
  if (oe) printf("OUTPUTS DIDN'T START: motors stay off\n");
  if (!hw_outputs_wired(&HW)) printf("no motors or servos wired: no pin is driven until the wiring is sent (this chip's usual motor pins: motors=" LB_STR(LB_MOTOR_PINS) ")\n");

  int se = hw_sensors_init(&HW, &SENS, log, sizeof log);
  printf("IMU: %s\nbarometer: %s\n%s%s", SENS.imu ? SENS.imu_name : "none", SENS.baro ? SENS.baro_name : "none (the throttle stick sets vertical acceleration; the failsafe descent is rough)", log, log[0] ? "\n" : "");
  printf("compass: %s\n",SENS.mag ? SENS.mag_name : "none");
  if (SENS.imu == 2) printf("The LIS3DH has no gyro: this board can't fly (it won't arm). Motor tests and telemetry work. Add an MPU-6050 (GY-521) for flying.\n");
  if (se) printf("no IMU: it won't arm\n");
  if ((HW.batt_pin >= 0 || HW.batt2_pin >= 0) && hw_battery_init(&HW)) printf("battery: GPIO %d / %d isn't an ADC1 pin\n", HW.batt_pin, HW.batt2_pin);
  if (HW.rt_mode && !rt_main()) return;   /* mode=runtime: the IDE's programs and nothing else (rt_esp.inc); if it can't start, the flight firmware */

  /* The pilot's radio before the program slots: Wi-Fi takes its memory first (the slots fit in what's left; one
   * slot fewer for programs from the Pi, maybe, but the drone can still be flown). Its news comes after the link starts. */
  RADIO_IO = radio_start();
  if (hw_peers(&HW)) radio_peer_start(hw_peers(&HW), HW.fleet, post);   /* (the other drones: ESP-NOW beside it) */

  /* The program slots: the built-in program's steps in IRAM, one slot for programs from the Pi (two if there's room). */
  int32_t asz; memcpy(&asz, rn_builtin_img + 8, 4); uint32_t acap = (uint32_t)asz + 512;
  int32_t cwords; memcpy(&cwords, rn_builtin_img + 16, 4);
  float *a0 = heap_caps_malloc(acap * 4, MALLOC_CAP_8BIT);
  int32_t *c0 = heap_caps_malloc((size_t)cwords * 4, MALLOC_CAP_EXEC | MALLOC_CAP_32BIT);
  img_buf = heap_caps_malloc(IMG_CAP, MALLOC_CAP_8BIT);
  float *a1 = img_buf ? heap_caps_malloc(acap * 4, MALLOC_CAP_8BIT) : NULL;
  int32_t *c1 = a1 ? heap_caps_malloc(CODE_CAP * 4, MALLOC_CAP_EXEC | MALLOC_CAP_32BIT) : NULL;
  if (!c1) { free(a1); a1 = NULL; }
  float *a2 = c1 ? heap_caps_malloc(acap * 4, MALLOC_CAP_8BIT) : NULL;
  int32_t *c2 = a2 ? heap_caps_malloc(CODE_CAP * 4, MALLOC_CAP_EXEC | MALLOC_CAP_32BIT) : NULL;
  if (a2 && !c2) { free(a2); a2 = NULL; }
  float *pools[3] = { calloc(POOL_CAP, 4), calloc(POOL_CAP, 4), calloc(POOL_CAP, 4) };
  float *arenas[3] = { a0, a1, a2 }; int32_t *codes[3] = { c0, c1, c2 };
  H.event = host_event; H.lock = host_lock;
  int e = a0 ? rn_host_init(&H, rn_builtin_img, rn_builtin_len, arenas, acap, codes, CODE_CAP, pools, POOL_CAP) : RN_E_TOO_BIG;
  printf("flight program: %s (%s)\n", rn_error_text(e), a2 ? "two slots for programs from the Pi" : a1 ? "one slot for programs from the Pi" : "built-in only");
  if (e) { printf("THE FLIGHT PROGRAM DIDN'T LOAD: motors stay off\n"); return; }
  if (fc_init(&F, &H)) { printf("flight code: %s\n", F.why); return; }
  F.vref = HW.vref; F.batt_wired = HW.batt_pin >= 0;

  /* The airframe from flash. */
  uint32_t afl = 0;   /* read into the program receive buffer, which isn't in use yet */
  if (img_buf && !hw_airframe_load(img_buf, AIRFRAME_CAP, &afl) && !fc_airframe_load(&F, img_buf, afl)) {
    outputs_ok = hw_outputs_ok(F.A.n_motors, F.A.n_joints, outputs_why, sizeof outputs_why);
    printf("%s\n%s\n", F.why, outputs_ok ? "every motor and servo has an output" : outputs_why);
  } else printf("no airframe yet: send one from the simulator (fly.py airframe FILE.dfa)\n");
  if (!img_buf) { printf("no memory for the link: this build can't run here\n"); return; }
  printf("control loop %d Hz on core %d; telemetry %d Hz; free heap %u bytes\n\n", HW.rate_hz, LB_FLIGHT_CPU, HW.telem_hz, (unsigned)esp_get_free_heap_size());

  link_uart_setup();
  /* (a task that can't start for want of memory says so, rather than leave the others to crash on its absence) */
  if (xTaskCreatePinnedToCore(flight_task, "flight", 12288, NULL, configMAX_PRIORITIES - 1, &flight_h, LB_FLIGHT_CPU) != pdPASS) {
    printf("NO MEMORY FOR THE CONTROL LOOP: motors stay off (free heap %u bytes)\n", (unsigned)esp_get_free_heap_size()); return;
  }
  if (xTaskCreatePinnedToCore(sensor_task, "sensors", 4096, NULL, configMAX_PRIORITIES - 2, &sensor_h, 0) != pdPASS) printf("no memory for the sensor task\n");
  if (xTaskCreatePinnedToCore(link_task, "link", 8192, NULL, 5, &link_h, 0) != pdPASS) printf("no memory for the link task\n");
  if (xTaskCreatePinnedToCore(radio_task, "radio", 6144, NULL, 4, &radio_h, 0) != pdPASS) printf("no memory for the radio task\n");
  printf("tasks started; free heap %u bytes\n", (unsigned)esp_get_free_heap_size());
  if (rt_fail[0]) post(rt_fail);   /* (mode=runtime, but the runtime didn't start: the Pi hears why) */
}
