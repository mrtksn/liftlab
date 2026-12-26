/* Portable wiring defaults, settings validation and diagnostics. */
#include "hw.h"
#include "esp_board.h"
#include "ina.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The defaults: no motors and no servos. A fresh board (or one whose saved wiring was refused) drives no pin until the
 * wiring says which: an ESC's idle pulse (1000 µs at 400 Hz: 40% duty) on a pin that turns out to be an H-bridge or
 * MOSFET input would spin that motor. The chip's usual pins (LB_MOTOR_PINS, LB_SERVO_PINS) are only suggested. */
static void no_drives(hw_config *c) {
  for (int i = 0; i < HW_MAX_DRIVES; i++) { c->drive_kind[i] = HW_DRIVE_NONE; c->drive_brake[i] = 3; c->drive_stop[i] = HW_STOP_ZERO; c->drive_lo[i] = -1; c->drive_hi[i] = 1; }
  memset(c->drive_pin, -1, sizeof c->drive_pin);
}
static void no_encoders(hw_config *c) { memset(c->enc_pin, -1, sizeof c->enc_pin); for (int i = 0; i < HW_MAX_ENC; i++) c->enc_counts[i] = 0; }
void hw_defaults(hw_config *c) {
  memset(c, 0, sizeof *c);
  c->version = HW_VERSION;
  no_drives(c); no_encoders(c); c->bus_tx = c->bus_rx = c->bus_dir = c->can_tx = c->can_rx = -1; c->bus_baud = 1000000; c->can_kbps = 1000;
  memset(c->motor_pin, -1, sizeof c->motor_pin); memset(c->servo_pin, -1, sizeof c->servo_pin);
  memset(c->motor_max_pct,100,sizeof c->motor_max_pct);c->brushed_hz=20000;
  c->esc_hz = 400; c->esc_min_us = 1000; c->esc_max_us = 2000;
  for (int j = 0; j < HW_MAX_SERVOS; j++) { c->servo_center_us[j] = 1500; c->servo_us_per_rad[j] = 500.0f / (float)(M_PI / 4); }   /* ±500 µs = ±45° */
  c->sda = LB_SDA; c->scl = LB_SCL;
  c->batt_pin = -1; c->batt_divider = 11.0f; c->batt2_pin = -1; c->batt2_divider = 11.0f;
  c->imu_pwr_pin = -1; c->imu_pwr_on = 1;
  for (int i = 0; i < 3; i++) c->acc_scale[i] = 1;
  c->pmon_chip = 0; c->pmon_addr = 0x40; for (int i = 0; i < 3; i++) c->pmon_shunt[i] = 0.1f;
  c->rt_hb_ms = 500;
  c->rate_hz = LB_RATE; c->link_baud = 921600;
  c->mag_driver = -1; for (int i=0;i<3;i++) { c->mag_matrix[4*i]=1; c->mag_scale[i]=1; }
  c->crsf_rx = c->crsf_tx = -1; for (int i = 0; i < 5; i++) c->nrf_pin[i] = -1; c->radio2_kind = -1;   /* (retired: none) */
  c->link_tx = c->link_rx = -1;
}
int hw_outputs_wired(const hw_config *c) {
  int n = 0; for (int i = 0; i < HW_MAX_MOTORS; i++) n += c->motor_pin[i] >= 0; for (int j = 0; j < HW_MAX_SERVOS; j++) n += c->servo_pin[j] >= 0;
  for (int i = 0; i < HW_MAX_DRIVES; i++) n += c->drive_kind[i] != HW_DRIVE_NONE;
  return n;
}
/* What usually answers at an I2C address: a guess from the address alone ("show" says what was identified). */
const char *hw_i2c_name(int a) {
  switch (a) {
    case 0x0C: return "AK8963 compass (an MPU-9250's): no driver";
    case 0x0D: return "QMC5883L compass: no driver yet";
    case 0x1E: return "HMC5883L compass";
    case 0x2C: return "QMC5883P or QMC7983 compass (QMC7983: mag=2)";
    case 0x2D: return "QMC7983 compass";
    case 0x18: case 0x19: return "LIS3DH accelerometer";
    case 0x29: return "VL53L0X rangefinder: no driver";
    case 0x52: return "possible TOF250 rangefinder";
    case 0x3C: case 0x3D: return "OLED display";
    case 0x40: return "INA219, INA226 or INA3221 power monitor, or a PCA9685";
    case 0x41: case 0x42: case 0x43: case 0x44: case 0x45: return "INA219, INA226 or INA3221 power monitor";
    case 0x48: case 0x49: case 0x4A: case 0x4B: return "ADS1115 or a temperature sensor";
    case 0x53: return "ADXL345 accelerometer: no driver";
    case 0x68: case 0x69: return "MPU-6050 family IMU (or a clock chip)";
    case 0x76: return "BMP280/BME280 barometer";
    case 0x77: return "BMP180, BMP280 or BME280 barometer";
    default: return "unknown";
  }
}
static int parse_list(const char *s, float *v, int max) {
  int n = 0; char *end;
  while (*s && n < max) { v[n] = strtof(s, &end); if (end == s) return -1; n++; s = end; while (*s == ',' || *s == ' ') s++; }
  return *s ? -1 : n;
}
/* GPIOs an ESP32 (WROOM) can drive an output on: not the flash pins (6–11), not UART0 (1, 3), not input-only (34–39),
 * and not the boot-strapping pins (0, 2, 5, 12, 15): something wired there can stop it booting, and some of them
 * toggle during boot, which an ESC could take as a pulse. */
static int pin_ok(int p) { return p == -1 || lb_output_pin(p); }
/* A bridge's pins, by its kind (PWM and direction: without a direction pin, a MOSFET that turns it one way), and how many
 * of them take PWM */
static int drive_pins(const hw_config *c, int i) { const int k = c->drive_kind[i]; return k == HW_DRIVE_PWM_DIR ? 1 + (c->drive_pin[1][i] >= 0 || c->drive_lo[i] < 0) : k == HW_DRIVE_IN_IN ? 2 : k == HW_DRIVE_PWM_IN_IN ? 3 : 0; }
static int drive_pwm(int kind) { return kind == HW_DRIVE_IN_IN ? 2 : kind == HW_DRIVE_PWM_DIR || kind == HW_DRIVE_PWM_IN_IN ? 1 : 0; }
/* The joints' motors, encoders and buses. A drive's settings are looked at once it has a kind, an encoder's once it has
 * counts: they come one line at a time (drives= and enc_counts= last). */
static int check_joints(const hw_config *c, char *err, int errn) {
  if (c->bus_tx >= 0 || c->bus_rx >= 0) {
    if (!lb_output_pin(c->bus_tx) || !lb_input_pin(c->bus_rx) || !pin_ok(c->bus_dir)) { snprintf(err, errn, "servo_bus=TX,RX,DIR,BAUD: a free output pin, a free input pin, an output pin or -1"); return -1; }
    if (c->bus_baud < 9600 || c->bus_baud > 4000000) { snprintf(err, errn, "servo_bus: 9600 to 4000000 baud"); return -1; }
  }
  if ((c->can_tx >= 0 || c->can_rx >= 0) && (!lb_output_pin(c->can_tx) || !lb_input_pin(c->can_rx))) { snprintf(err, errn, "can=TX,RX,KBPS: a free output pin and a free input pin"); return -1; }
  if (c->can_kbps != 125 && c->can_kbps != 250 && c->can_kbps != 500 && c->can_kbps != 1000) { snprintf(err, errn, "can: 125, 250, 500 or 1000 kbit/s"); return -1; }
  for (int j = 0; j < HW_MAX_SERVOS; j++) if (c->servo_stop[j] > HW_STOP_OFF) { snprintf(err, errn, "servo_stop: 0 its middle, 1 holds, 2 lets go"); return -1; }
  for (int i = 0; i < HW_MAX_DRIVES; i++) {
    const int k = c->drive_kind[i]; if (!k) continue;
    if (k > HW_DRIVE_CAN) { snprintf(err, errn, "drives: 1 to 5"); return -1; }
    for (int p = 0; p < drive_pins(c, i); p++) if (!lb_output_pin(c->drive_pin[p][i])) { snprintf(err, errn, "drive %d: drive_%c= needs an output GPIO for it%s", i + 1, "abc"[p], k == HW_DRIVE_PWM_DIR && p ? " (or drive_lo=0: one way)" : ""); return -1; }
    if (!isfinite(c->drive_lo[i]) || !isfinite(c->drive_hi[i]) || !(c->drive_lo[i] < c->drive_hi[i]) || c->drive_lo[i] > 0 || c->drive_hi[i] < 0) { snprintf(err, errn, "drive %d: drive_lo= to drive_hi= is a range around 0", i + 1); return -1; }
    if (drive_pwm(k) && (c->drive_lo[i] < -1 || c->drive_hi[i] > 1)) { snprintf(err, errn, "drive %d: a bridge takes -1 to 1", i + 1); return -1; }
    if (c->drive_stop[i] > HW_STOP_OFF || (drive_pwm(k) && c->drive_stop[i] == HW_STOP_HOLD)) { snprintf(err, errn, "drive %d: drive_stop= 0 stands still, 1 holds (on a bus), 2 lets go", i + 1); return -1; }
    if ((k == HW_DRIVE_SERIAL && c->bus_tx < 0) || (k == HW_DRIVE_CAN && c->can_tx < 0)) { snprintf(err, errn, "drive %d is on the %s bus: set %s first", i + 1, k == HW_DRIVE_CAN ? "CAN" : "serial", k == HW_DRIVE_CAN ? "can=" : "servo_bus="); return -1; }
  }
  int ne = 0;
  for (int i = 0; i < HW_MAX_ENC; i++) {
    if (!isfinite(c->enc_counts[i]) || c->enc_counts[i] < 0 || c->enc_counts[i] > 1e6f) { snprintf(err, errn, "enc_counts: counts a turn, up to 1000000"); return -1; }
    if (c->enc_counts[i] <= 0) continue;
    if (i && c->enc_counts[i - 1] <= 0) { snprintf(err, errn, "enc_counts: one after the other, expected no gap"); return -1; }
    if (!lb_input_pin(c->enc_pin[0][i]) || !lb_input_pin(c->enc_pin[1][i])) { snprintf(err, errn, "encoder %d: enc_a= and enc_b= need an input GPIO for it", i + 1); return -1; }
    ne++;
  }
  if (ne > (int)LB_ENCODERS) { snprintf(err, errn, "%d encoders: this chip can't count more than %d", ne, (int)LB_ENCODERS); return -1; }
  return 0;
}
/* How many channels the power monitor may have, and whether a sensor looked for on its own could sit at address a */
static int pmon_channels(const hw_config *c) { return c->pmon_chip == HW_PMON_CODE ? 3 : lb_ina_channels(c->pmon_chip); }
static int auto_takes(const hw_config *c, int a) {
  const int auto_imu = !c->imu_addr && (((c->imu_driver == 0 || c->imu_driver == 1 || c->imu_driver == 3) && a == 0x68)
      || ((c->imu_driver == 0 || c->imu_driver == 1) && a == 0x69)
      || ((c->imu_driver == 0 || c->imu_driver == 2) && (a == 0x18 || a == 0x19)));
  const int auto_baro = !c->baro_addr && (((c->baro_driver == 0 || c->baro_driver == 1) && a == 0x76) || (c->baro_driver >= 0 && a == 0x77));
  const int auto_mag = !c->mag_addr && ((c->mag_driver >= 0 && c->mag_driver != 2 && a == 0x1e)
      || ((c->mag_driver == 0 || c->mag_driver == 2) && (a == 0x2c || a == 0x2d)));
  return auto_imu || auto_baro || auto_mag;
}
/* The wiring as a whole: no pin used twice, the ESC's longest pulse fits its period. */
int hw_check(const hw_config *c, char *err, int errn) {
  for (int i = 0; i < HW_MAX_MOTORS; i++) if (!pin_ok(c->motor_pin[i])) { snprintf(err, errn, "reserved motor pin"); return -1; }
  for (int i = 0; i < HW_MAX_SERVOS; i++) if (!pin_ok(c->servo_pin[i])) { snprintf(err, errn, "reserved servo pin"); return -1; }
  if (!pin_ok(c->imu_pwr_pin) || (c->imu_pwr_on != 0 && c->imu_pwr_on != 1)) { snprintf(err, errn, "imu_power: an output GPIO and the level that powers it (1 or 0)"); return -1; }
  if (!lb_output_pin(c->sda) || !lb_output_pin(c->scl) || (c->batt_pin >= 0 && !lb_adc_pin(c->batt_pin)) || (c->batt2_pin >= 0 && !lb_adc_pin(c->batt2_pin))) {
    snprintf(err, errn, "reserved sensor pin"); return -1;
  }
  if ((c->link_tx >= 0) != (c->link_rx >= 0) || (c->link_tx >= 0 && (LB_LINK_UART < 0 || !lb_output_pin(c->link_tx) || !lb_input_pin(c->link_rx)))) {
    snprintf(err, errn, LB_LINK_UART < 0 ? "link_uart: this chip has no spare UART (the link stays on the USB port's)" : "link_uart=TX,RX: a free output pin and a free input pin"); return -1;
  }
  const int ds[3]={c->imu_driver,c->baro_driver,c->mag_driver}; const int as[3]={c->imu_addr,c->baro_addr,c->mag_addr};
  for(int i=0;i<3;i++) { if(ds[i]<-1 || ds[i]>4 || (as[i] && (as[i]<8 || as[i]>119))) { snprintf(err,errn,"invalid sensor driver/address"); return -1; }
    for(int j=0;j<i;j++) if(ds[i]>=0 && ds[j]>=0 && as[i] && as[i]==as[j]) { snprintf(err,errn,"I2C address used twice"); return -1; } }
  const int a = c->tof_addr;
  if (a) {
    if (a < 8 || a > 0x77) { snprintf(err, errn, "invalid TOF250 I2C address"); return -1; }
    for (int i = 0; i < 3; i++) if (ds[i] >= 0 && as[i] == a) { snprintf(err, errn, "I2C address used twice"); return -1; }
    if (auto_takes(c, a)) { snprintf(err, errn, "I2C address reserved by an automatic sensor address"); return -1; }
  }
  if (c->pmon_chip) {   /* the power monitor (pmon=, ina.h; a driver in code: any address) */
    const int pa = c->pmon_addr, nch = pmon_channels(c), code = c->pmon_chip == HW_PMON_CODE;
    if (!nch) { snprintf(err, errn, "pmon: the chip is 219, 226 or 3221, or 1: its driver in code"); return -1; }
    if (code && (pa < 8 || pa > 119)) { snprintf(err, errn, "pmon: an I2C address, 8-119"); return -1; }
    if (code && auto_takes(c, pa)) { snprintf(err, errn, "I2C address reserved by an automatic sensor address"); return -1; }
    if (!code && (pa < 0x40 || pa > (c->pmon_chip == LB_INA3221 ? 0x43 : 0x4F))) { snprintf(err, errn, "pmon: an INA%d answers at 0x40-0x%X", c->pmon_chip, c->pmon_chip == LB_INA3221 ? 0x43 : 0x4F); return -1; }
    if (pa == c->tof_addr) { snprintf(err, errn, "I2C address used twice"); return -1; }
    for (int i = 0; i < 3; i++) if (ds[i] >= 0 && as[i] == pa) { snprintf(err, errn, "I2C address used twice"); return -1; }
    int used = 0, roles = 0;
    for (int k = 0; k < 3; k++) {
      const int u = c->pmon_use[k];
      if (u < 0 || u > 3) { snprintf(err, errn, "pmon: channel %d watches 0 (nothing), 1, 2 or 3", k + 1); return -1; }
      if (u && k >= nch) { snprintf(err, errn, "pmon: channel %d can't be used on an INA%d", k + 1, c->pmon_chip); return -1; }
      if (u && (!isfinite(c->pmon_shunt[k]) || c->pmon_shunt[k] < 0.0001f || c->pmon_shunt[k] > 10)) { snprintf(err, errn, "pmon: a shunt of 0.0001-10 ohms"); return -1; }
      if (u == 1 || u == 2) { if (roles & u) { snprintf(err, errn, "pmon: one channel each for the motors' pack and the second pack"); return -1; } roles |= u; }
      used += u > 0;
    }
    if (!used) { snprintf(err, errn, "pmon: no channel in use"); return -1; }
  }
  for(int i=0;i<3;i++) if(!isfinite(c->mag_bias[i]) || !isfinite(c->mag_scale[i]) || c->mag_scale[i]<0.01f || c->mag_scale[i]>100) { snprintf(err,errn,"invalid compass calibration"); return -1; }
  for(int i=0;i<9;i++) if(!isfinite(c->mag_matrix[i]) || fabsf(c->mag_matrix[i])>1.001f) { snprintf(err,errn,"invalid compass rotation");return -1; }
  for (int i = 0; i < 3; i++) if (!isfinite(c->acc_bias[i]) || fabsf(c->acc_bias[i]) > 4 || !(c->acc_scale[i] > 0.7f && c->acc_scale[i] < 1.4f) || !isfinite(c->gyro_bias[i]) || fabsf(c->gyro_bias[i]) > 0.35f) { snprintf(err, errn, "invalid IMU calibration (acc_bias, acc_scale, gyro_bias)"); return -1; }
  for(int i=0;i<3;i++) for(int j=0;j<3;j++) { float dot=0;for(int k=0;k<3;k++) dot+=c->mag_matrix[3*i+k]*c->mag_matrix[3*j+k]; if(fabsf(dot-(i==j?1:0))>0.01f) { snprintf(err,errn,"compass matrix must be orthonormal");return -1; } }
  if(c->esc_hz<50 || c->esc_hz>490 || c->esc_min_us<800 || c->esc_max_us>2200 || c->esc_max_us-c->esc_min_us<500) {snprintf(err,errn,"invalid ESC pulse timing");return -1;}
  if(c->esc_stop_us && (c->esc_stop_us<300 || c->esc_stop_us>c->esc_min_us-100)) {snprintf(err,errn,"invalid ESC stop pulse");return -1;}
  if(c->brushed_hz<1000 || c->brushed_hz>30000) {snprintf(err,errn,"brushed_hz: 1000 to 30000 Hz");return -1;}
  for(int i=0;i<HW_MAX_MOTORS;i++)if(c->motor_driver[i]>1 || c->motor_max_pct[i]<1 || c->motor_max_pct[i]>100) {snprintf(err,errn,"invalid motor driver/duty ceiling");return -1;}
  if (check_joints(c, err, errn)) return -1;
  int used[SOC_GPIO_PIN_COUNT] = { 0 };
  #define USE(p, what) do { int p_ = (p); if (p_ >= 0 && p_ < SOC_GPIO_PIN_COUNT) { if (used[p_]) { snprintf(err, errn, "GPIO %d is used twice (%s)", p_, what); return -1; } used[p_] = 1; } } while (0)
  for (int i = 0; i < HW_MAX_MOTORS; i++) USE(c->motor_pin[i], "motor");
  for (int j = 0; j < HW_MAX_SERVOS; j++) USE(c->servo_pin[j], "servo");
  USE(c->sda, "I2C"); USE(c->scl, "I2C"); USE(c->batt_pin, "battery"); USE(c->batt2_pin, "battery 2");
  USE(c->link_tx, "companion link"); USE(c->link_rx, "companion link"); USE(c->imu_pwr_pin, "IMU power");
  USE(c->bus_tx, "servo bus"); USE(c->bus_rx, "servo bus"); USE(c->bus_dir, "servo bus"); USE(c->can_tx, "CAN bus"); USE(c->can_rx, "CAN bus");
  for (int i = 0; i < HW_MAX_DRIVES; i++) for (int p = 0; p < drive_pins(c, i); p++) USE(c->drive_pin[p][i], "bridge");
  for (int i = 0; i < HW_MAX_ENC; i++) if (c->enc_counts[i] > 0) { USE(c->enc_pin[0][i], "encoder"); USE(c->enc_pin[1][i], "encoder"); }
  #undef USE
  int nm = 0, ns = 0, nd = 0, nb = 0; for (int i = 0; i < HW_MAX_MOTORS; i++) nm += c->motor_pin[i] >= 0; for (int j = 0; j < HW_MAX_SERVOS; j++) ns += c->servo_pin[j] >= 0;
  for (int i = 0; i < HW_MAX_DRIVES; i++) { nd += c->drive_kind[i] != 0; nb += drive_pwm(c->drive_kind[i]); }
  if (nm + ns + nb > LB_PWM_OUTPUTS) {
    if (nb) snprintf(err, errn, "%d motors, %d servos and %d bridge inputs: this chip has %d PWM outputs", nm, ns, nb, LB_PWM_OUTPUTS);
    else snprintf(err, errn, "%d motors and %d servos: this chip has %d PWM outputs", nm, ns, LB_PWM_OUTPUTS);
    return -1;
  }
  if (nm + ns + nd > HW_MAX_OUTPUTS) { snprintf(err, errn, "%d motors, servos and drives: at most %d", nm + ns + nd, HW_MAX_OUTPUTS); return -1; }
  if (c->esc_max_us > 1000000 / c->esc_hz - 100) { snprintf(err, errn, "at %d Hz an ESC pulse can be at most %d µs: lower esc_hz or esc_us", c->esc_hz, 1000000 / c->esc_hz - 100); return -1; }
  return 0;
}
static int hw_set1(hw_config *c, const char *line, char *err, int errn);
int hw_set(hw_config *c, const char *line, char *err, int errn) {
  hw_config t = *c;
  if (hw_set1(&t, line, err, errn) || hw_check(&t, err, errn)) return -1;
  *c = t; return 0;
}
/* A list of whole numbers lo…hi into dst (max of them; the rest get `rest`). 0, or −1 and why. */
static int set_ints(const char *key, const float *v, int n, void *dst, int max, int lo, int hi, int rest, char *err, int errn) {
  if (n > max) { snprintf(err, errn, "%s: at most %d", key, max); return -1; }
  for (int i = 0; i < n; i++) if (v[i] != (int)v[i] || v[i] < lo || v[i] > hi) { snprintf(err, errn, "%s: expected whole numbers, %d to %d", key, lo, hi); return -1; }
  for (int i = 0; i < max; i++) ((int8_t *)dst)[i] = (int8_t)(i < n ? (int)v[i] : rest);   /* (0…127: the same byte for a uint8_t) */
  return 0;
}
static int hw_set1(hw_config *c, const char *line, char *err, int errn) {
  char key[24]; const char *eq = strchr(line, '='); float v[HW_MAX_MOTORS]; int n;
  if (!eq || eq - line >= (int)sizeof key) { snprintf(err, errn, "expected key=value"); return -1; }
  memcpy(key, line, (size_t)(eq - line)); key[eq - line] = 0;
  if (!strcmp(key, "rt_hb")) {                       /* rt_hb=SECONDS: the runtime panics when the knobs stop this long */
    char *end; float v = strtof(eq + 1, &end);
    if (end == eq + 1 || *end || !isfinite(v) || v < 0 || v > 10) { snprintf(err, errn, "rt_hb=SECONDS: the runtime panics when the IDE's knobs stop coming this long, 0.05 to 10 (0: never)"); return -1; }
    if (v > 0 && v < 0.05f) v = 0.05f;
    c->rt_hb_ms = (int16_t)lroundf(v * 1000); return 0;
  }
  n = parse_list(eq + 1, v, HW_MAX_MOTORS);
  for(int i=0;i<n;i++)if(!isfinite(v[i]))n=-1;
  if (n < 0) { snprintf(err, errn, "%s: not a list of numbers", key); return -1; }
  if (!strcmp(key, "pmon")) {   /* pmon=CHIP,ADDR,USE1,SHUNT1[,USE2,SHUNT2,USE3,SHUNT3] or pmon=-1 */
    if (n == 1 && v[0] == -1) { c->pmon_chip = 0; for (int k = 0; k < 3; k++) c->pmon_use[k] = 0; }
    else if (n < 4 || n > 8 || n % 2 || (v[0] != LB_INA219 && v[0] != LB_INA226 && v[0] != LB_INA3221 && v[0] != HW_PMON_CODE) || v[1] != (int)v[1] || v[1] < 0 || v[1] > 127) {
      snprintf(err, errn, "pmon=CHIP,ADDRESS,USE,SHUNT[,USE,SHUNT,USE,SHUNT]: chip 219, 226 or 3221 (1: its driver in code, with the flight program); per channel what it watches (0 nothing, 1 the motors' pack, 2 a second pack, 3 another) and its shunt in ohms; or pmon=-1"); return -1;
    } else {
      c->pmon_chip = (int16_t)v[0]; c->pmon_addr = (uint8_t)v[1];
      for (int k = 0; k < 3; k++) {
        const int i = 2 + 2 * k; if (i + 1 >= n) { c->pmon_use[k] = 0; continue; }
        if (v[i] != (int)v[i]) { snprintf(err, errn, "pmon: what a channel watches is 0, 1, 2 or 3"); return -1; }
        c->pmon_use[k] = (int8_t)v[i]; c->pmon_shunt[k] = v[i + 1];
      }
    }
  } else if (!strcmp(key, "imu_power")) {   /* imu_power=PIN[,LEVEL]: the IMU's supply on a GPIO (hw.h); −1: not switched */
    if (n == 1 && v[0] == -1) c->imu_pwr_pin = -1;
    else if (n < 1 || n > 2 || v[0] < 0 || v[0] != (int)v[0] || !pin_ok((int)v[0]) || (n == 2 && v[1] != 0 && v[1] != 1)) {
      snprintf(err, errn, "imu_power=PIN[,LEVEL]: an output GPIO and the level that powers the IMU, 1 (the pin feeds it) or 0 (a P-MOSFET), or -1"); return -1;
    } else { c->imu_pwr_pin = (int8_t)v[0]; c->imu_pwr_on = n == 2 ? (int8_t)v[1] : 1; }
  } else if (!strcmp(key, "tof")) {
    if (n != 1 || (v[0] != -1 && (v[0] < 8 || v[0] > 0x77 || v[0] != (int)v[0]))) {
      snprintf(err, errn, "tof=ADDRESS: TOF250 7-bit I2C address (8 to 119), or -1 to disable"); return -1;
    }
    c->tof_addr = v[0] == -1 ? 0 : (uint8_t)v[0];
  } else if (!strcmp(key,"imu") || !strcmp(key,"baro") || !strcmp(key,"mag")) {
    if(n!=2 || v[0]!=(int)v[0] || v[0]<-1 || v[0]>4 || v[1]!=(int)v[1] || (v[1]!=0 && (v[1]<8 || v[1]>119))) { snprintf(err,errn,"sensor=driver,address (-1 off,0 auto,1/2 named,3 custom C,4 in code)");return -1; }
    int8_t *d=!strcmp(key,"imu")?&c->imu_driver:!strcmp(key,"baro")?&c->baro_driver:&c->mag_driver;
    uint8_t *a=!strcmp(key,"imu")?&c->imu_addr:!strcmp(key,"baro")?&c->baro_addr:&c->mag_addr; *d=(int8_t)v[0];*a=(uint8_t)v[1];
  } else if (!strcmp(key, "acc_bias") || !strcmp(key, "acc_scale") || !strcmp(key, "gyro_bias")) {   /* the IMU's calibration (hw.h) */
    const int sc = !strcmp(key, "acc_scale"), gy = !strcmp(key, "gyro_bias"); const float lim = sc ? 0 : gy ? 0.35f : 4.0f;
    int ok = n == 3; for (int i = 0; ok && i < 3; i++) ok = isfinite(v[i]) && (sc ? v[i] > 0.7f && v[i] < 1.4f : fabsf(v[i]) <= lim);
    if (!ok) { snprintf(err, errn, "%s=X,Y,Z in the IMU's axes: %s", key, sc ? "a gain each, 0.7 to 1.4 (1: none)" : gy ? "rad/s, at most 0.35 (20 °/s)" : "m/s², at most 4"); return -1; }
    memcpy(sc ? c->acc_scale : gy ? c->gyro_bias : c->acc_bias, v, 3 * sizeof(float));
  } else if (!strcmp(key,"mag_matrix") || !strcmp(key,"mag_bias") || !strcmp(key,"mag_scale")) {
    int want=!strcmp(key,"mag_matrix")?9:3; if(n!=want) { snprintf(err,errn,"expected %d compass values",want);return -1; }
    float *out=want==9?c->mag_matrix:!strcmp(key,"mag_bias")?c->mag_bias:c->mag_scale;memcpy(out,v,(size_t)want*sizeof(float));
  } else if (!strcmp(key, "motors") || !strcmp(key, "servos")) {
    int m = !strcmp(key, "motors"), max = m ? HW_MAX_MOTORS : HW_MAX_SERVOS; int8_t *pins = m ? c->motor_pin : c->servo_pin;
    if (n > max) { snprintf(err, errn, "at most %d %s", max, key); return -1; }
    for (int i = 0; i < n; i++) if (v[i] < 0 || !pin_ok((int)v[i])) { snprintf(err, errn, "GPIO %d is reserved or cannot drive an output on this chip", (int)v[i]); return -1; }
    for (int i = 0; i < max; i++) pins[i] = i < n ? (int8_t)v[i] : -1;
  } else if (!strcmp(key,"motor_driver") || !strcmp(key,"motor_max")) {
    int driver=!strcmp(key,"motor_driver");uint8_t *dst=driver?c->motor_driver:c->motor_max_pct;
    for(int i=0;i<n;i++)if(v[i]<(driver?0:1) || v[i]>(driver?1:100) || v[i]!=(int)v[i]) {snprintf(err,errn,driver?"motor_driver: 0 ESC, 1 MOSFET":"motor_max: integer duty percentages 1–100");return -1;}
    for(int i=0;i<HW_MAX_MOTORS;i++)dst[i]=i<n?(uint8_t)v[i]:(driver?0:100);
  } else if (!strcmp(key,"brushed_hz")) {
    if(n!=1 || v[0]<1000 || v[0]>30000 || v[0]!=(int)v[0]) {snprintf(err,errn,"brushed_hz: integer 1000 to 30000 Hz");return -1;}
    c->brushed_hz=(int32_t)v[0];
  } else if (!strcmp(key, "esc_hz")) {
    if (n != 1 || v[0] < 50 || v[0] > 490) { snprintf(err, errn, "esc_hz: 50 to 490 for standard PWM ESCs"); return -1; }
    c->esc_hz = (int16_t)v[0];
  } else if (!strcmp(key, "esc_us")) {
    /* A third value is a stop pulse below the running range (some toy-drone ESCs stop at ~550 µs and start
     * near 1070 µs); two values clear it, so a standard ESC never gets a stop pulse left from before. */
    if ((n != 2 && n != 3) || v[0] < 800 || v[1] > 2200 || v[1] - v[0] < 500) { snprintf(err, errn, "esc_us=min,max[,stop], e.g. 1000,2000"); return -1; }
    if (n == 3 && v[2] != 0 && (v[2] != (int)v[2] || v[2] < 300 || v[2] > v[0] - 100)) { snprintf(err, errn, "esc_us stop: 0 (none) or 300 µs to 100 µs under the minimum"); return -1; }
    c->esc_min_us = (int16_t)v[0]; c->esc_max_us = (int16_t)v[1]; c->esc_stop_us = n == 3 ? (int16_t)v[2] : 0;
  } else if (!strcmp(key, "servo_center")) {
    for (int i = 0; i < n && i < HW_MAX_SERVOS; i++) { if (v[i] < 800 || v[i] > 2200) { snprintf(err, errn, "servo_center: 800 to 2200 µs"); return -1; } c->servo_center_us[i] = (int16_t)v[i]; }
  } else if (!strcmp(key, "servo_us_per_rad")) {
    for (int i = 0; i < n && i < HW_MAX_SERVOS; i++) { if (fabsf(v[i]) < 100 || fabsf(v[i]) > 2000) { snprintf(err, errn, "servo_us_per_rad: 100 to 2000 (negative to reverse)"); return -1; } c->servo_us_per_rad[i] = v[i]; }
  } else if (!strcmp(key, "i2c")) {
    if (n != 2 || !pin_ok((int)v[0]) || !pin_ok((int)v[1]) || v[0] < 0 || v[1] < 0) { snprintf(err, errn, "i2c=sda,scl"); return -1; }
    c->sda = (int8_t)v[0]; c->scl = (int8_t)v[1];
  } else if (!strcmp(key, "battery")) {
    if (n == 1 && v[0] == -1) c->batt_pin = -1;
    else if (n != 2 || !lb_adc_pin((int)v[0]) || v[1] < 1 || v[1] > 30) { snprintf(err, errn, "battery=pin,divider with a free ADC1 pin (or battery=-1)"); return -1; }
    else { c->batt_pin = (int8_t)v[0]; c->batt_divider = v[1]; }
  } else if (!strcmp(key, "battery2")) {
    if (n == 1 && v[0] == -1) c->batt2_pin = -1;
    else if (n != 2 || !lb_adc_pin((int)v[0]) || v[1] < 1 || v[1] > 30) { snprintf(err, errn, "battery2=pin,divider with a free ADC1 pin (or battery2=-1)"); return -1; }
    else { c->batt2_pin = (int8_t)v[0]; c->batt2_divider = v[1]; }
  } else if (!strcmp(key, "rate")) {
    if (n != 1 || (v[0] != 250 && v[0] != 500 && v[0] != 1000)) { snprintf(err, errn, "rate: 250, 500 or 1000 Hz"); return -1; }
    c->rate_hz = (int16_t)v[0];
  } else if (!strcmp(key, "baud")) {
    if (n != 1 || (v[0] != 115200 && v[0] != 230400 && v[0] != 460800 && v[0] != 921600)) { snprintf(err, errn, "baud: 115200, 230400, 460800 or 921600 (the runtime's telemetry and traces want 921600)"); return -1; }
    c->link_baud = (int32_t)v[0];
  } else if (!strcmp(key, "link_uart")) {          /* the companion link on pins of its own: link_uart=TX,RX, or -1 (the USB port's UART0) */
    if (n == 1 && v[0] == -1) c->link_tx = c->link_rx = -1;
    else if (LB_LINK_UART < 0) { snprintf(err, errn, "link_uart: this chip has no spare UART (the link stays on the USB port's)"); return -1; }
    else if (n != 2 || v[0] < 0 || !lb_output_pin((int)v[0]) || !lb_input_pin((int)v[1])) { snprintf(err, errn, "link_uart=TX,RX: a free output pin and a free input pin (or link_uart=-1: the USB port's UART0)"); return -1; }
    else { c->link_tx = (int8_t)v[0]; c->link_rx = (int8_t)v[1]; }
  } else if (!strcmp(key, "drives")) {             /* the joints' motors that aren't hobby servos: drives=KIND,… (hw.h HW_DRIVE_…); drives= alone clears them and all they had */
    if (!n) no_drives(c); else return set_ints(key, v, n, c->drive_kind, HW_MAX_DRIVES, 1, HW_DRIVE_CAN, 0, err, errn);
  } else if (!strcmp(key, "drive_a") || !strcmp(key, "drive_b") || !strcmp(key, "drive_c")) {
    return set_ints(key, v, n, c->drive_pin[key[6] - 'a'], HW_MAX_DRIVES, -1, SOC_GPIO_PIN_COUNT - 1, -1, err, errn);
  } else if (!strcmp(key, "drive_brake")) { return set_ints(key, v, n, c->drive_brake, HW_MAX_DRIVES, 0, 3, 3, err, errn);
  } else if (!strcmp(key, "drive_stop")) { return set_ints(key, v, n, c->drive_stop, HW_MAX_DRIVES, 0, HW_STOP_OFF, HW_STOP_ZERO, err, errn);
  } else if (!strcmp(key, "servo_stop")) { return set_ints(key, v, n, c->servo_stop, HW_MAX_SERVOS, 0, HW_STOP_OFF, HW_STOP_ZERO, err, errn);
  } else if (!strcmp(key, "drive_lo") || !strcmp(key, "drive_hi")) {
    float *dst = !strcmp(key, "drive_lo") ? c->drive_lo : c->drive_hi; for (int i = 0; i < HW_MAX_DRIVES; i++) dst[i] = i < n ? v[i] : dst == c->drive_lo ? -1 : 1;
  } else if (!strcmp(key, "enc_a") || !strcmp(key, "enc_b")) {
    return set_ints(key, v, n, c->enc_pin[key[4] - 'a'], HW_MAX_ENC, -1, SOC_GPIO_PIN_COUNT - 1, -1, err, errn);
  } else if (!strcmp(key, "enc_counts")) {         /* (alone: no encoders, their pins too) */
    if (n > HW_MAX_ENC) { snprintf(err, errn, "enc_counts: at most %d", HW_MAX_ENC); return -1; }
    if (!n) no_encoders(c); else for (int i = 0; i < HW_MAX_ENC; i++) c->enc_counts[i] = i < n ? v[i] : 0;
  } else if (!strcmp(key, "servo_bus")) {          /* the motors' serial bus: servo_bus=TX,RX,DIR,BAUD, or -1 */
    if (n == 1 && v[0] == -1) c->bus_tx = c->bus_rx = c->bus_dir = -1;
    else if (n != 4 || v[0] < 0 || v[1] < 0 || !pin_ok((int)v[0]) || !lb_input_pin((int)v[1]) || !pin_ok((int)v[2])) { snprintf(err, errn, "servo_bus=TX,RX,DIR,BAUD: a free output pin, a free input pin, an output pin or -1"); return -1; }
    else { c->bus_tx = (int8_t)v[0]; c->bus_rx = (int8_t)v[1]; c->bus_dir = (int8_t)v[2]; c->bus_baud = (int32_t)v[3]; }
  } else if (!strcmp(key, "can")) {                /* their CAN bus: can=TX,RX,KBPS, or -1 */
    if (n == 1 && v[0] == -1) c->can_tx = c->can_rx = -1;
    else if (n != 3 || v[0] < 0 || v[1] < 0 || !pin_ok((int)v[0]) || !lb_input_pin((int)v[1]) || v[2] != (int)v[2]) { snprintf(err, errn, "can=TX,RX,KBPS: a free output pin and a free input pin"); return -1; }
    else { c->can_tx = (int8_t)v[0]; c->can_rx = (int8_t)v[1]; c->can_kbps = (int16_t)v[2]; }
  } else { snprintf(err, errn, "unknown setting %s", key); return -1; }
  return 0;
}
/* The flight firmware's settings that went with it: its radio, the other drones, the MQTT link, the level trim, the
 * pack voltage its thrust tables were for, its telemetry rate, and the firmware's mode. */
int hw_retired(const char *line) {
  static const char *const K[] = { "radio", "elrs", "radio2", "bind", "fleet", "peers", "wifi", "link", "link_topic", "level", "level_yaw",
                                   "mode", "vref", "crsf", "nrf24", "telemetry" };
  const char *eq = strchr(line, '='); if (!eq) return 0;
  for (unsigned i = 0; i < sizeof K / sizeof *K; i++) if ((size_t)(eq - line) == strlen(K[i]) && !strncmp(line, K[i], (size_t)(eq - line))) return 1;
  return 0;
}
void hw_describe(const hw_config *c, char *out, int n) {
  int k=0;
  #define APP(...) do {if(k<n){int w=snprintf(out+k,(size_t)(n-k),__VA_ARGS__);if(w>0)k+=w<n-k?w:n-k;}}while(0)
  APP("motors=");for(int i=0;i<HW_MAX_MOTORS && c->motor_pin[i]>=0;i++)APP("%s%d",i?",":"",c->motor_pin[i]);
  APP(" motor_driver=");for(int i=0;i<HW_MAX_MOTORS && c->motor_pin[i]>=0;i++)APP("%s%u",i?",":"",c->motor_driver[i]);
  APP(" motor_max=");for(int i=0;i<HW_MAX_MOTORS && c->motor_pin[i]>=0;i++)APP("%s%u",i?",":"",c->motor_max_pct[i]);
  APP(" brushed_hz=%ld servos=",(long)c->brushed_hz);for(int i=0;i<HW_MAX_SERVOS && c->servo_pin[i]>=0;i++)APP("%s%d",i?",":"",c->servo_pin[i]);
  APP(" esc_hz=%d esc_us=%d,%d",c->esc_hz,c->esc_min_us,c->esc_max_us);if(c->esc_stop_us)APP(",%d",c->esc_stop_us);
  if (c->link_tx >= 0) APP(" link_uart=%d,%d", c->link_tx, c->link_rx); else APP(" link_uart=-1(the USB port's)");
  APP(" rt_hb=%.2f", c->rt_hb_ms / 1000.0);
  APP(" i2c=%d,%d battery=%d,%.1f rate=%d baud=%ld", c->sda,c->scl,c->batt_pin,(double)c->batt_divider,c->rate_hz,(long)c->link_baud);
  APP(" tof=%d", c->tof_addr ? c->tof_addr : -1);
  if (c->imu_pwr_pin >= 0) APP(" imu_power=%d,%d", c->imu_pwr_pin, c->imu_pwr_on); else APP(" imu_power=-1");
  APP(" acc_bias=%.4g,%.4g,%.4g acc_scale=%.5g,%.5g,%.5g gyro_bias=%.4g,%.4g,%.4g", (double)c->acc_bias[0], (double)c->acc_bias[1], (double)c->acc_bias[2],
      (double)c->acc_scale[0], (double)c->acc_scale[1], (double)c->acc_scale[2], (double)c->gyro_bias[0], (double)c->gyro_bias[1], (double)c->gyro_bias[2]);
  if (c->pmon_chip) { APP(" pmon=%d,%d", c->pmon_chip, c->pmon_addr); for (int ch = 0; ch < pmon_channels(c); ch++) APP(",%d,%.4g", c->pmon_use[ch], (double)c->pmon_shunt[ch]); }
  else APP(" pmon=-1");
  if (c->batt2_pin >= 0) APP(" battery2=%d,%.1f", c->batt2_pin, (double)c->batt2_divider); else APP(" battery2=-1");
  APP(" servo_center=");
  for(int i=0;i<HW_MAX_SERVOS && c->servo_pin[i]>=0;i++)APP("%s%d",i?",":"",c->servo_center_us[i]);
  APP(" servo_us_per_rad=");for(int i=0;i<HW_MAX_SERVOS && c->servo_pin[i]>=0;i++)APP("%s%.0f",i?",":"",(double)c->servo_us_per_rad[i]);
}
int hw_joints(const hw_config *c) {
  int any = c->bus_tx >= 0 || c->can_tx >= 0;
  for (int i = 0; i < HW_MAX_DRIVES; i++) any |= c->drive_kind[i] != 0;
  for (int i = 0; i < HW_MAX_ENC; i++) any |= c->enc_counts[i] > 0;
  for (int j = 0; j < HW_MAX_SERVOS; j++) any |= c->servo_pin[j] >= 0 && c->servo_stop[j] != HW_STOP_ZERO;
  return any;
}
void hw_describe_joints(const hw_config *c, char *out, int n) {
  int k = 0, nd = 0, ne = 0, ns = 0;
  while (ns < HW_MAX_SERVOS && c->servo_pin[ns] >= 0) ns++;
  for (int i = 0; i < HW_MAX_DRIVES; i++) if (c->drive_kind[i]) nd = i + 1;
  for (int i = 0; i < HW_MAX_ENC; i++) if (c->enc_counts[i] > 0) ne = i + 1;
  #define LIST(name, count, fmt, value) do { APP(name "="); for (int i = 0; i < (count); i++) APP("%s" fmt, i ? "," : "", value); } while (0)
  LIST("drives", nd, "%d", c->drive_kind[i]);
  if (nd) {
    LIST(" drive_a", nd, "%d", c->drive_pin[0][i]); LIST(" drive_b", nd, "%d", c->drive_pin[1][i]); LIST(" drive_c", nd, "%d", c->drive_pin[2][i]);
    LIST(" drive_lo", nd, "%.5g", (double)c->drive_lo[i]); LIST(" drive_hi", nd, "%.5g", (double)c->drive_hi[i]);
    LIST(" drive_stop", nd, "%d", c->drive_stop[i]); LIST(" drive_brake", nd, "%d", c->drive_brake[i]);
  }
  if (ne) { LIST(" enc_a", ne, "%d", c->enc_pin[0][i]); LIST(" enc_b", ne, "%d", c->enc_pin[1][i]); }
  LIST(" enc_counts", ne, "%.7g", (double)c->enc_counts[i]);
  LIST(" servo_stop", ns, "%d", c->servo_stop[i]);
  if (c->bus_tx >= 0) APP(" servo_bus=%d,%d,%d,%ld", c->bus_tx, c->bus_rx, c->bus_dir, (long)c->bus_baud); else APP(" servo_bus=-1");
  if (c->can_tx >= 0) APP(" can=%d,%d,%d", c->can_tx, c->can_rx, c->can_kbps); else APP(" can=-1");
  #undef LIST
  #undef APP
}

