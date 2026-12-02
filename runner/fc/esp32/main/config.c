/* Portable wiring defaults, settings validation and diagnostics. */
#include "hw.h"
#include "esp_board.h"
#include "radio_link.h"
#include "ina.h"
#include "../../../esp_radio/radio_cfg.h"   /* (by its path: the wiring tests build this file on a PC) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The defaults: no motors and no servos. A fresh board (or one whose saved wiring was refused) drives no pin until the
 * wiring says which: an ESC's idle pulse (1000 µs at 400 Hz: 40% duty) on a pin that turns out to be an H-bridge or
 * MOSFET input would spin that motor. The chip's usual pins (LB_MOTOR_PINS, LB_SERVO_PINS) are only suggested. */
void hw_defaults(hw_config *c) {
  memset(c, 0, sizeof *c);
  c->version = HW_VERSION;
  memset(c->motor_pin, -1, sizeof c->motor_pin); memset(c->servo_pin, -1, sizeof c->servo_pin);
  memset(c->motor_max_pct,100,sizeof c->motor_max_pct);c->brushed_hz=20000;
  c->esc_hz = 400; c->esc_min_us = 1000; c->esc_max_us = 2000;
  for (int j = 0; j < FC_MAX_JOINTS; j++) { c->servo_center_us[j] = 1500; c->servo_us_per_rad[j] = 500.0f / (float)(M_PI / 4); }   /* ±500 µs = ±45° */
  c->sda = LB_SDA; c->scl = LB_SCL;
  c->batt_pin = -1; c->batt_divider = 11.0f; c->batt2_pin = -1; c->batt2_divider = 11.0f;
  c->imu_pwr_pin = -1; c->imu_pwr_on = 1;
  for (int i = 0; i < 3; i++) c->acc_scale[i] = 1;
  c->pmon_chip = 0; c->pmon_addr = 0x40; for (int i = 0; i < 3; i++) c->pmon_shunt[i] = 0.1f;
  c->rt_mode = 0; c->rt_hb_ms = 500;
  c->rate_hz = LB_RATE; c->telem_hz = 20; c->vref = 16.0f; c->link_baud = 921600;
  c->mag_driver = -1; for (int i=0;i<3;i++) { c->mag_matrix[4*i]=1; c->mag_scale[i]=1; }
  c->crsf_rx = c->crsf_tx = -1; c->elrs_rate = 250; c->elrs_ratio = 4;
  c->radio_kind = RLINK_ELRS; c->radio_channel = 1; c->radio_opt = 0; strcpy(c->bind, RCFG_BIND_DEFAULT); c->radio_baud = 115200;
  for (int i = 0; i < 5; i++) c->nrf_pin[i] = -1;
  c->radio_kbps = 1000;
  c->radio2_kind = -1; c->radio2_a = c->radio2_b = 0;
  c->peer_channel = 0; strcpy(c->fleet, RCFG_BIND_DEFAULT);
  c->link_mqtt = 0; c->link_port = 1883; strcpy(c->link_prefix, "liftlab");
  c->link_tx = c->link_rx = -1;
}
/* An MQTT broker's name or address, a topic prefix: what they may hold. */
static int host_ok(const char *s) { if (!s[0]) return 0; for (; *s; s++) if (!((*s >= 'a' && *s <= 'z') || (*s >= 'A' && *s <= 'Z') || (*s >= '0' && *s <= '9') || *s == '.' || *s == '-')) return 0; return 1; }
static int prefix_ok(const char *s) { size_t n = strlen(s); if (!n || s[0] == '/' || s[n - 1] == '/') return 0; for (; *s; s++) if (*s <= ' ' || *s > '~' || *s == '+' || *s == '#') return 0; return 1; }
int hw_peers(const hw_config *c) { return c->peer_channel; }
int hw_wifi_crowded(const hw_config *c) {
#if LB_WIFI_BESIDE_LINK_UART
  (void)c; return 0;
#else
  int k = c->radio_kind, k2 = c->radio2_kind;
  return c->link_tx >= 0 && (k == RLINK_WIFI || k == RLINK_ESPNOW || k2 == RLINK_WIFI || k2 == RLINK_ESPNOW || c->peer_channel);
#endif
}
int hw_outputs_wired(const hw_config *c) {
  int n = 0; for (int i = 0; i < FC_MAX_MOTORS; i++) n += c->motor_pin[i] >= 0; for (int j = 0; j < FC_MAX_JOINTS; j++) n += c->servo_pin[j] >= 0;
  return n;
}
/* What usually answers at an I2C address: a guess from the address alone ("show" says what was identified). */
const char *hw_i2c_name(int a) {
  switch (a) {
    case 0x0C: return "AK8963 compass (an MPU-9250's): no driver";
    case 0x0D: return "QMC5883L compass: no driver yet";
    case 0x1E: return "HMC5883L compass";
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
int hw_radio2(const hw_config *c, rlink_cfg *L) { return c->radio2_kind < 0 ? -1 : rlink_make(L, c->radio2_kind, (int)c->radio2_a, (int)c->radio2_b); }
void hw_radio(const hw_config *c, rlink_cfg *L) {
  int e = c->radio_kind == RLINK_ESPNOW ? rlink_make(L, RLINK_ESPNOW, c->radio_channel, c->radio_opt)
        : c->radio_kind == RLINK_WIFI ? rlink_make(L, RLINK_WIFI, c->radio_opt, c->radio_channel)
        : c->radio_kind == RLINK_SERIAL ? rlink_make(L, RLINK_SERIAL, (int)c->radio_baud, c->radio_opt)
        : c->radio_kind == RLINK_NRF24 ? rlink_make(L, RLINK_NRF24, c->radio_kbps, 0)
        : c->radio_kind == RLINK_BLE ? rlink_make(L, RLINK_BLE, 0, 0)
        : rlink_make(L, RLINK_ELRS, c->elrs_rate, c->elrs_ratio);
  if (e) rlink_default(L);
}
static void radio_put(hw_config *c, const rlink_cfg *L) {
  c->radio_kind = (int8_t)L->kind;
  if (L->kind == RLINK_ELRS) { c->elrs_rate = (int16_t)L->rate_hz; c->elrs_ratio = (int16_t)L->ratio; }
  else if (L->kind == RLINK_ESPNOW) { c->radio_channel = (int8_t)L->channel; c->radio_opt = (int8_t)L->lr; }
  else if (L->kind == RLINK_SERIAL) { int a, b; rlink_args(L, &a, &b); c->radio_baud = L->baud; c->radio_opt = (int8_t)b; }   /* (b: half, up or down) */
  else if (L->kind == RLINK_NRF24) c->radio_kbps = (int16_t)L->kbps;
  else if (L->kind == RLINK_BLE) {}
  else { c->radio_opt = (int8_t)L->sta; if (!L->sta) c->radio_channel = (int8_t)L->channel; }   /* (wifi,sta keeps the channel an access point had) */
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
/* The wiring as a whole: no pin used twice, the ESC's longest pulse fits its period. */
int hw_check(const hw_config *c, char *err, int errn) {
  for (int i = 0; i < FC_MAX_MOTORS; i++) if (!pin_ok(c->motor_pin[i])) { snprintf(err, errn, "reserved motor pin"); return -1; }
  for (int i = 0; i < FC_MAX_JOINTS; i++) if (!pin_ok(c->servo_pin[i])) { snprintf(err, errn, "reserved servo pin"); return -1; }
  if (!pin_ok(c->imu_pwr_pin) || (c->imu_pwr_on != 0 && c->imu_pwr_on != 1)) { snprintf(err, errn, "imu_power: an output GPIO and the level that powers it (1 or 0)"); return -1; }
  if (!lb_output_pin(c->sda) || !lb_output_pin(c->scl) || (c->batt_pin >= 0 && !lb_adc_pin(c->batt_pin)) || (c->batt2_pin >= 0 && !lb_adc_pin(c->batt2_pin)) ||
      (c->crsf_rx >= 0 && !lb_input_pin(c->crsf_rx)) || (c->crsf_tx >= 0 && !lb_output_pin(c->crsf_tx))) {
    snprintf(err, errn, "reserved sensor or radio pin"); return -1;
  }
  if ((c->link_tx >= 0) != (c->link_rx >= 0) || (c->link_tx >= 0 && (LB_LINK_UART < 0 || !lb_output_pin(c->link_tx) || !lb_input_pin(c->link_rx)))) {
    snprintf(err, errn, LB_LINK_UART < 0 ? "link_uart: this chip has no spare UART (the link stays on the USB port's)" : "link_uart=TX,RX: a free output pin and a free input pin"); return -1;
  }
  const int ds[3]={c->imu_driver,c->baro_driver,c->mag_driver}; const int as[3]={c->imu_addr,c->baro_addr,c->mag_addr};
  if(c->mag_driver==2) {snprintf(err,errn,"unknown compass driver");return -1;}
  for(int i=0;i<3;i++) { if(ds[i]<-1 || ds[i]>3 || (as[i] && (as[i]<8 || as[i]>119))) { snprintf(err,errn,"invalid sensor driver/address"); return -1; }
    for(int j=0;j<i;j++) if(ds[i]>=0 && ds[j]>=0 && as[i] && as[i]==as[j]) { snprintf(err,errn,"I2C address used twice"); return -1; } }
  const int a = c->tof_addr;
  if (a) {
    if (a < 8 || a > 0x77) { snprintf(err, errn, "invalid TOF250 I2C address"); return -1; }
    for (int i = 0; i < 3; i++) if (ds[i] >= 0 && as[i] == a) { snprintf(err, errn, "I2C address used twice"); return -1; }
    const int auto_imu = !c->imu_addr && (((c->imu_driver == 0 || c->imu_driver == 1 || c->imu_driver == 3) && a == 0x68)
        || ((c->imu_driver == 0 || c->imu_driver == 1) && a == 0x69)
        || ((c->imu_driver == 0 || c->imu_driver == 2) && (a == 0x18 || a == 0x19)));
    const int auto_baro = !c->baro_addr && (((c->baro_driver == 0 || c->baro_driver == 1) && a == 0x76) || (c->baro_driver >= 0 && a == 0x77));
    const int auto_mag = !c->mag_addr && c->mag_driver >= 0 && a == 0x1e;
    if (auto_imu || auto_baro || auto_mag) { snprintf(err, errn, "I2C address reserved by an automatic sensor address"); return -1; }
  }
  if (c->pmon_chip) {   /* the power monitor (pmon=, ina.h) */
    const int pa = c->pmon_addr, nch = lb_ina_channels(c->pmon_chip);
    if (!nch) { snprintf(err, errn, "pmon: the chip is 219, 226 or 3221"); return -1; }
    if (pa < 0x40 || pa > (c->pmon_chip == LB_INA3221 ? 0x43 : 0x4F)) { snprintf(err, errn, "pmon: an INA%d answers at 0x40-0x%X", c->pmon_chip, c->pmon_chip == LB_INA3221 ? 0x43 : 0x4F); return -1; }
    if (pa == c->tof_addr) { snprintf(err, errn, "I2C address used twice"); return -1; }
    for (int i = 0; i < 3; i++) if (ds[i] >= 0 && as[i] == pa) { snprintf(err, errn, "I2C address used twice"); return -1; }
    int used = 0, roles = 0;
    for (int k = 0; k < 3; k++) {
      const int u = c->pmon_use[k];
      if (u < 0 || u > 3 || (u && k >= nch)) { snprintf(err, errn, "pmon: channel %d can't be used on an INA%d", k + 1, c->pmon_chip); return -1; }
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
  { rlink_cfg L; int k = c->radio_kind;
    if (k == RLINK_ELRS ? rlink_make(&L, k, c->elrs_rate, c->elrs_ratio) : k == RLINK_ESPNOW ? rlink_make(&L, k, c->radio_channel, c->radio_opt)
        : k == RLINK_WIFI ? rlink_make(&L, k, c->radio_opt, c->radio_channel) : k == RLINK_SERIAL ? rlink_make(&L, k, (int)c->radio_baud, c->radio_opt) : k == RLINK_NRF24 ? rlink_make(&L, k, c->radio_kbps, 0) : k == RLINK_BLE ? rlink_make(&L, k, 0, 0) : -1) { snprintf(err, errn, "invalid radio link"); return -1; }
    char t[RCFG_BIND_N];
    if (!rcfg_terminated(c->bind, sizeof c->bind) || (c->bind[0] && rcfg_bind_parse(t, c->bind, err, errn)))   /* (empty: the default) */
      { snprintf(err, errn, "invalid binding phrase"); return -1; }
    if (!rcfg_terminated(c->wifi_ssid, sizeof c->wifi_ssid) || !rcfg_terminated(c->wifi_pass, sizeof c->wifi_pass) || (c->wifi_pass[0] && !c->wifi_ssid[0])) { snprintf(err, errn, "invalid Wi-Fi network"); return -1; }
    if (c->link_mqtt) {   /* the MQTT link joins a network as a station: the links that set the Wi-Fi up themselves can't share it yet */
      int k2 = c->radio2_kind;
      if (!c->wifi_ssid[0]) { snprintf(err, errn, "link=mqtt joins a Wi-Fi network: set wifi=SSID,PASSWORD (the broker's network) first"); return -1; }
      if (k == RLINK_WIFI || k == RLINK_ESPNOW || k2 == RLINK_WIFI || k2 == RLINK_ESPNOW || c->peer_channel) { snprintf(err, errn, "link=mqtt uses the Wi-Fi: not yet beside radio=wifi, radio=espnow or peers (use elrs, nrf24, serial or ble)"); return -1; }
    }
    if (hw_wifi_crowded(c)) { snprintf(err, errn, "Wi-Fi radio or peers beside link_uart: no memory for both on this chip"); return -1; }
    if (c->radio2_kind >= 0) {                                       /* a second link: valid, and possible beside the first */
      rlink_cfg L2; char why[120];
      if (hw_radio2(c, &L2)) { snprintf(err, errn, "invalid second radio link"); return -1; }
      if (rlink_pair_ok(&L, &L2, 1, why, sizeof why)) { snprintf(err, errn, "radio2: %s", why); return -1; }
      if (L2.kind == RLINK_SERIAL && (c->crsf_rx < 0 || c->crsf_tx < 0 || c->crsf_rx == c->crsf_tx)) { snprintf(err, errn, "radio2=serial: set crsf=RX,TX first: the line's pins"); return -1; }
      if (L2.kind == RLINK_NRF24 && c->nrf_pin[0] < 0) { snprintf(err, errn, "radio2=nrf24: set nrf24=SCK,MOSI,MISO,CSN,CE first"); return -1; }
      if (L2.kind == RLINK_ELRS && c->crsf_rx < 0) { snprintf(err, errn, "radio2=elrs: set crsf=RX,TX first: the receiver's pins"); return -1; }
    } else if (!rlink_up(&L)) { snprintf(err, errn, "radio=%s carries nothing up: the drone would get no channels (as a second link, radio2=, it can)", "serial,...,down"); return -1; }
  }
  if (c->peer_channel) {                                            /* the other drones: on ESP-NOW, beside the links */
    rlink_cfg L[2]; int nl = 0; hw_radio(c, &L[nl++]); if (!hw_radio2(c, &L[nl])) nl++;
    if (c->peer_channel < 1 || c->peer_channel > 13) { snprintf(err, errn, "peers: a Wi-Fi channel, 1 to 13, or peers=off"); return -1; }
    for (int i = 0; i < nl; i++) {
      if (L[i].kind == RLINK_ESPNOW && L[i].channel != c->peer_channel) { snprintf(err, errn, "peers=%d: the ESP-NOW link is on channel %d: the same, please (they share the radio)", c->peer_channel, L[i].channel); return -1; }
      if (L[i].kind == RLINK_WIFI || L[i].kind == RLINK_BLE) { snprintf(err, errn, "peers: not beside a %s link (yet): ESP-NOW, ExpressLRS, nRF24 or a serial line", L[i].kind == RLINK_WIFI ? "Wi-Fi" : "Bluetooth"); return -1; }
    }
  }
  { char t[RCFG_BIND_N]; if (!rcfg_terminated(c->fleet, sizeof c->fleet) || (c->fleet[0] && rcfg_bind_parse(t, c->fleet, err, errn))) { snprintf(err, errn, "invalid fleet phrase"); return -1; } }
  if(c->esc_hz<50 || c->esc_hz>490 || c->esc_min_us<800 || c->esc_max_us>2200 || c->esc_max_us-c->esc_min_us<500) {snprintf(err,errn,"invalid ESC pulse timing");return -1;}
  if(c->esc_stop_us && (c->esc_stop_us<300 || c->esc_stop_us>c->esc_min_us-100)) {snprintf(err,errn,"invalid ESC stop pulse");return -1;}
  if(!rcfg_terminated(c->link_host,sizeof c->link_host) || !rcfg_terminated(c->link_prefix,sizeof c->link_prefix) || !prefix_ok(c->link_prefix) || (c->link_mqtt && (!host_ok(c->link_host) || !c->link_port))) {snprintf(err,errn,"invalid MQTT link");return -1;}
  if(c->brushed_hz<1000 || c->brushed_hz>30000) {snprintf(err,errn,"brushed_hz: 1000 to 30000 Hz");return -1;}
  for(int i=0;i<FC_MAX_MOTORS;i++)if(c->motor_driver[i]>1 || c->motor_max_pct[i]<1 || c->motor_max_pct[i]>100) {snprintf(err,errn,"invalid motor driver/duty ceiling");return -1;}
  int used[SOC_GPIO_PIN_COUNT] = { 0 };
  #define USE(p, what) do { int p_ = (p); if (p_ >= 0 && p_ < SOC_GPIO_PIN_COUNT) { if (used[p_]) { snprintf(err, errn, "GPIO %d is used twice (%s)", p_, what); return -1; } used[p_] = 1; } } while (0)
  for (int i = 0; i < FC_MAX_MOTORS; i++) USE(c->motor_pin[i], "motor");
  for (int j = 0; j < FC_MAX_JOINTS; j++) USE(c->servo_pin[j], "servo");
  USE(c->sda, "I2C"); USE(c->scl, "I2C"); USE(c->batt_pin, "battery"); USE(c->batt2_pin, "battery 2"); USE(c->crsf_rx, "radio receiver"); USE(c->crsf_tx, "radio receiver");
  for (int i = 0; i < 5; i++) USE(c->nrf_pin[i], "nRF24L01");
  USE(c->link_tx, "companion link"); USE(c->link_rx, "companion link"); USE(c->imu_pwr_pin, "IMU power");
  #undef USE
  int nm = 0, ns = 0; for (int i = 0; i < FC_MAX_MOTORS; i++) nm += c->motor_pin[i] >= 0; for (int j = 0; j < FC_MAX_JOINTS; j++) ns += c->servo_pin[j] >= 0;
  if (nm + ns > LB_PWM_OUTPUTS) { snprintf(err, errn, "%d motors and %d servos: this chip has %d PWM outputs", nm, ns, LB_PWM_OUTPUTS); return -1; }
  if (c->esc_max_us > 1000000 / c->esc_hz - 100) { snprintf(err, errn, "at %d Hz an ESC pulse can be at most %d µs: lower esc_hz or esc_us", c->esc_hz, 1000000 / c->esc_hz - 100); return -1; }
  return 0;
}
static int hw_set1(hw_config *c, const char *line, char *err, int errn);
int hw_set(hw_config *c, const char *line, char *err, int errn) {
  hw_config t = *c;
  if (hw_set1(&t, line, err, errn) || hw_check(&t, err, errn)) return -1;
  *c = t; return 0;
}
static int hw_set1(hw_config *c, const char *line, char *err, int errn) {
  char key[24]; const char *eq = strchr(line, '='); float v[FC_MAX_MOTORS]; int n;
  if (!eq || eq - line >= (int)sizeof key) { snprintf(err, errn, "expected key=value"); return -1; }
  memcpy(key, line, (size_t)(eq - line)); key[eq - line] = 0;
  if (!strcmp(key, "radio") || !strcmp(key, "elrs")) {   /* the radio link: radio=elrs,250,4 | espnow,CH[,lr] | wifi,ap,CH | wifi,sta | serial,BAUD[,half] (elrs=250,4 as before) */
    rlink_cfg L; if (rlink_parse(&L, eq + 1, err, errn)) return -1;
    if (key[0] == 'e' && L.kind != RLINK_ELRS) { snprintf(err, errn, "elrs=rate,ratio; for the other links radio="); return -1; }
    if (L.kind == RLINK_SERIAL && (c->crsf_rx < 0 || c->crsf_tx < 0 || c->crsf_rx == c->crsf_tx)) { snprintf(err, errn, "radio=serial: set crsf=RX,TX first: the pins from the line's output and to its input"); return -1; }
    if (L.kind == RLINK_NRF24 && c->nrf_pin[0] < 0) { snprintf(err, errn, "radio=nrf24: set nrf24=SCK,MOSI,MISO,CSN,CE first: the module's pins"); return -1; }
    radio_put(c, &L); return 0;
  }
  if (!strcmp(key, "radio2")) {                                      /* a second link at once: radio2=KIND,... as radio=, or radio2=none */
    if (!strcmp(eq + 1, "none") || !strcmp(eq + 1, "-1") || !eq[1]) { c->radio2_kind = -1; return 0; }
    rlink_cfg L; if (rlink_parse(&L, eq + 1, err, errn)) return -1;
    int a, b; rlink_args(&L, &a, &b); c->radio2_kind = (int8_t)L.kind; c->radio2_a = a; c->radio2_b = b; return 0;
  }
  if (!strcmp(key, "bind")) return rcfg_bind_parse(c->bind, eq + 1, err, errn);   /* the binding phrase */
  if (!strcmp(key, "fleet")) {                                       /* the fleet phrase: the other drones' */
    if (rcfg_bind_parse(c->fleet, eq + 1, err, errn)) { snprintf(err, errn, "fleet=PHRASE: 1 to 31 characters, the same on each drone of the fleet"); return -1; }
    return 0;
  }
  if (!strcmp(key, "peers")) {                                       /* the other drones: peers=CHANNEL, or peers=off */
    if (!strcmp(eq + 1, "off") || !strcmp(eq + 1, "0") || !eq[1]) { c->peer_channel = 0; return 0; }
    char *end; long ch = strtol(eq + 1, &end, 10);
    if (*end || ch < 1 || ch > 13) { snprintf(err, errn, "peers=CHANNEL (1 to 13: an ESP-NOW link's own), or peers=off"); return -1; }
    c->peer_channel = (int8_t)ch; return 0;
  }
  if (!strcmp(key, "wifi")) return rcfg_wifi_parse(c->wifi_ssid, c->wifi_pass, eq + 1, err, errn);   /* wifi=SSID,PASSWORD */
  if (!strcmp(key, "link")) {                        /* the companion link: link=uart, or link=mqtt,HOST[,PORT] beside the UART */
    const char *a = eq + 1;
    if (!a[0] || !strcmp(a, "uart")) { c->link_mqtt = 0; return 0; }
    if (strncmp(a, "mqtt,", 5)) { snprintf(err, errn, "link=uart, or link=mqtt,BROKER[,PORT]"); return -1; }
    a += 5; const char *cm = strchr(a, ','); size_t hl = cm ? (size_t)(cm - a) : strlen(a); char h[48]; long port = 1883;
    if (!hl || hl >= sizeof h) { snprintf(err, errn, "link=mqtt,BROKER[,PORT]: the broker's address or name"); return -1; }
    memcpy(h, a, hl); h[hl] = 0;
    if (cm) { char *end; port = strtol(cm + 1, &end, 10); if (*end || port < 1 || port > 65535) { snprintf(err, errn, "link=mqtt,BROKER,PORT: a port from 1 to 65535"); return -1; } }
    if (!host_ok(h)) { snprintf(err, errn, "link=mqtt: %s isn't an address or a name", h); return -1; }
    strcpy(c->link_host, h); c->link_port = (uint16_t)port; c->link_mqtt = 1; return 0;
  }
  if (!strcmp(key, "level")) {                       /* level=boot, level=off, or level=ROLL,PITCH (a trim, degrees) */
    const char *a = eq + 1; float r, p; char x;
    if (!strcmp(a, "boot")) { c->level_mode = 0; return 0; }
    if (!strcmp(a, "off")) { c->level_mode = 1; return 0; }
    if (sscanf(a, "%f,%f%c", &r, &p, &x) != 2 || !isfinite(r) || !isfinite(p) || fabsf(r) > 180 || fabsf(p) > 90 ||
        acosf(cosf(r * (float)M_PI / 180) * cosf(p * (float)M_PI / 180)) > FC_LEVEL_MAX * (float)M_PI / 180) {
      snprintf(err, errn, "level=boot (as it sits at power-up), level=off (the IMU mount as set), or level=ROLL,PITCH (a trim: roll -180..180, pitch -90..90, at most %.0f degrees from straight up)", (double)FC_LEVEL_MAX); return -1; }
    c->level_mode = 2; c->level_deg[0] = r; c->level_deg[1] = p; return 0;
  }
  if (!strcmp(key, "mode")) {                        /* mode=flight (the flight firmware) or mode=runtime (docs/fc-runtime.md) */
    if (!strcmp(eq + 1, "flight")) { c->rt_mode = 0; return 0; }
    if (!strcmp(eq + 1, "runtime")) { c->rt_mode = 1; return 0; }
    snprintf(err, errn, "mode=flight (the flight firmware) or mode=runtime (the IDE's programs and nothing else)"); return -1;
  }
  if (!strcmp(key, "rt_hb")) {                       /* rt_hb=SECONDS: the runtime panics when the knobs stop this long */
    char *end; float v = strtof(eq + 1, &end);
    if (end == eq + 1 || *end || !isfinite(v) || v < 0 || v > 10) { snprintf(err, errn, "rt_hb=SECONDS: the runtime panics when the IDE's knobs stop coming this long, 0.05 to 10 (0: never)"); return -1; }
    if (v > 0 && v < 0.05f) v = 0.05f;
    c->rt_hb_ms = (int16_t)lroundf(v * 1000); return 0;
  }
  if (!strcmp(key, "level_yaw")) {                   /* level_yaw=DEG: the IMU board turned about straight up */
    char *end; float y = strtof(eq + 1, &end);
    if (end == eq + 1 || *end || !isfinite(y) || fabsf(y) > 180) { snprintf(err, errn, "level_yaw=DEGREES: the IMU board turned about straight up, -180 to 180 (0: as the airframe says)"); return -1; }
    c->level_yaw = y; return 0;
  }
  if (!strcmp(key, "link_topic")) {                  /* the topics' prefix: PREFIX/link/to-fc and PREFIX/link/from-fc */
    if (strlen(eq + 1) >= sizeof c->link_prefix || !prefix_ok(eq + 1)) { snprintf(err, errn, "link_topic=PREFIX: up to 47 characters, no spaces, + or #, no / at either end"); return -1; }
    strcpy(c->link_prefix, eq + 1); return 0;
  }
  n = parse_list(eq + 1, v, FC_MAX_MOTORS);
  for(int i=0;i<n;i++)if(!isfinite(v[i]))n=-1;
  if (n < 0) { snprintf(err, errn, "%s: not a list of numbers", key); return -1; }
  if (!strcmp(key, "pmon")) {   /* pmon=CHIP,ADDR,USE1,SHUNT1[,USE2,SHUNT2,USE3,SHUNT3] or pmon=-1 */
    if (n == 1 && v[0] == -1) { c->pmon_chip = 0; for (int k = 0; k < 3; k++) c->pmon_use[k] = 0; }
    else if (n < 4 || n > 8 || n % 2 || (v[0] != LB_INA219 && v[0] != LB_INA226 && v[0] != LB_INA3221) || v[1] != (int)v[1] || v[1] < 0 || v[1] > 127) {
      snprintf(err, errn, "pmon=CHIP,ADDRESS,USE,SHUNT[,USE,SHUNT,USE,SHUNT]: chip 219, 226 or 3221; per channel what it watches (0 nothing, 1 the motors' pack, 2 a second pack, 3 another) and its shunt in ohms; or pmon=-1"); return -1;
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
    if(n!=2 || v[0]!=(int)v[0] || v[0]<-1 || v[0]>3 || v[1]!=(int)v[1] || (v[1]!=0 && (v[1]<8 || v[1]>119))) { snprintf(err,errn,"sensor=driver,address (-1 off,0 auto,1/2 named,3 custom)");return -1; }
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
    int m = !strcmp(key, "motors"), max = m ? FC_MAX_MOTORS : FC_MAX_JOINTS; int8_t *pins = m ? c->motor_pin : c->servo_pin;
    if (n > max) { snprintf(err, errn, "at most %d %s", max, key); return -1; }
    for (int i = 0; i < n; i++) if (v[i] < 0 || !pin_ok((int)v[i])) { snprintf(err, errn, "GPIO %d is reserved or cannot drive an output on this chip", (int)v[i]); return -1; }
    for (int i = 0; i < max; i++) pins[i] = i < n ? (int8_t)v[i] : -1;
  } else if (!strcmp(key,"motor_driver") || !strcmp(key,"motor_max")) {
    int driver=!strcmp(key,"motor_driver");uint8_t *dst=driver?c->motor_driver:c->motor_max_pct;
    for(int i=0;i<n;i++)if(v[i]<(driver?0:1) || v[i]>(driver?1:100) || v[i]!=(int)v[i]) {snprintf(err,errn,driver?"motor_driver: 0 ESC, 1 MOSFET":"motor_max: integer duty percentages 1–100");return -1;}
    for(int i=0;i<FC_MAX_MOTORS;i++)dst[i]=i<n?(uint8_t)v[i]:(driver?0:100);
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
    for (int i = 0; i < n && i < FC_MAX_JOINTS; i++) { if (v[i] < 800 || v[i] > 2200) { snprintf(err, errn, "servo_center: 800 to 2200 µs"); return -1; } c->servo_center_us[i] = (int16_t)v[i]; }
  } else if (!strcmp(key, "servo_us_per_rad")) {
    for (int i = 0; i < n && i < FC_MAX_JOINTS; i++) { if (fabsf(v[i]) < 100 || fabsf(v[i]) > 2000) { snprintf(err, errn, "servo_us_per_rad: 100 to 2000 (negative to reverse)"); return -1; } c->servo_us_per_rad[i] = v[i]; }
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
  } else if (!strcmp(key, "vref")) {
    if (n != 1 || v[0] < 3 || v[0] > 60) { snprintf(err, errn, "vref: the pack voltage the airframe's thrust is for, e.g. 16 for 4S"); return -1; }
    c->vref = v[0];
  } else if (!strcmp(key, "baud")) {
    if (n != 1 || (v[0] != 115200 && v[0] != 230400 && v[0] != 460800 && v[0] != 921600)) { snprintf(err, errn, "baud: 115200, 230400, 460800 or 921600 (the learning wants 921600)"); return -1; }
    c->link_baud = (int32_t)v[0];
  } else if (!strcmp(key, "crsf")) {
    if (n == 1 && v[0] == -1) c->crsf_rx = c->crsf_tx = -1;
    else if (n != 2 || !lb_input_pin((int)v[0]) || !pin_ok((int)v[1]) || v[1] < 0) { snprintf(err, errn, "crsf=rx,tx: free input and output pins (or crsf=-1)"); return -1; }
    else { c->crsf_rx = (int8_t)v[0]; c->crsf_tx = (int8_t)v[1]; }

  } else if (!strcmp(key, "link_uart")) {          /* the companion link on pins of its own: link_uart=TX,RX, or -1 (the USB port's UART0) */
    if (n == 1 && v[0] == -1) c->link_tx = c->link_rx = -1;
    else if (LB_LINK_UART < 0) { snprintf(err, errn, "link_uart: this chip has no spare UART (the link stays on the USB port's)"); return -1; }
    else if (n != 2 || v[0] < 0 || !lb_output_pin((int)v[0]) || !lb_input_pin((int)v[1])) { snprintf(err, errn, "link_uart=TX,RX: a free output pin and a free input pin (or link_uart=-1: the USB port's UART0)"); return -1; }
    else { c->link_tx = (int8_t)v[0]; c->link_rx = (int8_t)v[1]; }

  } else if (!strcmp(key, "nrf24")) {                 /* an nRF24L01's pins: nrf24=SCK,MOSI,MISO,CSN,CE, or nrf24=-1 */
    if (n == 1 && v[0] == -1) for (int i = 0; i < 5; i++) c->nrf_pin[i] = -1;
    else {
      int ok = n == 5; for (int i = 0; i < 5 && ok; i++) ok = v[i] >= 0 && (i == 2 ? lb_input_pin((int)v[i]) : pin_ok((int)v[i]));
      if (!ok) { snprintf(err, errn, "nrf24=SCK,MOSI,MISO,CSN,CE: free pins (MISO an input; the others outputs), or nrf24=-1"); return -1; }
      for (int i = 0; i < 5; i++) c->nrf_pin[i] = (int8_t)v[i];
    }

  } else if (!strcmp(key, "telemetry")) {
    if (n != 1 || v[0] < 0 || v[0] > 50) { snprintf(err, errn, "telemetry: 0 to 50 Hz"); return -1; }
    c->telem_hz = (int16_t)v[0];
  } else { snprintf(err, errn, "unknown setting %s", key); return -1; }
  return 0;
}
void hw_describe(const hw_config *c, char *out, int n) {
  int k=0;
  #define APP(...) do {if(k<n){int w=snprintf(out+k,(size_t)(n-k),__VA_ARGS__);if(w>0)k+=w<n-k?w:n-k;}}while(0)
  APP("motors=");for(int i=0;i<FC_MAX_MOTORS && c->motor_pin[i]>=0;i++)APP("%s%d",i?",":"",c->motor_pin[i]);
  APP(" motor_driver=");for(int i=0;i<FC_MAX_MOTORS && c->motor_pin[i]>=0;i++)APP("%s%u",i?",":"",c->motor_driver[i]);
  APP(" motor_max=");for(int i=0;i<FC_MAX_MOTORS && c->motor_pin[i]>=0;i++)APP("%s%u",i?",":"",c->motor_max_pct[i]);
  APP(" brushed_hz=%ld servos=",(long)c->brushed_hz);for(int i=0;i<FC_MAX_JOINTS && c->servo_pin[i]>=0;i++)APP("%s%d",i?",":"",c->servo_pin[i]);
  char rl[32]; rlink_cfg L; hw_radio(c,&L); rlink_describe(&L,rl,sizeof rl);
  APP(" esc_hz=%d esc_us=%d,%d",c->esc_hz,c->esc_min_us,c->esc_max_us);if(c->esc_stop_us)APP(",%d",c->esc_stop_us);
  if (c->link_mqtt) APP(" link=mqtt,%s,%u link_topic=%s", c->link_host, (unsigned)c->link_port, c->link_prefix); else APP(" link=uart link_topic=%s", c->link_prefix);
  if (c->link_tx >= 0) APP(" link_uart=%d,%d", c->link_tx, c->link_rx); else APP(" link_uart=-1(the USB port's)");
  if (c->level_mode == 2) APP(" level=%.1f,%.1f", (double)c->level_deg[0], (double)c->level_deg[1]); else APP(" level=%s", c->level_mode ? "off" : "boot");
  APP(" level_yaw=%.0f", (double)c->level_yaw);
  APP(" mode=%s rt_hb=%.2f", c->rt_mode ? "runtime" : "flight", c->rt_hb_ms / 1000.0);
  APP(" i2c=%d,%d battery=%d,%.1f vref=%.1f rate=%d telemetry=%d baud=%ld crsf=%d,%d radio=%s",
      c->sda,c->scl,c->batt_pin,(double)c->batt_divider,(double)c->vref,c->rate_hz,c->telem_hz,(long)c->link_baud,c->crsf_rx,c->crsf_tx,rl);
  APP(" tof=%d", c->tof_addr ? c->tof_addr : -1);
  if (c->imu_pwr_pin >= 0) APP(" imu_power=%d,%d", c->imu_pwr_pin, c->imu_pwr_on); else APP(" imu_power=-1");
  APP(" acc_bias=%.4g,%.4g,%.4g acc_scale=%.5g,%.5g,%.5g gyro_bias=%.4g,%.4g,%.4g", (double)c->acc_bias[0], (double)c->acc_bias[1], (double)c->acc_bias[2],
      (double)c->acc_scale[0], (double)c->acc_scale[1], (double)c->acc_scale[2], (double)c->gyro_bias[0], (double)c->gyro_bias[1], (double)c->gyro_bias[2]);
  if (c->pmon_chip) { APP(" pmon=%d,%d", c->pmon_chip, c->pmon_addr); for (int ch = 0; ch < lb_ina_channels(c->pmon_chip); ch++) APP(",%d,%.4g", c->pmon_use[ch], (double)c->pmon_shunt[ch]); }
  else APP(" pmon=-1");
  if (c->batt2_pin >= 0) APP(" battery2=%d,%.1f", c->batt2_pin, (double)c->batt2_divider); else APP(" battery2=-1");
  { rlink_cfg L2; if (!hw_radio2(c,&L2)) { rlink_describe(&L2,rl,sizeof rl); APP(" radio2=%s",rl); } else APP(" radio2=none"); }
  if (c->nrf_pin[0] >= 0) APP(" nrf24=%d,%d,%d,%d,%d",c->nrf_pin[0],c->nrf_pin[1],c->nrf_pin[2],c->nrf_pin[3],c->nrf_pin[4]); else APP(" nrf24=-1");
  /* the packet links' settings: the binding phrase and the password masked (show goes wherever the link goes) */
  if (rcfg_bind_default(c->bind)) APP(" bind=%s(the default: set your own)",RCFG_BIND_DEFAULT); else APP(" bind=(set, %d characters)",(int)strlen(c->bind));
  if (c->peer_channel) APP(" peers=%d",c->peer_channel); else APP(" peers=off");
  if (rcfg_bind_default(c->fleet)) APP(" fleet=%s(the default)",RCFG_BIND_DEFAULT); else APP(" fleet=(set, %d characters)",(int)strlen(c->fleet));
  if (c->wifi_ssid[0]) APP(" wifi=%s,%s",c->wifi_ssid,c->wifi_pass[0]?"********":"(default password)"); else APP(" wifi=(default)");
  APP(" servo_center=");
  for(int i=0;i<FC_MAX_JOINTS && c->servo_pin[i]>=0;i++)APP("%s%d",i?",":"",c->servo_center_us[i]);
  APP(" servo_us_per_rad=");for(int i=0;i<FC_MAX_JOINTS && c->servo_pin[i]>=0;i++)APP("%s%.0f",i?",":"",(double)c->servo_us_per_rad[i]);
  #undef APP
}

