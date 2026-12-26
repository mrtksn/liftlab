/* The flight controller's hardware: see hw.h. */
#include "hw.h"
#include "hw_migration.h"
#include "esp_board.h"
#include "bmp180.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define G 9.80665f

/* ───────── the wiring ───────── */
int hw_load(hw_config *c) {
  hw_defaults(c);
  nvs_handle_t h; if (nvs_open("dfb", NVS_READONLY, &h) != ESP_OK) return 0;
  hw_config t = {0}; size_t n = sizeof t;
  if(nvs_get_blob(h,"hw",&t,&n)==ESP_OK)lb_hw_restore(c,&t,n);
  nvs_close(h);
  char why[96];
  if (hw_check(c, why, sizeof why)) { printf("saved wiring refused: %s; using chip defaults\n", why); hw_defaults(c); }
  return 0;
}
int hw_save(const hw_config *c) {
  nvs_handle_t h; if (nvs_open("dfb", NVS_READWRITE, &h) != ESP_OK) return -1;
  esp_err_t e = nvs_set_blob(h, "hw", c, sizeof *c); if (e == ESP_OK) e = nvs_commit(h);
  nvs_close(h); return e == ESP_OK ? 0 : -1;
}
/* ───────── sensors ───────── */
#include "tof250.h"
#include "ina.h"
#include "qmc7983.h"
#include "bus_gate.h"
static i2c_master_bus_handle_t imu_i2c_bus;
static i2c_master_dev_handle_t imu_dev, baro_dev, mag_dev, tof_dev, pmon_dev;
static hw_config sensor_config;
static int custom_imu,custom_baro,custom_mag;
/* Drivers in code (driver=4): the flight program's drivers (flight.c, drv_core.h) read the chip; set by hw_drivers. */
static int (*code_read)(int role, float *out, int n);
static void (*code_restart)(int role);
static int64_t code_null_us;   /* since when the IMU's driver has given null (0: it gives readings) */
void hw_drivers(int (*read)(int role, float *out, int n), void (*restart)(int role)) { code_read = read; code_restart = restart; }
static int imu_kind, baro_kind, mag_kind;   /* mag_kind: 1 HMC5883L, 2 QMC7983 (as mag=) */
static int mag_misses;                         /* QMC7983 reads in a row that failed */
static uint8_t mag_at;                         /* its address */
static float gyro_bias[3];
static float acc_gain = 1;   /* the accelerometer's gain: makes it read 1 g at rest (hw_acc_calibrate) */
static i2c_master_dev_handle_t dev_at[128];   /* one handle an address: looking for the IMU again doesn't add more */
/* Each chip's gate (bus_gate.h): one that doesn't answer isn't asked all the time. The IMU's opens again soonest. */
static struct { i2c_master_dev_handle_t d; bus_gate g; } gates[12];
static bus_gate *gate_of(i2c_master_dev_handle_t d) {
  for (unsigned i = 0; i < sizeof gates / sizeof gates[0] && gates[i].d; i++) if (gates[i].d == d) return &gates[i].g;
  return NULL;
}
static void gate_add(i2c_master_dev_handle_t d) {
  for (unsigned i = 0; i < sizeof gates / sizeof gates[0]; i++) if (!gates[i].d) { gates[i].d = d; gates[i].g = (bus_gate){ .cap = 160000 }; return; }
}
static void gate_open(i2c_master_dev_handle_t d) { bus_gate *g = gate_of(d); if (g) bus_gate_reset(g); }
static void gates_open(void) { for (unsigned i = 0; i < sizeof gates / sizeof gates[0]; i++) bus_gate_reset(&gates[i].g); }
static void gate_cap(i2c_master_dev_handle_t d, int64_t cap) { bus_gate *g = gate_of(d); if (g) g->cap = cap; }
/* One transfer, 2 ms at most (14 bytes take 0.4 ms); none while the chip's gate is shut. */
static int wr(i2c_master_dev_handle_t d, uint8_t reg, uint8_t v) {
  bus_gate *g = gate_of(d); if (g && !bus_gate_open(g, esp_timer_get_time())) return -1;
  const uint8_t b[2] = { reg, v }; const int ok = i2c_master_transmit(d, b, 2, 2) == ESP_OK;
  if (g) bus_gate_said(g, esp_timer_get_time(), ok);
  return ok ? 0 : -1;
}
static int rd(i2c_master_dev_handle_t d, uint8_t reg, uint8_t *buf, int n) {
  bus_gate *g = gate_of(d); if (g && !bus_gate_open(g, esp_timer_get_time())) return -1;
  const int ok = i2c_master_transmit_receive(d, &reg, 1, buf, (size_t)n, 2) == ESP_OK;
  if (g) bus_gate_said(g, esp_timer_get_time(), ok);
  return ok ? 0 : -1;
}
static i2c_master_dev_handle_t add(uint8_t addr) {
  if (addr > 127) return NULL;
  if (dev_at[addr]) return dev_at[addr];
  i2c_device_config_t dc = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = 400000 };
  i2c_master_dev_handle_t d = NULL; if (i2c_master_bus_add_device(imu_i2c_bus, &dc, &d) != ESP_OK) return NULL;
  gate_add(d);
  return dev_at[addr] = d;
}
/* A chip cut off mid-byte (the ESP32 reset, or a voltage dip) can hold SDA low for good: nothing on the bus answers
 * until it's clocked out, and resetting the ESP32 doesn't power the chip off. Up to 9 clocks on SCL, then a stop. */
static void i2c_unstick(int sda, int scl) {
  if (sda < 0 || scl < 0) return;
  gpio_config_t g = { .pin_bit_mask = (1ULL << sda) | (1ULL << scl), .mode = GPIO_MODE_INPUT_OUTPUT_OD, .pull_up_en = GPIO_PULLUP_ENABLE };
  if (gpio_config(&g) != ESP_OK) return;
  gpio_set_level(sda, 1); gpio_set_level(scl, 1); esp_rom_delay_us(10);
  for (int i = 0; i < 9 && !gpio_get_level(sda); i++) { gpio_set_level(scl, 0); esp_rom_delay_us(5); gpio_set_level(scl, 1); esp_rom_delay_us(5); }
  gpio_set_level(scl, 0); esp_rom_delay_us(5); gpio_set_level(sda, 0); esp_rom_delay_us(5);
  gpio_set_level(scl, 1); esp_rom_delay_us(5); gpio_set_level(sda, 1); esp_rom_delay_us(10);
}

/* BMP280 calibration and state */
static struct { uint16_t T1, P1; int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9; } bc;
static float p0;
static lb_bmp180_cal b180;
static int b180_phase; static int32_t b180_ut; static int64_t b180_due;
static i2c_master_dev_handle_t custom_devices[128];
static int custom_read(int addr,int reg,uint8_t *buf,int n) {
  if(addr<8 || addr>119 || reg<0 || reg>255 || n<1 || n>64) return -1;
  if(!custom_devices[addr]) custom_devices[addr]=add((uint8_t)addr);
  return custom_devices[addr]?rd(custom_devices[addr],(uint8_t)reg,buf,n):-1;
}
static int custom_write(int addr,int reg,int value) {
  if(addr<8 || addr>119 || reg<0 || reg>255 || value<0 || value>255) return -1;
  if(!custom_devices[addr]) custom_devices[addr]=add((uint8_t)addr);
  return custom_devices[addr]?wr(custom_devices[addr],(uint8_t)reg,(uint8_t)value):-1;
}
#include "custom_sensors.h"

static SemaphoreHandle_t bus_lock;   /* the scan (link task) against a power cycle (sensor task) taking the bus down */
/* The bus for the devices' drivers in the flight program (rt_core.h rt_core.bus): one transfer, from the runtime's loop.
 * It waits for nothing: while a scan or a power cycle has the bus, the transfer fails (the driver reads nothing), and a
 * chip that holds the bus gets 2 ms. */
int hw_dev_xfer(void *ctx, int addr, int reg, const uint8_t *wr, int nw, uint8_t *rd, int nr) {
  (void)ctx;
  if (addr < 8 || addr > 119 || reg < -1 || reg > 255) return -1;
  if (bus_lock && xSemaphoreTake(bus_lock, 0) != pdTRUE) return -1;
  int r = -1;
  if (imu_i2c_bus) {
    i2c_master_dev_handle_t d = add((uint8_t)addr);
    if (d && nw > 0) r = i2c_master_transmit(d, wr, (size_t)nw, 2) == ESP_OK ? 0 : -1;
    else if (d && nr > 0 && reg >= 0) { const uint8_t r8 = (uint8_t)reg; r = i2c_master_transmit_receive(d, &r8, 1, rd, (size_t)nr, 2) == ESP_OK ? 0 : -1; }
    else if (d && nr > 0) r = i2c_master_receive(d, rd, (size_t)nr, 2) == ESP_OK ? 0 : -1;
  }
  if (bus_lock) xSemaphoreGive(bus_lock);
  return r;
}
static int i2c_scan(char *out, int n);
int hw_i2c_scan(char *out, int n) {
  if (bus_lock) xSemaphoreTake(bus_lock, portMAX_DELAY);
  const int found = i2c_scan(out, n);
  if (bus_lock) xSemaphoreGive(bus_lock);
  return found;
}
static int i2c_scan(char *out, int n) {
  int k = 0, found = 0, mpu = 0, mag = 0;
  #define APP(...) do { if (k < n) { int w = snprintf(out + k, (size_t)(n - k), __VA_ARGS__); if (w > 0) k += w < n - k ? w : n - k; } } while (0)
  APP("I2C on SDA %d, SCL %d:", sensor_config.sda, sensor_config.scl);
  if (!imu_i2c_bus) { APP(" the bus didn't start"); return 0; }
  for (int a = 0x08; a <= 0x77; a++) {
    if (i2c_master_probe(imu_i2c_bus, (uint16_t)a, 10) == ESP_OK) {
      found++; APP(" 0x%02x %s;", a, hw_i2c_name(a));
      mpu |= a == 0x68 || a == 0x69; mag |= a == 0x0C || a == 0x0D || a == 0x1E || a == 0x2C || a == 0x2D;
    }
    vTaskDelay(1);                                           /* (the sensor task's reads come in between) */
  }
  if (!found) APP(" nothing answers: check SDA/SCL, 3.3 V, ground and the pull-ups");
  else if (mpu && !mag && imu_kind != 1) APP(" (a GY-87's compass sits behind the MPU: it answers once the IMU driver is on, imu=0,0)");
  #undef APP
  return found;
}

/* An MPU-6050 family chip's settings: clock from the gyro's PLL (this also wakes it: after a reset it sleeps, reading
 * zeros); low-pass ~98 Hz (gyro; the MPU-6050's accelerometer too); 1 kHz; ±2000 °/s; ±8 g; the MPU-6500/9250's
 * accelerometer low-pass (its own register) ~99 Hz. Each is read back: a setting that didn't take would scale every
 * reading wrong. full: a chip reset first (100 ms). Then the GY-87's compass, behind the MPU, gets its bypass. */
static uint8_t imu_at, imu_who;
static int mpu_setup(i2c_master_dev_handle_t d, uint8_t who, int full) {
  if (full) { wr(d, 0x6B, 0x80); vTaskDelay(pdMS_TO_TICKS(100)); }
  static const uint8_t set[][2] = { { 0x6B, 0x01 }, { 0x1A, 0x02 }, { 0x19, 0x00 }, { 0x1B, 0x18 }, { 0x1C, 0x10 }, { 0x1D, 0x02 } };
  int bad = 0;
  for (unsigned q = 0; q < sizeof set / sizeof set[0]; q++) {
    if (set[q][0] == 0x1D && who == 0x68) continue;
    uint8_t back = 0xFF; wr(d, set[q][0], set[q][1]);
    if (rd(d, set[q][0], &back, 1) || (back & (set[q][0] == 0x1B || set[q][0] == 0x1C ? 0x18 : 0xFF)) != set[q][1]) bad = 1;
  }
  if (bad) return -1;
  return wr(d, 0x6A, 0x00) || wr(d, 0x37, 0x02) ? 1 : 0;   /* 1: set up, but the compass bypass failed */
}
static int lis_setup(i2c_master_dev_handle_t d) {
  wr(d, 0x20, 0x97);                                        /* 1.344 kHz, x y z on */
  wr(d, 0x23, 0x28);                                        /* ±8 g, high resolution */
  uint8_t r1 = 0, r4 = 0; return rd(d, 0x20, &r1, 1) || rd(d, 0x23, &r4, 1) || r1 != 0x97 || (r4 & 0x38) != 0x28 ? -1 : 0;
}
/* Looks for the IMU the wiring names (imu=), sets it up; what went wrong goes in log. Returns the log's length. */
static int imu_detect(const hw_config *c, hw_sensors *s, char *log, int logn) {
  int k = 0;
  #define LOG(...) do { if (log && k < logn) { int w_ = snprintf(log + k, (size_t)(logn - k), __VA_ARGS__); if (w_ > 0) k += w_ < logn - k ? w_ : logn - k; } } while (0)
  if (c->imu_driver == 4) { if (code_restart) { code_restart(HW_CODE_IMU); } imu_kind = 4; s->imu = 4; snprintf(s->imu_name, sizeof s->imu_name, "driver in code at 0x%02x", c->imu_addr); }
  if(c->imu_driver==3 && !custom_imu_init(c->imu_addr)) { custom_imu=1;imu_kind=3;s->imu=3;gate_cap(add(c->imu_addr?c->imu_addr:0x68),20000);snprintf(s->imu_name,sizeof s->imu_name,"custom C at 0x%02x",c->imu_addr); }
  /* The IMU: an MPU-6050 family chip at 0x68/0x69 (MPU-6050, MPU-6500, MPU-9250), else a LIS3DH at 0x18/0x19. */
  for (uint8_t a = 0x68; a <= 0x69 && !imu_kind && (c->imu_driver==0 || c->imu_driver==1); a++) {
    if(c->imu_addr && c->imu_addr!=a) continue;
    if (i2c_master_probe(imu_i2c_bus, a, 20) != ESP_OK) continue;
    i2c_master_dev_handle_t d = add(a); uint8_t who = 0;
    if (!d || rd(d, 0x75, &who, 1)) { LOG("0x%02x answers, but not its id; ", a); continue; }
    const char *nm = who == 0x68 ? "MPU-6050" : who == 0x70 ? "MPU-6500" : who == 0x71 ? "MPU-9250" : who == 0x73 ? "MPU-9255" : who == 0x72 ? "MPU-6052" : NULL;
    if (!nm) { LOG("0x%02x answers with id 0x%02x, not a known IMU; ", a, who); continue; }
    const int e = mpu_setup(d, who, 1);
    if (e < 0) { LOG("%s at 0x%02x didn't take its settings; ", nm, a); continue; }
    if (e > 0) LOG("MPU bypass failed; ");
    gate_cap(d, 20000); imu_dev = d; imu_kind = 1; imu_at = a; imu_who = who; s->imu = 1; snprintf(s->imu_name, sizeof s->imu_name, "%s at 0x%02x", nm, a);
  }
  for (uint8_t a = 0x18; a <= 0x19 && !imu_kind && (c->imu_driver==0 || c->imu_driver==2); a++) {
    if(c->imu_addr && c->imu_addr!=a) continue;
    if (i2c_master_probe(imu_i2c_bus, a, 20) != ESP_OK) continue;
    i2c_master_dev_handle_t d = add(a); uint8_t who = 0;
    if (!d || rd(d, 0x0F, &who, 1) || who != 0x33) continue;
    if (lis_setup(d)) { LOG("LIS3DH didn't take its settings; "); continue; }
    gate_cap(d, 20000); imu_dev = d; imu_kind = 2; imu_at = a; s->imu = 2; snprintf(s->imu_name, sizeof s->imu_name, "LIS3DH at 0x%02x (no gyro)", a);
  }
  if (!imu_kind && c->imu_driver >= 0) LOG("no IMU found on I2C (SDA %d, SCL %d); ", c->sda, c->scl);
  #undef LOG
  return k;
}

/* ── the bus, and the IMU's supply (imu_power=, hw.h) ── */
static int bus_start(const hw_config *c) {
  /* The driver prints several lines for every failed transfer, a byte at a time, from the sensor task: milliseconds
   * each. A chip that doesn't answer is said here, once (hw_imu_recover). */
  esp_log_level_set("i2c.master", ESP_LOG_NONE);
  i2c_unstick(c->sda, c->scl);
  i2c_master_bus_config_t bcfg = { .i2c_port = I2C_NUM_0, .sda_io_num = c->sda, .scl_io_num = c->scl, .clk_source = I2C_CLK_SRC_DEFAULT,
                                   .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true };
  return i2c_new_master_bus(&bcfg, &imu_i2c_bus) == ESP_OK ? 0 : -1;
}
static void bus_stop(void) {   /* every device off it, then the bus: what was found is looked for again after */
  for (int a = 0; a < 128; a++) if (dev_at[a]) i2c_master_bus_rm_device(dev_at[a]);
  memset(gates, 0, sizeof gates); memset(dev_at, 0, sizeof dev_at); memset(custom_devices, 0, sizeof custom_devices);
  imu_dev = baro_dev = mag_dev = tof_dev = pmon_dev = NULL;
  if (imu_i2c_bus) i2c_del_master_bus(imu_i2c_bus);
  imu_i2c_bus = NULL;
  imu_kind = baro_kind = mag_kind = mag_misses = 0; custom_imu = custom_baro = custom_mag = 0; b180_phase = 0;   /* (p0, the height's zero, stays) */
}
static void imu_supply(const hw_config *c, int on) { gpio_set_level(c->imu_pwr_pin, on ? c->imu_pwr_on : !c->imu_pwr_on); }
/* Off for 100 ms, the bus's lines held low meanwhile (through their pull-ups and the chip's input diodes they'd keep
 * it half powered, still latched), then on, 50 ms for the chip to start. */
static void imu_power_cycle(const hw_config *c) {
  gpio_config_t g = { .pin_bit_mask = (1ULL << c->sda) | (1ULL << c->scl), .mode = GPIO_MODE_OUTPUT };
  gpio_config(&g); gpio_set_level(c->sda, 0); gpio_set_level(c->scl, 0);
  imu_supply(c, 0); vTaskDelay(pdMS_TO_TICKS(100));
  imu_supply(c, 1); vTaskDelay(pdMS_TO_TICKS(50));
}
static int sensors_find(const hw_config *c, hw_sensors *s, char *log, int logn);
/* Continuous measurement, read back: 0 when it runs. */
static int qmc7983_start(i2c_master_dev_handle_t d) {
  uint8_t back=0;
  return wr(d,LB_QMC7983_PERIOD,1) || wr(d,LB_QMC7983_CTRL,LB_QMC7983_RUN) || rd(d,LB_QMC7983_CTRL,&back,1) || back!=LB_QMC7983_RUN ? -1 : 0;
}
int hw_sensors_init(const hw_config *c, hw_sensors *s, char *log, int logn) {
  memset(s, 0, sizeof *s); sensor_config=*c;
  if (!bus_lock) bus_lock = xSemaphoreCreateMutex();
  if (c->imu_pwr_pin >= 0) {   /* the IMU started from off: a reset of the ESP32 alone left it as it was */
    gpio_config_t g = { .pin_bit_mask = 1ULL << c->imu_pwr_pin, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&g); gpio_set_drive_capability(c->imu_pwr_pin, GPIO_DRIVE_CAP_3);   /* (~40 mA: the module straight from the pin) */
    imu_power_cycle(c);
  }
  if (bus_start(c)) { snprintf(log, logn, "I2C bus on SDA %d, SCL %d didn't start", c->sda, c->scl); return -1; }
  return sensors_find(c, s, log, logn);
}
static int sensors_find(const hw_config *c, hw_sensors *s, char *log, int logn) {
  int k = 0;
  if (c->tof_addr) tof_dev = add(c->tof_addr);
  if (c->pmon_chip && c->pmon_chip != HW_PMON_CODE) pmon_dev = add(c->pmon_addr);
  /* the IMU, three tries: a chip that came up with the ESP32 (one supply) can need a moment, or a bus reset */
  for (int tries = 0; tries < 3 && c->imu_driver >= 0; tries++) {
    if (tries) { i2c_master_bus_reset(imu_i2c_bus); vTaskDelay(pdMS_TO_TICKS(50)); }
    k = imu_detect(c, s, log, logn);
    if (imu_kind) break;
  }
  if (c->baro_driver == 4) { if (code_restart) { code_restart(HW_CODE_BARO); } baro_kind = 4; s->baro = 4; snprintf(s->baro_name, sizeof s->baro_name, "driver in code at 0x%02x", c->baro_addr); }
  if (c->mag_driver == 4) { if (code_restart) { code_restart(HW_CODE_MAG); } mag_kind = 4; s->mag = 4; snprintf(s->mag_name, sizeof s->mag_name, "driver in code at 0x%02x", c->mag_addr); }
  if(c->baro_driver==3 && !custom_baro_init(c->baro_addr)) { custom_baro=1;baro_kind=3;s->baro=3;snprintf(s->baro_name,sizeof s->baro_name,"custom C"); }
  if(c->mag_driver==3 && !custom_mag_init(c->mag_addr)) { custom_mag=1;s->mag=3;snprintf(s->mag_name,sizeof s->mag_name,"custom C"); }
  /* The barometer: BMP280 or BME280 at 0x76/0x77. */
  for (uint8_t a = 0x76; a <= 0x77 && !baro_kind && (c->baro_driver==0 || c->baro_driver==1); a++) {
    if (i2c_master_probe(imu_i2c_bus, a, 20) != ESP_OK) continue;
    if(c->baro_addr && c->baro_addr!=a) continue;
    i2c_master_dev_handle_t d = add(a); uint8_t id = 0, cal[24];
    if (!d || rd(d, 0xD0, &id, 1) || (id != 0x58 && id != 0x60) || rd(d, 0x88, cal, 24)) continue;
    #define U16(i) (uint16_t)(cal[i] | cal[i + 1] << 8)
    bc.T1 = U16(0); bc.T2 = (int16_t)U16(2); bc.T3 = (int16_t)U16(4); bc.P1 = U16(6); bc.P2 = (int16_t)U16(8); bc.P3 = (int16_t)U16(10);
    bc.P4 = (int16_t)U16(12); bc.P5 = (int16_t)U16(14); bc.P6 = (int16_t)U16(16); bc.P7 = (int16_t)U16(18); bc.P8 = (int16_t)U16(20); bc.P9 = (int16_t)U16(22);
    #undef U16
    wr(d, 0xF5, 0x08);                                        /* filter ×4, no standby */
    wr(d, 0xF4, 0x57);                                        /* temperature ×2, pressure ×16, running */
    baro_dev = d; baro_kind = 1; s->baro = 1; snprintf(s->baro_name, sizeof s->baro_name, "%s at 0x%02x", id == 0x60 ? "BME280" : "BMP280", a);
  }
  if(!baro_kind && (c->baro_driver==0 || c->baro_driver==2) && (!c->baro_addr || c->baro_addr==0x77)) {
    i2c_master_dev_handle_t d=add(0x77);uint8_t id=0,cal[22];
    if(d && !rd(d,0xD0,&id,1) && id==0x55 && !rd(d,0xAA,cal,22)) {
      int valid=1;for(int i=0;i<22;i+=2) if((cal[i]==0 && cal[i+1]==0) || (cal[i]==255 && cal[i+1]==255)) valid=0;
      if(valid) {
        #define B16(i) ((uint16_t)(cal[i]<<8|cal[i+1]))
        b180=(lb_bmp180_cal){.ac1=(int16_t)B16(0),.ac2=(int16_t)B16(2),.ac3=(int16_t)B16(4),.ac4=B16(6),.ac5=B16(8),.ac6=B16(10),.b1=(int16_t)B16(12),.b2=(int16_t)B16(14),.mb=(int16_t)B16(16),.mc=(int16_t)B16(18),.md=(int16_t)B16(20)};
        #undef B16
        baro_dev=d;baro_kind=2;s->baro=2;snprintf(s->baro_name,sizeof s->baro_name,"BMP180 at 0x77");
      }
    }
  }
  if(c->mag_driver==0 || c->mag_driver==1) {
    int addr=c->mag_addr?c->mag_addr:0x1e; i2c_master_dev_handle_t d=add((uint8_t)addr);uint8_t id[3];
    if(d && !rd(d,0x0A,id,3) && id[0]=='H' && id[1]=='4' && id[2]=='3' && !wr(d,0,0x78) && !wr(d,1,0x20) && !wr(d,2,0)) { mag_dev=d;mag_kind=1;s->mag=1;snprintf(s->mag_name,sizeof s->mag_name,"HMC5883L at 0x%02x",addr); }
  }
  /* QMC7983 at 0x2D, then 0x2C. One left running unread (the ESP32 restarted) answers only an address probe for up to
   * ~1.5 s: while it does, its ID is asked again, 50 ms apart. */
  for(int i=0;i<2 && !mag_kind && (c->mag_driver==0 || c->mag_driver==2);i++) {
    const uint8_t a=c->mag_addr?c->mag_addr:(uint8_t)(i?0x2C:0x2D);
    for(int t=0;t<40 && !mag_kind && i2c_master_probe(imu_i2c_bus,a,10)==ESP_OK;t++) {
      i2c_master_dev_handle_t d=add(a);uint8_t id=0;
      if(d && !rd(d,LB_QMC7983_ID_REG,&id,1)) { if(id!=LB_QMC7983_ID || qmc7983_start(d)) break;mag_dev=d;mag_at=a;mag_kind=2;s->mag=2;snprintf(s->mag_name,sizeof s->mag_name,"QMC7983 at 0x%02x",a); }
      else vTaskDelay(pdMS_TO_TICKS(50));
    }
    if(c->mag_addr) break;
  }
  if(!mag_kind && c->mag_driver>=0 && c->mag_driver<=2)
    k+=snprintf(log+k,logn-k,"%s not found; ",c->mag_driver==1?"HMC5883L":c->mag_driver==2?"QMC7983":"compass (HMC5883L, QMC7983)");
  if (k == 0 && log) log[0] = 0;
  return imu_kind ? 0 : -1;
}

int hw_tof_poll(int64_t now, float *range) {
  static int64_t next_poll, read_after;
  static int present;
  if (!tof_dev) return 0;
  if (read_after) {
    if (now < read_after) return 0;
    read_after = 0;
    uint8_t data[2];
    *range = i2c_master_receive(tof_dev, data, sizeof data, 2) == ESP_OK ? lb_tof250_metres(data) : 0;
    if (*range == 0) present = 0;
    return 1;
  }
  if (now < next_poll) return 0;
  if (!present) {
    /* An unplugged module is normal; probe slowly without flooding the console with transaction errors. */
    present = i2c_master_probe(imu_i2c_bus, sensor_config.tof_addr, 2) == ESP_OK;
    if (!present) { next_poll = now + 1000000; *range = 0; return 1; }
  }
  next_poll = now + 100000;   /* the factory 10 Hz update rate */
  const uint8_t reg = 0;
  if (i2c_master_transmit(tof_dev, &reg, 1, 2) != ESP_OK) { present = 0; *range = 0; return 1; }
  read_after = esp_timer_get_time() + 1000;   /* the datasheet's recommended preparation time */
  return 0;
}

/* The power monitor (ina.h): configured when it first answers, then read one register a call (each ~0.1 ms at
 * 400 kHz), the channels in use in turn, a full set every 50 ms. */
int hw_pmon_poll(int64_t now, float volts[3], float amps[3]) {
  static int64_t next; static int present, step; static float v[3], a[3];
  if (!pmon_dev || now < next) return 0;
  const hw_config *c = &sensor_config; const int chip = c->pmon_chip;
  if (!present) {
    int mask = 0; for (int k = 0; k < 3; k++) if (c->pmon_use[k]) mask |= 1 << k;
    const uint16_t cf = lb_ina_config(chip, mask); const uint8_t w[3] = { 0x00, (uint8_t)(cf >> 8), (uint8_t)cf };
    if (i2c_master_probe(imu_i2c_bus, c->pmon_addr, 2) != ESP_OK || i2c_master_transmit(pmon_dev, w, 3, 2) != ESP_OK) { next = now + 1000000; return -1; }
    present = 1; step = 0; next = now + 20000; return 0;     /* (its first conversions) */
  }
  /* step 2k: channel k's shunt, 2k + 1: its bus; channels not in use are passed over */
  while (step < 6 && !c->pmon_use[step / 2]) step += 2;
  if (step >= 6) {
    for (int k = 0; k < 3; k++) { volts[k] = c->pmon_use[k] ? v[k] : 0; amps[k] = c->pmon_use[k] ? a[k] : 0; }
    step = 0; next = now + 50000 - 6 * 3000;
    if (next < now + 3000) next = now + 3000;
    return 1;
  }
  const int k = step / 2, bus = step % 2; const uint8_t reg = lb_ina_reg(chip, k, bus); uint8_t b[2];
  if (i2c_master_transmit_receive(pmon_dev, &reg, 1, b, 2, 2) != ESP_OK) { present = 0; next = now + 1000000; return -1; }
  const float x = lb_ina_volts(chip, bus, b);
  if (bus) v[k] = x; else a[k] = x / c->pmon_shunt[k];
  step++; next = now + 3000; return 0;
}

/* A reading as the chip gives it (its axes, SI units), then calibrated: the accelerometer by its calibration (acc_bias,
 * acc_scale) and the gain measured at power-up (acc_gain: 1 when calibrated), the gyro less its offset. */
static int imu_read_raw(hw_imu *m);
int hw_imu_read(hw_imu *m) {
  const int e = imu_read_raw(m);
  if (e) return e;
  for (int i = 0; i < 3; i++) m->acc[i] = (m->acc[i] - sensor_config.acc_bias[i]) * sensor_config.acc_scale[i] * acc_gain;
  if (m->have_gyro) for (int i = 0; i < 3; i++) m->gyro[i] -= gyro_bias[i];
  return 0;
}
void hw_imu_uncal(const hw_imu *m, float acc[3], float gyro[3]) {
  for (int i = 0; i < 3; i++) { acc[i] = m->acc[i] / (sensor_config.acc_scale[i] * acc_gain) + sensor_config.acc_bias[i]; gyro[i] = m->gyro[i] + gyro_bias[i]; }
}
int hw_acc_calibrated(void) {
  for (int i = 0; i < 3; i++) if (sensor_config.acc_bias[i] != 0 || sensor_config.acc_scale[i] != 1) return 1;
  return 0;
}
static int imu_read_raw(hw_imu *m) {
  uint8_t b[14];
  m->have_gyro = 0;
  if (imu_kind == 4) {   /* its driver in code: gyro, then accel. No driver yet: HW_NONE; none from it for 0.5 s: failed */
    float o[7]; const int r = code_read ? code_read(HW_CODE_IMU, o, 7) : -2;
    if (r == -2) return HW_NONE;
    if (r < 0) return -1;
    if (r == 0) { const int64_t t = esp_timer_get_time(); if (!code_null_us) { code_null_us = t; } return t - code_null_us > 500000 ? -1 : HW_NONE; }
    code_null_us = 0;
    for (int i = 0; i < 3; i++) { m->gyro[i] = o[1 + i]; m->acc[i] = o[4 + i]; }
    m->have_gyro = 1; return 0;
  }
  if(custom_imu) return custom_imu_read(m);
  if (imu_kind == 1) {
    if (rd(imu_dev, 0x3B, b, 14)) return -1;
    /* A reading that can't be one: all zeros (the chip reset itself after a dip and sleeps: the accelerometer reads
     * no gravity) or all ones (nothing drives the bus). And one that doesn't change: a live chip's noise and
     * temperature change every sample, so 25 the same in a row is a chip that stopped. */
    static uint8_t last[14]; static int same;
    int z = 1, f = 1; for (int i = 0; i < 6; i++) { z &= b[i] == 0; } for (int i = 0; i < 14; i++) f &= b[i] == 0xFF;
    if (z) return HW_ASLEEP;
    if (f) return -1;
    if (!memcmp(b, last, sizeof last)) { if (++same >= 25) return -1; } else { same = 0; memcpy(last, b, sizeof last); }
    const float ka = 8 * G / 32768.0f, kg = 2000.0f * (float)M_PI / 180.0f / 32768.0f;
    for (int i = 0; i < 3; i++) {
      m->acc[i] = (float)(int16_t)(b[2 * i] << 8 | b[2 * i + 1]) * ka;
      m->gyro[i] = (float)(int16_t)(b[8 + 2 * i] << 8 | b[9 + 2 * i]) * kg;
    }
    m->have_gyro = 1; return 0;
  }
  if (imu_kind == 2) {
    if (rd(imu_dev, 0x28 | 0x80, b, 6)) return -1;
    for (int i = 0; i < 3; i++) { m->acc[i] = (float)((int16_t)(b[2 * i] | b[2 * i + 1] << 8) >> 4) * 0.004f * G; m->gyro[i] = 0; }
    return 0;
  }
  return -1;
}
void hw_gyro_calibrate(const float bias[3]) { for (int i = 0; i < 3; i++) gyro_bias[i] = bias[i]; }
void hw_acc_calibrate(float k) { acc_gain *= k; }
float hw_acc_gain(void) { return acc_gain; }

/* the I2C steps: the bus reset, then the IMU set up again (its registers, else a chip reset), else looked for again */
static int imu_recover_bus(hw_sensors *s, char *msg, int n) {
  i2c_master_bus_reset(imu_i2c_bus);   /* clocks out a chip holding SDA, and the ESP32's I2C unit starts again */
  gates_open();                        /* every chip gets asked afresh */
  if (imu_kind == 1) {
    uint8_t who = 0;
    if (rd(imu_dev, 0x75, &who, 1)) { snprintf(msg, n, "IMU at 0x%02x doesn't answer (bus reset): check SDA/SCL, 3.3 V, ground", imu_at); return -1; }
    if (who != imu_who) { snprintf(msg, n, "IMU at 0x%02x answers with id 0x%02x, not 0x%02x: a bad bus?", imu_at, who, imu_who); return -1; }
    if (mpu_setup(imu_dev, imu_who, 0) >= 0) { snprintf(msg, n, "IMU answers again (bus reset, settings written again)"); return 0; }
    if (mpu_setup(imu_dev, imu_who, 1) >= 0) { snprintf(msg, n, "IMU answers again (chip reset and set up again)"); return 0; }
    snprintf(msg, n, "IMU at 0x%02x answers but won't keep its settings", imu_at); return -1;
  }
  if (imu_kind == 3) {
    if (!custom_imu_init(sensor_config.imu_addr)) { snprintf(msg, n, "IMU answers again (custom driver set up again)"); return 0; }
    snprintf(msg, n, "custom IMU doesn't answer (bus reset)"); return -1;
  }
  if (imu_kind == 4) {
    if (code_restart) code_restart(HW_CODE_IMU);
    code_null_us = 0;
    snprintf(msg, n, "IMU: its driver in code starts again (bus reset)"); return 0;
  }
  if (imu_kind == 2) {
    if (!lis_setup(imu_dev)) { snprintf(msg, n, "accelerometer answers again"); return 0; }
    snprintf(msg, n, "LIS3DH doesn't answer (bus reset)"); return -1;
  }
  /* none found at the start: look again (an IMU powered after the ESP32, or a bus that was stuck then) */
  char log[96] = ""; imu_detect(&sensor_config, s, log, sizeof log);
  if (imu_kind) { snprintf(msg, n, "IMU found: %s", s->imu_name); return 0; }
  snprintf(msg, n, "still no IMU: %s", log[0] ? log : "nothing answers"); return -1;
}
int hw_imu_recover(hw_sensors *s, char *msg, int n) {
  const hw_config *c = &sensor_config;
  if (c->imu_driver < 0) { snprintf(msg, n, "no IMU wired (imu=-1)"); return -1; }
  if (!imu_i2c_bus) {   /* (it didn't start again after a power cycle: try again) */
    if (bus_lock) xSemaphoreTake(bus_lock, portMAX_DELAY);
    const int up = !bus_start(c); char log[96] = ""; hw_sensors t; memset(&t, 0, sizeof t);
    if (up) { sensors_find(c, &t, log, sizeof log); *s = t; }
    if (bus_lock) xSemaphoreGive(bus_lock);
    if (!up) { snprintf(msg, n, "the I2C bus on SDA %d, SCL %d doesn't start", c->sda, c->scl); return -1; }
    if (imu_kind) { snprintf(msg, n, "IMU answers again: %s", s->imu_name); return 0; }
  }
  if (!imu_recover_bus(s, msg, n)) return 0;
  /* The last step, with imu_power=: a chip latched by a spike answers nothing, whatever the bus sends; only taking
   * its power away clears it. The whole bus goes down for it (its other sensors share the supply), every sensor is
   * looked for again after, and that's said too. At most every 2 s: a missing IMU isn't switched off and on all along. */
  static int64_t last_cycle;
  const int64_t now = esp_timer_get_time();
  if (c->imu_pwr_pin < 0 || (last_cycle && now - last_cycle < 2000000)) return -1;
  last_cycle = now;
  if (bus_lock) xSemaphoreTake(bus_lock, portMAX_DELAY);
  bus_stop(); imu_power_cycle(c);
  const int up = !bus_start(c);
  char log[96] = "";
  hw_sensors t; memset(&t, 0, sizeof t);
  if (up) sensors_find(c, &t, log, sizeof log);
  if (bus_lock) xSemaphoreGive(bus_lock);
  if (!up) { snprintf(msg, n, "IMU power switched off and on, but the I2C bus didn't start again"); return -1; }
  *s = t;
  if (imu_kind) { snprintf(msg, n, "IMU answers again (its power switched off and on: %s)", s->imu_name); return 0; }
  snprintf(msg, n, "IMU power switched off and on: still no IMU (%s)", log[0] ? log : "nothing answers"); return -1;
}

int hw_baro_read(float *alt) {
  if(custom_baro) return custom_baro_read(alt);
  if (baro_kind == 4) { float o[2]; if (code_read && code_read(HW_CODE_BARO, o, 2) == 1 && isfinite(o[1])) { *alt = o[1]; return 1; } return 0; }
  if (!baro_kind) return 0;
  if(baro_kind==2) {
    int64_t now=esp_timer_get_time();uint8_t b[3];
    if(b180_phase && now<b180_due) return 0;
    if(!b180_phase) { if(wr(baro_dev,0xF4,0x2e)) return 0; b180_phase=1;b180_due=now+5000;return 0; }
    if(b180_phase==1) { if(rd(baro_dev,0xF6,b,2) || wr(baro_dev,0xF4,lb_bmp180_cmd(LB_BMP180_OSS))) {b180_phase=0;return 0;} b180_ut=b[0]<<8|b[1];b180_phase=2;b180_due=now+lb_bmp180_wait_us(LB_BMP180_OSS);return 0; }
    b180_phase=0;if(rd(baro_dev,0xF6,b,3)) return 0;int32_t pa;
    if(lb_bmp180_pressure(&b180,b180_ut,lb_bmp180_up(b,LB_BMP180_OSS),LB_BMP180_OSS,&pa)) return 0;
    if(p0==0) { p0=(float)pa; }
    *alt=44330.0f*(1-powf((float)pa/p0,0.190295f));return 1;
  }
  uint8_t b[6]; if (rd(baro_dev, 0xF7, b, 6)) return 0;
  int32_t adc_P = (int32_t)(b[0] << 12 | b[1] << 4 | b[2] >> 4), adc_T = (int32_t)(b[3] << 12 | b[4] << 4 | b[5] >> 4);
  /* the datasheet's compensation (32-bit temperature, 64-bit pressure) */
  int32_t v1 = ((((adc_T >> 3) - ((int32_t)bc.T1 << 1))) * (int32_t)bc.T2) >> 11;
  int32_t v2 = (((((adc_T >> 4) - (int32_t)bc.T1) * ((adc_T >> 4) - (int32_t)bc.T1)) >> 12) * (int32_t)bc.T3) >> 14;
  int32_t t_fine = v1 + v2;
  int64_t p1 = (int64_t)t_fine - 128000, p2 = p1 * p1 * (int64_t)bc.P6;
  p2 += (p1 * (int64_t)bc.P5) << 17; p2 += ((int64_t)bc.P4) << 35;
  p1 = ((p1 * p1 * (int64_t)bc.P3) >> 8) + ((p1 * (int64_t)bc.P2) << 12);
  p1 = ((((int64_t)1) << 47) + p1) * (int64_t)bc.P1 >> 33;
  if (!p1) return 0;
  int64_t p = 1048576 - adc_P; p = (((p << 31) - p2) * 3125) / p1;
  p1 = ((int64_t)bc.P9 * (p >> 13) * (p >> 13)) >> 25; p2 = ((int64_t)bc.P8 * p) >> 19;
  p = ((p + p1 + p2) >> 8) + ((int64_t)bc.P7 << 4);
  float pa = (float)p / 256.0f;
  if (pa < 30000 || pa > 110000) return 0;
  if (p0 == 0) p0 = pa;
  *alt = 44330.0f * (1.0f - powf(pa / p0, 0.190295f));
  return 1;
}

int hw_mag_read(float mag[3]) {
  float raw[3];
  if (mag_kind == 4) { float o[4]; if (!code_read || code_read(HW_CODE_MAG, o, 4) != 1) { return 0; } for (int i = 0; i < 3; i++) raw[i] = o[1 + i]; }
  else if(custom_mag) { if(!custom_mag_read(raw)) return 0; }
  else if(mag_kind==2) {
    uint8_t b[LB_QMC7983_READ];
    /* late reads (the loop held up) make it NACK a while: every 10th miss (~100 ms) it's probed and started again */
    if(rd(mag_dev,0,b,sizeof b)) { if(++mag_misses%10==0 && i2c_master_probe(imu_i2c_bus,mag_at,2)==ESP_OK) { gate_open(mag_dev); qmc7983_start(mag_dev); } return 0; }
    mag_misses=0;
    const int r=lb_qmc7983_field(b,raw);
    if(r<0) qmc7983_start(mag_dev);   /* back in standby on its own */
    if(r<=0) return 0;
  }
  else { if(!mag_dev) return 0;uint8_t status,b[6];if(rd(mag_dev,9,&status,1) || !(status&1) || rd(mag_dev,3,b,6)) return 0;
    int16_t x=(int16_t)(b[0]<<8|b[1]),z=(int16_t)(b[2]<<8|b[3]),y=(int16_t)(b[4]<<8|b[5]);if(x==-4096 || y==-4096 || z==-4096) return 0;
    raw[0]=x*(100.0f/1090);raw[1]=y*(100.0f/1090);raw[2]=z*(100.0f/1090); }
  for(int i=0;i<3;i++) { if(!isfinite(raw[i])) return 0;raw[i]=(raw[i]-sensor_config.mag_bias[i])*sensor_config.mag_scale[i]; }
  for(int i=0;i<3;i++) { mag[i]=0;for(int j=0;j<3;j++) mag[i]+=sensor_config.mag_matrix[3*i+j]*raw[j]; }
  return 1;
}

/* ───────── battery ───────── */
/* One ADC1 unit for both packs: battery= (the motors', read for the flight core) and battery2= (a second pack's). */
typedef struct { adc_channel_t ch; adc_cali_handle_t cali; float divider, vf; int on; } batt_in;
static adc_oneshot_unit_handle_t adc; static batt_in B1, B2;
static int batt_setup(batt_in *b, int pin, float divider) {
  adc_unit_t unit;
  if (adc_oneshot_io_to_channel(pin, &unit, &b->ch) != ESP_OK || unit != ADC_UNIT_1) return -1;
  if (!adc) { adc_oneshot_unit_init_cfg_t uc = { .unit_id = ADC_UNIT_1 }; if (adc_oneshot_new_unit(&uc, &adc) != ESP_OK) { adc = NULL; return -1; } }
  adc_oneshot_chan_cfg_t cc = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
  adc_oneshot_config_channel(adc, b->ch, &cc);
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
  adc_cali_curve_fitting_config_t ccali = { .unit_id = ADC_UNIT_1, .chan = b->ch, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
  if (adc_cali_create_scheme_curve_fitting(&ccali, &b->cali) != ESP_OK) b->cali = NULL;
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
  adc_cali_line_fitting_config_t lc = { .unit_id = ADC_UNIT_1, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
  if (adc_cali_create_scheme_line_fitting(&lc, &b->cali) != ESP_OK) b->cali = NULL;
#endif
  b->divider = divider; b->on = 1; return 0;
}
int hw_battery_init(const hw_config *c) {
  int r = 0;
  if (c->batt_pin >= 0 && batt_setup(&B1, c->batt_pin, c->batt_divider)) r = -1;
  if (c->batt2_pin >= 0 && batt_setup(&B2, c->batt2_pin, c->batt2_divider)) r = -1;
  return r;
}
static float batt_read(batt_in *b) {
  if (!adc || !b->on) return 0;
  int mv = 0, raw = 0;
  if (b->cali) { if (adc_oneshot_get_calibrated_result(adc, b->cali, b->ch, &mv) != ESP_OK) return b->vf; }
  else { if (adc_oneshot_read(adc, b->ch, &raw) != ESP_OK) return b->vf; mv = raw * 3300 / 4095; }
  float v = mv / 1000.0f * b->divider;
  b->vf = b->vf == 0 ? v : b->vf + (v - b->vf) * 0.2f;   /* called at 20 Hz: ~0.25 s smoothing */
  return b->vf;
}
float hw_battery_read(void) { return batt_read(&B1); }
float hw_battery2_read(void) { return batt_read(&B2); }

/* ── light sleep ── */
void hw_sleep_pins(const hw_config *c) {
  #define KEEP(p) do { if ((p) >= 0) gpio_sleep_sel_dis((gpio_num_t)(p)); } while (0)
  for (int i = 0; i < HW_MAX_MOTORS; i++) KEEP(c->motor_pin[i]);
  for (int i = 0; i < HW_MAX_SERVOS; i++) KEEP(c->servo_pin[i]);
  KEEP(c->sda); KEEP(c->scl); KEEP(c->imu_pwr_pin); KEEP(c->link_tx); KEEP(c->link_rx);
  for (int i = 0; i < HW_MAX_DRIVES; i++) if (c->drive_kind[i]) for (int p = 0; p < 3; p++) KEEP(c->drive_pin[p][i]);
  KEEP(c->bus_tx); KEEP(c->bus_rx); KEEP(c->bus_dir); KEEP(c->can_tx); KEEP(c->can_rx);
  #undef KEEP
}
