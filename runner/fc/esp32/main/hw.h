/* The controller's hardware: the wiring (kept in flash, changed over the link), the sensors on the I2C bus, the motors'
 * outputs (pulses, MOSFETs, H-bridges, a serial and a CAN bus), the encoders, and the battery voltage. Nothing about
 * flying or walking: the runtime's program does that (docs/fc-runtime.md). */
#ifndef DFB_HW_H
#define DFB_HW_H
#include <stdint.h>
#include "rn.h"

#define HW_MAX_MOTORS 12
#define HW_MAX_SERVOS 8
#define HW_MAX_DRIVES 12   /* the joints' other motors (drives=) */
#define HW_MAX_ENC 8       /* encoders (enc_a=) */
#define HW_MAX_OUTPUTS 16  /* motors of every kind at once (rt_core.h RT_OUT_MAX) */
/* What drives a joint that isn't a hobby servo. An H-bridge, by its inputs: two that both take PWM (DRV8833, L9110S); a
 * PWM and a direction (DRV8838, MD10C); or a PWM and two directions (TB6612, L298N). Or a motor with a controller of its
 * own, on the serial or the CAN bus (mot_core.h MOT_SERIAL, MOT_CAN), whose driver comes with the program. */
enum { HW_DRIVE_NONE = 0, HW_DRIVE_IN_IN = 1, HW_DRIVE_PWM_DIR = 2, HW_DRIVE_PWM_IN_IN = 3, HW_DRIVE_SERIAL = 4, HW_DRIVE_CAN = 5 };
/* What a joint's motor gets when its program stops: its zero (a servo's middle, standing still), what it was sent last,
 * or nothing (it lets go). */
enum { HW_STOP_ZERO = 0, HW_STOP_HOLD = 1, HW_STOP_OFF = 2 };
/* One IMU sample: the sensor's axes, rad/s and m/s² (the accelerometer reads +g up when level); the barometer's
 * height [m] from where it started and the compass, when there are new ones. */
typedef struct {
  float gyro[3], acc[3]; int have_gyro;
  float baro_alt; int have_baro;
  float mag[3]; int have_mag;
} hw_imu;
typedef hw_imu fc_imu;   /* (a custom_sensors.h written for the flight firmware: the same sample) */

#define HW_VERSION 22
/* The saved wiring (NVS "hw"). Its layout stays as it was saved: fields marked (retired) belonged to the flight
 * firmware that's gone (its radio, level trim, pack voltage, telemetry rate, mode); they're kept so a saved blob
 * still loads, and nothing reads them. */
typedef struct {
  uint32_t version;
  int8_t motor_pin[HW_MAX_MOTORS];   /* −1: not wired */
  int8_t servo_pin[HW_MAX_SERVOS];
  int16_t esc_hz, esc_min_us, esc_max_us;          /* standard PWM ESCs: 50–490 Hz, 1000–2000 µs (stop pulse: esc_stop_us) */
  int16_t servo_center_us[HW_MAX_SERVOS];
  float servo_us_per_rad[HW_MAX_SERVOS];           /* negative: the servo turns the other way */
  int8_t sda, scl;
  int8_t batt_pin; float batt_divider;             /* ADC pin (−1: none) and the divider's ratio (pack V / pin V) */
  int16_t rate_hz, telem_hz;                       /* the runtime's loop [Hz]; telem_hz (retired) */
  float vref;                                      /* (retired) */
  int32_t link_baud;                               /* the Pi's serial link (and the USB port): 921600 for the learning */
  int8_t crsf_rx, crsf_tx;                         /* (retired) */
  int16_t elrs_rate, elrs_ratio;                   /* (retired) */
  int8_t imu_driver, baro_driver, mag_driver; /* -1 disabled, 0 auto, 1/2 named (imu: MPU, LIS3DH; baro: BMP280, BMP180; mag: HMC5883L, QMC7983), 3 custom C */
  uint8_t imu_addr, baro_addr, mag_addr; /* 0 auto, otherwise 7-bit I2C address */
  float mag_matrix[9], mag_bias[3], mag_scale[3]; /* sensor axes -> body; bias in microtesla */
  /* Appended: v2–v5 blobs retain their layout and migrate to ESC defaults. */
  uint8_t motor_driver[HW_MAX_MOTORS]; /* 0 ESC pulse PWM, 1 active-high brushed MOSFET duty PWM */
  uint8_t motor_max_pct[HW_MAX_MOTORS]; /* brushed duty ceiling, 1–100%; ESC ignores it */
  int32_t brushed_hz;                 /* one shared brushed timer frequency, 1000–30000 Hz */
  /* Appended in v7–v11, (retired): the flight firmware's radio links, binding phrase, Wi-Fi network and the other
   * drones (radio=, radio2=, bind=, wifi=, nrf24=, peers=, fleet=). */
  int8_t radio_kind;                  /* RLINK_ELRS (its rate and ratio above), RLINK_ESPNOW, RLINK_WIFI, RLINK_SERIAL, RLINK_NRF24 */
  int8_t radio_channel;               /* ESP-NOW, Wi-Fi access point: the Wi-Fi channel, 1–13 */
  int8_t radio_opt;                   /* ESP-NOW: long range (1); Wi-Fi: joins a network (1) or makes one (0); serial: half (1) */
  int8_t radio_pad;
  char bind[32];                      /* the binding phrase, 1–31 characters (both ends the same) */
  char wifi_ssid[33], wifi_pass[64];  /* wifi=SSID,PASSWORD (empty: the defaults) */
  /* Appended in v8 (v7 blobs migrate with the default): a serial line's speed (radio=serial,BAUD; radio_opt: half). */
  int32_t radio_baud;
  /* Appended in v9 (v8 blobs migrate with no module): an nRF24L01's pins (nrf24=SCK,MOSI,MISO,CSN,CE; −1: none) and
   * its data rate (radio=nrf24,KBPS). */
  int8_t nrf_pin[5];
  int8_t nrf_pad;
  int16_t radio_kbps;
  /* Appended in v10 (v9 blobs migrate with none): a second radio link at once (radio2=; fc/lmux.h merges the two):
   * its kind (−1: none) and its settings as rlink_make takes them. */
  int8_t radio2_kind;
  int8_t radio2_pad[3];
  int32_t radio2_a, radio2_b;
  /* Appended in v11 (v10 blobs migrate with them off): the other drones (fc/peer.h over ESP-NOW): the Wi-Fi channel
   * (0: off; an ESP-NOW link's own) and the fleet phrase (every drone of the fleet the same). */
  int8_t peer_channel;
  int8_t peer_pad[3];
  char fleet[32];
  /* Appended in v12 (v11 blobs migrate with none): an ESC whose stop pulse lies below its running range
   * (esc_us=MIN,MAX,STOP). At zero throttle the motors get STOP µs instead of MIN; 0: MIN, as standard ESCs want. */
  int16_t esc_stop_us;
  int16_t esc_pad;
  /* Also v12, (retired): the companion link over MQTT (link=mqtt, link_topic=). */
  int8_t link_mqtt;
  int8_t link_pad;
  uint16_t link_port;
  char link_host[48], link_prefix[48];
  /* Appended in v13 (v12 blobs migrate with none): the companion's serial link on pins of its own (link_uart=TX,RX), on
   * a UART beside the USB port's (LB_LINK_UART): then programs come that way, and the USB port keeps the console,
   * settings and airframes. −1: the link shares UART0 with the USB port (GPIO 1 and 3 on an ESP32 DevKit). */
  int8_t link_tx, link_rx;
  int8_t link_uart_pad[2];
  /* Appended in v14, (retired): the flight firmware's level trim (level=). */
  int8_t level_mode;
  int8_t level_pad[3];
  float level_deg[2];
  /* Appended in v15 (v14 blobs migrate with none): a second pack's voltage (battery2=PIN,DIVIDER; −1: none), as a pack
   * of its own for the boards. It is only reported (telemetry item "packs"): the throttle's sag correction and the
   * arming check stay on the motors' pack (battery=). */
  int8_t batt2_pin;
  int8_t batt2_pad[3];
  float batt2_divider;
  /* Appended in v16, (retired): level_yaw=. */
  float level_yaw;
  uint8_t tof_addr;             /* TOF250 7-bit I2C address, 0 disabled */
  /* Appended in v18 (v17 blobs migrate with none): a power monitor on the sensors' I2C bus (pmon=CHIP,ADDR,USE,SHUNT…):
   * an INA219 or INA226 (one channel) or INA3221 (three), read by ina.h, or any chip whose driver in code comes with the
   * flight program (chip 1: drv_core.h DRV_POWER; it has its own settings: the shunts here are for the record). Each
   * channel measures one pack's voltage and current, an INA's through a shunt resistor in its + lead (pmon_shunt, ohms).
   * What a channel watches (pmon_use): 0 nothing, 1 the motors' pack (its voltage stands in for battery= when that has no
   * pin), 2 a second pack (for battery2=), 3 another source. "power" reports every channel in use: volts, amps and the
   * charge used since power-up. */
  uint8_t pmon_addr;
  int16_t pmon_chip;            /* 0 none, 219, 226, 3221, or HW_PMON_CODE */
  int8_t pmon_use[3];
  int8_t pmon_pad;
  float pmon_shunt[3];
  /* Appended in v19 (v18 blobs migrate with none): the IMU's supply switched by a GPIO (imu_power=PIN[,LEVEL]; −1: not
   * switched): the pin feeding the module's VCC itself (a few mA; LEVEL 1, the default) or a P-MOSFET's gate (LEVEL
   * 0: on while the pin is low). A chip latched up by a voltage spike answers nothing on the bus, whatever is sent to
   * it: the IMU's last recovery step switches it off and on (hw_imu_recover), and every start does (a reset of the
   * ESP32 alone leaves it powered). */
  int8_t imu_pwr_pin;
  int8_t imu_pwr_on;            /* the level that powers it: 1 or 0 */
  int8_t imu_pwr_pad[2];
  /* Appended in v20 (v19 blobs migrate uncalibrated): the IMU's calibration in its own axes, as LiftLab's Tune →
   * Sensor calibration measures it from still poses: acceleration = (raw − acc_bias) ∘ acc_scale [m/s², a gain an
   * axis]; gyro_bias [rad/s] is the gyro's offset when the drone moves or turns at power-up (still, it's measured
   * afresh; more than 3 °/s from this is a turn, not an offset: gyro_zero.h).
   * acc_bias 0 and acc_scale 1 (the defaults): not calibrated, and the gain that reads 1 g lying still is measured
   * at power-up instead (flight.c). */
  float acc_bias[3], acc_scale[3], gyro_bias[3];
  /* Appended in v21: rt_mode (retired: there is one firmware, the runtime); the runtime's link watch (rt_hb=S): it
   * panics when the IDE's knobs stop coming for this long [ms] (0: never). */
  int8_t rt_mode;
  int8_t rt_pad;
  int16_t rt_hb_ms;
  /* Appended in v22 (v21 blobs migrate with none): the joints' other motors (drives=KIND,…, HW_DRIVE_…), whose channels
   * come after the servos', in this order; a bridge's pins (drive_a=, drive_b=, drive_c=: IN1 and IN2; PWM and direction,
   * or PWM alone, one way; PWM, IN1 and IN2; −1: none) and where it brakes rather than lets the motor run on (drive_brake=:
   * 1 between the pulses, 2 at zero, 3 both); what a stop does (drive_stop=, HW_STOP_…); what each takes, lowest and
   * highest (drive_lo=, drive_hi=: a duty −1…1, or a bus motor's own unit). */
  uint8_t drive_kind[HW_MAX_DRIVES];
  int8_t drive_pin[3][HW_MAX_DRIVES];
  uint8_t drive_brake[HW_MAX_DRIVES], drive_stop[HW_MAX_DRIVES];
  /* Encoders (enc_a=, enc_b=: their two signals; enc_counts=: all four edges, a turn of the shaft it is about), whose
   * angle and speed the program gets, in this order (flight.c). */
  int8_t enc_pin[2][HW_MAX_ENC];
  uint8_t servo_stop[HW_MAX_SERVOS];               /* what a stop does to a servo (servo_stop=, HW_STOP_…) */
  /* The motors' serial bus (servo_bus=TX,RX,DIR,BAUD; −1: none), on a UART of its own (LB_BUS_UART). DIR: high while it
   * sends, for a transceiver that wants to be told (−1: it needs none). And their CAN bus (can=TX,RX,KBPS). */
  int8_t bus_tx, bus_rx, bus_dir, bus_pad;
  int8_t can_tx, can_rx; int16_t can_kbps;
  int32_t bus_baud;
  float drive_lo[HW_MAX_DRIVES], drive_hi[HW_MAX_DRIVES], enc_counts[HW_MAX_ENC];
} hw_config;

void hw_defaults(hw_config *c);
int hw_check(const hw_config *c, char *err, int errn);
int hw_load(hw_config *c);                         /* from flash; defaults if none. 0 ok */
int hw_save(const hw_config *c);
/* Apply one "key=value" setting (see flight.c's help); the wiring as a whole is checked too (no pin used twice).
 * Returns 0, or −1 with why in err (then nothing changed). */
int hw_set(hw_config *c, const char *line, char *err, int errn);
void hw_describe(const hw_config *c, char *out, int n);
/* The same for the joints' motors, encoders and buses, a line of their own; hw_joints: 1 if the wiring has any. */
int hw_joints(const hw_config *c);
void hw_describe_joints(const hw_config *c, char *out, int n);
/* 1 if line sets one of the flight firmware's retired settings (radio=, level=, vref=, …): the board says so and
 * takes it as done, so an older page's wiring still installs. */
int hw_retired(const char *line);
/* How many motors are wired, of every kind (0 on a fresh board: nothing is driven). */
int hw_outputs_wired(const hw_config *c);
/* What usually answers at a 7-bit I2C address (a guess from the address alone). */
const char *hw_i2c_name(int addr);

/* sensors */
typedef struct {
  int imu;                 /* 0 none, 1 MPU-6050 family (gyro + accelerometer), 2 LIS3DH (accelerometer only), 3 custom C */
  int mag; char mag_name[32];
  int baro;                /* 0 none, 1 BMP280/BME280, 2 BMP180, 3 custom C */
  char imu_name[40], baro_name[24];
} hw_sensors;
int hw_sensors_init(const hw_config *c, hw_sensors *s, char *log, int logn);
/* One IMU sample in the sensor's axes (rad/s, m/s²). Returns 0 or an error. */
/* 0 a reading; HW_NONE none yet (a driver in code that hasn't one: not a failure); HW_ASLEEP it answers,
 * but lost its settings (its power dipped) and measures nothing; else it failed */
#define HW_NONE 1
#define HW_ASLEEP -2
int hw_imu_read(hw_imu *m);
/* Barometer: start/finish a reading; height [m] above where it was switched on. Returns 1 when a new one came. */
int hw_baro_read(float *alt);
/* Poll the TOF250 without waiting for its register to settle. Returns 1 for a completed attempt.
 * Metres on success, -1 for out of range, 0 for a bus error. */
int hw_tof_poll(int64_t now, float *range);
/* Poll the power monitor (pmon=, a chip the firmware has the driver of): one register per call, spread over its 50 ms
 * period, so the sensor loop never waits long. Returns 1 when a full set has been read: each channel's volts and amps (0
 * where unused); −1 when the chip doesn't answer (it's looked for again once a second). 0: nothing new yet. */
int hw_pmon_poll(int64_t now, float volts[3], float amps[3]);
int hw_mag_read(float mag[3]);
/* The gyro's offset, as the chip reads it, taken off every reading from now on (it replaces the one before). */
void hw_gyro_calibrate(const float bias[3]);
/* The accelerometer's gain, times k (the gain starts at 1). A cheap card can read 0.9 g or 1.1 g lying still, and the
 * attitude estimate trusts the accelerometer's "up" only within 5% of 1 g: without this it would follow the gyro
 * alone, drifting. hw_acc_gain is the gain now. */
void hw_acc_calibrate(float k);
float hw_acc_gain(void);
/* 1 when the wiring has the IMU's calibration (acc_bias, acc_scale: hw_config). */
int hw_acc_calibrated(void);
/* A reading from hw_imu_read back as the chip gave it (its axes, before calibration, gain and gyro offset). */
void hw_imu_uncal(const hw_imu *m, float acc[3], float gyro[3]);
/* The IMU stopped answering (or none was found at the start): resets the I2C bus (clocking out a chip that holds
 * SDA) and sets the IMU up again, its registers rewritten, else the chip reset (100 ms), else looked for again.
 * 0 when it answers again; msg says what was done or what's wrong. From the sensor task only. */
int hw_imu_recover(hw_sensors *s, char *msg, int n);
/* Every address that answers on the sensors' I2C bus, with what usually sits there, as one line. Returns how many. */
int hw_i2c_scan(char *out, int n);
/* Drivers in code (driver=4 for imu=, baro=, mag=): read(role, out, n) runs the role's driver: 1 a reading (out: a flag,
 * then gyro[3] accel[3] rad/s m/s², alt m, or mag[3] µT, in the chip's axes), 0 none now, −1 it failed, −2 no driver for
 * it (yet); restart(role)
 * starts it again (its chip set up again). Set by the flight firmware (flight.c), which has them (drv_core.h). */
enum { HW_CODE_IMU = 1, HW_CODE_BARO, HW_CODE_MAG };   /* (drv_core.h DRV_IMU, DRV_BARO, DRV_MAG) */
enum { HW_PMON_CODE = 1 };   /* (hw_config pmon_chip: flight.c reads that one itself, hw_pmon_poll doesn't) */
void hw_drivers(int (*read)(int role, float *out, int n), void (*restart)(int role));
/* One transfer for a device's driver in the flight program (rt_core.h bus): reg −1 reads without a register. 0 ok. */
int hw_dev_xfer(void *ctx, int addr, int reg, const uint8_t *wr, int nw, uint8_t *rd, int nr);

/* outputs: from the start every ESC at its stop pulse (its minimum without one), every MOSFET at zero duty, every servo
 * and bridge as its stop says (a servo that holds, or lets go, gets no pulses); then the runtime's values. */
int hw_outputs_init(const hw_config *c, char *log, int logn);
void hw_outputs_safe(void);   /* ESC stop pulses, MOSFETs at zero duty, drives as their stop says */
/* The runtime's outputs (docs/fc-runtime.md): the wired channels, motors, then servos, then drives, each as the program
 * gives it: an ESC's or a servo's pulse [µs], a brushed motor's duty 0–1, a bridge's −1–1, a bus motor's own unit; NaN:
 * let go. hw_outputs_raw_info says how many there are, each one's safe value (NaN: let go, INFINITY: held; rt_core.h) and
 * limits, and which can be let go (*may_off, a bit each); hw_outputs_raw sends n of them (0 if they went out). */
int hw_outputs_raw_info(float *safe, float *lo, float *hi, uint32_t *may_off, int cap);
int hw_outputs_raw(const float *v, int n);
/* What drive i was sent last, for its driver on a bus (from any task; NaN: let go) */
float hw_outputs_drive(int i);
/* Before a light sleep: every output's line low, its channel kept (the next hw_outputs_raw starts it again). */
void hw_outputs_hush(void);

/* The encoders and the motors' buses (drives.c). Sets them up from the wiring; what stopped working is in log. */
int hw_drives_init(const hw_config *c, char *log, int logn);
/* How far encoder i turned since the last call [counts] (one task asks). hw_encoders: how many count. */
int hw_encoder_moved(int i);
int hw_encoders(void);
/* A bus for a motor's driver (rn.h rn_prog serial, can); hw_bus_fresh before each driver's turn: nothing of the last one
 * is left on its bus (bus: MOT_SERIAL, MOT_CAN). From one task. */
void hw_bus_fresh(int bus);
int hw_bus_serial(void *ctx, const uint8_t *wr, int nw, uint8_t *rd, int nr, float ms);
int hw_bus_can(void *ctx, int write, rn_can_frame *f, float ms);
/* What the CAN bus went through since the start: frames nobody acknowledged, times it went off the bus */
void hw_bus_count(uint32_t *unheard, uint32_t *off);
/* The pins of the wiring keep doing in light sleep what they do awake (an output stays driven, the link's RX is
 * heard): by itself the chip lets go of every pin as it sleeps. */
void hw_sleep_pins(const hw_config *c);

/* battery: pack volts, 0 if not wired */
int hw_battery_init(const hw_config *c);
float hw_battery_read(void);
/* the second pack (battery2=): its volts, 0 if not wired. hw_battery_init sets it up too. */
float hw_battery2_read(void);

#endif
