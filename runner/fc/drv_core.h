/*
 * The drone's drivers in code (docs/types.md "Drivers"): an rn image of its sensors' and its power monitor's drivers,
 * which comes with the flight program (after its image in the same upload: drv_split) and runs on the sensor side, in
 * memory of its own, apart from the flight program's loop. Each driver is a function named for what it reads and how often:
 *   imu_p0, baro_p<ms>, mag_p<ms>, power_p<ms>, dev<k>_p<ms>    (st, dt) → its reading or null: { flag, its outputs… }
 * imu: gyro[3] rad/s, accel[3] m/s²; baro: alt m; mag: mag[3] µT; all in the chip's axes, before calibration (the
 * firmware's, as for its own drivers). power: volts[n], amps[n], n its channels (1 to 3; an unused one's are 0): pmon=1,…
 * says what each watches. dev<k>: the design's k-th device of its own (s.dev, in order); p0: it has no
 * driver (its place in s.dev, null). p0 for the IMU: every sample.
 * Portable: no ESP-IDF, so a computer's test runs it as the ESP32 does.
 */
#ifndef DRV_CORE_H
#define DRV_CORE_H
#include <stdint.h>
#include "../rn.h"

#define DRV_N 12                  /* drivers in an image */
#define DRV_IMG_MAX (12 * 1024)   /* [bytes] the largest drivers image (js/sensor-drivers.js DRV_IMG_MAX) */
#define DRV_ARENA_MAX 4096        /* [numbers] its memory */
#define DRV_OUT_MAX 8             /* a reading: its flag and up to 7 numbers */
#define DRV_MAGIC 0x31565244u     /* "DRV1": the drivers' mark in an upload (drv_split) */
enum { DRV_IMU = 1, DRV_BARO, DRV_MAG, DRV_DEV, DRV_POWER };

typedef struct {
  int16_t fi, role, k, size;      /* its function, what it reads (DRV_*), which device (dev), its reading's floats */
  uint32_t period_us; int64_t last_us;
  uint8_t said;                   /* a trap was said */
} drv_fn;

typedef struct {
  rn_prog P; rn_fn fns[DRV_N];
  uint8_t *img; float *arena;     /* the image (its steps run where they are) and its memory: the caller's */
  uint32_t len, id;               /* the image's bytes and id (rt_core.h rt_image_id) */
  drv_fn f[DRV_N]; int n;
  int dev_floats;                 /* s.dev's floats the devices give, in order (a flag and the outputs each) */
  uint32_t runs, traps;
} drv_set;

/* An upload: [program], then what comes with it, each part with its bytes and its mark after it: [drivers][u32 bytes]
 * [u32 DRV_MAGIC], [the motors' (mot_core.h)][u32 bytes][u32 MOT_MAGIC]. Takes the last part off if it has this mark:
 * the bytes before it, and the part (*part, *part_len; 0 if it hasn't). */
uint32_t drv_split(const uint8_t *p, uint32_t len, uint32_t mark, const uint8_t **part, uint32_t *part_len);
/* Load an image (img: 4-byte aligned, kept while it runs; arena: arena_cap numbers): its functions checked and its
 * self-tests run. 0, or −1 and why. */
int drv_load(drv_set *D, uint8_t *img, uint32_t len, float *arena, uint32_t arena_cap, char *why, int whyn);
/* The driver of a role (dev: its k), or −1 */
int drv_find(const drv_set *D, int role, int k);
/* Due at now (µs)? A p0 IMU always; a p0 device never. */
int drv_due(const drv_set *D, int i, int64_t now_us);
/* Run driver i with the bus: out gets its reading (size floats: flag, then outputs). 1 a reading, 0 none (null), −1 it
 * trapped (*why, once: the text, else 0). */
int drv_run(drv_set *D, int i, int64_t now_us, int (*bus)(void *, int, int, const uint8_t *, int, uint8_t *, int), void *ctx,
            float *out, const char **why);
/* Driver i starts again: its memory as at the start (it sets its chip up again). */
void drv_restart(drv_set *D, int i);

#endif
