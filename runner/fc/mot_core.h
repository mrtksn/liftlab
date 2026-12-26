/*
 * Motors with a controller of their own, on a serial or a CAN bus (docs/types.md "Motors on a bus"): their types' drivers
 * in code. They come with the flight program (after it in the same upload: drv_core.h drv_split) and run in a task of
 * their own, so a bus holds up neither the program's loop nor the sensors.
 * One function serves every motor of a type: driver(st, u, params, dt) → what the motor says of itself, or null (it
 * didn't answer). Each motor has its own memory (st), settings (params) and rate: they are put in for its turn.
 * And enc_track: the speed of a shaft whose encoder the board counts.
 * The simulator runs the same drivers by the same rules (js/motor-drivers.js); tools/test_mot_core.c holds the two
 * against each other. Portable: no ESP-IDF.
 */
#ifndef MOT_CORE_H
#define MOT_CORE_H
#include <stdint.h>
#include "../rn.h"

#define MOT_N 12                  /* motors on buses (js/motor-drivers.js has the same numbers) */
#define MOT_FN_MAX 8              /* types of them */
#define MOT_OUT_MAX 12            /* what one says: a flag and up to 11 numbers */
#define MOT_NAME 16
#define MOT_IMG_MAX (16 * 1024)   /* [bytes] the largest image of drivers */
#define MOT_ARENA_MAX 4096        /* [numbers] its memory */
#define MOT_MEM_MAX 4096          /* [numbers] all the motors' settings and memories */
#define MOT_MAGIC 0x31544F4Du     /* "MOT1": this part's trailer in an upload */
#define MOT_EARLY_US 500          /* a turn this early is in time: the task wakes with the program's loop */
#define MOT_SILENT_N 10           /* so many turns in a row without an answer: it gets one only every MOT_SILENT_US, so that */
#define MOT_SILENT_US 100000      /* waiting for a motor that isn't there costs the others little */
enum { MOT_SERIAL = 4, MOT_CAN = 5 };   /* its bus (hw.h HW_DRIVE_SERIAL, HW_DRIVE_CAN) */

/* The motors' part of an upload:
 *   [u32 image bytes][u32 motors][u32 numbers][image], then each motor: [u8 drive][u8 bus][u8 function][u8 settings]
 *   [u32 period µs][its name, 16 bytes][its settings, f32 each]
 * drive: which of the board's drives it is (drives=, from 0); numbers: all motors' settings, and their memory (each
 * state field's flag and values). */
typedef struct {
  uint8_t drive, bus, fi, n_par; uint32_t period_us; char name[MOT_NAME];
  float *par, *st;                /* its settings and its memory */
  int64_t due_us, last_us;        /* its next turn; its last one (−1: none yet) */
  uint16_t silent; uint8_t said, told;   /* turns in a row without an answer; a trap was said; its silence was (mot_news) */
} mot_one;
typedef struct {
  rn_prog P; rn_fn fns[MOT_FN_MAX];
  mot_one m[MOT_N]; int n;
  uint32_t len, id;               /* the part's bytes and id (rt_core.h rt_image_id) */
  uint32_t turns, unanswered, traps;
  /* the owner's (rn.h rn_prog): a serial driver gets only the serial line, a CAN one only the CAN bus */
  int (*serial)(void *ctx, const uint8_t *wr, int nw, uint8_t *rd, int nr, float ms);
  int (*can)(void *ctx, int write, rn_can_frame *f, float ms);
  void *ctx;
} mot_set;

/* The memory a part of n bytes needs as a set, in one piece; 0 and why if it isn't one, or is too big. */
uint32_t mot_bytes(const uint8_t *b, uint32_t n, char *why, int whyn);
/* The set, in mem (bytes: mot_bytes; 8-byte aligned): checked, its self-tests run. NULL and why. mem is its only memory. */
mot_set *mot_load(void *mem, uint32_t bytes, const uint8_t *b, uint32_t n, char *why, int whyn);
/* Whose turn it is (whoever has waited longest), or −1; then *wait: how long until the next one's [µs]. */
int mot_next(const mot_set *M, int64_t now_us, int64_t *wait);
/* Motor i's turn: u is what the program asks of it (NaN: let go). out gets a flag and what the motor says (mot_size
 * floats). 1 an answer, 0 none, −1 its driver trapped (*why, the first time; it starts again), else *why is 0. */
int mot_run(mot_set *M, int i, int64_t now_us, float u, float *out, const char **why);
/* How many floats motor i says: its flag and its numbers. */
int mot_size(const mot_set *M, int i);
/* What changed since the last call, as a line: motors that stopped answering, or that answer again. 0: nothing. */
int mot_news(mot_set *M, char *out, int n);

/* A shaft with an encoder. A count says the shaft is somewhere within one step of it: the speed is that of a filter
 * that runs along with the shaft and is put right only when it would leave that step (at: where it is in it, 0…1), so a
 * coarse encoder gives a steady speed too. */
typedef struct { int64_t count; float at, v; } enc_state;   /* counts; and counts/s */
#define ENC_START { 0, 0.5f, 0 }
void enc_track(enc_state *E, int moved, float dt);
/* A counter that starts again from 0 at ±limit: how far it went from last to now (it is read often enough: less than
 * half of limit between two readings). */
int enc_moved(int now, int last, int limit);

#endif
