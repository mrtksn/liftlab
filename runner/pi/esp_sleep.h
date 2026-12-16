/* The ESP32's light sleep, switched from here (fc/esp32/main/flight.c nap): asleep while no program runs, awake before
 * anything has to reach it. This Pi knows which it is, so it never talks to a sleeping board.
 *
 *   Sleep: Auto-sleep is on, the ESP32's telemetry says that no program runs, and nothing was wanted from it for
 *     after_s seconds; or a person asks ("sleep"). The setting line "sleep" goes out, and the ESP32 says "asleep", or
 *     "not sleeping: WHY" (then it's tried again after after_s more).
 *   Wake: something needs it (esl_need): Run, a program on its way up, a setting, a page that connects or moves a
 *     control. Zeros go out, at every pass, until its telemetry comes; what came for it meanwhile waits (the lab port's
 *     datagrams in their socket: lab_tap.h; other frames here), and then goes, the newest knobs first.
 *   The knobs a page sends 20 times a second, and the camera's flow, don't wake it: they go nowhere while it sleeps.
 *   This program starting doesn't know: no telemetry in ESL_HEAR_S, and it wakes the board to be sure. It wakes it as
 *   it stops, too: nobody else would.
 *   A firmware from before this answers "sleep" with an error, or not at all: said once, and not asked again until the
 *   board starts anew.
 *
 * The setting is kept in esp-sleep.txt beside the Pi's program ("on 30"): on, and after 30 s, until a page says else.
 *
 * The lab port's datagrams (lab_tap.h): 'z' OP 0 0 [u32 V]: OP 0 asks, 1 sets Auto-sleep (V 0 or 1), 2 how long it
 * waits (V seconds, ESL_AFTER_MIN to _MAX), 3 sleeps it now, 4 wakes it. The answer, and the state with each hello and
 * as it changes: 'Z' 1 STATE AUTO, u32 after_s, f32 seconds in that state, u32 flags (1: its firmware can't sleep;
 * 2: a person put it to sleep), then why it doesn't sleep, as text.
 *
 * Include after serial_tx.h. runner/pi/test_esp_sleep.c tests it alone, test_rt_lab.c with a real dfb_pi. */
#ifndef PI_ESP_SLEEP_H
#define PI_ESP_SLEEP_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rn_link.h"
#include "rt_core.h"

enum { ESL_UNHEARD = 0, ESL_AWAKE = 1, ESL_GOING = 2, ESL_ASLEEP = 3, ESL_WAKING = 4 };   /* (the page: js/drone-link.js DL_SLEEP) */
#define ESL_AFTER 30                    /* [s] */
#define ESL_AFTER_MIN 5
#define ESL_AFTER_MAX 3600
#define ESL_HEAR_S 0.5                  /* [s] no telemetry this long: it isn't heard */
#define ESL_ANSWER_S 1.5                /* [s] for "asleep" or a refusal (its sensors' task may take half a second to stop) */
#define ESL_WAKE_S 4.0                  /* [s] zeros at most: it looks up every 2 s by itself, should the pin not wake it */
#define ESL_HELD 4096                   /* [bytes] frames that wait for it */
#define ESL_REPLY 160                   /* [bytes] a 'Z' at most */

typedef struct {
  int state; double since;              /* ESL_*, and since when */
  int autosleep, after_s;               /* the setting */
  double used, tel_t;                   /* when it was last wanted, last heard */
  int running;                          /* its program runs, by its telemetry */
  int want;                             /* 1: wake it (asked for while it was going to sleep) */
  int by_hand;                          /* a person put it to sleep */
  int too_old;                          /* its firmware can't */
  char why[100];                        /* why it didn't sleep */
  float step; int again;                /* telemetry's step (it fell: the board started again) */
  uint8_t held[ESL_HELD]; uint32_t held_n;   /* whole frames, as they came */
  uint8_t knobs[11 + 4 + 4 * RT_KNOB_MAX]; uint32_t knobs_n; double knobs_t;   /* the newest knob frame */
  unsigned lost;                        /* frames there was no room for */
  int baud; const char *file;           /* its link's speed; where the setting is kept (0: nowhere) */
  unsigned changes;                     /* counts what a page should hear of */
} esp_sleep;

static inline const char *esl_name(const esp_sleep *E) {
  return E->state == ESL_ASLEEP ? "asleep" : E->state == ESL_GOING ? "going to sleep" : E->state == ESL_WAKING ? "waking" : E->state == ESL_AWAKE ? "awake" : "not heard";
}
static void esl_to(esp_sleep *E, int state, double t) { if (E->state != state) { E->state = state; E->since = t; E->changes++; } }
static void esl_why(esp_sleep *E, const char *s) { if (strncmp(E->why, s, sizeof E->why - 1)) { snprintf(E->why, sizeof E->why, "%s", s); E->changes++; } }

static void esl_init(esp_sleep *E, const char *file, int baud, double t) {
  memset(E, 0, sizeof *E); E->autosleep = 1; E->after_s = ESL_AFTER; E->since = E->used = t; E->tel_t = -1e9; E->file = file; E->baud = baud;
  FILE *f = file ? fopen(file, "r") : NULL; if (!f) return;
  char w[8] = ""; int s = 0; const int n = fscanf(f, "%7s %d", w, &s); fclose(f);
  if (n >= 1) E->autosleep = strcmp(w, "off") != 0;
  if (n == 2 && s >= ESL_AFTER_MIN && s <= ESL_AFTER_MAX) E->after_s = s;
}
/* dfb_pi's writer beside its loop (steady.h), or NULL: written here. */
static void (*esl_put)(const char *name, uint8_t *d, uint32_t n);
static int esl_keep(const esp_sleep *E) {
  if (!E->file) return 0;
  if (esl_put) { char *w = malloc(16); if (!w) return -1; esl_put(E->file, (uint8_t *)w, (uint32_t)snprintf(w, 16, "%s %d\n", E->autosleep ? "on" : "off", E->after_s)); return 0; }
  char tmp[512]; snprintf(tmp, sizeof tmp, "%s.part", E->file);
  FILE *f = fopen(tmp, "w"); int ok = f && fprintf(f, "%s %d\n", E->autosleep ? "on" : "off", E->after_s) > 0;
  if (f && fclose(f)) ok = 0;
  if (ok && !rename(tmp, E->file)) return 0;
  remove(tmp); return -1;
}
/* It can be talked to (or isn't there at all: then frames go as they always did). */
static int esl_up(const esp_sleep *E) { return E->state == ESL_AWAKE || E->state == ESL_UNHEARD; }
/* Something needs it now: it stays awake after_s from here, or wakes. */
static void esl_need(esp_sleep *E, double t) {
  E->used = t;
  if (E->state == ESL_ASLEEP) esl_to(E, ESL_WAKING, t);
  else if (E->state == ESL_GOING) E->want = 1;
}
/* A frame on its way to it: 1 when this took it (held, or of no use to a sleeping board), 0 to send it. */
static int esl_gate(esp_sleep *E, const uint8_t *fr, uint32_t n, double t) {
  if (esl_up(E)) return 0;
  const int type = n > 2 ? fr[2] : 0;
  if (type == RN_LINK_RT_FLOW) return 1;
  if (type == RN_LINK_RT_IN) { if (n <= sizeof E->knobs) { memcpy(E->knobs, fr, n); E->knobs_n = n; E->knobs_t = t; } return 1; }
  if (E->held_n + n <= sizeof E->held) { memcpy(E->held + E->held_n, fr, n); E->held_n += n; } else E->lost++;
  esl_need(E, t); return 1;
}
/* Awake (or given up on): what waited goes out, the newest knobs before a Run. out: whole frames. */
static void esl_release(esp_sleep *E, void (*out)(const uint8_t *fr, uint32_t n), double t) {
  if (E->knobs_n && t - E->knobs_t < 0.3) out(E->knobs, E->knobs_n);
  for (uint32_t at = 0; at + 11 <= E->held_n;) {
    uint32_t len; memcpy(&len, E->held + at + 3, 4); len += 11; if (at + len > E->held_n) break;
    out(E->held + at, len); at += len;
  }
  E->held_n = E->knobs_n = 0; E->want = 0;
  if (E->lost) { printf("sleep: %u frames for the ESP32 had no room while it woke\n", E->lost); E->lost = 0; }
}
/* Its telemetry: awake, whatever was thought (while it goes to sleep, a few more come before "asleep"). */
static void esl_heard(esp_sleep *E, unsigned flags, float step, double t) {
  if (step < E->step) { E->too_old = 0; esl_why(E, ""); }   /* (started again: another firmware, perhaps) */
  E->step = step; E->tel_t = t; E->running = (flags & RT_F_PROGRAM) && !(flags & (RT_F_PANIC | RT_F_STOPPED));
  if (E->running) E->used = t;
  if (E->state != ESL_GOING && E->state != ESL_AWAKE) { E->used = t; E->by_hand = 0; esl_to(E, ESL_AWAKE, t); }
}
/* Its words (events and reports): 1 when they were about this. */
static int esl_said(esp_sleep *E, const char *s, double t) {
  if (!strcmp(s, "asleep")) {
    esl_why(E, ""); esl_to(E, ESL_ASLEEP, t);
    if (E->want) { E->want = 0; esl_to(E, ESL_WAKING, t); }
    return 1;
  }
  if (!strncmp(s, "awake:", 6)) return 1;
  if (!strncmp(s, "not sleeping: ", 14)) { esl_why(E, s + 14); if (E->state == ESL_GOING) { E->used = t; E->by_hand = 0; esl_to(E, ESL_AWAKE, t); } return 1; }
  if (E->state == ESL_GOING && !strcmp(s, "expected key=value")) {   /* (an older firmware's answer to a line it doesn't know) */
    E->too_old = 1; esl_why(E, "its firmware is older than this: install the new one"); E->by_hand = 0; esl_to(E, ESL_AWAKE, t); return 1;
  }
  return 0;
}
/* Each pass. busy: something is on its way to it, or asked of it. Returns 1 when "sleep" should go out now, 2 when
 * zeros should (wake them by this many: *zeros), 0 for neither. */
static int esl_poll(esp_sleep *E, int busy, double t, int *zeros) {
  const int fresh = t - E->tel_t < ESL_HEAR_S;
  if (busy) esl_need(E, t);
  switch (E->state) {
    case ESL_UNHEARD: case ESL_AWAKE:
      if (!fresh && E->state == ESL_AWAKE) esl_to(E, ESL_UNHEARD, t);
      if (E->tel_t < 0 && !E->again && t - E->since > ESL_HEAR_S) { E->again = 1; esl_to(E, ESL_WAKING, t); break; }   /* (just started: asleep, perhaps) */
      if (E->state == ESL_AWAKE && !E->running && !busy && !E->too_old && (E->by_hand || (E->autosleep && t - E->used >= E->after_s))) {
        E->want = 0; esl_to(E, ESL_GOING, t); return 1;
      }
      break;
    case ESL_GOING:
      if (t - E->since <= ESL_ANSWER_S) break;
      if (fresh) { E->too_old = 1; esl_why(E, "it doesn't answer: its firmware may be older than this"); E->by_hand = 0; esl_to(E, ESL_AWAKE, t); }
      else { esl_to(E, ESL_ASLEEP, t); if (E->want) { E->want = 0; esl_to(E, ESL_WAKING, t); } }   /* (its "asleep" got lost) */
      break;
    case ESL_WAKING:
      if (t - E->since > ESL_WAKE_S) { esl_to(E, ESL_UNHEARD, t); break; }
      *zeros = E->baud / 8000 < 16 ? 16 : E->baud / 8000 > 128 ? 128 : E->baud / 8000;   /* (about a millisecond of them) */
      return 2;
  }
  return 0;
}
/* A person's: Auto-sleep, how long it waits, sleep now, wake. 0, or −1 for a value that can't be. */
static int esl_ask(esp_sleep *E, int op, uint32_t v, double t) {
  if (op == 1) { E->autosleep = v != 0; E->used = t; E->changes++; return esl_keep(E), 0; }
  if (op == 2) { if (v < ESL_AFTER_MIN || v > ESL_AFTER_MAX) return -1; E->after_s = (int)v; E->used = t; E->changes++; return esl_keep(E), 0; }
  if (op == 3) { if (E->state == ESL_AWAKE && !E->running) { E->by_hand = 1; esl_why(E, ""); } else if (E->running) esl_why(E, "its program runs"); return 0; }
  if (op == 4) { E->by_hand = 0; esl_need(E, t); return 0; }
  return op == 0 ? 0 : -1;
}
static uint32_t esl_reply(const esp_sleep *E, uint8_t *d, double t) {
  const uint32_t after = (uint32_t)E->after_s, flags = (E->too_old ? 1u : 0u) | (E->by_hand ? 2u : 0u); const float s = (float)(t - E->since);
  d[0] = 'Z'; d[1] = 1; d[2] = (uint8_t)E->state; d[3] = (uint8_t)E->autosleep; memcpy(d + 4, &after, 4); memcpy(d + 8, &s, 4); memcpy(d + 12, &flags, 4);
  const uint32_t n = (uint32_t)strlen(E->why); memcpy(d + 16, E->why, n); return 16 + n;
}
#endif
