/* The ESP32's light sleep as the Pi switches it (esp_sleep.h), on a clock of its own:
 *   cc -Wall -Wextra -Werror -Wno-unused-parameter -fsanitize=address,undefined -Irunner -Irunner/fc runner/pi/test_esp_sleep.c runner/rn_link.c -lm -o /tmp/t && /tmp/t */
#include <stdlib.h>
#include <unistd.h>
#include "esp_sleep.h"
static int fails;
#define CHECK(c, what) do { if (!(c)) { printf("FAIL %s (line %d)\n", what, __LINE__); fails++; } } while (0)
static char sent[4000]; static int n_sent;
static void out(const uint8_t *fr, uint32_t n) { n_sent += snprintf(sent + n_sent, sizeof sent - (size_t)n_sent, "%d:%u ", fr[2], (unsigned)n); }
static esp_sleep E; static double t; static int awake = 1, can = 1; static float step;
static unsigned fl = RT_F_PANIC | RT_F_PROGRAM;
/* the board and dfb_pi's loop for s seconds: how often it was told to sleep, and how many passes had zeros */
static int slept, woke;
static void run(double s, int busy) {
  for (const double end = t + s; t < end; t += 0.005) {
    int z = 0; const int up0 = esl_up(&E), r = esl_poll(&E, busy, t, &z);
    if (r == 1) { slept++; if (can > 0) { awake = 0; esl_said(&E, "asleep", t); } else if (can == 0) esl_said(&E, "expected key=value", t); }
    if (r == 2) { woke++; CHECK(z >= 16 && z <= 128, "zeros"); awake = 1; }
    if (awake) esl_heard(&E, fl, step += 5, t);
    if (!up0 && esl_up(&E)) esl_release(&E, out, t);
  }
}
static uint32_t frame(uint8_t *b, int type, const void *p, uint32_t n) { return rn_link_frame(b, 400, (uint8_t)type, p, n); }
int main(void) {
  char dir[] = "/tmp/eslXXXXXX"; if (!mkdtemp(dir)) return 2;
  char file[64]; snprintf(file, sizeof file, "%s/esp-sleep.txt", dir);
  uint8_t b[400]; const float k[3] = { 0, 1, 2 }; const uint32_t clr = RT_CTL_CLEAR;
  esl_init(&E, file, 921600, t = 100);
  CHECK(E.autosleep && E.after_s == ESL_AFTER, "on by itself, after 30 s");
  run(29, 0); CHECK(E.state == ESL_AWAKE && !slept, "awake for after_s");
  run(2, 0); CHECK(E.state == ESL_ASLEEP && slept == 1 && !awake, "then asleep");
  run(600, 0); CHECK(E.state == ESL_ASLEEP && !woke, "and stays so");
  /* the heartbeat doesn't wake it; a command does, after the newest knobs */
  CHECK(esl_gate(&E, b, frame(b, RN_LINK_RT_IN, k, 12), t) && E.state == ESL_ASLEEP, "knobs wait");
  CHECK(esl_gate(&E, b, frame(b, RN_LINK_RT_FLOW, k, 12), t) && E.state == ESL_ASLEEP, "flow is dropped");
  CHECK(esl_gate(&E, b, frame(b, RN_LINK_RT_CTL, &clr, 4), t) && E.state == ESL_WAKING, "Run wakes it");
  CHECK(esl_gate(&E, b, frame(b, RN_LINK_SETTING, "show", 4), t), "and what follows waits too");
  run(0.1, 0); CHECK(E.state == ESL_AWAKE && !strcmp(sent, "16:23 17:15 5:15 "), "knobs, Run, the setting, in this order"); n_sent = 0;
  CHECK(!esl_gate(&E, b, frame(b, RN_LINK_RT_IN, k, 12), t), "awake: frames go");
  /* a program that runs is never put to sleep, by the clock or by hand */
  fl = RT_F_PROGRAM; slept = 0; run(300, 0); esl_ask(&E, 3, 0, t); run(1, 0); CHECK(!slept && E.state == ESL_AWAKE && !E.by_hand && !strcmp(E.why, "its program runs"), "a running program stays");
  fl = RT_F_PANIC | RT_F_PROGRAM; run(29, 0); CHECK(!slept, "after_s counts from its end"); run(2, 0); CHECK(slept == 1 && !E.why[0], "then it sleeps");
  /* by hand */
  esl_ask(&E, 4, 0, t); run(0.1, 0); CHECK(E.state == ESL_AWAKE, "woken by hand");
  esl_ask(&E, 1, 0, t); run(300, 0); CHECK(E.state == ESL_AWAKE, "auto-sleep off: awake");
  esl_ask(&E, 3, 0, t); run(0.1, 0); CHECK(E.state == ESL_ASLEEP && E.by_hand, "asleep by hand");
  run(1, 1); CHECK(E.state == ESL_AWAKE && !E.by_hand, "something on its way wakes it"); 
  /* the setting is kept */
  CHECK(esl_ask(&E, 2, 4, t) && esl_ask(&E, 2, 5000, t) && !esl_ask(&E, 2, 12, t), "how long: its limits");
  { esp_sleep F; esl_init(&F, file, 921600, t); CHECK(!F.autosleep && F.after_s == 12, "kept off, 12 s"); esl_ask(&F, 1, 1, t); esl_init(&F, file, 115200, t); CHECK(F.autosleep && F.after_s == 12, "kept on"); }
  /* asked for while it was falling asleep */
  esl_ask(&E, 1, 1, t); run(11, 0); { int z; while (esl_poll(&E, 0, t, &z) != 1) { t += 0.005; esl_heard(&E, fl, step += 5, t); } }
  CHECK(E.state == ESL_GOING && esl_gate(&E, b, frame(b, RN_LINK_RT_CTL, &clr, 4), t), "held as it goes"); esl_said(&E, "asleep", t); CHECK(E.state == ESL_WAKING, "woken at once"); run(0.1, 0); CHECK(n_sent && E.state == ESL_AWAKE, "and sent");
  /* its "asleep" lost: no telemetry is the same; a refusal: why, and again later */
  { int z; run(11, 0); while (esl_poll(&E, 0, t, &z) != 1) { t += 0.005; esl_heard(&E, fl, step += 5, t); } } awake = 0; run(2, 0); CHECK(E.state == ESL_ASLEEP, "quiet: asleep");
  esl_need(&E, t); run(0.1, 0);
  { int z; run(11, 0); while (esl_poll(&E, 0, t, &z) != 1) { t += 0.005; esl_heard(&E, fl, step += 5, t); } } esl_said(&E, "not sleeping: a computer is on its USB port", t);
  CHECK(E.state == ESL_AWAKE && strstr(E.why, "USB"), "refused"); slept = 0; run(11, 0); CHECK(!slept, "not at once again"); run(2, 0); CHECK(slept == 1 && !E.why[0], "later");
  /* it isn't there when it should wake: given up, what waited goes as it always did */
  esl_need(&E, t); { double e = t + 5; int z; while (t < e) { const int up0 = esl_up(&E); esl_poll(&E, 0, t, &z); if (!up0 && esl_up(&E)) esl_release(&E, out, t); t += 0.005; } } CHECK(E.state == ESL_UNHEARD && !esl_gate(&E, b, 15, t), "not heard: frames go");
  awake = 1; run(0.1, 0); CHECK(E.state == ESL_AWAKE, "heard again");
  /* firmware from before: said once; not asked again until the board starts anew */
  can = 0; slept = 0; run(60, 0); CHECK(slept == 1 && E.too_old && E.state == ESL_AWAKE, "an older firmware is asked once");
  can = -1; step = 0; run(60, 0); CHECK(slept == 2 && E.too_old, "and after a restart once more (one that says nothing)");
  step = 0; can = 1; run(14, 0); CHECK(E.state == ESL_ASLEEP && !E.too_old, "the new firmware sleeps");
  { uint8_t d[ESL_REPLY]; const uint32_t n = esl_reply(&E, d, t); uint32_t a; memcpy(&a, d + 4, 4); CHECK(n == 16 && d[0] == 'Z' && d[2] == ESL_ASLEEP && d[3] == 1 && a == 12, "what a page gets"); }
  /* this program starts beside a sleeping board: it wakes it */
  esl_init(&E, NULL, 115200, t); woke = 0; run(1, 0); CHECK(woke && E.state == ESL_AWAKE, "found asleep: woken");
  esl_init(&E, NULL, 921600, t); woke = 0; awake = 1; run(1, 0); CHECK(!woke, "found awake: left alone");
  remove(file); rmdir(dir);
  printf(fails ? "%d FAILED\n" : "the ESP32's light sleep, from the Pi: ok\n", fails); return fails ? 1 : 0;
}
