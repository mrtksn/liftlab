/* The link's protocol (dlink.c) between two ends over paths that lose, delay and repeat packets: every radio's own
 * size and speed, one way at a time, one way only; what goes first when there isn't room; a path that stops; an end
 * that starts again; what is worth only its newest (the light map, pictures) beside what can't wait (Stop); and packets that aren't
 * the other end's.
 *   cc -O2 -o test_dlink test_dlink.c dlink.c -lm && ./test_dlink */
#include "dlink.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define Q 4096
typedef struct { uint8_t b[DL_MTU]; int n, kind; double t; } pkt;
typedef struct { pkt q[Q]; int a, b; } pipe_t;
typedef struct { double loss, delay, dup; int cut; } air_t;
typedef struct end_s end_t;
typedef struct { end_t *e; int kind; } pctx;
struct end_s { dlink D; pipe_t out; pctx C[DL_KINDS]; int got[DL_TYPES]; int bytes[DL_TYPES]; uint8_t knobs[1400], state[1400], data[DL_MSG]; int knobs_n, state_n, data_n, state_count; double t_state; int seen[4096]; };
static air_t A[DL_KINDS];
static double now; static end_t *G_, *R_;
static double rnd(void) { return rand() / (RAND_MAX + 1.0); }
static uint8_t tape[4][DL_MTU]; static int tape_n[4], taped, sniff;
static int send_(void *c, const uint8_t *p, int n) {
  pctx *C = c; air_t *a = &A[C->kind]; pipe_t *o = &C->e->out;
  if (sniff && C->e == G_ && taped < 4) { memcpy(tape[taped], p, (size_t)n); tape_n[taped++] = n; }
  if (a->cut || rnd() < a->loss) return 1;
  for (int k = 0; k < (rnd() < a->dup ? 2 : 1); k++) { pkt *x = &o->q[o->b++ % Q]; memcpy(x->b, p, (size_t)n); x->n = n; x->kind = C->kind; x->t = now + a->delay; }
  return 1;
}
/* the light map's lines as they came: 'M', layer, then its number; and pictures: 'V', piece, pieces, camera, then the picture's number */
static uint32_t lay[32], shot[4]; static int lines, back, part[4], shots[4], early[4];
static void news(int type, const uint8_t *b, int n) {
  uint32_t no; if (n < 12) return; memcpy(&no, b + 4, 4);
  if (type == DL_CMD && b[0] == 'M' && b[2] == 255 && b[3] == 255) { lines++; if (no <= lay[b[1]]) back++; lay[b[1]] = no; }
  if (type == DL_DATA && b[0] == 'V') { const int c = b[3]; if (no != shot[c]) { if (no < shot[c]) early[c]++; shot[c] = no; part[c] = 0; } if (++part[c] == b[2]) shots[c]++; }
}
static void take(void *c, int type, int key, const uint8_t *b, int n) {
  end_t *e = c; e->got[type]++; e->bytes[type] += n; news(type, b, n);
  if (type == DL_KNOBS) { memcpy(e->knobs, b, (size_t)n); e->knobs_n = n; }
  else if (type == DL_STATE) { (void)key; memcpy(e->state, b, (size_t)n); e->state_n = n; e->state_count++; e->t_state = now; }
  else { memcpy(e->data, b, (size_t)n); e->data_n = n; if (n >= 4) { uint32_t id; memcpy(&id, b, 4); if (id < 4096) e->seen[id]++; } }
}
static uint32_t ses = 100;
static void start(end_t *e, int role, const char *phrase) { dl_init(&e->D, role, phrase, ++ses); e->D.take = take; e->D.ctx = e; }
static void path(end_t *e, int kind, dl_path_cfg C) { e->C[kind].e = e; e->C[kind].kind = kind; C.send = send_; C.ctx = &e->C[kind]; dl_path_set(&e->D, kind, &C); }
static dl_path_cfg cfg(int kind) {
  dl_path_cfg C = { .tx = 1, .rx = 1, .keep = 0.1 };
  switch (kind) {
    case DL_WIFI: C.mtu = 1200; C.rate = 400e3; break;
    case DL_ESPNOW: C.mtu = 250; C.rate = 40e3; break;
    case DL_BLE: C.mtu = 244; C.rate = 15e3; break;
    case DL_SERIAL: C.mtu = 172; C.rate = 2400; C.polled = 1; C.slow = 1; break;
    case DL_NRF24: C.mtu = 32; C.rate = 8e3; C.slow = 1; break;
    case DL_ELRS: C.mtu = 58; C.rate = 218; C.slow = 1; C.keep = 0.5; break;
    case DL_MQTT: C.mtu = 1200; C.rate = 100e3; break;
  }
  return C;
}
static float kn[20]; static int fly, stick; static double t_kn, t_tel, tel_hz, alive_gap, t_alive; static uint32_t steps;
static void fresh(void) {
  t_kn = t_tel = t_alive = 0;
  for (int i = 0; i < DL_KINDS; i++) A[i] = (air_t){ 0, 0.003, 0, 0 };
  A[DL_ELRS].delay = 0.1; A[DL_SERIAL].delay = 0.07;
  if (G_) { dl_close(&G_->D); dl_close(&R_->D); } else { G_ = malloc(sizeof *G_); R_ = malloc(sizeof *R_); }
  memset(G_, 0, sizeof *G_); memset(R_, 0, sizeof *R_); now = 100; start(G_, DL_GROUND, "a phrase"); start(R_, DL_AIR, "a phrase");
}
static void both(int kind) { path(G_, kind, cfg(kind)); path(R_, kind, cfg(kind)); }
static void move(end_t *f, end_t *to) { while (f->out.a != f->out.b && f->out.q[f->out.a % Q].t <= now) { pkt *x = &f->out.q[f->out.a++ % Q]; dl_rx(&to->D, x->kind, x->b, x->n, now); } }
/* delays differ by path, so a pipe isn't in order of time: sorted as they're taken */
static void sortq(pipe_t *p) { for (int i = p->a + 1; i < p->b; i++) for (int k = i; k > p->a && p->q[k % Q].t < p->q[(k - 1) % Q].t; k--) { pkt x = p->q[k % Q]; p->q[k % Q] = p->q[(k - 1) % Q]; p->q[(k - 1) % Q] = x; } }
static void run(double s) {
  for (double e = now + s; now < e; now += 0.002) {
    if (fly && now - t_kn >= 0.05) { t_kn = now; if (stick) { kn[1] = (float)sin(now); kn[2] = (float)cos(now); } dl_send(&G_->D, DL_KNOBS, 0, (uint8_t *)kn, sizeof kn, now); }
    if (tel_hz > 0 && now - t_tel >= 1 / tel_hz) {
      t_tel = now; float f[90]; memset(f, 0, sizeof f); f[0] = (float)(steps += 10); f[1] = (float)now; for (int i = 11; i < 40; i++) f[i] = (float)(i + sin(now * i) + rnd() * 0.01);
      uint32_t w = 7; memcpy(&f[60], &w, 4); dl_send(&R_->D, DL_STATE, 0x8B | DL_NUMS, (uint8_t *)f, sizeof f, now);
    }
    sortq(&G_->out); sortq(&R_->out); move(G_, R_); move(R_, G_); dl_poll(&G_->D, now); dl_poll(&R_->D, now);
    if (dl_alive(&R_->D, now)) t_alive = now; else if (now - t_alive > alive_gap) alive_gap = now - t_alive;
  }
}
static void say(int type, uint32_t id, int n, end_t *e) { uint8_t b[DL_MSG]; for (int i = 0; i < n; i++) b[i] = (uint8_t)(i * 7 + id); memcpy(b, &id, 4); dl_send(&e->D, type, 0, b, n, now); }
static int right(const uint8_t *b, int n) { uint32_t id; memcpy(&id, b, 4); for (int i = 4; i < n; i++) if (b[i] != (uint8_t)(i * 7 + id)) return 0; return 1; }

int main(int argc, char **argv) {
  srand(argc > 1 ? (unsigned)atoi(argv[1]) : 5);
  /* each radio alone, losing one packet in eight: they meet, every command and answer comes once and whole, the knobs
   * come exactly and stay alive, the telemetry comes */
  for (int k = 0; k < DL_KINDS; k++) {
    fresh(); both(k); A[k].loss = k == DL_SERIAL ? 0.05 : 0.12; A[k].dup = 0.05; fly = stick = 0; tel_hz = 0; run(k == DL_ELRS ? 9 : 3);
    CHECK(dl_use(&G_->D, now) == k && dl_use(&R_->D, now) == k, "%s: didn't meet (%d %d)", DL_NAME[k], dl_use(&G_->D, now), dl_use(&R_->D, now));
    for (int i = 1; i <= 10; i++) { say(DL_CMD, (uint32_t)i, 20 + i, G_); run(k == DL_ELRS ? 1 : 0.2); }
    run(k == DL_ELRS ? 3 : 1);
    int once = 0, more = 0; for (int i = 1; i <= 10; i++) { once += R_->seen[i] == 1; more += R_->seen[i] > 1; }
    CHECK(once >= (k == DL_ELRS || k == DL_SERIAL ? 9 : 10) && !more, "%s: %d of 10 commands, %d twice", DL_NAME[k], once, more); CHECK(right(R_->data, R_->data_n), "%s: damaged", DL_NAME[k]);
    if (k != DL_ELRS) { say(DL_DATA, 50, 1400, R_); run(5); CHECK(G_->seen[50] == 1 && G_->data_n == 1400 && right(G_->data, 1400), "%s: 1400 bytes down: %d", DL_NAME[k], G_->data_n); }
    fly = 1; stick = 1; tel_hz = k == DL_ELRS || k == DL_SERIAL ? 5 : 50; run(4); int s0 = G_->state_count, k0 = R_->got[DL_KNOBS]; alive_gap = 0; t_alive = now; run(8); stick = 0; run(1.5);
    double th = (G_->state_count - s0) / 9.5, kh = (R_->got[DL_KNOBS] - k0) / 8.0;
    printf("%-7s knobs %.1f/s, telemetry %.1f/s, round trip %.0f ms, most without a heartbeat %.2f s\n", DL_NAME[k], kh, th, G_->D.P[k].rtt * 1000, alive_gap);
    CHECK(R_->knobs_n == sizeof kn && !memcmp(R_->knobs, kn, sizeof kn), "%s: the knobs aren't the same", DL_NAME[k]);
    CHECK(th > (k == DL_ELRS ? 0.3 : k == DL_SERIAL ? 1.5 : 25), "%s: telemetry %.2f/s", DL_NAME[k], th);
    if (k != DL_ELRS) CHECK(alive_gap < (k == DL_SERIAL ? 0.45 : 0.15), "%s: the knobs stopped for %.2f s", DL_NAME[k], alive_gap);
    float f[90]; memcpy(f, G_->state, sizeof f); uint32_t w; memcpy(&w, &f[60], 4); CHECK(w == 7 && fabsf(f[1] - (float)now) < 4 && fabs(f[12] - 12) < 1.1, "%s: telemetry wrong (%g %g)", DL_NAME[k], f[1], f[12]);
    fly = 0; run(1); CHECK(!dl_alive(&R_->D, now), "%s: alive with no one flying", DL_NAME[k]);
  }
  /* two at once: the first in the list is used; it stops: the next takes over, the knobs don't stop, nothing is lost; back again */
  fresh(); both(DL_WIFI); both(DL_ESPNOW); fly = 1; stick = 1; tel_hz = 50; run(2);
  CHECK(dl_use(&G_->D, now) == DL_WIFI && dl_up(&G_->D, DL_ESPNOW, now), "Wi-Fi first");
  alive_gap = 0; t_alive = now; for (int i = 100; i < 130; i++) { if (i == 110) A[DL_WIFI].cut = 1; say(DL_CMD, (uint32_t)i, 40, G_); run(0.05); }
  run(1); int came = 0; for (int i = 100; i < 130; i++) came += R_->seen[i] == 1;
  CHECK(dl_use(&G_->D, now) == DL_ESPNOW && dl_use(&R_->D, now) == DL_ESPNOW, "ESP-NOW took over"); CHECK(came == 30, "%d of 30 commands through the change", came);
  CHECK(alive_gap < 0.02, "the knobs stopped for %.2f s", alive_gap); CHECK(now - G_->t_state < 0.1, "telemetry after the change");
  A[DL_WIFI].cut = 0; run(2); CHECK(dl_use(&G_->D, now) == DL_WIFI && dl_use(&R_->D, now) == DL_WIFI, "back to Wi-Fi");
  /* the ground says which path: the air's list in another order */
  fresh(); both(DL_ESPNOW); path(G_, DL_WIFI, cfg(DL_WIFI)); memset(&R_->D.order, 0, sizeof R_->D.order); R_->D.n_order = 0; path(R_, DL_WIFI, cfg(DL_WIFI)); path(R_, DL_ESPNOW, cfg(DL_ESPNOW)); run(2);
  CHECK(dl_use(&R_->D, now) == DL_ESPNOW, "the air follows the ground");
  /* a full path: files wait, the telemetry and the knobs don't */
  fresh(); both(DL_BLE); fly = stick = 1; tel_hz = 20; run(2); for (int i = 0; i < 40; i++) say(DL_FILE, 200u + (uint32_t)i, 1100, R_);
  int s1 = G_->state_count; alive_gap = 0; t_alive = now; run(2); CHECK(G_->state_count - s1 > 30, "telemetry beside a file: %d in 2 s", G_->state_count - s1); CHECK(alive_gap < 0.1, "knobs beside a file");
  tel_hz = 0; run(6); int files = 0; for (int i = 200; i < 240; i++) files += G_->seen[i] == 1; CHECK(files == 40, "the file's pieces: %d of 40", files);
  /* a slow radio and a frame whose every number changes: it takes longer than a frame is usually worth, and comes all the same */
  fresh(); both(DL_ELRS); run(3); { const int was = G_->state_count; float f[110]; for (int i = 0; i < 400; i++) { for (int k = 0; k < 110; k++) f[k] = (float)sin(0.37 * i + k) * 3.1f; dl_send(&R_->D, DL_STATE, 139 | DL_NUMS, (uint8_t *)f, sizeof f, now); run(0.05); }
    CHECK(G_->state_count - was >= 5, "a whole frame over ExpressLRS: %d in 20 s", G_->state_count - was); }
  /* a program of 64 pieces over it: in the queue for minutes, and all of it comes */
  fresh(); both(DL_ELRS); run(3); for (int i = 0; i < 64; i++) say(DL_FILE, 400u + (uint32_t)i, 1040, G_);
  run(64 * 1040 / 218.0 * 3.5); { int came2 = 0; for (int i = 400; i < 464; i++) came2 += R_->seen[i] == 1; CHECK(came2 == 64, "a program's pieces over ExpressLRS: %d of 64", came2); }
  /* one way up (a laser), beside ESP-NOW: it works, they say so by the other */
  fresh(); dl_path_cfg u = cfg(DL_SERIAL), d = u; u.polled = d.polled = 0; u.rx = 0; d.tx = 0; path(G_, DL_SERIAL, u); path(R_, DL_SERIAL, d); both(DL_ESPNOW); run(3);
  CHECK(dl_up(&G_->D, DL_SERIAL, now) && dl_use(&G_->D, now) == DL_SERIAL && dl_use(&R_->D, now) == DL_ESPNOW, "one way up");
  say(DL_CMD, 300, 40, G_); run(1); CHECK(R_->seen[300] == 1, "a command by the one-way path"); A[DL_SERIAL].cut = 1; run(2); CHECK(dl_use(&G_->D, now) == DL_ESPNOW, "its end is noticed (%d)", dl_use(&G_->D, now));
  /* the air starts again in the middle: they meet again, and the knobs come whole */
  fresh(); both(DL_WIFI); fly = 1; stick = 0; tel_hz = 20; run(2); dl_close(&R_->D); start(R_, DL_AIR, "a phrase"); path(R_, DL_WIFI, cfg(DL_WIFI)); R_->knobs_n = 0; run(4);
  CHECK(dl_use(&G_->D, now) == DL_WIFI && R_->knobs_n == sizeof kn && dl_alive(&R_->D, now), "met again after a restart (%d, %d)", dl_use(&G_->D, now), R_->knobs_n);
  dl_close(&G_->D); start(G_, DL_GROUND, "a phrase"); path(G_, DL_WIFI, cfg(DL_WIFI)); run(4); CHECK(dl_use(&R_->D, now) == DL_WIFI && dl_alive(&R_->D, now), "and after the ground's");
  /* a recording, a packet with a bit turned, another phrase: refused */
  sniff = 1; taped = 0; run(0.3); sniff = 0; int again = 0; for (int i = 0; i < taped; i++) again += dl_rx(&R_->D, DL_WIFI, tape[i], tape_n[i], now); CHECK(taped && !again, "a recording was taken");
  uint8_t x[DL_MTU]; memcpy(x, tape[0], (size_t)tape_n[0]); x[4] ^= 1; CHECK(!dl_rx(&R_->D, DL_WIFI, x, tape_n[0], now), "a damaged packet was taken");
  for (int i = 0; i < 20000; i++) { int n = rand() % 300; for (int k = 0; k < n; k++) x[k] = (uint8_t)rand(); if (n) x[0] = (uint8_t)(64 * (1 + rand() % 2) + (rand() & 23)); dl_rx(&R_->D, rand() % 2 ? DL_WIFI : DL_ELRS, x, n, now); }
  fresh(); path(G_, DL_WIFI, cfg(DL_WIFI)); dl_close(&R_->D); start(R_, DL_AIR, "another"); path(R_, DL_WIFI, cfg(DL_WIFI)); run(3); CHECK(dl_use(&G_->D, now) < 0 && dl_use(&R_->D, now) < 0, "another phrase was taken");
  /* the live map over a slow radio that loses packets: more of it than there is room for. Run and Stop, a command, the knobs and the
   * telemetry come as if it weren't there; of each layer the newest comes, never an older one after it; and after "off" none */
  { static const struct { int kind; double rate; const char *what; } on[] = { { DL_ESPNOW, 40e3, "ESP-NOW" }, { DL_ESPNOW, 12e3, "ESP-NOW, long range" }, { DL_BLE, 12e3, "Bluetooth" }, { DL_NRF24, 8e3, "nRF24" }, { DL_NRF24, 3e3, "nRF24, 250 kbit/s" } };
    for (int r = 0; r < 5; r++) {
      fresh(); dl_path_cfg C2 = cfg(on[r].kind); C2.rate = on[r].rate; path(G_, on[r].kind, C2); path(R_, on[r].kind, C2); fly = stick = 1; tel_hz = 5; run(2);
      A[on[r].kind].loss = 0.08; memset(lay, 0, sizeof lay); lines = back = 0; alive_gap = 0; t_alive = now;
      static uint32_t no; uint32_t last[32] = { 0 }; double worst = 0, slow = 0, t_map = now; const int s2 = G_->state_count; int all = 1;
      for (int k = 0; k < 10; k++) {
        const uint32_t id = 1000u + (uint32_t)k; const double t0 = now; double t1 = 0, t2 = 0; uint8_t stop[16] = { 0 }; memcpy(stop, &id, 4); dl_put(&G_->D, DL_DATA, DL_NOW, 0, 0, stop, 16, now); say(DL_CMD, id + 100, 30, G_);
        while (now < t0 + 1) {
          if (now >= t_map) { t_map += 0.25; for (int i = 0; i < 13; i++) { uint8_t m[286]; for (int j = 0; j < 286; j++) m[j] = (uint8_t)rand(); m[0] = 'M'; m[1] = (uint8_t)i; m[2] = m[3] = 255; no++; memcpy(m + 4, &no, 4); last[i] = no; dl_put(&G_->D, DL_CMD, DL_FRESH, 0x100u + (uint32_t)i, no, m, 286, now); } }
          run(0.002); if (!t1 && R_->seen[id]) t1 = now - t0; if (!t2 && R_->seen[id + 100]) t2 = now - t0;
        }
        if (!t1 || !t2) all = 0; worst = fmax(worst, t1); slow = fmax(slow, t2);
      }
      const int carried = lines, tel = G_->state_count - s2; run(on[r].rate < 5e3 ? 6 : 2.5); int newest = 0; for (int i = 0; i < 13; i++) newest += lay[i] == last[i];
      printf("the map over %-20s Stop after %.2f s at most, a command %.2f, the knobs stopped %.2f s, telemetry %.1f/s, the map's lines %.1f/s\n", on[r].what, worst, slow, alive_gap, tel / 10.0, carried / 10.0);
      CHECK(all && worst < (on[r].rate < 5e3 ? 0.35 : 0.2), "%s: Stop beside the map: all %d, %.2f s", on[r].what, all, worst); CHECK(slow < 0.45, "%s: a command beside the map: %.2f s", on[r].what, slow);
      CHECK(alive_gap < (on[r].rate < 5e3 ? 0.4 : 0.15), "%s: the knobs beside the map stopped for %.2f s", on[r].what, alive_gap); CHECK(tel >= 35, "%s: telemetry beside the map: %d in 10 s", on[r].what, tel);
      CHECK(!back, "%s: %d older lines after newer ones", on[r].what, back); CHECK(newest == 13, "%s: the newest of %d layers of 13", on[r].what, newest);
      CHECK(carried * 286 > 10 * (on[r].rate > 15e3 ? 14e3 : on[r].rate * 0.25), "%s: %d lines carried", on[r].what, carried);
      for (int i = 0; i < 13; i++) { uint8_t m[286] = { 'M', (uint8_t)i, 255, 255 }; no++; memcpy(m + 4, &no, 4); dl_put(&G_->D, DL_CMD, DL_FRESH, 0x100u + (uint32_t)i, no, m, 286, now); }
      dl_forget(&G_->D, DL_FRESH); lines = 0; run(2.5); CHECK(!lines, "%s: %d lines after they were taken back", on[r].what, lines);
    } }
  /* two cameras' pictures down a radio, 19 KB each, eight a second: far too much. Whole ones come all the same, none late, and the telemetry stays; small ones (JPEG) come all */
  for (int small = 0; small < 2; small++) {
    fresh(); both(DL_ESPNOW); A[DL_ESPNOW].loss = 0.05; fly = stick = 1; tel_hz = 25; run(2); memset(shot, 0, sizeof shot); memset(part, 0, sizeof part); memset(shots, 0, sizeof shots); memset(early, 0, sizeof early); const int s3 = G_->state_count; const int N = small ? 3 : 15;
    for (int k = 1; k <= 40; k++) { for (int c = 0; c < 2; c++) for (int i = 0; i < N; i++) { static uint8_t m[1372]; for (int j = 12; j < 1372; j++) m[j] = (uint8_t)rand(); m[0] = 'V'; m[1] = (uint8_t)i; m[2] = (uint8_t)N; m[3] = (uint8_t)c; memcpy(m + 4, &k, 4); dl_put(&R_->D, DL_DATA, DL_PICTURE, 0x200u + (uint32_t)c, (uint32_t)k, m, i == N - 1 && small ? 400 : 1372, now); } run(0.25); }
    run(1); printf("pictures of %d pieces over ESP-NOW: %d and %d whole ones in 10 s, telemetry %.1f/s\n", N, shots[0], shots[1], (G_->state_count - s3) / 11.0);
    CHECK(shots[0] >= (small ? 36 : 5) && shots[1] >= (small ? 36 : 5), "whole pictures: %d and %d", shots[0], shots[1]); CHECK(!early[0] && !early[1], "older pictures after newer ones: %d, %d", early[0], early[1]);
    CHECK(G_->state_count - s3 > 200, "telemetry beside pictures: %d in 11 s", G_->state_count - s3);
  }
  /* a command that takes another's place (a goal, and none): at once, whatever became of the one before */
  fresh(); both(DL_BLE); fly = stick = 0; tel_hz = 0; run(2); for (int i = 0; i < 20; i++) { const uint32_t id = 1500u + (uint32_t)i; uint8_t m[24] = { 0 }; memcpy(m, &id, 4); dl_put(&G_->D, DL_CMD, DL_AT_CMD, 0x300, id, m, 24, now); }
  run(0.5); { int others = 0; for (int i = 1500; i < 1519; i++) others += R_->seen[i]; CHECK(R_->seen[1519] == 1 && !others, "only the last goal: %d, and %d others", R_->seen[1519], others); }
  /* the heartbeat by the radio's own channel */
  fresh(); both(DL_ELRS); fly = 1; stick = 0; tel_hz = 0; run(8); uint8_t b[4]; CHECK(dl_beat_out(&G_->D, DL_ELRS, b, now), "a heartbeat"); run(1.0); R_->D.t_beat = -1e9; CHECK(dl_beat_out(&G_->D, DL_ELRS, b, now) && dl_beat_in(&R_->D, DL_ELRS, b, now) && dl_alive(&R_->D, now), "taken");
  CHECK(!dl_beat_in(&R_->D, DL_ELRS, b, now), "twice"); b[1]++; CHECK(!dl_beat_in(&R_->D, DL_ELRS, b, now), "made up"); fly = 0; run(0.5); CHECK(!dl_beat_out(&G_->D, DL_ELRS, b, now), "no one flies");
  dl_close(&G_->D); dl_close(&R_->D); free(G_); free(R_);
  if (fails) printf("%d of %d link checks FAILED\n", fails, checks); else printf("link protocol: all %d checks passed\n", checks); return fails != 0;
}
