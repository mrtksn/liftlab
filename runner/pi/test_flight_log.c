/* Checks the flight log (flight_log.h): what goes in comes out exactly, packed or not, over the lab port's datagrams;
 * the roll stays within its size, drops the oldest, and still reads; runs begin and end logs by themselves; the note. */
#define _DEFAULT_SOURCE
#include "rn_link.h"
#include <math.h>
#include <arpa/inet.h>
#include <poll.h>
#include <unistd.h>
#include "flight_log.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static uint32_t kb = 1 << 20;
static uint32_t mem(void) { return kb; }
static int srv, cli; static struct sockaddr_in to, from;
static void ask(flog *F, const void *d, int n, double t) { flog_msg(F, srv, &from, d, n, t); }
static int hear(uint8_t *b, int cap) { struct pollfd p = { cli, POLLIN, 0 }; return poll(&p, 1, 50) > 0 ? (int)recv(cli, b, (size_t)cap, 0) : -1; }
static void ask3(flog *F, int c, uint32_t a, uint32_t b, double t) { uint8_t d[12] = { 'l', (uint8_t)c }; memcpy(d + 4, &a, 4); memcpy(d + 8, &b, 4); ask(F, d, 12, t); }

/* a log, whole, as LiftLab takes it down */
static uint8_t got[12 << 20]; static uint32_t first;
static uint32_t take(flog *F, uint32_t id, uint32_t a, uint32_t end) {
  uint32_t off = first = a; uint8_t b[2000];
  while (off < end) {
    uint8_t d[12] = { 'l', 5, 16, 0 }; memcpy(d + 4, &id, 4); memcpy(d + 8, &off, 4); ask(F, d, 12, 0);
    const uint32_t was = off;
    const uint32_t till = end - off > 16 * FLOG_PIECE ? off + 16 * FLOG_PIECE : end;
    for (int p = 0; p < 4; p++) {
      flog_serve(F, srv);
      for (int n; off < till && off < was + (uint32_t)(p + 1) * FLOG_PER_PASS * FLOG_PIECE && (n = hear(b, sizeof b)) > 0;) {
        uint32_t o, i; memcpy(&i, b + 4, 4); memcpy(&o, b + 8, 4);
        if (b[0] != 'L' || i != id || b[1] == 2) return 0;
        if (o != off || n - 12 != (b[2] | b[3] << 8)) { printf("piece at %u, wanted %u\n", o, off); return off - first; }
        memcpy(got + off - first, b + 12, (size_t)n - 12); off += (uint32_t)n - 12;
      }
    }
    if (off == was) break;
  }
  return off - first;
}
/* what it holds: every record in order; floats of kind 0 checked against what was put in (want) */
static void want(int i, float *v, int n) { for (int k = 0; k < n; k++) v[k] = k % 3 == 0 ? 7.5f : k % 3 == 1 ? sinf(i * 0.01f + k) : (float)(i * k); }
static int read_all(uint32_t n, int nf, int *firsti, int *packed, int *pics) {
  uint32_t at = 0; int recs = 0, prev = 0, i = -1; uint32_t last[FLOG_FLOATS]; *packed = *pics = 0;
  while (at + 8 <= n) {
    const uint8_t *r = got + at; const uint32_t len = r[2] | (uint32_t)r[3] << 8; uint32_t ti; memcpy(&ti, r + 4, 4);
    if (at + 8 + len > n) return -1;
    if (r[0] == 0x8B) {
      if (r[1]) {
        if (!prev) return -2;
        const int m = r[8]; uint32_t k = 1 + (uint32_t)(m + 3) / 4; (*packed)++;
        if (m != nf) return -3;
        for (int q = 0; q < m; q++) { const int c = r[9 + q / 4] >> (2 * (q % 4)) & 3; uint32_t x = 0; if (c) for (int j = 0; j <= c; j++) x |= (uint32_t)r[8 + k++] << (8 * j); last[q] ^= x; }
        if (k != len) return -4;
      } else { if (len != (uint32_t)nf * 4) return -5; memcpy(last, r + 8, len); prev = 1; }
      const int now = (int)(ti / 100.0 + 0.5); if (i < 0) *firsti = now; else if (now != i + 1) { printf("%d after %d\n", now, i); return -6; }
      i = now; float v[FLOG_FLOATS]; want(i, v, nf); if (memcmp(v, last, (size_t)nf * 4)) return -7;
    } else if (r[0] == FLOG_PIC) { (*pics)++; for (uint32_t q = 0; q < len; q++) if (r[8 + q] != (uint8_t)(q * 3)) return -8; }
    at += 8 + len; recs++;
  }
  return at == n ? recs : -9;
}
static uint32_t u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }

int main(void) {
  srv = socket(AF_INET, SOCK_DGRAM, 0); cli = socket(AF_INET, SOCK_DGRAM, 0); socklen_t l = sizeof to;
  memset(&to, 0, sizeof to); to.sin_family = AF_INET; to.sin_addr.s_addr = htonl(INADDR_LOOPBACK); from = to;
  if (bind(srv, (struct sockaddr *)&to, sizeof to) || bind(cli, (struct sockaddr *)&from, sizeof from)) return 2;
  getsockname(cli, (struct sockaddr *)&from, &l);
  static flog F; flog_init(&F, 10); F.mem_free = mem;
  CHECK(F.max_b == 10 << 20 && F.auto_on, "10 MB, by itself, to begin with");
  uint8_t b[2000]; float v[80]; int fi = 0, packed, pics;
  /* a run begins a log, and ends it FLOG_AFTER later */
  double t = 100; flog_poll(&F, srv, 0, t); CHECK(!F.on, "writes before a run");
  flog_poll(&F, srv, 1, t); CHECK(F.on && F.n == 1, "a run begins one");
  static uint8_t pic[2 * 2 + 16 + 160 * 120]; for (size_t q = 0; q < sizeof pic; q++) pic[q] = (uint8_t)(q * 3);
  for (int i = 0; i < 1000; i++) { want(i, v, 70); flog_floats(&F, 0, 0x8B, v, 70, 100 + i * 0.01 + 1e-5); if (i % 20 == 0) flog_put(&F, FLOG_PIC, pic, sizeof pic, 100 + i * 0.01); flog_poll(&F, srv, 1, 100 + i * 0.01); }
  t = 110; flog_poll(&F, srv, 0, t + 2); CHECK(F.on, "goes on after the program stopped"); flog_poll(&F, srv, 0, t + 3.1); CHECK(!F.on && F.n == 1, "ends");
  { static flog H; flog_init(&H, 8); flog_start(&H, 1, 1); flog_poll(&H, -1, 0, 9); CHECK(H.on, "begun by hand, nothing has run: goes on"); flog_poll(&H, -1, 1, 10); flog_poll(&H, -1, 0, 12); CHECK(H.on, "still"); flog_poll(&H, -1, 0, 13.2); CHECK(!H.on, "ends after the run, as the others"); }
  ask3(&F, 0, 0, 0, 120); int n = hear(b, sizeof b);
  CHECK(n == 48 + 28 && b[0] == 'l' && b[3] == 1, "the status: %d bytes, %d logs", n, b[3]);
  float ago, len; memcpy(&ago, b + 60, 4); memcpy(&len, b + 64, 4);
  CHECK(fabsf(ago - 20) < 0.01f && fabsf(len - 10) < 0.02f && u32(b + 68) == 1, "begun %.2f s ago, %.2f s long, flags %u", ago, len, u32(b + 68));
  uint32_t end = u32(b + 56); n = (int)take(&F, u32(b + 48), u32(b + 52), end);
  CHECK((uint32_t)n == end, "%d of %u bytes came", n, end);
  int r = read_all((uint32_t)n, 70, &fi, &packed, &pics); CHECK(r == 1050 && fi == 0 && packed > 900 && pics == 50, "read: %d records (from %d, %d packed, %d pictures)", r, fi, packed, pics);
  printf("ten seconds of 70 floats, 100 a second: %.0f KB packed (%.0f KB as they are)\n", (end - 50.0 * (sizeof pic + 8)) / 1024, 1000 * 288 / 1024.0);
  /* by hand, and the roll: 3 MB kept of some 12 */
  ask3(&F, 1, 3 << 20, 160 | 5u << 16, 130); hear(b, sizeof b); CHECK(!F.auto_on && F.pic_w == 160 && F.pic_hz == 5, "the settings");
  ask3(&F, 2, 0, 0, 200); hear(b, sizeof b); ask3(&F, 2, 0, 0, 200); hear(b, sizeof b); CHECK(F.on && F.n == 2, "begun once by hand");
  for (int i = 0; i < 60000; i++) { want(i, v, 70); flog_floats(&F, 0, 0x8B, v, 70, 200 + i * 0.01 + 1e-5); CHECK(F.k <= 48, "over its size: %d chunks", F.k); }
  CHECK(F.n == 1 && F.log[0].first > 0, "the first log and this one's beginning rolled off");
  ask3(&F, 3, 0, 0, 800); hear(b, sizeof b); CHECK(!F.on, "stopped by hand");
  CHECK(F.log[0].end - F.log[0].first > (3 << 20) - 2 * FLOG_CHUNK, "holds %u", F.log[0].end - F.log[0].first);
  n = (int)take(&F, F.log[0].id, F.log[0].first, F.log[0].end); r = read_all((uint32_t)n, 70, &fi, &packed, &pics);
  CHECK(r > 1000 && fi + r == 60000, "the roll reads on from %d: %d records", fi, r);
  { uint8_t d[12] = { 'l', 5, 4, 0 }; uint32_t id = F.log[0].id, z = 0; memcpy(d + 4, &id, 4); memcpy(d + 8, &z, 4); ask(&F, d, 12, 0); flog_serve(&F, srv); n = hear(b, sizeof b);
    CHECK(n == 12 && b[1] == 2 && u32(b + 8) == F.log[0].first, "what rolled off: told where it begins"); }
  /* short of memory: it takes no more, and rolls in what it has */
  ask3(&F, 4, 0, 0, 801); hear(b, sizeof b); CHECK(!F.n && !F.k, "all forgotten");
  ask3(&F, 2, 0, 0, 802); hear(b, sizeof b); for (int i = 0; i < 2000; i++) { want(i, v, 70); flog_floats(&F, 0, 0x8B, v, 70, 802 + i * 0.01); }
  const int had = F.k; kb = 1000; F.free_t = -1e9; for (int i = 2000; i < 9000; i++) { want(i, v, 70); flog_floats(&F, 0, 0x8B, v, 70, 802 + i * 0.01); }
  CHECK(F.on && F.k == had && F.scarce, "%d chunks, had %d", F.k, had); kb = 1 << 20;
  /* the note: in pieces, one lost; every log keeps its own */
  static uint8_t note[3000]; for (int q = 0; q < 3000; q++) note[q] = (uint8_t)(q * 7);
  for (int pass = 0; pass < 2; pass++) for (uint32_t o = 0; o < 3000; o += 1024) if (pass ? o == 1024 : o != 1024) {
    uint8_t d[16 + 1024] = { 'l', 6 }; uint32_t id = 77, total = 3000, m = 3000 - o < 1024 ? 3000 - o : 1024; memcpy(d + 4, &id, 4); memcpy(d + 8, &total, 4); memcpy(d + 12, &o, 4); memcpy(d + 16, note + o, m); ask(&F, d, 16 + (int)m, 900);
    if (!pass && o == 2048) { ask3(&F, 0, 0, 0, 900); hear(b, sizeof b); CHECK(u32(b + 4 + 28) == 77 && u32(b + 4 + 32) == 5 && !F.note_id, "two pieces of the note here"); }
  }
  CHECK(F.note_id == 77 && F.log[0].note == 77, "the note is the log's");
  { uint8_t d[12] = { 'l', 5, 8, 1 }; uint32_t id = 77, z = 0; memcpy(d + 4, &id, 4); memcpy(d + 8, &z, 4); ask(&F, d, 12, 0); flog_serve(&F, srv); int m = 0, k; while ((k = hear(b, sizeof b)) > 0) { CHECK(b[1] == 1 && !memcmp(b + 12, note + m, (size_t)k - 12), "the note's bytes"); m += k - 12; } CHECK(m == 3000, "the note: %d bytes", m); }
  for (uint32_t id = 80; id < 90; id++) {
    flog_stop(&F); flog_start(&F, 1000 + id, 1); uint8_t d[16 + 100] = { 'l', 6 }; uint32_t total = 100, o = 0; memcpy(d + 4, &id, 4); memcpy(d + 8, &total, 4); memcpy(d + 12, &o, 4); ask(&F, d, 116, 1000);
    flog_put(&F, 0, "x", 1, 1000 + id); CHECK(F.log[F.n - 1].note == id && flog_note_of(&F, id), "note %u", id);
  }
  /* many short ones: never more than the status can say */
  for (int i = 0; i < 100; i++) { flog_stop(&F); flog_start(&F, 2000 + i, 1); flog_put(&F, 0, "y", 1, 2000 + i); }
  flog_stop(&F); CHECK(F.n == FLOG_LOGS, "%d logs", F.n);
  ask3(&F, 0, 0, 0, 3000); n = hear(b, sizeof b); CHECK(n == 48 + 28 * FLOG_LOGS && n <= 1400, "the status with %d logs: %d bytes", F.n, n);
  /* none kept: --log-mb 0 */
  static flog Z; flog_init(&Z, 0); flog_poll(&Z, srv, 1, 1); flog_start(&Z, 1, 1); CHECK(!Z.on && !Z.n, "nothing with 0 MB");
  printf(fails ? "%d failed\n" : "flight log: all passed\n", fails);
  return !!fails;
}
