/* The drone's link over any radio: see dlink.h. */
#include "dlink.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

const char *const DL_NAME[DL_KINDS] = { "wifi", "elrs", "espnow", "ble", "serial", "nrf24", "mqtt" };
enum { G = 4 };                                  /* [bytes] a granule: what pieces are cut in */
enum { PK_DATA = 1, PK_HELLO = 2 };
enum { CH_ACK = 8, CH_BEAT = 9 };                /* (the other chunks: a message's type) */
#define GONE 5.0                                 /* [s] silent this long, by every path: the other end may have started again (hello) */
#define UP_AGAIN 0.5                             /* [s] a path that stopped works this long before it's used again */
#define BEAT_HOLD 0.4                            /* [s] the air goes on with the knobs it has this long after a heartbeat */
/* each type's place in the queue */
static const uint8_t PLACE[DL_TYPES] = { 0, DL_AT_CMD, DL_AT_DATA, DL_AT_KNOBS, DL_AT_STATE, DL_AT_LOG, DL_AT_FILE };
/* [s] how long a message at each place is worth sending (the light map: a slow radio takes seconds to get round to a layer) */
static const double LIFE[DL_PLACES] = { 0, 5, 3, 5, 0.6, 1.5, 6, 2, 1.5, 60 };
/* messages at each place at most: the oldest make room (log lines, files), or the new one isn't taken. Together fewer than DL_MSGS at each end (the
 * ground sends no pictures, the air no light map), so there is always room for a Stop. Beside the streams: the values of a person's own jobs */
static const int MOST[DL_PLACES] = { 0, 16, 24, 40, 8, 2 * DL_STREAMS + 48, 64, 24, 96, 136 };

/* ── SipHash-2-4 (Aumasson, Bernstein) ── */
#define ROTL(x, b) (uint64_t)(((x) << (b)) | ((x) >> (64 - (b))))
#define SIPROUND do { v0 += v1; v1 = ROTL(v1, 13); v1 ^= v0; v0 = ROTL(v0, 32); v2 += v3; v3 = ROTL(v3, 16); v3 ^= v2; \
  v0 += v3; v3 = ROTL(v3, 21); v3 ^= v0; v2 += v1; v1 = ROTL(v1, 17); v1 ^= v2; v2 = ROTL(v2, 32); } while (0)
uint64_t dl_siphash(uint64_t k0, uint64_t k1, const uint8_t *m, int n) {
  uint64_t v0 = 0x736f6d6570736575ULL ^ k0, v1 = 0x646f72616e646f6dULL ^ k1, v2 = 0x6c7967656e657261ULL ^ k0, v3 = 0x7465646279746573ULL ^ k1;
  int end = n - n % 8;
  for (int i = 0; i < end; i += 8) {
    uint64_t w = 0; for (int k = 7; k >= 0; k--) w = w << 8 | m[i + k];
    v3 ^= w; SIPROUND; SIPROUND; v0 ^= w;
  }
  uint64_t b = (uint64_t)n << 56; for (int k = n % 8 - 1; k >= 0; k--) b |= (uint64_t)m[end + k] << (8 * k);
  v3 ^= b; SIPROUND; SIPROUND; v0 ^= b;
  v2 ^= 0xff; SIPROUND; SIPROUND; SIPROUND; SIPROUND;
  return v0 ^ v1 ^ v2 ^ v3;
}

static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, v); put16(p + 2, v >> 16); }
static uint32_t get16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }
static uint32_t get32(const uint8_t *p) { return get16(p) | get16(p + 2) << 16; }
static int bit(const uint8_t *b, int i) { return b[i >> 3] >> (i & 7) & 1; }
static void set(uint8_t *b, int i) { b[i >> 3] |= (uint8_t)(1 << (i & 7)); }
static void clr(uint8_t *b, int i) { b[i >> 3] &= (uint8_t)~(1 << (i & 7)); }
static void want(dl_msg *m, int g) { if (!bit(m->need, g)) { set(m->need, g); m->todo++; } }
static void unwant(dl_msg *m, int g) { if (bit(m->need, g)) { clr(m->need, g); m->todo--; } }
static int tag_len(const dl_path *P) { return P->C.mtu > 100 ? 8 : 4; }

/* the tag of a packet's n bytes, between from and to's sessions (a hello: between no ones) */
static uint64_t tag_of(const dlink *D, uint32_t from, uint32_t to, uint32_t seq, const uint8_t *p, int n) {
  uint8_t b[12 + DL_MTU]; put32(b, from); put32(b + 4, to); put32(b + 8, seq); memcpy(b + 12, p, (size_t)n);
  return dl_siphash(D->k0, D->k1, b, 12 + n);
}
static int seal(const dlink *D, const dl_path *P, uint32_t from, uint32_t to, uint32_t seq, uint8_t *p, int n) {
  uint64_t h = tag_of(D, from, to, seq, p, n); for (int i = 0; i < tag_len(P); i++) p[n + i] = (uint8_t)(h >> (8 * i)); return n + tag_len(P);
}
static int sealed(const dlink *D, const dl_path *P, uint32_t from, uint32_t to, uint32_t seq, const uint8_t *p, int n) {
  uint64_t h = tag_of(D, from, to, seq, p, n); uint8_t d = 0; for (int i = 0; i < tag_len(P); i++) d |= p[n + i] ^ (uint8_t)(h >> (8 * i)); return !d;
}

void dl_init(dlink *D, int role, const char *phrase, uint32_t session) {
  memset(D, 0, sizeof *D); D->role = role; D->me = session ? session : 1; D->want = -1;
  int n = (int)strlen(phrase);
  D->k0 = dl_siphash(0x4c6966744c616231ULL, 0x6b65792d30303031ULL, (const uint8_t *)phrase, n);   /* ("LiftLab1", "key-0001") */
  D->k1 = dl_siphash(0x6b65792d30303032ULL, 0x4c6966744c616232ULL, (const uint8_t *)phrase, n);
  D->t_peer = D->t_hello = D->t_beat = D->alive_until = -1e9;
  for (int i = 0; i < DL_STREAMS; i++) { D->Tx[i].key = D->Rx[i].key = -1; D->Tx[i].base = -1; }
  D->beat_last = -1;
}
void dl_path_set(dlink *D, int kind, const dl_path_cfg *C) {
  dl_path *P = &D->P[kind]; memset(P, 0, sizeof *P); P->C = *C; if (P->C.mtu > DL_MTU) P->C.mtu = DL_MTU;
  P->t_tx = P->t_rx = P->t_q = P->t_owed = -1e9; P->lq = P->lq_out = -1; P->slack = 1;
  D->order[D->n_order++] = kind;
}
static dl_thing *thing(dlink *D, uint32_t what, int make) {
  dl_thing *idle = 0;
  for (int i = 0; i < DL_THINGS; i++) { dl_thing *x = &D->N[i]; if (x->what == what) return x; if (!idle && !x->n[0] && !x->n[1]) idle = x; }
  if (!make || !idle) return 0;
  memset(idle, 0, sizeof *idle); idle->what = what; return idle;
}
static void msg_free(dlink *D, dl_msg *m) {
  if (m->what) { dl_thing *T = thing(D, m->what, 0); if (T) T->n[m->next]--; }
  free(m->b); m->b = 0; m->live = 0; m->gen++;
  while (D->top && !D->M[D->top - 1].live) D->top--;
}
void dl_close(dlink *D) { for (int i = 0; i < D->top; i++) if (D->M[i].live) msg_free(D, &D->M[i]); }
void dl_forget(dlink *D, int place) { for (int i = 0; i < D->top; i++) if (D->M[i].live && D->M[i].place == place) msg_free(D, &D->M[i]); }
void dl_forget_of(dlink *D, uint32_t what) { for (int i = 0; i < D->top; i++) if (D->M[i].live && D->M[i].what == what) msg_free(D, &D->M[i]); }

/* Another session at the other end (it started, or started again): nothing said before counts. */
static void meet(dlink *D, uint32_t peer, double t) {
  D->peer = peer; D->t_peer = t; D->done_n = 0; memset(D->done, 0, sizeof D->done); memset(D->I, 0, sizeof D->I); D->t_beat = -1e9;
  for (int k = 0; k < DL_KINDS; k++) {
    dl_path *P = &D->P[k]; P->rx_any = 0; P->rx_bits = 0; P->rx_owed = 0; P->tx_seq = 0; P->fine = P->up = 0; P->lq = P->lq_out = -1; P->q_top = P->q_got = 0; P->a_top = 0; P->polls = 0;
    memset(P->S, 0, sizeof P->S);
  }
  for (int i = 0; i < D->top; i++) {                       /* (what was on its way goes again, whole; a change to a frame it never had doesn't) */
    dl_msg *m = &D->M[i]; if (!m->live) continue;
    if (m->stream >= 0) { msg_free(D, m); continue; }
    int g = (m->n + G - 1) / G; memset(m->have, 0, sizeof m->have); for (int k = 0; k < g; k++) want(m, k);
    m->left = g;
  }
  for (int i = 0; i < DL_STREAMS; i++) { D->Tx[i].base = -1; D->Tx[i].going = 0; D->Rx[i].key = -1; D->Rx[i].rx_any = 0; }
}

/* ── state: what changed ── */
static float f32(uint32_t w) { float f; memcpy(&f, &w, 4); return f; }
static uint32_t u32(float f) { uint32_t w; memcpy(&w, &f, 4); return w; }
static uint16_t to_half(float v) {
  uint32_t w = u32(v), s = w >> 16 & 0x8000; float a = fabsf(v);
  if (!(a < 65504.f)) return (uint16_t)(s | 0x7C00);
  if (a < 6.1035156e-5f) return (uint16_t)(s | (uint32_t)lrintf(a * 16777216.f));
  uint32_t m = (u32(a) - 0x38000000u + 0x1000u - (!(u32(a) & 0x2000u) && (u32(a) & 0x1FFFu) == 0x1000u)) >> 13; return (uint16_t)(s | m);
}
static float from_half(uint16_t h) {
  uint32_t e = h >> 10 & 31, m = h & 1023; float a = e ? ldexpf(1.f + (float)m / 1024.f, (int)e - 15) : ldexpf((float)m, -24);
  return h & 0x8000 ? -a : a;
}
/* a word that is a number (not a counter or text in a float's place) */
static int numeric(uint32_t w) { float a = fabsf(f32(w)); return w == 0 || (a > 1e-6f && a < 1e9f); }
/* A frame as its differences from base (0s if there is none): two bits a word (0 the same, 1 a half-precision change, 2
 * the word), then their bytes, then what's left over a word. got: the frame as the other end will have it. lossy: a
 * change may be off by a thousandth of itself (not the first word, a clock, nor whole numbers: ids, counters, flags). */
static int state_pack(const uint8_t *b, int n, const uint8_t *base, int lossy, uint8_t *out, uint8_t *got) {
  int w = n / 4, k = (w + 3) / 4; memset(out, 0, (size_t)k);
  for (int i = 0; i < w; i++) {
    uint32_t v = get32(b + 4 * i), o = base ? get32(base + 4 * i) : 0; int how = 0;
    if (v != o) {
      how = 2;
      if (numeric(v) && numeric(o)) {
        uint16_t h = to_half(f32(v) - f32(o)); float r = f32(o) + from_half(h), e = fabsf(r - f32(v));
        if (lossy && i && f32(v) != rintf(f32(v)) ? e <= 1e-3f * fabsf(f32(v) - f32(o)) + 1e-6f && e < 0.02f : u32(r) == v) { how = 1; put16(out + k, h); k += 2; v = u32(r); }
      }
      if (how == 2) { put32(out + k, v); k += 4; }
    }
    out[i / 4] |= (uint8_t)(how << (2 * (i % 4))); put32(got + 4 * i, v);
  }
  for (int i = 4 * w; i < n; i++) got[i] = out[k++] = b[i];
  return k;
}
static int state_unpack(const uint8_t *p, int pn, int n, const uint8_t *base, uint8_t *out) {
  int w = n / 4, k = (w + 3) / 4; if (k > pn) return -1;
  for (int i = 0; i < w; i++) {
    uint32_t v = base ? get32(base + 4 * i) : 0; int how = p[i / 4] >> (2 * (i % 4)) & 3;
    if (how == 1) { if (k + 2 > pn) return -1; v = u32(f32(v) + from_half((uint16_t)get16(p + k))); k += 2; }
    else if (how == 2) { if (k + 4 > pn) return -1; v = get32(p + k); k += 4; }
    else if (how) return -1;
    put32(out + 4 * i, v);
  }
  if (k + n - 4 * w != pn) return -1;
  for (int i = 4 * w; i < n; i++) out[i] = p[k++];
  return 0;
}
static dl_stream *stream(dl_stream *S, int key, int make) {
  for (int i = 0; i < DL_STREAMS; i++) if (S[i].key == key) return &S[i];
  if (make) for (int i = 0; i < DL_STREAMS; i++) if (S[i].key < 0) { memset(&S[i], 0, sizeof S[i]); S[i].key = key; S[i].base = -1; return &S[i]; }
  return 0;
}

/* ── messages out ── */
static uint32_t fnv(int type, const uint8_t *b, int n) { uint32_t h = 2166136261u ^ (uint32_t)type; for (int i = 0; i < n; i++) h = (h ^ b[i]) * 16777619u; return h; }
static dl_msg *msg_new(dlink *D, int type, int place, const uint8_t *b, int n, double t) {
  if (n < 1 || n > DL_MSG) return 0;
  dl_msg *m = 0, *old = 0; int count = 0;
  for (int i = 0; i < D->top; i++) {
    dl_msg *x = &D->M[i]; if (!x->live) { if (!m) m = x; continue; }
    if (x->place == place) { count++; if (!old || x->t < old->t) old = x; }
  }
  if (!m && D->top < DL_MSGS) m = &D->M[D->top];
  if (count >= MOST[place] || !m) {                        /* (full: the newest of these is worth more than the oldest; of the rest, who asked asks again) */
    D->n_dropped++; if (!old || (type != DL_LOG && type != DL_KNOBS && type != DL_STATE)) return 0;
    if (old->stream >= 0 && old->sid == D->Tx[old->stream].sid) D->Tx[old->stream].going = 0;
    msg_free(D, old); m = old;
  }
  uint16_t gen = m->gen; memset(m, 0, sizeof *m); m->gen = gen;
  if (!(m->b = malloc((size_t)n))) return 0;
  memcpy(m->b, b, (size_t)n); m->n = n; m->type = type; m->pin = -1; m->id = D->next_id++; m->t = m->since = t; m->place = (uint8_t)place; m->life = LIFE[place]; m->stream = -1; m->live = 1; if (m - D->M >= D->top) D->top = (int)(m - D->M) + 1;
  m->left = (n + G - 1) / G; for (int k = 0; k < m->left; k++) want(m, k);
  return m;
}
/* the second path that works: the knobs go over it too, so a path that stops costs no time */
static int second(const dlink *D, int use, double t) {
  for (int i = 0; i < D->n_order; i++) if (D->order[i] != use && D->P[D->order[i]].C.tx && dl_up(D, D->order[i], t)) return D->order[i];
  return -1;
}
static void state_go(dlink *D, dl_stream *S, int type, double t) {
  const int use = dl_use(D, t), two = type == DL_KNOBS ? second(D, use, t) : -1;
  dl_frame *B = 0; for (int i = 0; i < DL_KEEP && S->base >= 0; i++) if (S->F[i].ok && S->F[i].sid == (uint8_t)S->base && S->F[i].n == S->wait_n) B = &S->F[i];
  if (B && (uint8_t)(S->sid + 1 - B->sid) > DL_KEEP / 2) B = 0;   /* (the other end won't have it any more) */
  const uint8_t sid = ++S->sid; dl_frame *N = &S->F[sid % DL_KEEP];
  uint8_t got[DL_WORDS * 4], m[DL_MSG];                  /* (N may be B's place: got first) */
  m[0] = (uint8_t)S->key; m[1] = sid; m[2] = B ? (uint8_t)(sid - B->sid) : 0; put16(m + 3, (uint32_t)S->wait_n);
  int k = 5 + state_pack(S->wait, S->wait_n, B ? B->b : 0, S->nums && use >= 0 && D->P[use].C.slow, m + 5, got);
  memcpy(N->b, got, (size_t)S->wait_n); N->n = S->wait_n; N->sid = sid; N->ok = 1;
  S->going = 0;
  /* state on a slow path: given the time it takes there, with what else of it is on its way (one given up halfway, time and again, would never arrive) */
  double since = S->wait_t, life = LIFE[PLACE[type]];
  if (type == DL_STATE && use >= 0) {
    double bytes = k; for (int i = 0; i < D->top; i++) if (D->M[i].live && D->M[i].type == DL_STATE) bytes += D->M[i].left * G;
    double takes = 4 * bytes / (D->P[use].C.rate * D->P[use].slack); if (takes > life) { life = takes < 12 ? takes : 12; since = t; }
  }
  for (int i = 0; i < (two >= 0 ? 2 : 1); i++) {
    dl_msg *M = msg_new(D, type, PLACE[type], m, k, since); if (!M) break;
    M->life = life;
    M->stream = (int)(S - D->Tx); M->sid = sid; if (i) M->pin = two; else S->going = 1;
  }
  S->wait_n = 0;
  if (type == DL_KNOBS) D->beat_sid = sid;
}
/* a newer one of a thing: whether its message has room. The one that waits makes it, and one that goes too where it mustn't come after (a command) */
static dl_thing *newest(dlink *D, int place, uint32_t what, uint32_t number, double t) {
  dl_thing *T = thing(D, what, 1); if (!T) return 0;
  if (T->any && T->last == number) return T->full ? 0 : T;    /* (more of the same one) */
  const int all = place != DL_FRESH && place != DL_PICTURE, waited = T->n[1] > 0;
  for (int i = 0; i < D->top; i++) {
    dl_msg *x = &D->M[i]; if (!x->live || x->what != what || !(x->next || all)) continue;
    if (place == DL_AT_STATE && !x->next && x->todo > 0 && x->todo < (x->n + G - 1) / G) continue;   /* (cut across two packets, half of it gone: it is let finish, or it would never arrive while newer ones keep coming) */
    msg_free(D, x);
  }
  if (!waited) T->since = t;                                /* (it takes the other's place in the queue too) */
  T->any = 1; T->last = number; T->begun = T->full = 0; return T;
}
/* its turn has come */
static void begin(dlink *D, dl_msg *m, int use, double t) {
  dl_thing *T = thing(D, m->what, 0); if (!T || !m->next) return;
  double bytes = 0; for (int i = 0; i < D->top; i++) if (D->M[i].live && D->M[i].what == m->what) bytes += D->M[i].n;
  double life = LIFE[m->place]; if (use >= 0) { const double takes = 4 * bytes / (D->P[use].C.rate * D->P[use].slack); if (takes > life) life = takes < 12 ? takes : 12; }   /* (begun, it is let finish) */
  for (int i = 0; i < D->top; i++) { dl_msg *x = &D->M[i]; if (x->live && x->what == m->what && x->next) { x->next = 0; x->t = t; x->life = life; T->n[1]--; T->n[0]++; } }
  T->begun = 1;
}
int dl_put(dlink *D, int type, int place, uint32_t what, uint32_t number, const uint8_t *b, int n, double t) {
  if (type < 1 || type >= DL_TYPES || type == DL_STATE || type == DL_KNOBS || place < 1 || place >= DL_PLACES) return 0;
  uint32_t h = fnv(type, b, n); dl_thing *T = 0;
  if (what) { if (!(T = newest(D, place, what, number, t))) return 0; }
  else for (int i = 0; i < D->top; i++) if (D->M[i].live && D->M[i].type == type && D->M[i].hash == h && D->M[i].n == n && !memcmp(D->M[i].b, b, (size_t)n)) return 1;
  dl_msg *m = msg_new(D, type, place, b, n, t);
  if (!m) {
    if (T) { T->full = 1; if (!T->begun) for (int i = 0; i < D->top; i++) if (D->M[i].live && D->M[i].what == what && D->M[i].next) msg_free(D, &D->M[i]); }   /* (a part of it is of no use) */
    return 0;
  }
  m->hash = h;
  if (T) { m->what = what; m->since = T->since; m->next = (uint8_t)!T->begun; T->n[m->next]++; }
  if (type == DL_FILE) {                                   /* (a file on a slow path: what waits before it has to go first) */
    const int use = dl_use(D, t); double bytes = 0; for (int i = 0; i < D->top; i++) if (D->M[i].live && D->M[i].type == DL_FILE) bytes += D->M[i].left * G;
    if (use >= 0) { double takes = 4 * bytes / (D->P[use].C.rate * D->P[use].slack); if (takes > m->life) m->life = takes < 1200 ? takes : 1200; }
  }
  return 1;
}
int dl_send(dlink *D, int type, int key, const uint8_t *b, int n, double t) {
  const int nums = key & DL_NUMS; key &= 255;
  if (type == DL_STATE || type == DL_KNOBS) {
    if (n < 1 || n > DL_WORDS * 4 - 400) return 0;         /* (a frame of only new words, and their marks, fits a message) */
    dl_stream *S = stream(D->Tx, key, 1); if (!S) return 0;
    if (type == DL_KNOBS) {
      D->alive_until = t + 0.3;                             /* (20 a second come while someone flies) */
      dl_frame *L = &S->F[S->sid % DL_KEEP];
      if (!S->wait_n && L->ok && L->sid == S->sid && L->n == n && !memcmp(L->b, b, (size_t)n) && (S->going || S->base == S->sid)) return 1;   /* (the same: the heartbeat says so) */
    }
    S->nums = nums; memcpy(S->wait, b, (size_t)n); S->wait_n = n; S->wait_t = t;
    return 1;
  }
  return type > 0 && type < DL_TYPES ? dl_put(D, type, PLACE[type], 0, 0, b, n, t) : 0;
}
/* all of it came */
static void msg_there(dlink *D, dl_msg *m) {
  if (m->stream >= 0) {
    dl_stream *S = &D->Tx[m->stream];
    if (S->base < 0 || (int8_t)(m->sid - (uint8_t)S->base) > 0) S->base = m->sid;
    if (m->sid == S->sid) S->going = 0;
    for (int i = 0; i < D->top; i++) if (&D->M[i] != m && D->M[i].live && D->M[i].stream == m->stream && (int8_t)(m->sid - D->M[i].sid) >= 0) msg_free(D, &D->M[i]);   /* (its twin on the other path) */
  }
  msg_free(D, m);
}
static void sent_there(dlink *D, dl_path *P, dl_sent *s, double t) {
  double r = t - s->t; P->rtt = P->rtt > 0 ? P->rtt + 0.125 * (r - P->rtt) : r; P->quick = P->quick > 0 && r > P->quick ? P->quick + 0.02 * (r - P->quick) : r; P->slack += 0.01f; if (P->slack > 1) P->slack = 1;
  for (int i = 0; i < s->n; i++) {
    dl_msg *m = &D->M[s->r[i].slot]; if (!m->live || m->gen != s->r[i].gen) continue;
    for (int g = s->r[i].at; g < s->r[i].at + s->r[i].len; g++) if (!bit(m->have, g)) { set(m->have, g); unwant(m, g); m->left--; }
    if (m->left <= 0) msg_there(D, m);
  }
  s->live = 0;
}
static void sent_lost(dlink *D, dl_path *P, dl_sent *s) {
  P->n_lost++; P->slack *= 0.96f; if (P->slack < 0.35f) P->slack = 0.35f;
  for (int i = 0; i < s->n; i++) {
    dl_msg *m = &D->M[s->r[i].slot]; if (!m->live || m->gen != s->r[i].gen) continue;
    for (int g = s->r[i].at; g < s->r[i].at + s->r[i].len; g++) if (!bit(m->have, g)) want(m, g);
  }
  s->live = 0;
}

/* ── paths ── */
static double silent_after(const dl_path *P) { double s = (P->C.polled ? 8 : 3.2) * P->C.keep; return s < 0.5 ? 0.5 : s; }
static int fine(const dlink *D, int kind, double t) {         /* heard lately, if it can be; and what we send there arrives */
  const dl_path *P = &D->P[kind];
  if (!P->C.mtu || !D->peer || t - D->t_peer > GONE) return 0;
  if (P->C.rx && (t - P->t_rx > silent_after(P) || (P->lq >= 0 && P->lq < 30))) return 0;
  if (P->C.tx && !P->C.rx && P->lq_out < 30) return 0;         /* (one way up: only they can say) */
  return 1;
}
int dl_up(const dlink *D, int kind, double t) { return D->P[kind].up && fine(D, kind, t); }
int dl_use(const dlink *D, double t) {
  if (D->role == DL_AIR && D->want >= 0 && D->P[D->want].C.tx && dl_up(D, D->want, t)) return D->want;
  for (int i = 0; i < D->n_order; i++) if (D->P[D->order[i]].C.tx && dl_up(D, D->order[i], t)) return D->order[i];
  return -1;
}
void dl_lq(dlink *D, int kind, int lq) { D->P[kind].lq = (float)lq; }

/* ── the heartbeat by a channel of the radio's own: the knobs' number, a counter, and a tag of 16 bits ── */
static uint16_t beat_tag(const dlink *D, int kind, uint32_t from, uint32_t to, const uint8_t *b) {
  uint8_t m[11]; put32(m, from); put32(m + 4, to); m[8] = (uint8_t)kind; m[9] = b[0]; m[10] = b[1]; return (uint16_t)dl_siphash(D->k1, D->k0, m, 11);
}
int dl_beat_out(dlink *D, int kind, uint8_t b[4], double t) {
  if (t >= D->alive_until || !D->peer) return 0;
  if (t - D->t_count > 0.1) { D->t_count = t; D->count++; }
  b[0] = D->beat_sid; b[1] = D->count; put16(b + 2, beat_tag(D, kind, D->me, D->peer, b)); return 1;
}
static void beat(dlink *D, uint8_t sid, double t) {
  const dl_stream *S = stream(D->Rx, 0, 0);
  if (S && S->rx_any && S->rx_sid == sid) D->t_beat = t;
}
int dl_beat_in(dlink *D, int kind, const uint8_t b[4], double t) {
  if (!D->peer || get16(b + 2) != beat_tag(D, kind, D->peer, D->me, b) || b[1] == D->beat_last) return 0;
  D->beat_last = b[1]; D->P[kind].t_rx = D->t_peer = t; beat(D, b[0], t); return 1;
}
int dl_alive(const dlink *D, double t) { return t - D->t_beat < BEAT_HOLD; }

/* ── packets in ── */
static void whole(dlink *D, dl_in *I, double t) {
  const uint8_t *b = I->b; int n = I->n;
  if (I->type != DL_STATE && I->type != DL_KNOBS) { D->take(D->ctx, I->type, 0, b, n); return; }
  if (n < 6) return;
  int fn = (int)get16(b + 3); dl_stream *S = stream(D->Rx, b[0], 1); if (!S || fn < 1 || fn > DL_WORDS * 4) return;
  const int late = S->rx_any && (int8_t)(b[1] - S->rx_sid) <= 0;   /* (older than what we have: kept all the same, as the other end may send changes to it) */
  if (S->rx_any && late && (uint8_t)(S->rx_sid - b[1]) >= DL_KEEP) return;
  const dl_frame *B = 0;
  if (b[2]) { B = &S->F[(uint8_t)(b[1] - b[2]) % DL_KEEP]; if (!B->ok || B->sid != (uint8_t)(b[1] - b[2]) || B->n != fn) return; }
  uint8_t out[DL_WORDS * 4]; if (state_unpack(b + 5, n - 5, fn, B ? B->b : 0, out)) return;
  dl_frame *N = &S->F[b[1] % DL_KEEP]; memcpy(N->b, out, (size_t)fn); N->n = fn; N->sid = b[1]; N->ok = 1;
  if (late) return;
  S->rx_sid = b[1]; S->rx_any = 1;
  if (I->type == DL_KNOBS) D->t_beat = t;
  D->take(D->ctx, I->type, b[0], N->b, fn);
}
static void piece(dlink *D, int type, uint16_t id, int at, int last, const uint8_t *b, int n, double t) {
  if (at * G + n > DL_MSG || n < 1 || (!last && n % G)) return;
  for (int i = 0; i < 512 && i < D->done_n; i++) if (D->done[i].id == id && D->done[i].type == type) return;   /* (had it) */
  dl_in *I = 0, *old = &D->I[0];
  for (int i = 0; i < DL_IN; i++) { dl_in *x = &D->I[i]; if (x->used && x->id == id && x->type == type) { I = x; break; } if (!x->used || (old->used && x->t < old->t)) old = x; }
  if (!I) { I = old; memset(I->got, 0, sizeof I->got); I->used = 1; I->type = type; I->id = id; I->n = 0; }
  I->t = t; memcpy(I->b + at * G, b, (size_t)n); for (int k = 0; k < (n + G - 1) / G; k++) set(I->got, at + k);
  if (last) I->n = at * G + n;
  if (!I->n) return;
  for (int k = 0; k < (I->n + G - 1) / G; k++) if (!bit(I->got, k)) return;
  D->done[D->done_n % 512].id = id; D->done[D->done_n % 512].type = (uint8_t)type; D->done_n = D->done_n + 1 >= 1024 ? 512 : D->done_n + 1;
  I->used = 0; whole(D, I, t);
}
static void acked(dlink *D, const uint8_t *p, double t) {     /* path, how much of ours comes there, the newest number, the 32 before it */
  if (p[0] >= DL_KINDS) return;
  dl_path *P = &D->P[p[0]]; uint32_t bits = get32(p + 4), top = P->tx_seq - (uint16_t)(P->tx_seq - get16(p + 2));
  if (!P->C.mtu || !P->tx_seq || top > P->tx_seq) return;
  P->lq_out = p[1] > 100 ? -1 : p[1];
  if (top < P->a_top) return;
  P->a_top = top;
  for (int i = 0; i < DL_SENT; i++) {
    dl_sent *s = &P->S[i]; if (!s->live || s->seq > top) continue;
    uint32_t d = top - s->seq;
    if (!d || (d <= 32 && bits >> (d - 1) & 1)) sent_there(D, P, s, t); else if (d > 2) sent_lost(D, P, s);
  }
}
int dl_rx(dlink *D, int kind, const uint8_t *p, int n, double t) {
  dl_path *P = &D->P[kind]; const int tl = tag_len(P);
  if (!P->C.mtu || n < 3 + tl || n > P->C.mtu || (p[0] & 7) != kind || (p[0] >> 3 & 1) == D->role) { P->n_bad++; return 0; }
  n -= tl;
  if (p[0] >> 6 == PK_HELLO) {
    if (n != 9 || !sealed(D, P, 0, 0, 0, p, n)) { P->n_bad++; return 0; }
    uint32_t from = get32(p + 1), to = get32(p + 5); if (!from) return 0;
    if (P->C.polled && D->role == DL_AIR) P->polls = 1;
    if (from != D->peer) {                                   /* (another one is taken once this one is silent, and only if it answers us: not a recording) */
      if (D->peer && t - D->t_peer < 0.5) return 0;
      if (to != D->me) { D->cand = from; D->answer = 1; return 0; }
      meet(D, from, t);
    }
    D->cand = from; D->t_peer = P->t_rx = t;
    if (!(p[0] & 16)) D->answer = 1;                         /* (it hasn't met us yet) */
    return 1;
  }
  if (p[0] >> 6 != PK_DATA) return 0;
  if (!D->peer) { D->answer = 1; if (P->C.polled && D->role == DL_AIR) P->polls = 1; return 0; }   /* (it knows us, we don't know it: hello) */
  uint32_t s16 = get16(p + 1), seq = P->rx_any ? P->rx_top + (uint32_t)(int32_t)(int16_t)(uint16_t)(s16 - P->rx_top) : s16;
  if (!sealed(D, P, D->peer, D->me, seq, p, n)) { P->n_bad++; return 0; }
  if (!P->rx_any) { P->rx_any = 1; P->rx_top = seq; P->rx_bits = 1; P->q_top = seq - 1; P->q_got = 0; P->t_q = t; }
  else if (seq > P->rx_top) { uint32_t d = seq - P->rx_top; P->rx_bits = d < 64 ? P->rx_bits << d | 1 : 1; P->rx_top = seq; }
  else { uint32_t d = P->rx_top - seq; if (d >= 64 || P->rx_bits >> d & 1) return 0; P->rx_bits |= 1ULL << d; }   /* (had it: a replay) */
  P->q_got++; P->n_rx++; P->t_rx = D->t_peer = t; if (P->C.polled && D->role == DL_AIR) P->polls = 1; else P->polls = 0;
  for (int i = 3; i < n;) {
    int type = p[i] & 15;
    if (type == CH_ACK) { if (i + 9 > n) break; acked(D, p + i + 1, t); i += 9; continue; }
    if (type == CH_BEAT) { if (i + 3 > n) break; if (p[i] & 16) beat(D, p[i + 1], t); D->want = p[i + 2] < DL_KINDS ? p[i + 2] : -1; i += 3; continue; }
    if (type < 1 || type >= DL_TYPES || i + 5 > n) break;
    int last = p[i] >> 4 & 1, rest = p[i] >> 5 & 1; uint16_t id = (uint16_t)get16(p + i + 1); int at = (int)get16(p + i + 3), len; i += 5;
    if (rest) len = n - i; else { if (i + 1 > n) break; len = p[i++]; if (len & 128) { if (i + 1 > n) break; len = (len & 127) | p[i++] << 7; } }
    if (len < 1 || i + len > n) break;
    if (!P->rx_owed++) P->t_owed = t;
    piece(D, type, id, at, last, p + i, len, t); i += len;
  }
  return 1;
}

/* ── packets out ── */
static int put_ack(dlink *D, dl_path *on, uint8_t *p, int room, double t) {   /* what came, of every path that has something to say */
  int k = 0;
  for (int i = 0; i < D->n_order; i++) {
    dl_path *Q = &D->P[D->order[i]]; if (!Q->rx_any || !Q->C.rx || (Q != on && !Q->rx_owed && Q->C.tx) || k + 9 > room) continue;
    p[k] = CH_ACK; p[k + 1] = (uint8_t)D->order[i]; p[k + 2] = t - Q->t_rx > silent_after(Q) ? 0 : Q->lq < 0 ? 255 : (uint8_t)Q->lq; put16(p + k + 3, Q->rx_top); put32(p + k + 5, (uint32_t)(Q->rx_bits >> 1));
    k += 9; Q->rx_owed = 0;
  }
  return k;
}
static int hello(dlink *D, int kind, double t) {
  dl_path *P = &D->P[kind]; uint8_t p[32]; const int met = D->peer && D->peer == (D->cand ? D->cand : D->peer);
  p[0] = (uint8_t)(PK_HELLO << 6 | met << 4 | D->role << 3 | kind); put32(p + 1, D->me); put32(p + 5, D->cand ? D->cand : D->peer);
  int n = seal(D, P, 0, 0, 0, p, 9); if (!P->C.send(P->C.ctx, p, n)) return 0;
  P->t_tx = t; P->tokens -= n; return 1;
}
/* A packet for this path: the chunks due, the most important first. −1: nothing to say. */
static int packet(dlink *D, int kind, int use, int due, double t) {
  dl_path *P = &D->P[kind]; uint8_t p[DL_MTU]; const int end = P->C.mtu - tag_len(P); int n = 3, data = 0;
  dl_sent *s = &P->S[(P->tx_seq + 1) % DL_SENT]; if (s->live) sent_lost(D, P, s);   /* (the ring's round: 64 packets on, no word) */
  s->n = 0;
  if (D->role == DL_GROUND && (due || kind == use)) { p[n] = (uint8_t)(CH_BEAT | (t < D->alive_until ? 16 : 0)); p[n + 1] = D->beat_sid; p[n + 2] = (uint8_t)(use < 0 ? 255 : use); n += 3; }
  if (due) n += put_ack(D, P, p + n, end - n, t);
  while (s->n < DL_REFS && n + 6 + G <= end) {
    dl_msg *m = 0;                                              /* of the first place that has something to send here, the oldest; of things, the one that waits longest */
    for (int i = 0; i < D->top; i++) {
      dl_msg *x = &D->M[i]; if (!x->live || !x->todo || (x->pin < 0 ? use : x->pin) != kind || (m && x->place > m->place)) continue;
      if (m && x->place == m->place && ((x->place == DL_FRESH || x->place == DL_PICTURE || x->place == DL_AT_STATE) && x->since != m->since ? x->since > m->since : (int16_t)(x->id - m->id) > 0)) continue;
      if (x->next && thing(D, x->what, 0)->n[0]) continue;      /* (the one before it hasn't come yet) */
      m = x;
    }
    if (!m) break;
    if (m->next) begin(D, m, use, t);
    const int all = (m->n + G - 1) / G; int at = 0; while (!bit(m->need, at)) at++;
    int room = end - n - 5, len = 0; while (at + len < all && bit(m->need, at + len) && (len + 1) * G <= room) len++;
    int bytes = len * G, rest = 1, last = at + len == all;
    if (last) bytes = m->n - at * G;
    if (bytes + 6 + G + 2 <= room) { rest = 0; }                /* (something more may follow) */
    else if (bytes > room) { len--; bytes = len * G; last = 0; }
    if (len < 1) break;
    p[n] = (uint8_t)(m->type | last << 4 | rest << 5); put16(p + n + 1, m->id); put16(p + n + 3, (uint32_t)at); n += 5;
    if (!rest) { if (bytes < 128) p[n++] = (uint8_t)bytes; else { p[n++] = (uint8_t)(bytes & 127) | 128; p[n++] = (uint8_t)(bytes >> 7); } }
    memcpy(p + n, m->b + at * G, (size_t)bytes); n += bytes; data = 1;
    s->r[s->n].slot = (int16_t)(m - D->M); s->r[s->n].gen = m->gen; s->r[s->n].at = (uint16_t)at; s->r[s->n].len = (uint16_t)len; s->n++; m->t_gone = t;
    for (int g = at; g < at + len; g++) unwant(m, g);
    if (rest) goto full;
  }
full:
  if (n == 3 || (!data && !due)) return -1;
  const uint32_t seq = P->tx_seq + 1; p[0] = (uint8_t)(PK_DATA << 6 | D->role << 3 | kind); put16(p + 1, seq);
  n = seal(D, P, D->me, D->peer, seq, p, n);
  s->seq = seq; s->t = t; s->live = 1;
  if (!P->C.send(P->C.ctx, p, n)) { P->n_lost--; float k = P->slack; sent_lost(D, P, s); P->slack = k; P->busy_until = t + 0.002; return 0; }
  P->tx_seq = seq; P->t_tx = t; P->tokens -= n; P->n_tx++; P->polls = P->C.polled && D->role == DL_GROUND ? 1 : 0;
  return n;
}
void dl_poll(dlink *D, double t) {
  if (D->peer && t - D->t_peer > 10) { D->peer = 0; D->cand = 0; }
  for (int i = 0; i < D->n_order; i++) {
    dl_path *P = &D->P[D->order[i]];
    if (P->rx_any && t - P->t_q >= 0.5 && P->rx_top - P->q_top >= 5) {   /* how much of theirs comes */
      float q = 100.f * (float)P->q_got / (float)(P->rx_top - P->q_top); if (q > 100) q = 100;
      if (D->order[i] != DL_ELRS) P->lq = P->lq < 0 ? q : 0.5f * (P->lq + q);
      P->q_top = P->rx_top; P->q_got = 0; P->t_q = t;
    }
    const int f = fine(D, D->order[i], t);
    if (f && !P->fine) P->t_fine = t;
    if (!f && P->fine) for (int k = 0; k < DL_SENT; k++) if (P->S[k].live) sent_lost(D, P, &P->S[k]);   /* (what it had goes by another) */
    P->fine = f; P->up = f && (P->up || t - P->t_fine >= UP_AGAIN || dl_use(D, t) < 0);   /* (one that comes and goes isn't used at once, unless it's the only one) */
    double rto = fmax(2.5 * P->quick, 1.5 * P->rtt) + 0.05, least = P->C.slow || !P->quick ? 0.25 : 0.06; if (P->C.slow) least += 3.0 * P->C.mtu / P->C.rate;
    if (rto < least) rto = least;
    for (int k = 0; k < DL_SENT; k++) if (P->S[k].live && t - P->S[k].t > rto) sent_lost(D, P, &P->S[k]);
  }
  const int use = dl_use(D, t);
  for (int i = 0; i < D->top; i++) if (D->M[i].live && t - D->M[i].t > D->M[i].life) {   /* too old to matter */
    if (D->M[i].stream >= 0 && D->M[i].sid == D->Tx[D->M[i].stream].sid) D->Tx[D->M[i].stream].going = 0;
    msg_free(D, &D->M[i]);
  }
  for (int i = 0; i < D->top; i++) {                        /* the knobs don't wait for a gap in the numbers to say they were lost */
    dl_msg *m = &D->M[i]; const int on = m->pin < 0 ? use : m->pin; if (!m->live || m->type != DL_KNOBS || m->todo || on < 0) continue;
    if (t - m->t_gone > 1.3 * D->P[on].quick + (D->P[on].C.slow ? 0.1 : 0.03)) for (int g = 0; g < (m->n + G - 1) / G; g++) if (!bit(m->have, g)) want(m, g);
  }
  if (use >= 0) for (int i = 0; i < DL_STREAMS; i++) {
    dl_stream *S = &D->Tx[i]; if (S->key < 0 || !S->wait_n) continue;
    int busy = 0;                                            /* (the one before still has pieces that haven't gone once) */
    for (int k = 0; k < D->top; k++) if (D->M[k].live && D->M[k].stream == i && D->M[k].pin < 0 && D->M[k].todo) busy = 1;
    if (!busy) state_go(D, S, S->key ? DL_STATE : DL_KNOBS, t);
  }
  const int known = D->peer && t - D->t_peer < GONE, greet = t - D->t_hello >= (D->answer ? 0.05 : known ? 1e9 : 0.25);
  for (int i = 0; i < D->n_order; i++) {
    const int kind = D->order[i]; dl_path *P = &D->P[kind]; if (!P->C.tx || !P->C.mtu || t < P->busy_until) continue;
    double rate = P->C.rate * P->slack, most = rate * 0.03; if (most < 1.1 * P->C.mtu) most = 1.1 * P->C.mtu;
    P->tokens += (t - P->t_tok) * rate; P->t_tok = t; if (P->tokens > most) P->tokens = most;
    if (P->C.polled) {                                       /* one at a time: the air on its turn, the ground when the answer came (or won't) */
      double wait = 2.2 * P->C.mtu / P->C.rate + 0.04;
      if (D->role == DL_AIR ? !P->polls : P->polls && t - P->t_tx < wait) continue;
    }
    if (greet && (P->tokens > 0 || t - P->t_tx > 1) && hello(D, kind, t)) { D->t_hello = t; D->answer = 0; if (P->C.polled && D->role == DL_AIR) P->polls = 0; }
    if (!known) continue;
    for (int k = 0; k < 16; k++) {
      const double late = P->C.slow ? 0.1 : 0.01; int owed = 0;
      for (int j = 0; j < D->n_order; j++) { dl_path *Q = &D->P[D->order[j]]; if (Q->rx_owed && (Q == P || kind == use) && (t - Q->t_owed > late || Q->rx_owed >= 8)) owed = 1; }
      int due = t - P->t_tx >= P->C.keep || owed || P->C.polled;
      if (P->tokens <= 0) break;
      int r = packet(D, kind, use, due, t); if (r <= 0) break;
      if (P->C.polled) break;
    }
  }
}
