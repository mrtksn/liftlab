/* Motors on a bus, their drivers in code: see mot_core.h. */
#include "mot_core.h"
#include <string.h>

static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static void say(char *o, int n, const char *a, const char *b) {   /* a then b (no C library printf: portable) */
  int k = 0;
  for (; a && *a && k < n - 1; a++) o[k++] = *a;
  for (; b && *b && k < n - 1; b++) o[k++] = *b;
  if (n > 0) o[k] = 0;
}
#define HEAD 12        /* [image bytes][motors][numbers] */
#define ONE 24         /* a motor before its settings */

uint32_t mot_bytes(const uint8_t *b, uint32_t n, char *why, int whyn) {
  if (n < HEAD + 32) { say(why, whyn, "motors: not a set of drivers", 0); return 0; }
  const uint32_t img = get32(b), motors = get32(b + 4), nums = get32(b + 8);
  if (img < 32 || img > n - HEAD || img % 4) { say(why, whyn, "motors: not a set of drivers", 0); return 0; }
  const uint32_t arena = get32(b + HEAD + 8);   /* (the image's own word for it: rn_load checks the image) */
  if (motors < 1 || motors > MOT_N) { say(why, whyn, "motors: more on the buses than this board drives", 0); return 0; }
  if (img > MOT_IMG_MAX || arena > MOT_ARENA_MAX || nums > MOT_MEM_MAX) { say(why, whyn, "motors: their drivers are too big for this board", 0); return 0; }
  return (uint32_t)((sizeof(mot_set) + 7) & ~(size_t)7) + 4 * (arena + nums) + img;
}
static int state_size(const rn_fn *f) { int n = 0; for (int k = 0; k < f->n_state; k++) n += 1 + f->state[k].size; return n; }

mot_set *mot_load(void *mem, uint32_t bytes, const uint8_t *b, uint32_t n, char *why, int whyn) {
  const uint32_t need = mot_bytes(b, n, why, whyn); if (!need) return 0;
  if (bytes < need) { say(why, whyn, "motors: no memory for their drivers", 0); return 0; }
  const uint32_t len = get32(b), motors = get32(b + 4), nums = get32(b + 8), arena = get32(b + HEAD + 8);
  mot_set *M = mem; memset(M, 0, sizeof *M); M->P.fn = M->fns; M->P.fn_cap = MOT_FN_MAX;
  float *A = (float *)(void *)((uint8_t *)mem + ((sizeof(mot_set) + 7) & ~(size_t)7)), *at = A + arena, *const end = at + nums;
  uint8_t *img = (uint8_t *)(void *)end; memcpy(img, b + HEAD, len);
  int e = rn_load(&M->P, img, len, A, arena, 0, 0);
  if (e) { say(why, whyn, "motors: ", rn_error_text(e)); return 0; }
  for (int i = 0; i < M->P.n_fn; i++) {
    const rn_fn *f = &M->P.fn[i];
    if (f->n_args != 4 || f->arg_addr[0] >= 0 || f->arg_size[1] != 2 || f->arg_size[3] != 1 || f->ret_size < 2 || f->ret_size > MOT_OUT_MAX) { say(why, whyn, "motors: not driver(st, u, params, dt) → what it says: ", f->name); return 0; }
  }
  float worst = 0; e = rn_selftest(&M->P, img, len, 1e-2f, &worst);
  if (e) { say(why, whyn, "motors: ", rn_error_text(e)); return 0; }
  uint32_t p = HEAD + len; uint32_t taken = 0;
  for (uint32_t i = 0; i < motors; i++) {
    mot_one *m = &M->m[i];
    if (p + ONE > n) { say(why, whyn, "motors: a part of them is missing", 0); return 0; }
    m->drive = b[p]; m->bus = b[p + 1]; m->fi = b[p + 2]; m->n_par = b[p + 3]; m->period_us = get32(b + p + 4); memcpy(m->name, b + p + 8, MOT_NAME); m->name[MOT_NAME - 1] = 0;
    p += ONE;
    if (m->drive >= 32 || taken & (1u << m->drive) || (m->bus != MOT_SERIAL && m->bus != MOT_CAN) || m->fi >= M->P.n_fn || m->n_par != M->P.fn[m->fi].arg_size[2] || m->period_us < 100 || p + 4u * m->n_par > n) { say(why, whyn, "motors: settings this board can't read: ", m->name); return 0; }
    taken |= 1u << m->drive;
    const int st = state_size(&M->P.fn[m->fi]); if (end - at < (int)m->n_par + st) { say(why, whyn, "motors: settings this board can't read: ", m->name); return 0; }
    m->par = at; memcpy(at, b + p, 4u * m->n_par); at += m->n_par; p += 4u * m->n_par;
    m->st = at; memset(at, 0, 4u * (uint32_t)st); at += st;
    m->due_us = 0; m->last_us = -1;
  }
  if (p != n) { say(why, whyn, "motors: not a set of drivers", 0); return 0; }
  M->n = (int)motors; M->len = n;
  return M;
}

int mot_size(const mot_set *M, int i) { return M->P.fn[M->m[i].fi].ret_size; }
int mot_next(const mot_set *M, int64_t now_us, int64_t *wait) {
  int best = -1;
  for (int i = 0; i < M->n; i++) if (best < 0 || M->m[i].due_us < M->m[best].due_us) best = i;
  const int64_t in = best < 0 ? 1000000 : M->m[best].due_us - now_us - MOT_EARLY_US;
  *wait = in > 0 ? in : 0;
  return in > 0 ? -1 : best;
}
/* A formula's memory in the arena, to and from a motor's own copy */
static void swap_state(const rn_prog *P, const rn_fn *f, float *own, int in) {
  for (int k = 0; k < f->n_state; k++) {
    const rn_field *F = &f->state[k]; float *A = P->arena;
    if (in) A[F->flag] = *own; else *own = A[F->flag];
    own++;
    if (F->size > 0) { if (in) memcpy(A + F->addr, own, (size_t)F->size * 4); else memcpy(own, A + F->addr, (size_t)F->size * 4); own += F->size; }
  }
}
int mot_run(mot_set *M, int i, int64_t now_us, float u, float *out, const char **why) {
  mot_one *m = &M->m[i]; const rn_fn *f = &M->P.fn[m->fi]; float *A = M->P.arena; const int go = u - u == 0;
  *why = 0;
  swap_state(&M->P, f, m->st, 1);
  A[f->arg_addr[1]] = go ? 1.0f : 0; A[f->arg_addr[1] + 1] = go ? u : 0;
  memcpy(A + f->arg_addr[2], m->par, 4u * m->n_par);
  A[f->arg_addr[3]] = m->last_us < 0 ? (float)(m->period_us * 1e-6) : (float)((double)(now_us - m->last_us) * 1e-6);
  m->last_us = now_us;
  M->P.serial = m->bus == MOT_SERIAL ? M->serial : 0; M->P.can = m->bus == MOT_CAN ? M->can : 0; M->P.wire_ctx = M->ctx; M->P.dbg = 0;
  const int e = rn_run(&M->P, m->fi);
  M->P.serial = 0; M->P.can = 0; M->turns++;
  const float *r = A + f->ret_addr; int ok = !e && r[0] != 0;
  for (int j = 1; ok && j < f->ret_size; j++) ok = r[j] - r[j] == 0;
  for (int j = 0; j < f->ret_size; j++) out[j] = ok ? (j ? r[j] : 1.0f) : 0;
  if (e) {                                             /* a trap: it starts again, as if it had never run */
    M->traps++; if (!m->said) { m->said = 1; *why = rn_error_text(e); }
    memset(m->st, 0, 4u * (uint32_t)state_size(f)); m->last_us = -1;
  } else swap_state(&M->P, f, m->st, 0);
  if (ok) m->silent = 0; else { M->unanswered++; if (m->silent < 0xFFFF) m->silent++; }
  const int64_t every = m->silent >= MOT_SILENT_N && m->period_us < MOT_SILENT_US ? MOT_SILENT_US : m->period_us;
  m->due_us = m->due_us + every > now_us ? m->due_us + every : now_us;
  return e ? -1 : ok;
}

int mot_news(mot_set *M, char *out, int n) {
  for (int quiet = 1; quiet >= 0; quiet--) {
    int k = 0, more = 0; char num[4] = { 0 }; if (n > 0) out[0] = 0;
    #define ADD(t) do { for (const char *p_ = (t); *p_ && k < n - 1; p_++) out[k++] = *p_; if (n > 0) out[k] = 0; } while (0)
    for (int i = 0; i < M->n; i++) {
      mot_one *m = &M->m[i]; const int now = m->silent >= MOT_SILENT_N; if (now != quiet || m->told == quiet) continue;
      m->told = (uint8_t)quiet;
      if (more || k + (int)strlen(m->name) + 24 > n) { more++; continue; }   /* (room for "and 11 more answer again") */
      ADD(k ? ", " : quiet ? "no answer from " : ""); ADD(m->name);
    }
    if (!k && !more) continue;
    if (more) { if (more > 9) { num[0] = '1'; num[1] = (char)('0' + more - 10); } else num[0] = (char)('0' + more); ADD(k ? " and " : ""); ADD(num); ADD(" more"); }
    if (!quiet) ADD(" answer again");
    #undef ADD
    return 1;
  }
  return 0;
}

void enc_track(enc_state *E, int moved, float dt) {
  if (!(dt > 0)) return;
  E->count += moved; E->at += E->v * dt - (float)moved;
  float w = 2 * 3.14159265f * 25 * dt; if (w > 0.5f) w = 0.5f;
  const float off = E->at < 0 ? E->at : E->at > 1 ? E->at - 1 : 0;
  E->at -= 2 * w * off; E->v -= w * w * off / dt;
}
int enc_moved(int now, int last, int limit) {
  const int d = now - last; return d > limit / 2 ? d - limit : d < -(limit / 2) ? d + limit : d;
}
