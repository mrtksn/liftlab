#include "jobs_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define MAGIC 0x31424A4Cu               /* "LJB1" */
static uint32_t ms_of(double t) { return (uint32_t)(unsigned long long)(t * 1000); }

void jobs_init(jobs_node *N, int role, void (*send)(void *, const uint8_t *, int), void *ctx) {
  memset(N, 0, sizeof *N); N->role = role; N->send = send; N->ctx = ctx; N->said_none = 1;
}
static void runs_free(jobs_run *R, int n) { for (int i = 0; R && i < n; i++) { free(R[i].arena); free(R[i].code); } free(R); }

/* ── the blob (js/job-link.js jobBlob): what this computer is to run ── */
typedef struct { const uint8_t *b; uint32_t n, at; int bad; } rd;
static const uint8_t *take(rd *D, uint32_t n) { static const uint8_t none[256]; if (D->bad || n > D->n - D->at) { D->bad = 1; return n <= sizeof none ? none : NULL; } const uint8_t *p = D->b + D->at; D->at += n; return p; }
static float num(rd *D) { const float v = jw_f32(take(D, 4)); if (!isfinite(v)) D->bad = 1; return v; }
static void name_of(rd *D, char *to) { memcpy(to, take(D, JOBS_NAME), JOBS_NAME); to[JOBS_NAME] = 0; for (char *c = to; *c; c++) if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') || *c == '_' || *c == '$' || *c == '-' || *c == '.')) D->bad = 1; }
#define NO(...) do { snprintf(why, (size_t)wn, __VA_ARGS__); goto no; } while (0)

int jobs_load(jobs_node *N, const uint8_t *b, uint32_t n, double t, char *why, int wn) {
  if (n < 28 || n > JOBS_BLOB || jw_u32(b) != MAGIC) { snprintf(why, (size_t)wn, "these aren't jobs this program reads: bring its software up to date"); return -1; }
  if (rn_crc32(b, n - 4) != jw_u32(b + n - 4)) { snprintf(why, (size_t)wn, "it came damaged"); return -1; }
  uint8_t *keep = malloc(n); jobs_run *R = NULL; int n_run = 0; if (!keep) { snprintf(why, (size_t)wn, "no memory for it"); return -1; }
  memcpy(keep, b, n); rd D = { keep, n - 4, 4, 0 };
  const uint32_t id = jw_u32(take(&D, 4)), prog = jw_u32(take(&D, 4)), piprog = jw_u32(take(&D, 4)); const uint8_t *h = take(&D, 8);
  const int role = h[0], runs = h[1], n_set = h[2], n_want = h[3], n_start = h[4]; const uint8_t list = h[5];
  jobs_set S[JOBS_SETS]; jobs_want W[JOBS_WANTS]; char start[JOBS_STARTS][JOBS_NAME + 1];
  if (role != N->role) NO("it is for the other computer");
  if (runs > JOBS_MAX || n_set > JOBS_SETS || n_want > JOBS_WANTS || n_start > JOBS_STARTS) NO("more than there is room for");
  if (!(R = calloc((size_t)(runs ? runs : 1), sizeof *R))) NO("no memory for it");
  for (; n_run < runs; ) {
    jobs_run *r = R + n_run++; const uint8_t *q = take(&D, 8);
    r->slot = q[0]; r->stand_in = q[1] != 0; r->program = q[2] != 0; r->n_param = q[3]; r->n_give = q[4]; r->n_group = q[5]; r->n_in = jw_u16(q + 6); r->hz = num(&D);
    name_of(&D, r->name); name_of(&D, r->exe);
    if (D.bad || r->slot >= JOBS_MAX || r->n_param > JOBS_PARAMS || r->n_give > JOBS_GIVES || r->n_group > JOBS_TAKES || r->n_in < 1 || r->n_in > (int)(sizeof r->in / 4) || !(r->hz > 0 && r->hz <= 100)) NO("a job isn't one this program reads");
    r->param_at = D.at; for (int i = 0; i < r->n_param; i++) r->param[i] = num(&D);
    for (int i = 0; i < r->n_param; i++) { r->lo[i] = num(&D); r->hi[i] = num(&D); }
    int fields = 0;
    for (int g = 0; g < r->n_group; g++) {
      const uint8_t *p = take(&D, 8); r->g[g].own = p[0] != 0; r->g[g].src = p[1]; r->g[g].n = p[2]; r->g[g].flag = jw_u16(p + 4); r->g[g].age = jw_u16(p + 6); r->g[g].fresh = num(&D);
      if (D.bad || r->g[g].src >= (r->g[g].own ? JOBS_MAX : JOBS_BLOCK_OWN) || (fields += r->g[g].n) > JOBS_TAKES || r->g[g].flag >= r->n_in || r->g[g].age >= r->n_in) NO("%s: what it takes isn't there", r->name);
      for (int f = 0; f < r->g[g].n; f++) {
        const uint8_t *e = take(&D, 4); r->g[g].f[f].dst = jw_u16(e); r->g[g].f[f].at = e[2]; r->g[g].f[f].n = e[3];
        if (e[2] + e[3] > JOBS_ROW || jw_u16(e) + e[3] > r->n_in) NO("%s: what it takes isn't there", r->name);
      }
    }
    const uint32_t img = jw_u32(take(&D, 4)); if (D.bad || img > D.n - D.at) NO("a part of it is missing");
    const uint8_t *im = keep + D.at; D.at += img; D.at = (D.at + 3) & ~3u;
    const uint32_t wl = jw_u32(take(&D, 4)); if (D.bad || wl > D.n - D.at) NO("a part of it is missing");
    r->words = (const char *)keep + D.at; int words = 0; for (uint32_t i = 0; i < wl; i++) words += !r->words[i]; D.at += wl; D.at = (D.at + 3) & ~3u;
    r->t0 = t; r->t = -1e9; r->asked = -1e9;
    if (r->program) { if (words != r->n_group + fields + r->n_param + r->n_give) NO("%s: its names are missing", r->name); continue; }
    const uint32_t code = img < JOBS_CODE ? img : JOBS_CODE;
    if (!(r->arena = calloc(JOBS_ARENA, 4)) || !(r->code = malloc((size_t)(code ? code : 1) * 4))) NO("no memory for it");
    r->P.fn = &r->fn; r->P.fn_cap = 1;
    const int e = rn_load(&r->P, im, img, r->arena, JOBS_ARENA, r->code, code); if (e) NO("%s: %s", r->name, rn_error_text(e));
    const rn_fn *F = r->P.fn; r->fi = 0;
    if (r->P.n_fn < 1 || F->n_args != 4 || F->arg_addr[0] != -1 || F->arg_size[1] != r->n_in || F->arg_size[2] != r->n_param || F->arg_size[3] != 1 || F->ret_size != r->n_give) NO("%s: its code isn't a job's", r->name);
  }
  for (int i = 0; i < n_set; i++) { const uint8_t *q = take(&D, 4); S[i].knob = q[0]; S[i].slot = q[1]; S[i].at = q[2]; S[i].stick = q[3]; S[i].lo = num(&D); S[i].hi = num(&D); S[i].rest = num(&D); S[i].fresh = num(&D); if (S[i].knob >= JOBS_ROW || S[i].slot >= JOBS_MAX || S[i].at >= JOBS_GIVES) NO("a control it sets isn't there"); }
  for (int i = 0; i < n_want; i++) { const uint8_t *q = take(&D, 12); W[i].from = q[0]; W[i].block = q[1]; W[i].ms = jw_u16(q + 2); memcpy(W[i].at, q + 4, 8); if (W[i].from >= JOBS_ENDS || W[i].block >= JOBS_BLOCKS) NO("what it takes isn't there"); }
  for (int i = 0; i < n_start; i++) name_of(&D, start[i]);
  if (D.bad || D.at != D.n) NO("a part of it is missing");
  runs_free(N->R, N->n_run); free(N->blob);
  N->R = R; N->n_run = n_run; N->blob = keep; N->blob_n = n; N->id = id; N->prog = prog; N->piprog = piprog; N->list = list; N->loaded = 1; N->gen++;
  memcpy(N->S, S, sizeof S); N->n_set = n_set; memcpy(N->W, W, sizeof W); N->n_want = n_want; memcpy(N->start, start, sizeof start); N->n_start = n_start;
  memset(N->B, 0, sizeof N->B); memset(N->use, 0, sizeof N->use); memset(N->asked_t, 0, sizeof N->asked_t); N->log_n = 0; N->sets_now = 0; N->set_t = 0;
  snprintf(why, (size_t)wn, "%d job%s here", n_run, n_run == 1 ? "" : "s"); return 0;
no:
  runs_free(R, n_run); free(keep); return -1;
}
void jobs_forget(jobs_node *N) {
  runs_free(N->R, N->n_run); free(N->blob); N->R = NULL; N->blob = NULL; N->blob_n = 0; N->n_run = N->n_set = N->n_want = N->n_start = 0; N->loaded = 0; N->id = 0; N->gen++; N->sets_now = 0; N->said_none = 0; N->set_t = 0;
  memset(N->B, 0, sizeof N->B);
}
const uint8_t *jobs_kept(jobs_node *N, uint32_t *n) {
  if (!N->loaded) return NULL;
  for (int i = 0; i < N->n_run; i++) memcpy(N->blob + N->R[i].param_at, N->R[i].param, (size_t)N->R[i].n_param * 4);
  const uint32_t c = rn_crc32(N->blob, N->blob_n - 4); memcpy(N->blob + N->blob_n - 4, &c, 4); *n = N->blob_n; return N->blob;
}
static uint32_t params_hash(const jobs_node *N) {   /* (js/job-link.js jobParamsHash) */
  uint32_t h = 0x811c9dc5u; for (int i = 0; i < N->n_run; i++) for (int k = 0; k < N->R[i].n_param; k++) { uint8_t b[4]; memcpy(b, &N->R[i].param[k], 4); for (int j = 0; j < 4; j++) h = (h ^ b[j]) * 16777619u; } return h;
}

/* ── a job's turn ── */
static int fresh_now(const jobs_node *N, int block, double t, double fresh) { return N->B[block].n && t - N->B[block].t <= fresh; }
/* Whose values of this job count now, the first one's or its stand-in's: their block, or -1 */
static int pick(jobs_node *N, int slot, double t, double fresh) {
  const int first = JOBS_BLOCK_OWN + 2 * slot, a = fresh_now(N, first, t, fresh), b = fresh_now(N, first + 1, t, fresh);
  int *on = &N->use[slot].on; double *back = &N->use[slot].back;
  if (*on && a) { if (*back <= 0) *back = t; if (t - *back >= JOBS_BACK) { *on = 0; *back = 0; } } else *back = 0;
  if (!*on && !a && b) *on = 1;
  if (*on && !b && a) *on = 0;
  return *on ? (b ? first + 1 : -1) : a ? first : -1;
}
static void fill(jobs_node *N, jobs_run *r, double t) {
  memset(r->in, 0, (size_t)r->n_in * 4); r->in[0] = (float)(t - r->t0);
  for (int g = 0; g < r->n_group; g++) {
    const int block = r->g[g].own ? pick(N, r->g[g].src, t, r->g[g].fresh) : fresh_now(N, r->g[g].src, t, r->g[g].fresh) ? r->g[g].src : -1; if (block < 0) continue;
    const jobs_row *B = &N->B[block]; const double age = t - B->t; r->in[r->g[g].flag] = 1; r->in[r->g[g].age] = (float)(age > 0 ? age : 0);
    for (int f = 0; f < r->g[g].n; f++) for (int i = 0; i < r->g[g].f[f].n; i++) { const int k = r->g[g].f[f].at + i; const float v = k < B->n ? B->v[k] : 0; r->in[r->g[g].f[f].dst + i] = isfinite(v) ? v : 0; }
  }
}
typedef struct { jobs_node *N; jobs_run *r; double t; } logs;
static void on_log(void *ctx, const rn_prog *P, int kind, int32_t site, int32_t tbl, int32_t n, int32_t steps) {
  (void)steps; if (kind != 0) return;
  logs *L = ctx; jobs_node *N = L->N; jobs_run *r = L->r; int32_t nf = 0, a, m;
  int k = 0; while (k < 8 && r->said[k] > 0 && r->site[k] != site) k++;     /* at most 20 a second of each line */
  if (k < 8) { if (r->said[k] > 0 && L->t - r->said[k] < 0.05) return; r->site[k] = site; r->said[k] = L->t; }
  for (int32_t i = 0; i < n / 2; i++) if (rn_dbg_pair(P, tbl, i, &a, &m)) nf += m;
  if (N->log_n + 12 + nf * 4 > (int)sizeof N->log) return;
  uint8_t *o = N->log + N->log_n; const uint16_t s16 = (uint16_t)site, n16 = (uint16_t)nf; memset(o, 0, 12); memcpy(o, &r->n, 4); o[4] = r->slot; memcpy(o + 6, &s16, 2); memcpy(o + 8, &n16, 2); o += 12;
  for (int32_t i = 0; i < n / 2; i++) if (rn_dbg_pair(P, tbl, i, &a, &m)) { memcpy(o, P->arena + a, (size_t)m * 4); o += m * 4; }
  if (!N->log_n) N->log_t = L->t;
  N->log_n += 12 + nf * 4;
}
static void stopped(jobs_run *r, const char *why) { r->state = JOB_STOPPED; snprintf(r->why, sizeof r->why, "%s", why); }
void jobs_gave(jobs_node *N, int run, const float *gives, const char *why, double t) {
  if (run < 0 || run >= N->n_run) return;
  jobs_run *r = N->R + run; if (!gives) { stopped(r, why); return; }
  for (int i = 0; i < r->n_give; i++) if (!isfinite(gives[i])) { stopped(r, "it gave a value that isn't a number"); return; }
  if (r->program && r->asked > 0) r->us = (float)((t - r->asked) * 1e6);
  r->state = JOB_RUNS; r->why[0] = 0; r->n++; r->t = t; memcpy(r->give, gives, (size_t)r->n_give * 4);
  jobs_row *B = &N->B[JOBS_BLOCK_OWN + 2 * r->slot + r->stand_in]; memcpy(B->v, gives, (size_t)r->n_give * 4); B->n = r->n_give; B->t = t;
}
static void turn(jobs_node *N, int i, double t) {
  jobs_run *r = N->R + i; const float dt = 1 / r->hz;
  fill(N, r, t);
  if (r->program) { if (N->ask && N->ask(N->ctx, i, t)) r->asked = t; return; }
  const rn_fn *F = &r->P.fn[r->fi]; logs L = { N, r, t };
  memcpy(r->arena + F->arg_addr[1], r->in, (size_t)r->n_in * 4); if (r->n_param) memcpy(r->arena + F->arg_addr[2], r->param, (size_t)r->n_param * 4); r->arena[F->arg_addr[3]] = dt;
  r->P.dbg = on_log; r->P.dbg_ctx = &L; const double c0 = N->clock ? N->clock() : 0;
  const int e = rn_run(&r->P, r->fi); if (N->clock) r->us = 0.9f * r->us + 0.1f * (float)((N->clock() - c0) * 1e6);
  if (e) { stopped(r, rn_error_text(e)); return; }
  float g[JOBS_GIVES]; memcpy(g, r->arena + F->ret_addr, (size_t)r->n_give * 4); jobs_gave(N, i, g, NULL, t);
}

/* ── the controls ── */
static void sets(jobs_node *N, double t) {
  uint8_t b[JOBS_DGRAM]; int n = 0, at = jw_head(b, JOBS_DRONE, 'K', N->role); uint64_t have = 0;
  memcpy(b + 4, &N->prog, 4); memcpy(b + 8, &N->piprog, 4); at = 16;
  for (int i = 0; i < N->n_set; i++) {
    const jobs_set *s = N->S + i; const int from = have >> s->knob & 1u ? -1 : pick(N, s->slot, t, s->fresh); if (from < 0 || s->at >= N->B[from].n) continue;
    float v = N->B[from].v[s->at]; if (!isfinite(v) || v >= JOBS_LEAVE / 10) continue;
    v = v < s->lo ? s->lo : v > s->hi ? s->hi : v; have |= 1ull << s->knob;
    b[at] = s->knob; b[at + 1] = s->stick; b[at + 2] = (uint8_t)(from - JOBS_BLOCK_OWN); b[at + 3] = 0; memcpy(b + at + 4, &v, 4); memcpy(b + at + 8, &s->lo, 4); memcpy(b + at + 12, &s->hi, 4); memcpy(b + at + 16, &s->rest, 4); at += 20;
    N->set_by[n] = b[at - 18]; N->set_k[n] = s->knob; n++;
  }
  b[12] = (uint8_t)n; b[13] = b[14] = b[15] = 0; N->sets_now = n;
  if (at == N->last_n && !memcmp(b, N->last, (size_t)at) && t - N->set_t < (n ? 0.1 : 0.3)) return;
  memcpy(N->last, b, (size_t)at); N->last_n = at; N->set_t = t; N->send(N->ctx, b, at);
}

/* ── what it says of itself, to the page ──
 * 'S': u32 id (0: nothing), u32 of its parameters, u8 runs, u8 controls it sets, u8 programs, u8 why the controls don't count, u16 how late the
 * drone's values come [ms], u16 0, then for each run: u8 slot, u8 bit 7 a stand-in, bits 0–6 its state, u8 values, u8 letters, u32 of its last
 * run's time [µs], u32 how long ago [ms], its values, its letters (and zeros to 4); then for each control: u8 knob, u8 whose (2 × slot, + 1 its
 * stand-in's), u8 it counts, u8 0; for each program of LiftLab's: u8 state, u8 letters, u16 0, its letters (and zeros to 4) */
static int text(uint8_t *b, int at, const char *s, int most) { int n = (int)strlen(s); if (n > most) n = most; if (at + n + 4 > JOBS_DGRAM - 8) n = 0; memcpy(b + at, s, (size_t)n); memset(b + at + n, 0, 4); return n; }
static void status(jobs_node *N, double t) {
  uint8_t b[JOBS_DGRAM + 8]; jw_head(b, JOBS_PAGE, 'S', N->role); const uint32_t p = params_hash(N); memcpy(b + 4, &N->id, 4); memcpy(b + 8, &p, 4);
  const uint16_t late = (uint16_t)(N->late[N->role == JOBS_AIR ? JOBS_GROUND : JOBS_DRONE] * 1000); b[12] = (uint8_t)N->n_run; b[13] = (uint8_t)N->sets_now; b[14] = (uint8_t)N->n_start; b[15] = (uint8_t)N->set_why; memcpy(b + 16, &late, 2); b[18] = b[19] = 0; int at = 20;
  for (int i = 0; i < N->n_run; i++) {
    const jobs_run *r = N->R + i; const int given = r->state == JOB_RUNS ? r->n_give : 0; const uint32_t us = (uint32_t)r->us, ago = r->t > -1e8 ? (uint32_t)((t - r->t) * 1000) : 0xFFFFFFFFu; if (at + 16 + 4 * given > JOBS_DGRAM - 8) { b[12] = (uint8_t)i; break; }
    b[at] = r->slot; b[at + 1] = (uint8_t)(r->state | r->stand_in << 7); b[at + 2] = (uint8_t)given; memcpy(b + at + 4, &us, 4); memcpy(b + at + 8, &ago, 4); memcpy(b + at + 12, r->give, (size_t)given * 4);
    const int n = text(b, at + 12 + 4 * given, r->why, 72); b[at + 3] = (uint8_t)n; at += 12 + 4 * given + ((n + 3) & ~3);
  }
  for (int i = 0; i < N->sets_now; i++) { if (at + 4 > JOBS_DGRAM) { b[13] = (uint8_t)i; break; } b[at] = N->set_k[i]; b[at + 1] = N->set_by[i]; b[at + 2] = N->set_ok[i]; b[at + 3] = 0; at += 4; }
  for (int i = 0; i < N->n_start; i++) {
    char s[80] = { JOB_WAITS }; if (N->start_says) N->start_says(N->ctx, i, s, sizeof s); if (at + 8 > JOBS_DGRAM - 8) { b[14] = (uint8_t)i; break; }
    b[at] = (uint8_t)s[0]; b[at + 2] = b[at + 3] = 0; const int n = text(b, at + 4, s + 1, 72); b[at + 1] = (uint8_t)n; at += 4 + ((n + 3) & ~3);
  }
  N->send(N->ctx, b, at);
}
static void answer(jobs_node *N, uint32_t id, int ok, const char *s) {
  uint8_t b[160]; jw_head(b, JOBS_PAGE, 'A', N->role); memcpy(b + 4, &id, 4); b[8] = (uint8_t)ok; b[9] = b[10] = b[11] = 0; int n = (int)strlen(s); if (n > 140) n = 140; memcpy(b + 12, s, (size_t)n); N->send(N->ctx, b, 12 + n);
}

/* ── what comes ── */
static void piece(jobs_node *N, const uint8_t *d, int n) {
  const uint32_t id = jw_u32(d + 4), total = jw_u32(d + 8), off = jw_u32(d + 12), len = (uint32_t)n - 16; if (!total || total > JOBS_BLOB) return;
  if (id != N->rx_id || total != N->rx_total || !N->rx) { free(N->rx); free(N->rx_got); N->rx = malloc(total); N->rx_got = calloc(JOBS_BLOB / JOBS_PIECE / 8 + 1, 1); N->rx_id = id; N->rx_total = total; if (!N->rx || !N->rx_got) { N->rx_total = 0; return; } }
  if (off % JOBS_PIECE || off >= total || len != (total - off < JOBS_PIECE ? total - off : JOBS_PIECE)) return;
  memcpy(N->rx + off, d + 16, len); N->rx_got[off / JOBS_PIECE / 8] |= (uint8_t)(1u << (off / JOBS_PIECE % 8));
}
static void go(jobs_node *N, const uint8_t *d, double t) {
  const uint32_t id = jw_u32(d + 4), total = jw_u32(d + 8), pieces = (total + JOBS_PIECE - 1) / JOBS_PIECE; if (!total || total > JOBS_BLOB) { answer(N, id, 0, "more than there is room for"); return; }
  if (N->told == id && N->told_n == total && !(N->rx && N->rx_id == id)) { answer(N, id, N->told_ok, N->told_why); return; }   /* (it didn't hear) */
  int all = N->rx && N->rx_id == id && N->rx_total == total; for (uint32_t k = 0; all && k < pieces; k++) all = N->rx_got[k / 8] >> (k % 8) & 1;
  if (!all) {
    uint8_t m[12 + JOBS_BLOB / JOBS_PIECE / 8 + 1] = { 0 }; jw_head(m, JOBS_PAGE, 'M', N->role); memcpy(m + 4, &id, 4); memcpy(m + 8, &total, 4);
    if (N->rx && N->rx_id == id && N->rx_total == total) memcpy(m + 12, N->rx_got, (pieces + 7) / 8);
    N->send(N->ctx, m, 12 + (int)(pieces + 7) / 8); return;
  }
  N->told_ok = !jobs_load(N, N->rx, total, t, N->told_why, sizeof N->told_why); N->told = id; N->told_n = total; if (N->told_ok) { N->keep = 1; N->keep_t = -1e9; }
  free(N->rx); free(N->rx_got); N->rx = N->rx_got = NULL; answer(N, id, N->told_ok, N->told_why);
}
static void values(jobs_node *N, const uint8_t *d, int n, double t) {
  const int from = d[3]; if (!N->loaded || d[10] != N->list || from >= JOBS_ENDS) return;
  const uint32_t trip = ms_of(t) - jw_u32(d + 4) - jw_u16(d + 8);
  if (trip < 20000) { const double e = trip / 2000.0; double *l = &N->late[from]; *l = *l <= 0 || e < *l ? e : *l + (e - *l) * 0.05; }
  for (int at = 12; at + 4 <= n; ) {
    const int block = d[at], m = d[at + 1]; const double seen = t - jw_u16(d + at + 2) / 1000.0 - N->late[from]; at += 4; if (at + 4 * m > n) return;
    const jobs_want *w = NULL; for (int i = 0; i < N->n_want; i++) if (N->W[i].from == from && N->W[i].block == block) w = N->W + i;
    int k = 0, top = 0; if (w) for (int j = 0; j < JOBS_ROW; j++) if (w->at[j >> 5] >> (j & 31) & 1u) { k++; top = j + 1; }
    if (w && k == m && block < JOBS_BLOCKS) {
      jobs_row *B = &N->B[block];
      if (!B->n || seen > B->t) { int i = 0; for (int j = 0; j < top; j++) if (w->at[j >> 5] >> (j & 31) & 1u) B->v[j] = jw_f32(d + at + 4 * i++); B->n = top; B->t = seen; }
    }
    at += 4 * m;
  }
}
void jobs_msg(jobs_node *N, const uint8_t *d, int n, double t) {
  if (n < 8 || d[0] != 'j' || d[1] != N->role || d[3] >= JOBS_ENDS) return;
  switch (d[2]) {
    case 'H': N->status_ms = jw_u32(d + 4) < 100 ? 100 : jw_u32(d + 4); N->status_hold = t + 6; break;
    case 'P': if (n > 16) piece(N, d, n); break;
    case 'G': if (n >= 12) go(N, d, t); break;
    case 'F': if (N->loaded) { jobs_forget(N); N->keep = 1; N->keep_t = -1e9; } N->status_t = 0; break;
    case 'W': jobs_asked(&N->sub[d[3]], d, n, t); break;
    case 'V': if (n >= 16) values(N, d, n, t); break;
    case 'N': for (int i = 0; i < N->n_run; i++) { jobs_run *r = N->R + i; if (r->slot != d[4] || r->n_param != d[5] || n < 8 + 4 * r->n_param) continue;
        for (int k = 0; k < r->n_param; k++) { const float v = jw_f32(d + 8 + 4 * k); if (isfinite(v)) r->param[k] = v < r->lo[k] ? r->lo[k] : v > r->hi[k] ? r->hi[k] : v; }
        if (!N->keep) { N->keep = 1; N->keep_t = t; } } break;
    case 'k': for (int i = 0; i < d[4] && i < JOBS_SETS && 8 + i < n; i++) N->set_ok[i] = d[8 + i]; N->set_why = d[5]; break;
  }
}

static const jobs_row *own_row(void *ctx, int block) { return &((jobs_node *)ctx)->B[block]; }
double jobs_poll(jobs_node *N, double t) {
  if (t - N->hello_t >= 0.5) { uint8_t b[8] = { 0 }; jw_head(b, JOBS_HUB, 'H', N->role); N->hello_t = t; N->send(N->ctx, b, 8); }
  for (int e = 1; e < JOBS_ENDS && N->loaded; e++) if (t - N->asked_t[e] >= 1) {
    uint8_t b[20 + 12 * JOBS_WANTS] = { 0 }; int k = 0; jw_head(b, e, 'W', N->role); const uint32_t now = ms_of(t); memcpy(b + 4, &now, 4); b[8] = N->list;
    for (int i = 0; i < N->n_want; i++) if (N->W[i].from == e) { uint8_t *o = b + 12 + 12 * k++; o[0] = N->W[i].block; memcpy(o + 2, &N->W[i].ms, 2); memcpy(o + 4, N->W[i].at, 8); }
    N->asked_t[e] = t; if (!k) continue;
    b[9] = (uint8_t)k; memcpy(b + 12 + 12 * k, &N->prog, 4); memcpy(b + 16 + 12 * k, &N->piprog, 4); N->send(N->ctx, b, 20 + 12 * k);
  }
  double next = N->loaded ? 0.02 : 0.25;
  for (int i = 0; i < N->n_run; i++) {
    jobs_run *r = N->R + i; if (r->state == JOB_STOPPED && !r->program) continue;
    if (t >= r->next) { const double dt = 1 / r->hz; r->next = t - r->next < dt ? r->next + dt : t + dt; turn(N, i, t); }
    if (r->next - t < next) next = r->next - t;
  }
  if (N->role == JOBS_AIR && (N->n_set || !N->said_none)) { sets(N, t); N->said_none = !N->n_set; }
  for (int e = 1; e < JOBS_ENDS; e++) jobs_tell(&N->sub[e], e, N->role, t, own_row, N, N->send, N->ctx);
  if (t < N->status_hold && t - N->status_t >= N->status_ms / 1000) { N->status_t = t; status(N, t); }
  if (N->log_n && t - N->log_t >= 0.1) { uint8_t b[4 + sizeof N->log]; jw_head(b, JOBS_PAGE, 'L', N->role); memcpy(b + 4, N->log, (size_t)N->log_n); N->send(N->ctx, b, 4 + N->log_n); N->log_n = 0; }
  return next < 0 ? 0 : next;
}
