/* The person's own jobs, at the drone's end (docs/jobs.md, jobs/jobs_wire.h): what they get of the drone, and the controls they set.
 *
 * They run in a program of their own (jobs/dfb_jobs.c, the suite's [jobs]), so that nothing of theirs can hold this one up; it talks to
 * this on 127.0.0.1:14566 (--jobs-port N, 0: off). This passes their messages on between it, the page and the ground's jobs program (the lab
 * port, lab_tap.h), tells both the drone's values as often as they ask, and puts the controls the jobs set in place of the person's:
 *   - only while the flight program they were made for runs, on the ESP32 and here (its id, as RT_T_PROG has it);
 *   - only for JOBS_SET_S after they were said last, so that a jobs program that ends, or hangs, lets go by itself;
 *   - never a stick that somebody's hand moves, nor what the Pi's program sets (pi_rt_frame puts that in after);
 *   - inside the limits the panel gives. The frames themselves stay the page's: without them the drone stops, or covers, as ever.
 * What a computer is to run is taken only while it doesn't fly.
 *
 * Include after pi_rt.h, flow_in.h and space_in.h. */
#ifndef PI_JOBS_TAP_H
#define PI_JOBS_TAP_H
#include "../jobs/jobs_wire.h"

#define JOBS_SET_S 0.5
#define JOBS_SET_MAX 32
typedef struct {
  int fd, lab; struct sockaddr_in node, far; double node_t, far_t;    /* the drone's jobs program; who is at the lab port for them */
  jobs_sub sub[JOBS_ENDS]; jobs_row row[JOBS_BLOCK_OWN];
  struct { uint8_t knob, stick; float v, lo, hi, rest; } set[JOBS_SET_MAX]; int n; double set_t; uint32_t prog, piprog;
  float hand[RT_KNOB_MAX]; int n_hand; const pi_rt *P;
} jobs_tap;
static jobs_tap JT = { .fd = -1 };

static void jt_open(int port, const pi_rt *P) {
  JT.P = P; JT.node_t = JT.far_t = JT.set_t = -1e9; if (port <= 0) return;
  const int fd = socket(AF_INET, SOCK_DGRAM, 0); struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port), .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
  if (fd < 0 || bind(fd, (struct sockaddr *)&a, sizeof a)) { perror("the jobs' port"); if (fd >= 0) close(fd); return; }
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK); JT.fd = fd;
}
static unsigned jt_flags(void) { return JT.fd < 0 ? 0 : 512u | (now_s() - JT.node_t < 2 ? 1024u : 0); }   /* (lab_tap.h 'i') */
/* The flight program they were made for runs, here and on the ESP32 */
static int jt_same(uint32_t prog, uint32_t piprog) { const pi_rt *P = JT.P; return P->fc_n > RT_T_PROG && prog && (uint32_t)P->fc[RT_T_PROG] == prog && (P->ready ? P->R.prog_id : 0) == piprog; }
static int jt_flies(double t) {
  const pi_rt *P = JT.P; if (P->ready && P->cov) return pi_rt_flies(P);
  const int f = P->fc_n && t - P->fc_t < 2 ? (int)P->fc[RT_T_FLAGS] : 0; return (f & RT_F_PROGRAM) && !(f & (RT_F_PANIC | RT_F_STOPPED));   /* (a program that doesn't say: while it runs) */
}

/* ── the controls ── */
static int jt_counts(int i, double t) {
  if (t - JT.set_t > JOBS_SET_S || JT.set[i].knob >= JT.n_hand) return 0;
  return !JT.set[i].stick || fabsf(JT.hand[JT.set[i].knob] - JT.set[i].rest) <= 1e-6f;
}
/* Into the knobs k (n of them, the person's): 1 if any is another now. */
static int jt_over(float *k, int n) {
  const double t = now_s(); int any = 0; if (!JT.n || t - JT.set_t > JOBS_SET_S || !jt_same(JT.prog, JT.piprog)) return 0;
  for (int i = 0; i < JT.n; i++) if (JT.set[i].knob < n && jt_counts(i, t)) { const float v = JT.set[i].v; k[JT.set[i].knob] = v < JT.set[i].lo ? JT.set[i].lo : v > JT.set[i].hi ? JT.set[i].hi : v; any = 1; }
  return any;
}
static void jt_hand(const float *k, int n) { JT.n_hand = n; memcpy(JT.hand, k, (size_t)n * 4); }                       /* the person's, as they come */
static void jt_went(const float *k, int n, double t) { memcpy(JT.row[5].v, k, (size_t)n * 4); JT.row[5].n = n; JT.row[5].t = t; }   /* and as the ESP32 gets them */
/* A knob frame for the ESP32 with no Pi program to put it together: 1 sent, with theirs in it */
static int jt_frame(int link, const uint8_t *p, uint32_t n, double t) {
  uint8_t b[4 + 4 * RT_KNOB_MAX]; float k[RT_KNOB_MAX]; const int nk = n < 4 ? 0 : (n - 4) / 4 > RT_KNOB_MAX ? RT_KNOB_MAX : (int)((n - 4) / 4);
  memcpy(k, p + 4, (size_t)nk * 4); jt_hand(k, nk); const int any = jt_over(k, nk); jt_went(k, nk, t); if (!any) return 0;
  memcpy(b, p, 4); memcpy(b + 4, k, (size_t)nk * 4); send_frame(link, RN_LINK_RT_IN, b, 4 + (uint32_t)nk * 4); return 1;
}

/* ── the drone's values (js/rt-jobs.js JOB_BLOCKS: their order) ── */
static void jt_put(int block, const float *v, int n, double t) { if (n > JOBS_ROW) n = JOBS_ROW; memcpy(JT.row[block].v, v, (size_t)n * 4); JT.row[block].n = n; JT.row[block].t = t; }
static void jt_telemetry(void) {   /* the ESP32's, as it comes */
  const float *f = JT.P->fc, *s = f + RT_T_S; const int no = (int)f[RT_T_NOUT], ns = (int)f[RT_T_NSHOW]; if (JT.fd < 0 || RT_T_S + RT_S_BASE > JT.P->fc_n) return;
  const float v[12] = { s[1], s[2], s[3], s[4], s[5], s[6], s[9], s[10], s[11], s[13], s[15] ? s[16] : -1, s[17] }; jt_put(0, v, 12, JT.P->fc_t);
  if (no >= 0 && ns >= 0 && ns <= RT_SHOW_MAX && RT_T_S + RT_S_BASE + no + ns <= JT.P->fc_n) jt_put(1, s + RT_S_BASE + no, ns, JT.P->fc_t);
}
static void jt_step(const rt_pi_in *I, double t) {   /* the Pi's program had its turn: what it got, what it shows */
  if (JT.fd < 0) return;
  if (JT.P->R.act >= 0 && !JT.P->R.stopped) jt_put(2, JT.P->R.show, JT.P->R.n_show, t);
  if (I->have_flow && I->flow_new) { const float v[4] = { I->flow_rate[0], I->flow_rate[1], I->flow_range, I->flow_q }; jt_put(3, v, 4, t - I->flow_age); }
  if (I->have_near) jt_put(4, I->near, RT_PI_S_NEAR - 1, t);
}
static const jobs_row *jt_row(void *ctx, int b) {
  const jobs_sub *S = ctx; if (b >= JOBS_BLOCK_OWN || ((b == 1 || b == 2 || b == 5) && !jt_same(S->prog, S->piprog))) return NULL;   /* (another program's values have other places) */
  return &JT.row[b];
}

/* ── the messages ── */
static void jt_send(void *to, const uint8_t *d, int n) {
  if (to) sendto(JT.fd, d, (size_t)n, MSG_DONTWAIT, (struct sockaddr *)&JT.node, sizeof JT.node);
  else if (JT.lab >= 0 && now_s() - JT.far_t < 10) sendto(JT.lab, d, (size_t)n, MSG_DONTWAIT, (struct sockaddr *)&JT.far, sizeof JT.far);
}
static void jt_controls(const uint8_t *d, int n, double t) {
  const int k = d[12]; if (k > JOBS_SET_MAX || n < 16 + 20 * k) return;
  JT.prog = jw_u32(d + 4); JT.piprog = jw_u32(d + 8); JT.n = k; JT.set_t = t;
  for (int i = 0; i < k; i++) { const uint8_t *e = d + 16 + 20 * i; JT.set[i].knob = e[0]; JT.set[i].stick = e[1]; JT.set[i].v = jw_f32(e + 4); JT.set[i].lo = jw_f32(e + 8); JT.set[i].hi = jw_f32(e + 12); JT.set[i].rest = jw_f32(e + 16); if (!isfinite(JT.set[i].v)) JT.set[i].knob = 255; }
  uint8_t r[8 + JOBS_SET_MAX] = { 0 }; jw_head(r, JOBS_AIR, 'k', JOBS_DRONE); const int same = jt_same(JT.prog, JT.piprog); r[4] = (uint8_t)k; r[5] = (uint8_t)(!same ? 1 : !JT.n_hand ? 2 : 0);
  for (int i = 0; i < k; i++) r[8 + i] = (uint8_t)(same && jt_counts(i, t));
  jt_send(&JT, r, 8 + k);
}
/* From the lab port: the page, or the ground's jobs program behind it. */
static void jt_lab(int lab, const struct sockaddr_in *from, const uint8_t *d, int n, double t) {
  if (JT.fd < 0 || n < 8 || d[3] == JOBS_AIR || d[3] >= JOBS_ENDS) return;
  JT.lab = lab; JT.far = *from; JT.far_t = t;
  if (d[1] == JOBS_DRONE) { if (d[2] == 'W') jobs_asked(&JT.sub[d[3]], d, n, t); return; }
  if (d[1] != JOBS_AIR) return;
  if ((d[2] == 'P' || d[2] == 'G' || d[2] == 'F') && jt_flies(t)) {
    if (d[2] == 'G' && n >= 12) {
      const char *no = JT.P->ready && JT.P->cov ? "not while it flies" : "press Stop motors first: this program doesn't say when it flies"; const size_t k = strlen(no);
      uint8_t a[12 + 80] = { 0 }; jw_head(a, JOBS_PAGE, 'A', JOBS_AIR); memcpy(a + 4, d + 4, 4); a[8] = 2; memcpy(a + 12, no, k); jt_send(NULL, a, 12 + (int)k);
    }
    return;
  }
  if (t - JT.node_t < 3) jt_send(&JT, d, n);
}
/* Each pass. */
static void jt_poll(double t) {
  if (JT.fd < 0) return;
  for (int k = 0; k < 64; k++) {
    uint8_t d[JOBS_DGRAM + 64]; struct sockaddr_in from; socklen_t fl = sizeof from; const ssize_t n = recvfrom(JT.fd, d, sizeof d, 0, (struct sockaddr *)&from, &fl);
    if (n < 0) break;
    if (n < 8 || d[0] != 'j' || d[3] != JOBS_AIR) continue;
    if (t - JT.node_t > 3) { printf("jobs: their program is here\n"); fflush(stdout); }
    JT.node = from; JT.node_t = t;
    if (d[1] == JOBS_DRONE) { if (d[2] == 'W') jobs_asked(&JT.sub[JOBS_AIR], d, (int)n, t); else if (d[2] == 'K') jt_controls(d, (int)n, t); }
    else if (d[1] == JOBS_PAGE || d[1] == JOBS_GROUND) jt_send(NULL, d, (int)n);
  }
  jobs_tell(&JT.sub[JOBS_AIR], JOBS_AIR, JOBS_DRONE, t, jt_row, &JT.sub[JOBS_AIR], jt_send, &JT);
  jobs_tell(&JT.sub[JOBS_GROUND], JOBS_GROUND, JOBS_DRONE, t, jt_row, &JT.sub[JOBS_GROUND], jt_send, NULL);
}
#endif
