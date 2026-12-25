/* The jobs' core against a drone and a link that are made up, on a clock of its own: tools/test_jobs_run.js drives it.
 *   test_jobs AIR.bin GROUND.bin ("-": none), then lines on its input:
 *     row BLOCK v v …   the drone's values from now on     late MS   the link, one way     cut 0|1   nothing goes over it
 *     load 1|2 FILE     what a computer runs from now on, by the messages (a piece lost)    param SLOT v …    run S      show */
#include "jobs_core.h"
#include <stdio.h>
#include <stdlib.h>

static jobs_node A, G; static double T = 1000; static double late = 0.004; static int cut;
typedef struct { double at; int n; uint8_t d[JOBS_DGRAM + 8]; } mail; static mail Q[4096]; static int nq;
static jobs_row R[JOBS_BLOCK_OWN]; static float V[JOBS_BLOCK_OWN][JOBS_ROW]; static int VN[JOBS_BLOCK_OWN]; static jobs_sub S[JOBS_ENDS];
static struct { int knob; float v; int by; } K[JOBS_SETS]; static int nk; static double kt; static char said[200], st[2][1400]; static int stn[2]; static int logs_n, pieces_lost;
static int side(int who) { return who == JOBS_GROUND || who == JOBS_PAGE; }
static void deliver(const uint8_t *d, int n) {
  if (d[1] == JOBS_AIR) jobs_msg(&A, d, n, T);
  else if (d[1] == JOBS_GROUND) jobs_msg(&G, d, n, T);
  else if (d[1] == JOBS_DRONE && d[2] == 'W') jobs_asked(&S[d[3]], d, n, T);
  else if (d[1] == JOBS_DRONE && d[2] == 'K') { nk = d[12]; kt = T; uint8_t k[8 + JOBS_SETS] = { 0 }; jw_head(k, JOBS_AIR, 'k', JOBS_DRONE); k[4] = (uint8_t)nk; for (int i = 0; i < nk; i++) { const uint8_t *e = d + 16 + 20 * i; K[i].knob = e[0]; K[i].by = e[2]; K[i].v = jw_f32(e + 4); k[8 + i] = 1; } jobs_msg(&A, k, 8 + nk, T); }
  else if (d[1] == JOBS_PAGE && d[2] == 'S') { memcpy(st[d[3] - 1], d, (size_t)n); stn[d[3] - 1] = n; }
  else if (d[1] == JOBS_PAGE && d[2] == 'A') snprintf(said, sizeof said, "%d %.*s", d[8], n - 12, (const char *)d + 12);
  else if (d[1] == JOBS_PAGE && d[2] == 'M') snprintf(said, sizeof said, "missing %02x", d[12]);
  else if (d[1] == JOBS_PAGE && d[2] == 'L') logs_n++;
}
static void post(void *ctx, const uint8_t *d, int n) {
  (void)ctx; const int over = side(d[1] == JOBS_HUB ? d[3] : d[1]) != side(d[3]); if ((over && cut) || nq == 4096) return;
  mail *m = Q + nq++; m->at = T + (over ? late : 0); m->n = n; memcpy(m->d, d, (size_t)n);
}
static const jobs_row *row(void *ctx, int b) { (void)ctx; return b < JOBS_BLOCK_OWN ? R + b : NULL; }
static void run(double s) {
  for (const double end = T + s; T < end; T += 0.001) {
    for (int b = 0; b < JOBS_BLOCK_OWN; b++) if (VN[b]) { memcpy(R[b].v, V[b], sizeof V[b]); R[b].n = VN[b]; R[b].t = T; }
    for (int i = 0; i < nq;) if (Q[i].at <= T) { static mail m; m = Q[i]; memmove(Q + i, Q + i + 1, sizeof *Q * (size_t)(--nq - i)); deliver(m.d, m.n); } else i++;
    for (int e = 1; e < JOBS_ENDS; e++) jobs_tell(&S[e], e, JOBS_DRONE, T, row, NULL, post, NULL);
    jobs_poll(&A, T); jobs_poll(&G, T); if (T - kt > 0.5) nk = 0;
  }
}
static uint8_t *file(const char *f, uint32_t *n) { FILE *F = fopen(f, "rb"); uint8_t *b = malloc(JOBS_BLOB); if (!F || !b) exit(3); *n = (uint32_t)fread(b, 1, JOBS_BLOB, F); fclose(F); return b; }
static void node(const jobs_node *N) {
  printf("{\"id\":%u,\"late\":%.4f,\"runs\":[", (unsigned)N->id, N->late[N->role == JOBS_AIR ? JOBS_GROUND : JOBS_DRONE]);
  for (int i = 0; i < N->n_run; i++) { const jobs_run *r = N->R + i; printf("%s{\"slot\":%d,\"st\":%d,\"state\":%d,\"n\":%u,\"why\":\"%s\",\"in\":[", i ? "," : "", r->slot, r->stand_in, r->state, (unsigned)r->n, r->why); for (int k = 0; k < r->n_in; k++) printf("%s%.7g", k ? "," : "", r->in[k]); printf("],\"gives\":["); for (int k = 0; k < r->n_give; k++) printf("%s%.7g", k ? "," : "", r->give[k]); printf("]}"); }
  printf("]}");
}
int main(int argc, char **argv) {
  jobs_init(&A, JOBS_AIR, post, NULL); jobs_init(&G, JOBS_GROUND, post, NULL); char why[120];
  for (int i = 1; i < argc && i < 3; i++) if (argv[i][0] != '-') { uint32_t n; uint8_t *b = file(argv[i], &n); const int no = jobs_load(i == 1 ? &A : &G, b, n, T, why, sizeof why); free(b); if (no) { printf("{\"refused\":\"%s\"}\n", why); return 1; } }
  uint8_t h[8]; jw_head(h, JOBS_AIR, 'H', JOBS_PAGE); const uint32_t ms = 200; memcpy(h + 4, &ms, 4);
  static char l[4096];
  while (fgets(l, sizeof l, stdin)) {
    char *a = strchr(l, ' '); if (a) *a++ = 0;
    if (!strcmp(l, "row")) { char *e; const int b = (int)strtol(a, &e, 10); int n = 0; for (a = e; n < JOBS_ROW; n++, a = e) { V[b][n] = strtof(a, &e); if (e == a) break; } VN[b] = n; if (!n) R[b].n = 0; }
    else if (!strcmp(l, "late")) late = atof(a) / 1000;
    else if (!strcmp(l, "cut")) cut = atoi(a);
    else if (!strcmp(l, "run")) { for (double s = atof(a); s > 0; s -= 1) { h[1] = JOBS_AIR; post(NULL, h, 8); h[1] = JOBS_GROUND; post(NULL, h, 8); run(s < 1 ? s : 1); } }
    else if (!strcmp(l, "param")) { uint8_t d[8 + 4 * JOBS_PARAMS] = { 0 }; char *e; jw_head(d, JOBS_AIR, 'N', JOBS_PAGE); d[4] = (uint8_t)strtol(a, &e, 10); int n = 0; for (a = e; n < JOBS_PARAMS; n++, a = e) { const float v = strtof(a, &e); if (e == a) break; memcpy(d + 8 + 4 * n, &v, 4); } d[5] = (uint8_t)n; jobs_msg(&A, d, 8 + 4 * n, T); d[1] = JOBS_GROUND; jobs_msg(&G, d, 8 + 4 * n, T); }
    else if (!strcmp(l, "load")) {
      char *f = strchr(a, ' '); *f++ = 0; f[strcspn(f, "\n")] = 0; const int to = atoi(a); uint32_t n; uint8_t *b = file(f, &n), d[16 + JOBS_PIECE]; const uint32_t num = 77 + (uint32_t)T; said[0] = 0;
      for (int go = 0; go < 2; go++) {
        for (uint32_t off = 0, k = 0; off < n; off += JOBS_PIECE, k++) { if (!go == (k == 0)) continue; const uint32_t m = n - off < JOBS_PIECE ? n - off : JOBS_PIECE; jw_head(d, to, 'P', JOBS_PAGE); memcpy(d + 4, &num, 4); memcpy(d + 8, &n, 4); memcpy(d + 12, &off, 4); memcpy(d + 16, b + off, m); post(NULL, d, 16 + (int)m); }
        jw_head(d, to, 'G', JOBS_PAGE); post(NULL, d, 12); run(0.1); if (!go && !strncmp(said, "missing", 7)) pieces_lost++;
      }
      free(b);
    }
    else if (!strncmp(l, "show", 4)) {
      printf("{\"sets\":["); for (int i = 0; i < nk; i++) printf("%s{\"knob\":%d,\"v\":%.7g,\"by\":%d}", i ? "," : "", K[i].knob, K[i].v, K[i].by);
      printf("],\"air\":"); node(&A); printf(",\"ground\":"); node(&G); printf(",\"said\":\"%s\",\"lost\":%d,\"logs\":%d,\"status\":[", said, pieces_lost, logs_n);
      for (int k = 0; k < 2; k++) { printf("%s\"", k ? "," : ""); for (int i = 0; i < stn[k]; i++) printf("%02x", st[k][i] & 255); printf("\""); } printf("]}\n"); fflush(stdout);
    }
  }
  return 0;
}
