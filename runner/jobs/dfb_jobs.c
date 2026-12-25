/* The person's own jobs, on the drone's computer or on the ground (docs/jobs.md): one of this program on each. LiftLab sends it what
 * to run when a job is put there; jobs_core.c runs the functions. This has the socket, the clock, and the programs installed here.
 *
 *   dfb_jobs air [--hub 14566] [--keep jobs.bin] [--programs programs.conf]      a service of the Pi suite (section [jobs])
 *   dfb_jobs ground --hub PORT [--programs FILE] ...                             started by runner/ground/wifi_bridge.py; ends with its input
 *
 * It talks to 127.0.0.1:hub alone (dfb_pi --jobs-port, or the bridge). --keep: what it runs is kept there for its next start.
 *
 * A program does a job's work, or one of LiftLab's own (Room Survey). It has to be in a programs file (two may be given, the later one
 * goes first), which only somebody at this computer can write: from the page comes a name, never a command.
 *
 *   [room-survey]
 *   command = ../.venv/bin/python server.py      its path is from the folder, or a program on the PATH; no shell
 *   folder = ../../survey                        from this file's own (default: that)
 *   port = 8779                                  something answers there already: it runs, and isn't ours to stop
 *
 * One that does a job of the person's gets a line of JSON for each turn, and answers with one (liftlab_job.py):
 *   {"t": 12.3, "dt": 0.1, "near": {"age": 0.05, "nearest": 1.7}, "knobs": {"far": 2}}      a group nobody hears: null
 *   {"speed": 1.2}                                                                         null: the control stays as the person has it
 * It ends when its input does. One that ends by itself is started again, later each time (half a minute at most). */
#define _DEFAULT_SOURCE
#define _DARWIN_C_SOURCE
#include "jobs_core.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define PROCS (JOBS_MAX + JOBS_STARTS)
#define LINE 16384
typedef struct { char name[JOBS_NAME + 1], folder[600], text[600], exe[1300], *argv[33]; int port; } entry;
typedef struct {
  char name[JOBS_NAME + 1]; int run, used, missing;      /* run: the job whose turns it gets, -1: one of LiftLab's, that only runs */
  int slot, theirs; pid_t pid; int in, out; double since, again, looked, ends; int fails; char say[80]; char buf[LINE]; int n;
} proc;
static jobs_node N; static int sock; static proc PR[PROCS]; static const char *files[4], *keep_file; static int n_files; static char state_dir[600];
static volatile sig_atomic_t quit; static void on_quit(int s) { (void)s; quit = 1; }
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec + (double)t.tv_nsec * 1e-9; }
static void out(void *ctx, const uint8_t *d, int n) { (void)ctx; send(sock, d, (size_t)n, MSG_DONTWAIT); }

/* ── the programs file ── */
static char *trim(char *s) { while (*s == ' ' || *s == '\t') s++; char *e = s + strlen(s); while (e > s && strchr(" \t\r\n", e[-1])) *--e = 0; return s; }
static void path_of(char *to, size_t n, const char *base, const char *p) {
  const char *home = getenv("HOME");
  if (*p == '/') snprintf(to, n, "%s", p); else if (p[0] == '~' && p[1] == '/' && home) snprintf(to, n, "%s%s", home, p + 1); else snprintf(to, n, "%s/%s", base, p);
}
static int split(entry *E) {   /* words, "with spaces" or 'so' */
  int k = 0; char *s = E->text, *o = s;
  while (k < 32) {
    while (*s == ' ' || *s == '\t') s++;
    if (!*s) break;
    E->argv[k++] = o; char q = 0;
    for (; *s && (q || (*s != ' ' && *s != '\t')); s++) { if (q ? *s == q : *s == '"' || *s == '\'') q = q ? 0 : *s; else *o++ = *s; }
    const int end = !*s; *o++ = 0; if (end) break; s++;
  }
  E->argv[k] = NULL; return k;
}
/* The program of this name: 1, or 0 it isn't in any file, or not there */
static int find(entry *E, const char *name) {
  int have = 0;
  for (int f = 0; f < n_files; f++) {
    FILE *F = fopen(files[f], "r"); if (!F) continue;
    char l[600], whole[PATH_MAX], base[600]; snprintf(base, sizeof base, "%s", realpath(files[f], whole) ? whole : files[f]); char *sl = strrchr(base, '/'); if (sl) *sl = 0; else strcpy(base, ".");
    int in = 0;
    while (fgets(l, sizeof l, F)) {
      char *s = trim(l); if (*s == '#' || *s == ';' || !*s) continue;
      if (*s == '[') { char *e = strchr(s, ']'); if (e) *e = 0; in = !strcmp(s + 1, name); if (in) { memset(E, 0, sizeof *E); snprintf(E->name, sizeof E->name, "%s", name); snprintf(E->folder, sizeof E->folder, "%s", base); } continue; }
      char *v = strchr(s, '='); if (!in || !v) continue;
      *v++ = 0; s = trim(s); v = trim(v);
      if (!strcmp(s, "command")) snprintf(E->text, sizeof E->text, "%s", v);
      else if (!strcmp(s, "folder")) path_of(E->folder, sizeof E->folder, base, v);
      else if (!strcmp(s, "port")) E->port = atoi(v);
    }
    fclose(F); if (E->text[0] && !strcmp(E->name, name)) have = 1;
  }
  if (!have || split(E) < 1) return 0;
  if (strchr(E->argv[0], '/')) { path_of(E->exe, sizeof E->exe, E->folder, E->argv[0]); E->argv[0] = E->exe; return !access(E->exe, X_OK); }
  return 1;
}
static int answers(int port) {
  if (port <= 0) return 0;
  int s = socket(AF_INET, SOCK_STREAM, 0); struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port), .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
  struct timeval tv = { 0, 100000 }; setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
  const int ok = !connect(s, (struct sockaddr *)&a, sizeof a); close(s); return ok;
}

/* ── one of them ── */
static void say(proc *p, const char *f, ...) { va_list a; va_start(a, f); vsnprintf(p->say, sizeof p->say, f, a); va_end(a); }
/* One of LiftLab's goes on when this ends (somebody may be at work in it): its number is kept, so that the next one knows it for ours */
static void pid_file(const proc *p, char *to, size_t n) { snprintf(to, n, "%s/%s.pid", state_dir, p->name); }
static void pid_put(const proc *p) { char f[700]; pid_file(p, f, sizeof f); if (!p->pid) { unlink(f); return; } FILE *F = fopen(f, "w"); if (F) { fprintf(F, "%d\n", (int)p->pid); fclose(F); } }
static pid_t pid_kept(const proc *p) { char f[700]; int v = 0; pid_file(p, f, sizeof f); FILE *F = fopen(f, "r"); if (!F) return 0; if (fscanf(F, "%d", &v) != 1) v = 0; fclose(F); return v > 1 && !kill(v, 0) && getpgid(v) == v ? v : 0; }
static void proc_start(proc *p, double t) {
  entry E = { 0 }; p->missing = !find(&E, p->name); p->looked = t;
  if (p->missing) { say(p, "not installed on this computer"); p->again = t + 5; return; }
  if (p->run < 0 && answers(E.port)) { p->pid = pid_kept(p); p->theirs = !p->pid; p->since = t; say(p, "%s", p->pid ? "" : "it ran already"); return; }
  int i[2] = { -1, -1 }, o[2] = { -1, -1 };
  if (p->run >= 0 && (pipe(i) || pipe(o))) { say(p, "no room to start it"); p->again = t + 5; return; }
  const pid_t c = fork();
  if (c < 0) { say(p, "no room to start it"); p->again = t + 5; for (int k = 0; k < 2; k++) { if (i[k] >= 0) close(i[k]); if (o[k] >= 0) close(o[k]); } return; }
  if (!c) {
    setpgid(0, 0); signal(SIGPIPE, SIG_DFL);
    if (chdir(E.folder)) _exit(126);
    if (p->run >= 0) { dup2(i[0], 0); dup2(o[1], 1); } else { const int z = open("/dev/null", O_RDWR); dup2(z, 0); dup2(2, 1); }
    for (int k = 3; k < 256; k++) close(k);
    execvp(E.argv[0], E.argv); _exit(127);
  }
  if (p->run >= 0 && p->run < N.n_run) { N.R[p->run].state = JOB_WAITS; N.R[p->run].why[0] = 0; N.R[p->run].asked = -1e9; }
  setpgid(c, c); p->pid = c; p->theirs = 0; p->since = t; p->n = 0; p->in = p->out = -1; p->ends = 0; say(p, "");
  if (p->run >= 0) { close(i[0]); close(o[1]); p->in = i[1]; p->out = o[0]; fcntl(p->in, F_SETFL, O_NONBLOCK); fcntl(p->out, F_SETFL, O_NONBLOCK); } else pid_put(p);
  fprintf(stderr, "jobs: started %s\n", p->name);
}
static void proc_closed(proc *p) { if (p->in >= 0) close(p->in); if (p->out >= 0) close(p->out); p->in = p->out = -1; p->pid = 0; if (p->run < 0) pid_put(p); }
/* Told to end: its input closed, then TERM, then, 3 s later, KILL. wait: until it has. */
static void proc_stop(proc *p) {
  if (!p->used) return;
  if (p->pid && !p->theirs) {
    const pid_t c = p->pid; if (p->in >= 0) { close(p->in); p->in = -1; }
    killpg(c, SIGTERM); const double t0 = now(); int st;
    while (now() - t0 < 3 && waitpid(c, &st, WNOHANG) != c && !kill(c, 0)) usleep(20000);
    if (!kill(c, 0)) { killpg(c, SIGKILL); waitpid(c, &st, 0); }
    fprintf(stderr, "jobs: stopped %s\n", p->name);
  }
  proc_closed(p); p->used = 0;
}
static void procs_now(double t) {   /* another blob: what it needs is started, what it doesn't, stopped; what goes on, goes on */
  uint8_t stay[PROCS] = { 0 }; struct { const char *name; int run, slot; } want[PROCS]; int n = 0;
  for (int i = 0; i < N.n_run; i++) if (N.R[i].program) { want[n].name = N.R[i].exe; want[n].run = i; want[n++].slot = N.R[i].slot; }
  for (int i = 0; i < N.n_start; i++) { want[n].name = N.start[i]; want[n].run = -1; want[n++].slot = -1; }
  uint8_t have[PROCS] = { 0 };
  for (int w = 0; w < n; w++) for (int k = 0; k < PROCS && !have[w]; k++) if (PR[k].used && !stay[k] && (PR[k].run < 0) == (want[w].run < 0) && PR[k].slot == want[w].slot && !strcmp(PR[k].name, want[w].name)) { stay[k] = have[w] = 1; PR[k].run = want[w].run; }
  for (int k = 0; k < PROCS; k++) if (PR[k].used && !stay[k]) proc_stop(PR + k);
  for (int w = 0; w < n; w++) if (!have[w]) for (int k = 0; k < PROCS; k++) if (!PR[k].used) { memset(PR + k, 0, sizeof PR[k]); PR[k].used = 1; PR[k].in = PR[k].out = -1; PR[k].run = want[w].run; PR[k].slot = want[w].slot; snprintf(PR[k].name, sizeof PR[k].name, "%s", want[w].name); proc_start(PR + k, t); break; }
}
static void proc_look(proc *p, double t) {
  if (!p->used) return;
  int st = 0;
  if (p->pid && !p->theirs && (waitpid(p->pid, &st, WNOHANG) == p->pid || (kill(p->pid, 0) && errno == ESRCH))) {
    if (t - p->since > 30) p->fails = 0;
    const double w = p->fails > 4 ? 30 : (double)(1 << p->fails); p->fails++; proc_closed(p); p->again = t + w;
    const int code = WIFEXITED(st) ? WEXITSTATUS(st) : -1;
    if (code == 127 || code == 126) say(p, "its command doesn't start"); else if (code > 0) say(p, "it ended with an error (%d): once more in %.0f s", code, w); else say(p, "it ended: once more in %.0f s", w);
    fprintf(stderr, "jobs: %s: %s\n", p->name, p->say);
  }
  if (p->theirs && t - p->looked > 5) { entry E = { 0 }; p->looked = t; if (!find(&E, p->name) || !answers(E.port)) { p->theirs = 0; p->again = t; } }   /* (somebody ended it) */
  if (!p->pid && !p->theirs && t >= p->again) proc_start(p, t);
  if (p->run >= 0 && !p->pid) { jobs_gave(&N, p->run, NULL, p->say, t); if (p->run < N.n_run && p->missing) N.R[p->run].state = JOB_MISSING; }
}

/* ── a turn of one that does a job ── */
static int put(char *b, int at, const char *f, ...) { va_list a; va_start(a, f); const int k = at < LINE ? vsnprintf(b + at, (size_t)(LINE - at), f, a) : 0; va_end(a); return at + k; }
static const char *past(const char *s) { return s + strlen(s) + 1; }
static int ask(void *ctx, int run, double t) {
  (void)ctx; jobs_run *r = N.R + run; proc *p = NULL; for (int k = 0; k < PROCS; k++) if (PR[k].used && PR[k].run == run) p = PR + k;
  if (!p || !p->pid || p->in < 0) return 0;
  if (r->asked > 0 && r->asked > r->t) { if (t - r->asked < 3) return 0; jobs_gave(&N, run, NULL, "it doesn't answer", t); }   /* (one question at a time) */
  static char b[LINE]; const char *w = r->words; int at = put(b, 0, "{\"t\":%.3f,\"dt\":%.6g", r->in[0], 1 / r->hz);
  for (int g = 0; g < r->n_group; g++) {
    const int have = r->in[r->g[g].flag] > 0; at = put(b, at, have ? ",\"%s\":{\"age\":%.3f" : ",\"%s\":null", w, r->in[r->g[g].age]); w = past(w);
    for (int f = 0; f < r->g[g].n; f++, w = past(w)) {
      if (!have) continue;
      const int m = r->g[g].f[f].n; const float *v = r->in + r->g[g].f[f].dst; at = put(b, at, m > 1 ? ",\"%s\":[%.6g" : ",\"%s\":%.6g", w, v[0]); for (int i = 1; i < m; i++) at = put(b, at, ",%.6g", v[i]); if (m > 1) at = put(b, at, "]");
    }
    if (have) at = put(b, at, "}");
  }
  at = put(b, at, ",\"knobs\":{"); for (int i = 0; i < r->n_param; i++, w = past(w)) at = put(b, at, "%s\"%s\":%.6g", i ? "," : "", w, r->param[i]);
  at = put(b, at, "}}\n"); if (at >= LINE) return 0;
  return write(p->in, b, (size_t)at) == at;
}
static void answered(proc *p, char *l, double t) {   /* {"name": number or null, …}: its values */
  jobs_run *r = N.R + p->run; float g[JOBS_GIVES]; const char *w = r->words; int left = r->n_param; for (int i = 0; i < r->n_group; i++) left += 1 + r->g[i].n;
  while (left--) w = past(w);
  if (*trim(l) != '{') return;                          /* (a line that isn't an answer: its own words) */
  for (int i = 0; i < r->n_give; i++, w = past(w)) {
    char k[80]; snprintf(k, sizeof k, "\"%s\"", w); const char *a = strstr(l, k); g[i] = JOBS_LEAVE; if (!a) continue;
    a += strlen(k); while (*a == ' ') a++;
    if (*a++ != ':') continue;
    while (*a == ' ') a++;
    char *e; const float v = !strncmp(a, "true", 4) ? 1 : !strncmp(a, "false", 5) ? 0 : strtof(a, &e); if (strncmp(a, "null", 4)) g[i] = v;
  }
  jobs_gave(&N, p->run, g, NULL, t);
}
static void hear(proc *p, double t) {
  for (;;) {
    const ssize_t k = read(p->out, p->buf + p->n, (size_t)(LINE - 1 - p->n)); if (k <= 0) return;
    p->n += (int)k; p->buf[p->n] = 0; char *s = p->buf, *e;
    while ((e = strchr(s, '\n'))) { *e = 0; answered(p, s, t); s = e + 1; }
    p->n -= (int)(s - p->buf); memmove(p->buf, s, (size_t)p->n); if (p->n >= LINE - 1) p->n = 0;
  }
}
static void start_says(void *ctx, int i, char *s, int n) {
  (void)ctx; proc *p = NULL; for (int k = 0; k < PROCS; k++) if (PR[k].used && PR[k].run < 0 && !strcmp(PR[k].name, N.start[i])) p = PR + k;
  s[0] = JOB_WAITS; if (!p) return;
  s[0] = (char)(p->pid || p->theirs ? JOB_RUNS : p->missing ? JOB_MISSING : JOB_STOPPED); snprintf(s + 1, (size_t)n - 1, "%s", p->say);
}

static void keep_now(double t) {
  if (!keep_file || !N.keep || t - N.keep_t < 3) return;
  N.keep = 0; uint32_t n = 0; const uint8_t *b = jobs_kept(&N, &n); if (!b) { unlink(keep_file); return; }
  char f[700]; snprintf(f, sizeof f, "%s.new", keep_file); FILE *F = fopen(f, "wb"); if (!F) { perror(f); return; }
  const int ok = fwrite(b, 1, n, F) == n && !fflush(F) && !fsync(fileno(F)); fclose(F); if (ok) rename(f, keep_file); else unlink(f);
}
int main(int argc, char **argv) {
  const int air = argc > 1 && !strcmp(argv[1], "air"); int hub = air ? JOBS_PORT : 0;
  for (int i = 2; i + 1 < argc; i += 2) {
    if (!strcmp(argv[i], "--hub")) hub = atoi(argv[i + 1]);
    else if (!strcmp(argv[i], "--keep")) keep_file = argv[i + 1];
    else if (!strcmp(argv[i], "--programs") && n_files < 4) files[n_files++] = argv[i + 1];
    else { hub = 0; break; }
  }
  if (argc < 2 || (!air && strcmp(argv[1], "ground")) || hub <= 0) { fprintf(stderr, "dfb_jobs air|ground [--hub PORT] [--keep FILE] [--programs FILE] ...\n"); return 2; }
  const char *home = getenv("HOME"); snprintf(state_dir, sizeof state_dir, "%s/.liftlab", home ? home : "."); mkdir(state_dir, 0755);
  signal(SIGPIPE, SIG_IGN); signal(SIGTERM, on_quit); signal(SIGINT, on_quit);
  sock = socket(AF_INET, SOCK_DGRAM, 0); struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)hub), .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
  if (sock < 0 || connect(sock, (struct sockaddr *)&a, sizeof a)) { perror("jobs: the hub's port"); return 1; }
  fcntl(sock, F_SETFL, O_NONBLOCK);
  jobs_init(&N, air ? JOBS_AIR : JOBS_GROUND, out, NULL); N.clock = now; N.ask = ask; N.start_says = start_says;
  if (keep_file) {
    FILE *F = fopen(keep_file, "rb"); uint8_t *b = F ? malloc(JOBS_BLOB) : NULL;
    if (b) { const size_t n = fread(b, 1, JOBS_BLOB, F); char why[120]; const int bad = jobs_load(&N, b, (uint32_t)n, now(), why, sizeof why); fprintf(stderr, "jobs: kept: %s\n", why); (void)bad; free(b); }
    if (F) fclose(F);
  }
  uint32_t gen = 0;
  while (!quit) {
    double t = now(); if (gen != N.gen) { gen = N.gen; procs_now(t); t = now(); }
    for (int k = 0; k < PROCS; k++) proc_look(PR + k, t);
    keep_now(t);
    const double wait = jobs_poll(&N, t);
    struct pollfd pf[2 + PROCS]; int of[2 + PROCS], n = 0; pf[n].fd = sock; pf[n].events = POLLIN; of[n++] = -1; if (!air) { pf[n].fd = 0; pf[n].events = POLLIN; of[n++] = -2; }
    for (int k = 0; k < PROCS; k++) if (PR[k].used && PR[k].out >= 0) { pf[n].fd = PR[k].out; pf[n].events = POLLIN; of[n++] = k; }
    int ms = (int)ceil((wait - (now() - t)) * 1000); if (ms < 0) ms = 0;
    if (poll(pf, (nfds_t)n, ms) <= 0) continue;
    t = now();
    for (int i = 0; i < n; i++) {
      if (!(pf[i].revents & (POLLIN | POLLHUP | POLLERR))) continue;
      if (of[i] == -1) { uint8_t d[2048]; for (int k = 0; k < 256; k++) { const ssize_t m = recv(sock, d, sizeof d, 0); if (m <= 0) break; jobs_msg(&N, d, (int)m, t); } }
      else if (of[i] == -2) { char z[64]; if (read(0, z, sizeof z) <= 0) quit = 1; }
      else hear(PR + of[i], t);
    }
    if (pf[0].revents & POLLERR) usleep(20000);   /* (nobody at the hub's port yet) */
  }
  for (int k = 0; k < PROCS; k++) if (PR[k].used && PR[k].run >= 0) proc_stop(PR + k);
  N.keep_t = -1e9; keep_now(now()); return 0;
}
