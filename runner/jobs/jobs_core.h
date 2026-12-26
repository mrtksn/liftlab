/* The person's own jobs, on one computer: what runs, what it hears, what it gives (docs/jobs.md). No sockets, no clock of its own, no
 * processes: dfb_jobs.c brings those, test_jobs.c the test's. The same rules as the simulator's (js/job-run.js, js/job-plan.js), so what
 * is tried there is what runs here: a function on the same step runner (rn.c), values that count for some of their turns, a stand-in that
 * takes over when the first one isn't heard, and only the controls the page allowed, inside their limits. */
#ifndef JOBS_CORE_H
#define JOBS_CORE_H
#include "../rn.h"
#include "jobs_wire.h"

#define JOBS_MAX 12                     /* js/rt-jobs.js JOB_MAX, _TAKES, _GIVES, _PARAMS, _ARENA_MAX, _CODE_MAX */
#define JOBS_TAKES 32
#define JOBS_GIVES 16
#define JOBS_PARAMS 16
#define JOBS_ARENA 8192
#define JOBS_CODE 32768
#define JOBS_SETS 32
#define JOBS_STARTS 8                   /* programs of LiftLab's own that belong here now (Room Survey, …) */
#define JOBS_BLOB (512 * 1024)          /* [bytes] the most a computer is sent */
#define JOBS_BACK 1.0                   /* [s] the first one is heard again this long before it is listened to again (js/job-run.js JOBS_BACK) */
#define JOBS_NAME 24

enum { JOB_WAITS = 0, JOB_RUNS = 1, JOB_STOPPED = 2, JOB_MISSING = 3 };   /* (missing: its program isn't installed on this computer) */
typedef struct {
  uint8_t slot, stand_in, program;      /* program: 1, an installed one does it (dfb_jobs.c), 0: its function */
  int n_param, n_give, n_group, n_in; float hz;
  char name[JOBS_NAME + 1], exe[JOBS_NAME + 1];
  float param[JOBS_PARAMS], lo[JOBS_PARAMS], hi[JOBS_PARAMS]; uint32_t param_at;   /* param_at: where they are in the blob */
  struct { uint8_t own, src; int n; uint16_t flag, age; float fresh; struct { uint16_t dst; uint8_t at, n; } f[JOBS_TAKES]; } g[JOBS_TAKES];
  const char *words;                    /* a program's: the names of its groups, their fields, its parameters, its values, each ending in 0 */
  rn_prog P; rn_fn fn; int fi; float *arena; int32_t *code;
  float in[2 * JOBS_ROW * JOBS_BLOCK_OWN];   /* what it gets, in the order the page laid out */
  int state; char why[80]; double next, t, t0, asked; uint32_t n; float us, give[JOBS_GIVES]; double said[8]; int site[8];
} jobs_run;
typedef struct { uint8_t knob, slot, at, stick; float lo, hi, rest, fresh; } jobs_set;
typedef struct { uint8_t from, block; uint16_t ms; uint32_t at[2]; } jobs_want;

typedef struct {
  int role; void (*send)(void *ctx, const uint8_t *d, int n); void *ctx;
  double (*clock)(void);                /* [s] to time a run; NULL: not timed */
  int (*ask)(void *ctx, int run, double t);                 /* a program's turn: its inputs are in R[run].in. 0: it isn't there */
  void (*start_says)(void *ctx, int i, char *s, int n);     /* how a program of LiftLab's does: a word in s[0] (JOB_…), then text */
  uint32_t id, prog, piprog, gen; uint8_t list; int loaded;  /* gen: another blob, or none */
  uint8_t *blob; uint32_t blob_n;
  int n_run, n_set, n_want, n_start; jobs_run *R; jobs_set S[JOBS_SETS]; jobs_want W[JOBS_WANTS]; char start[JOBS_STARTS][JOBS_NAME + 1];
  jobs_row B[JOBS_BLOCKS]; struct { int on; double back; } use[JOBS_MAX];
  jobs_sub sub[JOBS_ENDS]; double late[JOBS_ENDS], asked_t[JOBS_ENDS];   /* what others want of us; how long theirs take to come [s] */
  double hello_t, set_t, status_t, status_hold, status_ms; int sets_now, said_none; uint8_t set_by[JOBS_SETS], set_ok[JOBS_SETS], set_k[JOBS_SETS]; int set_why;
  uint8_t log[1200]; int log_n; double log_t;
  uint32_t rx_id, rx_total; uint8_t *rx, *rx_got;            /* a blob on its way */
  uint32_t told, told_n; int told_ok; char told_why[120];    /* what came of the last one */
  uint8_t last[JOBS_DGRAM]; int last_n;                      /* the controls as they went out last */
  int keep; double keep_t;                                   /* something changed that is worth keeping; since when */
} jobs_node;

void jobs_init(jobs_node *N, int role, void (*send)(void *, const uint8_t *, int), void *ctx);
/* What this computer is to run: 0, or -1 with why (then what ran runs on). */
int jobs_load(jobs_node *N, const uint8_t *b, uint32_t n, double t, char *why, int wn);
void jobs_forget(jobs_node *N);
/* The blob as it is now, with its parameters (to keep it), its size in *n; NULL: none. */
const uint8_t *jobs_kept(jobs_node *N, uint32_t *n);
void jobs_msg(jobs_node *N, const uint8_t *d, int n, double t);
/* Runs whose turn it is, and what is due goes out. Returns how long until there is something to do again [s]. */
double jobs_poll(jobs_node *N, double t);
/* What a program gave (n numbers), or what is wrong with it (gives NULL). */
void jobs_gave(jobs_node *N, int run, const float *gives, const char *why, double t);
#endif
