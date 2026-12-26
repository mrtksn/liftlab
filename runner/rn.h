/*
 * LiftLab step runner.
 *
 * Runs the flight formulas compiled by the simulator's step compiler (js/rn-compile.js). The same C builds for
 * the ESP32 (ESP-IDF), for a PC (the test harness) and for WebAssembly (the simulator flies on it).
 *
 * A program image holds constants, steps and a table of formulas. rn_load() checks every step before accepting
 * it: every fixed address inside the arena, no writes to the constants, jumps only to the start of a step inside
 * the same formula, and every block (a 3×3 matrix, a list) inside the arena. At run time, steps that go through
 * a computed address check it, list lengths are checked against their capacity, and a formula that runs longer
 * than its step limit is stopped. So a bad or corrupted image can at worst produce wrong numbers in its own
 * arena: it can't write anywhere else or hang the flight loop.
 *
 * All arithmetic is in 32-bit floats, as on the ESP32.
 */
#ifndef RN_H
#define RN_H
#include <stdint.h>
#include "rn_ops.h"

#define RN_FN_MAX 32
#define RN_NAME 32
#define RN_ARGS_MAX 12           /* inputs per formula */
#define RN_STATE_MAX 16          /* fields in a formula's memory */
#define RN_SNAME 16              /* a memory field's name, zero-padded */
#define RN_BLS_MAX 48            /* most inputs the least-squares kernel handles */
#define RN_CODE_MAX 65536        /* most code words in a program */
/* The kernels' scratch space: one per thread on a computer with threads (a Pi runs the learning's fits on a worker,
 * each thread with its own host, beside the flight's formulas: runner/pi/learn_fit_worker.h); plain statics on the
 * flight controller and in the simulator. */
#if defined(__linux__) || defined(__APPLE__)
#define RN_TLS _Thread_local
#else
#define RN_TLS
#endif

/* A formula's memory field: its present flag, its place and size in the arena (address −1, size 0 while it
 * has no type yet), and its name, so the memory can move to another program by name. */
typedef struct { int32_t flag, addr, size; char name[RN_SNAME]; } rn_field;

/* A formula: where its steps are, and where the firmware's glue puts its inputs and reads its result. An input
 * that is the formula's memory has address −1 and size 0. */
typedef struct {
  char name[RN_NAME];
  int32_t entry, end, max_steps;
  int32_t n_args, arg_addr[RN_ARGS_MAX], arg_size[RN_ARGS_MAX];
  int32_t ret_addr, ret_size;
  int32_t n_state; rn_field state[RN_STATE_MAX];
} rn_fn;

/* A CAN frame: ext 0: an 11-bit id; 1: a 29-bit one */
typedef struct { uint32_t id; uint8_t ext, n, data[8]; } rn_can_frame;

typedef struct rn_prog_s {
  float *arena; int32_t arena_size, const_end;
  int32_t *code; int32_t code_len;
  rn_fn *fn; int32_t fn_cap;              /* its formulas' table, the caller's, and how many fit: set before rn_load */
  int32_t n_fn;
  uint32_t tests_at; int32_t n_tests;     /* the image's self-test section: byte offset, count */
  /* after a call */
  int32_t steps, trap_pc, trap_code; float trap_value;
  uint32_t work;                          /* kernel arithmetic in the last call (multiply-adds), for the time budget */
  /* Debugging (LOGV, TRACE, TRIG: js/rn-ops.js): called at each of those steps if set, else they're stepped over.
   * kind 0 a log line, 1 a traced call or return, 2 trace(); tbl: the arena address of its (address, size) pairs,
   * n: their floats (2 a pair); steps: the formula's steps so far. The hook checks the pairs itself (rn_dbg_pair). */
  void (*dbg)(void *ctx, const struct rn_prog_s *P, int kind, int32_t site, int32_t tbl, int32_t n, int32_t steps);
  void *dbg_ctx;
  /* A device's bus (I2CR, I2CW: js/rn-ops.js): called for each transfer if set, else reads give no bytes and writes 0.
   * addr 0–127; reg 0–255, or −1 (no register: a plain read; a write is always plain); wr, nw: the bytes to send
   * (nw 0 for a read); rd, nr: where the read's bytes go. Returns 0 when the transfer worked. */
  int (*bus)(void *ctx, int addr, int reg, const uint8_t *wr, int nw, uint8_t *rd, int nr);
  void *bus_ctx;
  /* A motor bus (SERW, SERR, CANW, CANR): called if set, else nothing is sent and nothing comes. serial: wr, nw: bytes to
   * send (nr 0) → 0 sent; or rd, nr: take up to nr bytes, waiting at most ms → how many came. can: write 1: send f → 0
   * sent; write 0: the next frame into f within ms → 0 got one. */
  int (*serial)(void *ctx, const uint8_t *wr, int nw, uint8_t *rd, int nr, float ms);
  int (*can)(void *ctx, int write, rn_can_frame *f, float ms);
  void *wire_ctx;
  /* A simulated device's chance (RAND): a standard normal draw if set, else 0 */
  float (*rand)(void *ctx); void *rand_ctx;
} rn_prog;
#define RN_BUS_MAX 32            /* bytes a transfer moves (js/rn-vm.js RN_BUS_MAX) */
#define RN_SER_MAX 64            /* and one on a serial line */
#define RN_WAIT_MAX 100          /* [ms] the longest a driver waits for an answer (js/rn-vm.js) */
/* Pair k of a debug step's table: its values' address and size, or 0 if they don't lie in the arena. */
static inline int rn_dbg_pair(const rn_prog *P, int32_t tbl, int32_t k, int32_t *addr, int32_t *size) {
  const float a = P->arena[tbl + 2 * k], n = P->arena[tbl + 2 * k + 1];
  if (!(a >= 0 && n >= 0 && a + n <= (float)P->arena_size)) return 0;
  *addr = (int32_t)a; *size = (int32_t)n; return 1;
}

enum {
  RN_OK = 0,
  /* loading */
  RN_E_MAGIC = 1, RN_E_VERSION, RN_E_SIZE, RN_E_CRC, RN_E_TOO_BIG, RN_E_BAD_OP, RN_E_BAD_ADDR, RN_E_WRITES_CONST, RN_E_BAD_JUMP, RN_E_BAD_BLOCK, RN_E_TABLE, RN_E_TESTS, RN_E_SELFTEST,
  /* running */
  /* loading on the drone (rn_host.c) */
  RN_E_SIGNATURE = 64, RN_E_BUSY, RN_E_INSTANCES,
  RN_T_STEPS = 32, RN_T_INDEX, RN_T_ADDR, RN_T_LIST_FULL, RN_T_LIST_LEN, RN_T_FORMULA, RN_T_BAD_OP, RN_T_NO_FN, RN_T_KERNEL,
};

/* Load an image into the given buffers (and P->fn: as big a table as its formulas need, 600 bytes each, for a small
 * board's sake). Returns RN_OK or an RN_E_ code (P->trap_pc holds the offending step).
 * With code = NULL the steps run from the image itself (a built-in program in flash): the image must stay put
 * and be 4-byte aligned. */
int rn_load(rn_prog *P, const uint8_t *img, uint32_t len, float *arena, uint32_t arena_cap, int32_t *code, uint32_t code_cap);
/* Run formula i. Returns RN_OK or an RN_T_ code; P->steps counts the steps taken. */
int rn_run(rn_prog *P, int32_t i);
/* Run the image's self-tests: each sets a formula's inputs and memory, runs it and compares the result and the
 * memory with what the simulator's runner got, within tol·(|expected| + the block's scale). The image must be the
 * one loaded. Clears the working memory afterwards. Returns RN_OK, RN_E_SELFTEST (P->trap_pc = failing test,
 * *worst = its error) or a run-time trap code. */
int rn_selftest(rn_prog *P, const uint8_t *img, uint32_t len, float tol, float *worst);
/* Carry formula memory from one program to another: every field with the same formula name, field name and
 * size is copied (flag and data); others start empty. Returns how many were copied. */
int rn_transfer(rn_prog *dst, const rn_prog *src);
/* Empty all working memory and every formula's memory (as after loading). */
void rn_clear(rn_prog *P);
int rn_find(const rn_prog *P, const char *name);
const char *rn_error_text(int code);
uint32_t rn_crc32(const uint8_t *p, uint32_t n);

#endif
