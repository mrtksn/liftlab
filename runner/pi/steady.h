/* What keeps the Pi's programs steady beside everything else on it: their memory stays in memory, they write files
 * without waiting for the SD card, their messages never hold them up, and a serial port has one owner. */
#ifndef PI_STEADY_H
#define PI_STEADY_H
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

/* All of this program stays in memory (a priority doesn't help a program that waits for the SD card to get its own code
 * back: a Pi short of memory swaps out what it hasn't used for a while). Only where the service may lock all it wants
 * (LimitMEMLOCK=infinity): under a limit the flight log's memory would be refused later. 1 when it is locked. */
static inline int steady_memory(void) {
  struct rlimit r;
  if (geteuid() && (getrlimit(RLIMIT_MEMLOCK, &r) || r.rlim_cur != RLIM_INFINITY)) return 0;
#ifdef __linux__
  return !mlockall(MCL_CURRENT | MCL_FUTURE);
#else
  return 0;
#endif
}
/* Messages into the journal (a socket) are dropped when it doesn't take them, instead of waited for. */
static inline void steady_words(void) {
  for (int fd = 1; fd <= 2; fd++) { struct stat s; if (!fstat(fd, &s) && S_ISSOCK(s.st_mode)) fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK); }
}
/* This program's alone (the motor bench panel asks the same way): 0, or −1 when another program has it. */
static inline int steady_alone(int fd) { return flock(fd, LOCK_EX | LOCK_NB) && errno == EWOULDBLOCK ? -1 : 0; }

/* Files written beside the loop by a thread of ordinary priority: an fsync on an SD card can take a second, and the
 * flight can't wait for it. Each file has one place for what is to be in it: something newer takes the place of what
 * the thread hasn't begun, so it never fills up. The memory is malloc'd and freed here, not in the thread: that takes
 * no lock the loop could wait for. */
#define STEADY_FILES 8
typedef struct steady_job { struct steady_job *next; const char *name; uint8_t *d; uint32_t n; int err; } steady_job;
static struct {
  char name[STEADY_FILES][256]; int names;                          /* (the loop's) */
  _Atomic(steady_job *) next[STEADY_FILES], done;                   /* to write, by file; written, to free */
  atomic_int left; sem_t *go; sem_t go_; int on;                    /* how many still to write */
} STF;
/* The whole file, then in place of the one there; d NULL: the file goes. 0, or −1. */
static inline int steady_write(const char *name, const uint8_t *d, uint32_t n) {
  if (!d) return unlink(name) && errno != ENOENT ? -1 : 0;
  char part[300]; snprintf(part, sizeof part, "%s.part", name);
  const int fd = open(part, O_WRONLY | O_CREAT | O_TRUNC, 0644); if (fd < 0) return -1;
  uint32_t at = 0; while (at < n) { const ssize_t w = write(fd, d + at, n - at); if (w < 0 && errno == EINTR) continue; if (w <= 0) break; at += (uint32_t)w; }
  const int ok = at == n && !fsync(fd);
  if (close(fd) || !ok || rename(part, name)) { unlink(part); return -1; }
  return 0;
}
static inline void *steady_thread(void *x) {
  (void)x;
  for (;;) {
    while (!atomic_load(&STF.left)) sem_wait(STF.go);
    for (int i = 0; i < STEADY_FILES; i++) {
      steady_job *j = atomic_exchange(&STF.next[i], NULL); if (!j) continue;
      j->err = steady_write(j->name, j->d, j->n) ? (errno ? errno : EIO) : 0;
      j->next = atomic_load(&STF.done); while (!atomic_compare_exchange_weak(&STF.done, &j->next, j)) {}
      atomic_fetch_sub(&STF.left, 1);
    }
  }
  return NULL;
}
static inline void steady_files(void) {
  if (STF.on) return;
#ifdef __APPLE__
  char nm[32]; snprintf(nm, sizeof nm, "/dfbsteady%d", (int)getpid()); STF.go = sem_open(nm, O_CREAT, 0600, 0); sem_unlink(nm);
  if (STF.go == SEM_FAILED) return;
#else
  STF.go = &STF.go_; if (sem_init(STF.go, 0, 0)) return;
#endif
  pthread_attr_t a; pthread_t th; struct sched_param p = { 0 };
  pthread_attr_init(&a); pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
  pthread_attr_setstacksize(&a, 128 * 1024);                        /* (locked in memory too: not the usual 8 MB) */
  pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED); pthread_attr_setschedpolicy(&a, SCHED_OTHER); pthread_attr_setschedparam(&a, &p);
  STF.on = !pthread_create(&th, &a, steady_thread, NULL); pthread_attr_destroy(&a);
}
/* What has been written: its memory back, and why one wasn't. */
static inline void steady_poll(void) {
  for (steady_job *j = atomic_exchange(&STF.done, NULL), *n; j; j = n) {
    n = j->next; if (j->err) printf("couldn't write %s: %s\n", j->name, strerror(j->err));
    free(j->d); free(j);
  }
}
/* d (malloc'd: it is this one's now) into the file, or NULL: the file goes. Without the thread: at once. */
static inline void steady_put(const char *name, uint8_t *d, uint32_t n) {
  steady_poll();
  int i = 0; while (i < STF.names && strcmp(STF.name[i], name)) i++;
  steady_job *j = STF.on && i < STEADY_FILES && strlen(name) < sizeof STF.name[0] ? malloc(sizeof *j) : NULL;
  if (!j) { if (steady_write(name, d, n)) printf("couldn't write %s: %s\n", name, strerror(errno)); free(d); return; }
  if (i == STF.names) { strcpy(STF.name[i], name); STF.names++; }
  *j = (steady_job){ .name = STF.name[i], .d = d, .n = n };
  atomic_fetch_add(&STF.left, 1);
  steady_job *was = atomic_exchange(&STF.next[i], j);
  if (was) { free(was->d); free(was); atomic_fetch_sub(&STF.left, 1); }   /* (not begun: this one instead) */
  sem_post(STF.go);
}
/* Everything written (before this program stops), s seconds at most: 1 when it is. */
static inline int steady_done(double s) {
  for (int i = 0; atomic_load(&STF.left); i++) { if (i * 0.005 > s) return 0; struct timespec ts = { 0, 5000000 }; nanosleep(&ts, NULL); }
  steady_poll(); return 1;
}
#endif
