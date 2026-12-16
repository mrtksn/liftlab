/* The Pi companion has one flight UART. Nonblocking writes retain frame tails.
 */
#ifndef PI_SERIAL_TX_H
#define PI_SERIAL_TX_H
#include "rn_link.h"
#include <errno.h>
#include <string.h>
#include <unistd.h>
/* Include after the monotonic now_s() clock helper. */
/* Preserve frame boundaries over nonblocking short writes. A stalled UART must
 * not replay old flight commands: tx_failed, and what waited is dropped
 * (tx_reset) before anything new goes. */
static uint8_t tx_queue[8192];
static size_t tx_len;
static double tx_since;                              /* since when the queue hasn't been empty */
static int tx_catch;                                 /* a large frame just went: the queue behind it is going out */
static int tx_failed;
/* One large frame at a time (a formula program from the FC lab, lab_tap.h: up to 40 KB, a third of a second at
 * 921600 baud) goes out as the UART takes it while the loop carries on. The bytes queued before it go first, frames sent
 * meanwhile wait behind it (and are dropped, counted, if the queue fills: the next command replaces them), and the
 * UART counts as stalled only when it takes nothing for 0.2 s. Then the queue that grew behind it goes out (up to 8 KB, 90 ms
 * at 921600 baud): meanwhile stalled is nothing taken for 0.04 s, not the queue not empty for that long. The frame's buffer must stay put until tx_big is NULL. */
static const uint8_t *tx_big;
static size_t tx_big_len, tx_big_at, tx_big_after;   /* its length, how much is written, queued bytes that go before it */
static double tx_big_moved;                          /* when the UART last took some of it */
static unsigned tx_dropped;                          /* frames dropped while it went */
/* Each whole frame as it is queued (the FC lab shows the commands sent): NULL for none. */
static void (*tx_tap)(const uint8_t *frame, uint32_t n);
/* Each whole frame before it is queued: 1 when it was taken (the ESP32 sleeps: esp_sleep.h holds it), 0 to send it. */
static int (*tx_gate)(const uint8_t *frame, uint32_t n);
/* After tx_failed: what waited is forgotten, and it goes on after TX_QUIET_S of silence: the ESP32 takes what comes as
 * the rest of a frame that broke off, until nothing has come for 50 ms (fc/esp32/main/flight.c). Frames sent in that
 * time wait and go first: a Stop isn't lost. */
#define TX_QUIET_S .06
static double tx_quiet;
static inline void tx_reset(void) {
  tx_quiet = now_s() + TX_QUIET_S;
  tx_len = 0;
  tx_since = 0;
  tx_catch = 0;
  tx_big = NULL;
  tx_big_after = 0;
  tx_failed = 0;
}
static void flush_link(int fd) {
  if (tx_failed)
    return;
  if (tx_quiet > 0) {
    if (now_s() < tx_quiet)
      return;
    tx_quiet = 0;
    if (tx_len)
      tx_since = now_s();
    tx_big_moved = now_s();
  }
  for (;;) {
    const uint8_t *p = tx_queue;
    size_t n = tx_big ? tx_big_after : tx_len;
    if (tx_big && !tx_big_after) {
      p = tx_big + tx_big_at;
      n = tx_big_len - tx_big_at;
      if (!n) {                                      /* the large frame is out: the queue goes on */
        tx_big = NULL;
        tx_since = tx_len ? now_s() : 0;
        tx_catch = tx_len > 0;
        continue;
      }
    }
    if (!n)
      break;
    ssize_t w = write(fd, p, n);
    if (w > 0) {
      if (tx_big)
        tx_big_moved = now_s();
      if (p == tx_queue) {
        memmove(tx_queue, tx_queue + w, tx_len - (size_t)w);
        tx_len -= (size_t)w;
        if (tx_big)
          tx_big_after -= (size_t)w;
        else if (tx_catch)
          tx_since = now_s();
      } else
        tx_big_at += (size_t)w;
    } else if (w < 0 && errno == EINTR)
      continue;
    else if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
      break;
    else {
      tx_failed = 1;
      break;
    }
  }
  if (tx_big) {
    if (now_s() - tx_big_moved > .2)
      tx_failed = 1;
  } else if (!tx_len) {
    tx_since = 0;
    tx_catch = 0;
  }
  else if (now_s() - tx_since > .04)
    tx_failed = 1;
}
/* A whole frame (rn_link_frame's) into the queue, after what is there. */
static void tx_enqueue(int fd, const uint8_t *fr, uint32_t len) {
  flush_link(fd);
  if (!len || tx_failed)
    return;
  if (tx_gate && tx_gate(fr, len))
    return;
  if (tx_tap)
    tx_tap(fr, len);
  if (tx_len + len > sizeof tx_queue) {
    if (tx_big || tx_catch)
      tx_dropped++;
    else
      tx_failed = 1;
    return;
  }
  if (!tx_len)
    tx_since = now_s();
  memcpy(tx_queue + tx_len, fr, len);
  tx_len += len;
  flush_link(fd);
}
#ifndef TX_FRAME_CAP
#define TX_FRAME_CAP 4096                 /* [bytes] the largest payload send_frame takes (a program goes by tx_send_big) */
#endif
static void send_frame(int fd, uint8_t type, const void *p, uint32_t n) {
  uint8_t fr[TX_FRAME_CAP + 32];
  uint32_t len = rn_link_frame(fr, sizeof fr, type, (const uint8_t *)p, n);
  tx_enqueue(fd, fr, len);
}
/* Start sending a large frame (see tx_big): 0, or -1 when one is going already or the UART failed. */
static inline int tx_send_big(int fd, const uint8_t *fr, size_t len) {
  if (tx_big || tx_failed || !len)
    return -1;
  tx_big = fr;
  tx_big_len = len;
  tx_big_at = 0;
  tx_big_after = tx_len;
  tx_big_moved = now_s();
  flush_link(fd);
  return 0;
}

#endif
