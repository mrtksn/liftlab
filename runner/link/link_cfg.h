/* What the link program is told (js/link.js linksText writes it): the phrase both ends sign with, then a line a link,
 * the one to use first first.
 *   bind=PHRASE
 *   link=wifi
 *   link=elrs,PORT,rate=250,ratio=4,power=100     how the module is set: its packets a second, 1 of RATIO of them the drone's
 *   link=espnow,PORT,channel=1,lr=0               an ESP32 on USB with the radio firmware (esp32/)
 *   link=ble,PORT                                 the same
 *   link=serial,PORT,baud=115200,half=0           half: 0 both ways at once, 1 one way at a time, 2 up only, 3 down only
 *   link=nrf24,PORT,kbps=1000,ce=25               the ESP32's port, or an SPI device (/dev/spidev0.0) and its CE GPIO
 *   link=mqtt,HOST[:PORT][/PREFIX]                a broker both ends reach
 *   #room=KIND,BYTES                              what that link has room for [bytes a second], when its radio's definition says another
 *                                                 than dfb_link.c path_of does (an older program passes over it, as it starts with #)
 *   drone=ADDRESS:PORT                            (the ground, for Wi-Fi: where the drone's link program listens)
 * Header only: test_link_cfg.c. */
#ifndef LINK_CFG_H
#define LINK_CFG_H
#include "dlink.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef struct { int kind; char port[96]; int rate, ratio, power, channel, lr, baud, half, kbps, ce; double room; } lk_one;
typedef struct { char bind[32], drone[64]; lk_one L[DL_KINDS]; int n; } lk_cfg;
static inline int lk_bad(char *why, int wn, const char *what, const char *s) { snprintf(why, (size_t)wn, "%s: %s", what, s); return -1; }
static inline int lk_within(int v, int lo, int hi) { return v >= lo && v <= hi; }
/* A device of this computer's (no .. in it), or a broker's address. */
static inline int lk_port_ok(int kind, const char *s) {
  if (kind != DL_MQTT && (strncmp(s, "/dev/", 5) || strstr(s, ".."))) return 0;
  if (!*s) return 0;
  for (; *s; s++) if (!((*s >= '0' && *s <= '9') || (*s >= 'a' && *s <= 'z') || (*s >= 'A' && *s <= 'Z') || strchr("/._-:", *s))) return 0;
  return 1;
}
/* 0, or −1 and why. text is changed. */
static inline int lk_parse(lk_cfg *C, char *text, char *why, int wn) {
  memset(C, 0, sizeof *C); char *save = 0; double room[DL_KINDS] = { 0 };
  for (char *line = strtok_r(text, "\r\n", &save); line; line = strtok_r(0, "\r\n", &save)) {
    if (!strncmp(line, "#room=", 6)) { char *e = strchr(line, ','); if (e) { *e = 0; const double v = atof(e + 1); for (int k = 0; k < DL_KINDS; k++) if (!strcmp(line + 6, DL_NAME[k]) && v >= 1 && v <= 1e8) room[k] = v; } continue; }
    if (!*line || *line == '#') continue;
    if (!strncmp(line, "bind=", 5)) { const size_t n = strlen(line + 5); if (n < 1 || n >= sizeof C->bind) return lk_bad(why, wn, "the phrase has 1 to 31 characters", line); memcpy(C->bind, line + 5, n + 1); continue; }
    if (!strncmp(line, "drone=", 6)) { if (strlen(line + 6) >= sizeof C->drone) return lk_bad(why, wn, "too long", line); strcpy(C->drone, line + 6); continue; }
    if (strncmp(line, "link=", 5)) return lk_bad(why, wn, "not a line of this file", line);
    lk_one L = { .kind = -1, .rate = 250, .ratio = 4, .power = 100, .channel = 1, .baud = 115200, .kbps = 1000, .ce = 25 }; char *in = 0, all[200]; snprintf(all, sizeof all, "%s", line);
    char *f = strtok_r(line + 5, ",", &in); for (int k = 0; f && k < DL_KINDS; k++) if (!strcmp(f, DL_NAME[k])) L.kind = k;
    if (L.kind < 0) return lk_bad(why, wn, "no such link", all);
    for (int i = 0; i < C->n; i++) if (C->L[i].kind == L.kind) return lk_bad(why, wn, "twice", all);
    if (L.kind != DL_WIFI) { f = strtok_r(0, ",", &in); if (!f || strlen(f) >= sizeof L.port || !lk_port_ok(L.kind, f)) return lk_bad(why, wn, "its port", all); strcpy(L.port, f); }
    while ((f = strtok_r(0, ",", &in))) {
      char *e = strchr(f, '='); if (!e) return lk_bad(why, wn, "not a setting", all);
      *e = 0; const int v = atoi(e + 1);
      struct { const char *k; int *p; } S[] = { { "rate", &L.rate }, { "ratio", &L.ratio }, { "power", &L.power }, { "channel", &L.channel }, { "lr", &L.lr }, { "baud", &L.baud }, { "half", &L.half }, { "kbps", &L.kbps }, { "ce", &L.ce } };
      int known = 0; for (unsigned i = 0; i < sizeof S / sizeof *S; i++) if (!strcmp(f, S[i].k)) { *S[i].p = v; known = 1; }
      if (!known) return lk_bad(why, wn, "no such setting", all);
    }
    if (!lk_within(L.rate, 25, 1000) || !lk_within(L.ratio, 2, 128) || !lk_within(L.channel, 1, 13) || !lk_within(L.baud, 9600, 3000000) || !lk_within(L.half, 0, 3) || (L.kbps != 250 && L.kbps != 1000 && L.kbps != 2000) || !lk_within(L.ce, 0, 27))
      return lk_bad(why, wn, "a setting out of range", all);
    C->L[C->n++] = L;
  }
  if (!C->bind[0]) return lk_bad(why, wn, "no phrase", "bind=");
  if (!C->n) return lk_bad(why, wn, "no links", "link=");
  for (int i = 0; i < C->n; i++) C->L[i].room = room[C->L[i].kind];
  return 0;
}
#endif
