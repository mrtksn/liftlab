/*
 * A small grey picture as a JPEG file, for the cameras' live pictures (cam_live.h): a sixth of their bytes at quality 80,
 * and the map made from them is as good (docs/map-navigation.md). Baseline, 8 bits, one component, the standard's own
 * example tables (ITU-T T.81, K.1, K.3 and K.5), so anything that reads JPEG reads it. No library: a Pi Zero makes a
 * 160 x 120 one in about a millisecond.
 */
#ifndef GREY_JPEG_H
#define GREY_JPEG_H
#include <stdint.h>

/* w x h grey bytes, the top row first, into out (room bytes); quality 1 to 100, as everywhere (50: the standard's tables as
 * they are). Its size [bytes], or -1: no room, or no such picture. */
int grey_jpeg(uint8_t *out, int room, const uint8_t *grey, int w, int h, int quality);

#endif
