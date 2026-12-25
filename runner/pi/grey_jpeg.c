/* A small grey picture as a JPEG file: see grey_jpeg.h. */
#include "grey_jpeg.h"
#include <string.h>

/* the order the numbers of a block go in, and how much each may be off (K.1), row by row */
static const uint8_t ZIGZAG[64] = {
  0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
  35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63 };
static const uint8_t COARSE[64] = {
  16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62,
  18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99 };
/* the codes (K.3, K.5): how many there are of each length, and what they stand for */
static const uint8_t DC_COUNT[16] = { 0, 1, 5, 1, 1, 1, 1, 1, 1 }, DC_FOR[12] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
static const uint8_t AC_COUNT[16] = { 0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 125 }, AC_FOR[162] = {
  0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
  0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
  0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
  0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
  0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
  0xf9, 0xfa };

typedef struct { uint16_t code[256]; uint8_t len[256]; } codes;
typedef struct { uint8_t *p, *end; uint32_t bits; int n, full; } writer;

static void codes_of(codes *C, const uint8_t count[16], const uint8_t *of) {
  unsigned code = 0; int k = 0;
  for (int len = 1; len <= 16; len++, code <<= 1) for (int i = 0; i < count[len - 1]; i++, k++) { C->code[of[k]] = (uint16_t)code++; C->len[of[k]] = (uint8_t)len; }
}
static void byte(writer *W, int v) { if (W->p < W->end) *W->p++ = (uint8_t)v; else W->full = 1; }
static void word(writer *W, int v) { byte(W, v >> 8); byte(W, v & 255); }
static void bytes(writer *W, const uint8_t *b, int n) { for (int i = 0; i < n; i++) byte(W, b[i]); }
/* n bits, at most 16; a 255 among the picture's bytes has a 0 after it */
static void put(writer *W, unsigned v, int n) {
  W->bits = W->bits << n | (v & ((1u << n) - 1)); W->n += n;
  while (W->n >= 8) { const int b = (int)(W->bits >> (W->n - 8) & 255); byte(W, b); if (b == 255) byte(W, 0); W->n -= 8; }
}
/* a number's own bits, after the code that says how many they are */
static int size_of(int v) { int n = 0; for (unsigned a = (unsigned)(v < 0 ? -v : v); a; a >>= 1) n++; return n; }

/* The cosine transform of eight numbers `step` apart (Arai, Agui and Nakajima's: five multiplications; its scale is put right with the
 * rounding, see scale) */
static void dct8(float *d, int step) {
  float *const p[8] = { d, d + step, d + 2 * step, d + 3 * step, d + 4 * step, d + 5 * step, d + 6 * step, d + 7 * step };
  const float s07 = *p[0] + *p[7], d07 = *p[0] - *p[7], s16 = *p[1] + *p[6], d16 = *p[1] - *p[6], s25 = *p[2] + *p[5], d25 = *p[2] - *p[5], s34 = *p[3] + *p[4], d34 = *p[3] - *p[4];
  const float a = s07 + s34, b = s07 - s34, c = s16 + s25, e = s16 - s25, z1 = (e + b) * 0.707106781f;
  *p[0] = a + c; *p[4] = a - c; *p[2] = b + z1; *p[6] = b - z1;
  const float u = d34 + d25, v = d25 + d16, w = d16 + d07, z5 = (u - w) * 0.382683433f, z2 = 0.541196100f * u + z5, z4 = 1.306562965f * w + z5, z3 = v * 0.707106781f, g = d07 + z3, h = d07 - z3;
  *p[5] = h + z2; *p[3] = h - z2; *p[1] = g + z4; *p[7] = g - z4;
}

int grey_jpeg(uint8_t *out, int room, const uint8_t *grey, int w, int h, int quality) {
  static codes DC, AC; static float scale[64]; static uint8_t table[64]; static int made, for_q;
  if (w < 1 || h < 1 || w > 65535 || h > 65535 || room < 1) return -1;
  quality = quality < 1 ? 1 : quality > 100 ? 100 : quality;
  if (!made) { codes_of(&DC, DC_COUNT, DC_FOR); codes_of(&AC, AC_COUNT, AC_FOR); made = 1; }
  if (for_q != quality) {
    static const float K[8] = { 1, 1.387039845f, 1.306562965f, 1.175875602f, 1, 0.785694958f, 0.541196100f, 0.275899379f }; const int s = quality < 50 ? 5000 / quality : 200 - 2 * quality;
    for (int i = 0; i < 64; i++) { int v = (COARSE[i] * s + 50) / 100; v = v < 1 ? 1 : v > 255 ? 255 : v; table[i] = (uint8_t)v; scale[i] = 1.0f / ((float)v * K[i >> 3] * K[i & 7] * 8.0f); }
    for_q = quality;
  }
  writer W = { out, out + room, 0, 0, 0 };
  word(&W, 0xFFD8);
  word(&W, 0xFFDB); word(&W, 67); byte(&W, 0); for (int i = 0; i < 64; i++) byte(&W, table[ZIGZAG[i]]);
  word(&W, 0xFFC0); word(&W, 11); byte(&W, 8); word(&W, h); word(&W, w); byte(&W, 1); byte(&W, 1); byte(&W, 0x11); byte(&W, 0);
  word(&W, 0xFFC4); word(&W, 2 + 17 + 12 + 17 + 162); byte(&W, 0x00); bytes(&W, DC_COUNT, 16); bytes(&W, DC_FOR, 12); byte(&W, 0x10); bytes(&W, AC_COUNT, 16); bytes(&W, AC_FOR, 162);
  word(&W, 0xFFDA); word(&W, 8); byte(&W, 1); byte(&W, 1); byte(&W, 0); byte(&W, 0); byte(&W, 63); byte(&W, 0);
  int before = 0;
  for (int y0 = 0; y0 < h; y0 += 8) for (int x0 = 0; x0 < w; x0 += 8) {
    float d[64]; int16_t q[64];
    for (int y = 0; y < 8; y++) {                            /* (past the edge: the edge again) */
      const uint8_t *r = grey + (size_t)(y0 + y < h ? y0 + y : h - 1) * (size_t)w + x0;
      for (int x = 0; x < 8; x++) d[8 * y + x] = (float)r[x0 + x < w ? x : w - 1 - x0] - 128.0f;
    }
    for (int i = 0; i < 8; i++) dct8(d + 8 * i, 1);
    for (int i = 0; i < 8; i++) dct8(d + i, 8);
    for (int i = 0; i < 64; i++) { const float v = d[ZIGZAG[i]] * scale[ZIGZAG[i]]; q[i] = (int16_t)(v < 0 ? v - 0.5f : v + 0.5f); }
    int v = q[0] - before, n = size_of(v), last = 63, none = 0; before = q[0];
    put(&W, DC.code[n], DC.len[n]); if (n) put(&W, (unsigned)(v < 0 ? v - 1 : v), n);
    while (last && !q[last]) last--;
    for (int i = 1; i <= last; i++) {
      if (!q[i]) { none++; continue; }
      for (; none > 15; none -= 16) put(&W, AC.code[0xF0], AC.len[0xF0]);
      v = q[i]; n = size_of(v); put(&W, AC.code[none << 4 | n], AC.len[none << 4 | n]); put(&W, (unsigned)(v < 0 ? v - 1 : v), n); none = 0;
    }
    if (last < 63) put(&W, AC.code[0], AC.len[0]);
    if (W.full) return -1;
  }
  if (W.n) put(&W, 0x7F, 8 - W.n);                           /* (the last byte filled with ones) */
  word(&W, 0xFFD9);
  return W.full ? -1 : (int)(W.p - out);
}
