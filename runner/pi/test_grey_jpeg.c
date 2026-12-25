/* The cameras' small JPEGs (grey_jpeg.c), read back by a reader made from the standard (ITU-T T.81: the markers, the codes, the
 * transform by its definition), which knows nothing of how they were written: pictures of every shape, size and quality come back
 * as near as that quality promises, and a buffer too small for one is left with none.
 *   cc runner/pi/test_grey_jpeg.c runner/pi/grey_jpeg.c -lm && ./a.out */
#include "grey_jpeg.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails, checks;
#define CHECK(ok, ...) do { checks++; if (!(ok)) { fails++; printf("FAIL  "); printf(__VA_ARGS__); printf("\n"); } } while (0)

typedef struct { int first[17], count[17], at[17]; uint8_t of[256]; } table;
static const uint8_t *P, *E; static int bit_n; static unsigned bit_b; static int broken;
static int bit(void) {
  if (!bit_n) { if (P >= E) { broken = 1; return 0; } bit_b = *P++; bit_n = 8; if (bit_b == 255) { if (P >= E || *P) broken = 1; else P++; } }
  return (int)(bit_b >> --bit_n & 1);
}
static int symbol(const table *T) { int c = 0; for (int n = 1; n <= 16; n++) { c = c << 1 | bit(); if (c - T->first[n] < T->count[n] && c >= T->first[n]) return T->of[T->at[n] + c - T->first[n]]; } broken = 1; return 0; }
static int number(int n) { int v = 0; for (int i = 0; i < n; i++) v = v << 1 | bit(); return n && v < 1 << (n - 1) ? v - (1 << n) + 1 : v; }

/* The picture in b: its w x h grey bytes in out, or 0 */
static int read_jpeg(const uint8_t *b, int n, uint8_t *out, int *w, int *h) {
  static table T[2][4]; static double cosine[8][8]; int q[4][64] = { { 0 } }, zz[64], tq = 0, seen = 0; memset(T, 0, sizeof T);
  for (int i = 0, r = 0, c = 0; i < 64; i++) { zz[i] = 8 * r + c; if ((r + c) % 2 == 0) { if (c == 7) r++; else if (!r) c++; else { r--; c++; } } else { if (r == 7) c++; else if (!c) r++; else { r++; c--; } } }
  for (int i = 0; i < 8; i++) for (int k = 0; k < 8; k++) cosine[i][k] = cos((2 * i + 1) * k * M_PI / 16) * (k ? 1 : sqrt(.5)) / 2;
  if (n < 4 || b[0] != 0xFF || b[1] != 0xD8 || b[n - 2] != 0xFF || b[n - 1] != 0xD9) return 0;
  for (int i = 2; i + 4 <= n;) {
    if (b[i] != 0xFF) return 0;
    const int m = b[i + 1], len = b[i + 2] << 8 | b[i + 3], end = i + 2 + len; if (end > n) return 0; int k = i + 4; i = end;
    if (m == 0xDB) while (k < end) { const int id = b[k++]; if (id > 3) return 0; for (int j = 0; j < 64; j++) q[id][zz[j]] = b[k++]; seen |= 1; }
    else if (m == 0xC0) { if (b[k] != 8 || b[k + 5] != 1 || b[k + 7] != 0x11) return 0; *h = b[k + 1] << 8 | b[k + 2]; *w = b[k + 3] << 8 | b[k + 4]; tq = b[k + 8]; seen |= 2; }
    else if (m == 0xC4) while (k < end) {
      const int c = b[k] >> 4, id = b[k] & 15; k++; if (c > 1 || id > 3) return 0; table *H = &T[c][id]; int code = 0, at = 0;
      for (int l = 1; l <= 16; l++) { H->count[l] = b[k + l - 1]; H->first[l] = code; H->at[l] = at; at += H->count[l]; code = (code + H->count[l]) << 1; if (code > 2 << l) return 0; }
      k += 16; memcpy(H->of, b + k, (size_t)at); k += at; seen |= 4;
    } else if (m == 0xDA) {
      if (seen != 7 || b[k] != 1) return 0;
      const table *D = &T[0][b[k + 2] >> 4], *A = &T[1][b[k + 2] & 15]; P = b + end; E = b + n - 2; bit_n = 0; broken = 0; int dc = 0;
      for (int y0 = 0; y0 < *h; y0 += 8) for (int x0 = 0; x0 < *w; x0 += 8) {
        double c[64] = { 0 }; dc += number(symbol(D)); c[0] = dc * q[tq][0];
        for (int j = 1; j < 64; j++) { const int s = symbol(A), z = s >> 4, v = s & 15; if (!v) { if (z != 15) break; j += 15; continue; } j += z; if (j > 63) return 0; c[zz[j]] = number(v) * q[tq][zz[j]]; }
        if (broken) return 0;
        for (int y = 0; y < 8 && y0 + y < *h; y++) for (int x = 0; x < 8 && x0 + x < *w; x++) {
          double s = 128; for (int u = 0; u < 8; u++) for (int v = 0; v < 8; v++) if (c[8 * u + v] != 0) s += c[8 * u + v] * cosine[y][u] * cosine[x][v];
          out[(y0 + y) * *w + x0 + x] = (uint8_t)(s < 0 ? 0 : s > 255 ? 255 : s + .5);
        }
      }
      while (bit_n) if (!bit()) return 0;                    /* (what is left of the last byte: ones) */
      return P == E;
    } else return 0;
  }
  return 0;
}

int main(void) {
  static uint8_t g[320 * 240], back[320 * 240], j[200000]; static const int size[][2] = { { 1, 1 }, { 7, 3 }, { 8, 8 }, { 9, 17 }, { 80, 60 }, { 83, 61 }, { 160, 120 } }, QUALITY[] = { 1, 10, 50, 80, 95, 100 };
  srand(3); int n80 = 0;
  for (int s = 0; s < 7; s++) for (int kind = 0; kind < 6; kind++) for (int k = 0; k < 6; k++) {
    const int w = size[s][0], h = size[s][1], q = QUALITY[k];
    for (int i = 0; i < w * h; i++) { const int x = i % w, y = i / w; g[i] = (uint8_t)(kind == 0 ? rand() & 255 : kind == 1 ? 0 : kind == 2 ? 255 : kind == 3 ? (x + y) % 2 * 255 : kind == 4 ? 255 * i / (w * h) : 128 + 90 * sin(x * .11 + y * .07) + 20 * sin(x * .9 - y * .5)); }
    const int n = grey_jpeg(j, sizeof j, g, w, h, q); int W = 0, H = 0; memset(back, 0, sizeof back);
    const int ok = n > 0 && read_jpeg(j, n, back, &W, &H) && W == w && H == h; CHECK(ok, "%d x %d, kind %d, quality %d: not a picture (%d bytes)", w, h, kind, q, n); if (!ok) continue;
    double e = 0; for (int i = 0; i < w * h; i++) e += (g[i] - back[i]) * (g[i] - back[i]); e = sqrt(e / (w * h));
    const double most = kind == 0 || kind == 3 ? (q == 100 ? 1 : q == 95 ? 4 : 1e9) : (q == 100 ? 1 : q >= 80 ? 4 : q >= 50 ? 6 : 30);   /* (noise is what it leaves out first) */
    CHECK(e <= most, "%d x %d, kind %d, quality %d: off by %.1f", w, h, kind, q, e);
    CHECK(grey_jpeg(j, n, g, w, h, q) == n && grey_jpeg(j, n - 1, g, w, h, q) == -1 && grey_jpeg(j, 100, g, w, h, q) == -1, "room for exactly it, and for less");
    if (s == 6 && kind == 5 && q == 80) n80 = n;
  }
  CHECK(n80 > 500 && n80 < 160 * 120 / 4, "a picture of 160 x 120 at 80: %d bytes", n80); CHECK(grey_jpeg(j, sizeof j, g, 0, 8, 80) == -1, "no picture");
  if (fails) printf("%d of %d JPEG checks FAILED\n", fails, checks); else printf("small JPEGs: all %d checks passed\n", checks); return fails > 0;
}
