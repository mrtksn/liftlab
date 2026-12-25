/* See near_core.h. */
#include "near_core.h"

#define CELLS (NEAR_N * NEAR_N)
static float root(float v) { return __builtin_sqrtf(v); }
static int down(float v) { const int i = (int)v; return (float)i > v ? i - 1 : i; }
static float least(float a, float b) { return a < b ? a : b; }

void near_init(near_map *M) {
  uint8_t *b = (uint8_t *)M; for (uint32_t i = 0; i < sizeof *M; i++) b[i] = 0;
  M->cell = 0.15f; M->r = 0.35f; M->h = 0.2f; M->show[0] = -1; M->dirty = 1;
}

/* A number: its value, *s past it; *ok 0 when there is none */
static float number(const char **s, int *ok) {
  const char *p = *s; while (*p == ' ') p++;
  int neg = 0, any = 0; if (*p == '-') { neg = 1; p++; }
  float v = 0, part = 1; for (; *p >= '0' && *p <= '9'; p++) { v = v * 10 + (float)(*p - '0'); any = 1; }
  if (*p == '.') for (p++; *p >= '0' && *p <= '9'; p++) { part *= 0.1f; v += part * (float)(*p - '0'); any = 1; }
  if (!any || (*p && *p != ' ') || v > 1e6f) *ok = 0;
  *s = p; return neg ? -v : v;
}
static const char *word(const char *s, const char *w) { while (*w) if (*s++ != *w++) return 0; return *s == ' ' || !*s ? s : 0; }
static int digit(char c) { return c >= 'A' && c <= 'Z' ? c - 'A' : c >= 'a' && c <= 'z' ? c - 'a' + 26 : c >= '0' && c <= '9' ? c - '0' + 52 : c == '-' ? 62 : c == '_' ? 63 : -1; }

int near_line(near_map *M, const char *s, double t) {
  const char *a; int ok = 1;
  if ((a = word(s, "body"))) {
    const float r = number(&a, &ok), h = number(&a, &ok); float i[4]; for (int k = 0; k < 4; k++) i[k] = number(&a, &ok);
    if (!ok || !(r > 0) || r > 3 || !(h > 0) || h > 3) { M->bad++; return -1; }
    while (*a == ' ') a++;
    const float look = *a ? number(&a, &ok) : 0; M->look = ok && look >= 1 && look < 65536 ? (int)look : 0;
    M->r = r; M->h = h; for (int k = 0; k < 4; k++) M->show[k] = (int)i[k];
    M->dirty = 1; return 1;
  }
  if ((a = word(s, "goal"))) {
    while (*a == ' ') a++;
    if (word(a, "none")) { M->goal = 0; M->way = 0; return 1; }
    const float x = number(&a, &ok), y = number(&a, &ok); if (!ok) { M->bad++; return -1; }
    if (!M->goal || x != M->gx || y != M->gy) M->dirty = 1;
    M->gx = x; M->gy = y; M->goal = 1; M->goal_t = t; return 1;
  }
  if (word(s, "off")) { for (int i = 0; i < NEAR_L; i++) M->L[i].have = 0; M->lines = 0; M->goal = M->way = 0; M->dirty = 1; return 1; }
  if (!(a = word(s, "map"))) return 0;
  const float cm = number(&a, &ok), kf = number(&a, &ok), ox = number(&a, &ok), oy = number(&a, &ok); while (*a == ' ') a++;
  if (!ok || !(cm >= 2 && cm <= 100)) { M->bad++; return -1; }
  for (const char *p = a; *p; p++) if (digit(*p) < 0) { M->bad++; return -1; }      /* (all of it is right, or none of it is taken) */
  if (cm * 0.01f != M->cell) { M->cell = cm * 0.01f; for (int i = 0; i < NEAR_L; i++) M->L[i].have = 0; }
  const int k = (int)kf; near_layer *L = &M->L[((k % NEAR_L) + NEAR_L) % NEAR_L];
  L->k = k; L->ox = (int)ox; L->oy = (int)oy; L->t = t; L->have = 1;
  int at = 0;
  while (*a && at < CELLS) {
    const int v = digit(*a++); int run = (v & 15) + 1; if ((v & 15) == 15 && *a) run = 16 + digit(*a++);
    for (; run > 0 && at < CELLS; run--) L->c[at++] = (uint8_t)(v >> 4);
  }
  while (at < CELLS) L->c[at++] = NEAR_UNSEEN;
  M->lines++; M->t = t; M->dirty = 1; return 1;
}

/* What the cells at its height are, seen from above: solid where any layer it takes up is, else unseen where any is. */
static void slice(near_map *M, float x, float y, float z) {
  const int k0 = down((z - M->h) / M->cell), k1 = down((z + M->h) / M->cell), cx = down(x / M->cell), cy = down(y / M->cell);
  M->k0 = k0; M->k1 = k1; M->ox = cx - NEAR_N / 2; M->oy = cy - NEAR_N / 2;
  for (int i = 0; i < CELLS; i++) M->flat[i] = 255;
  for (int k = k0; k <= k1; k++) {
    const near_layer *L = &M->L[((k % NEAR_L) + NEAR_L) % NEAR_L]; const int have = L->have && L->k == k;
    for (int j = 0; j < NEAR_N; j++) for (int i = 0; i < NEAR_N; i++) {
      const int a = i + M->ox - L->ox, b = j + M->oy - L->oy, v = have && a >= 0 && b >= 0 && a < NEAR_N && b < NEAR_N ? L->c[b * NEAR_N + a] : NEAR_UNSEEN;
      uint8_t *f = &M->flat[j * NEAR_N + i];
      if (v == NEAR_SOLID || *f == 255) *f = (uint8_t)v;
      else if (*f != NEAR_SOLID && v == NEAR_UNSEEN) *f = NEAR_UNSEEN;
      else if (*f == NEAR_FREE && v == NEAR_LIKELY) *f = NEAR_LIKELY;
    }
  }
  /* where it is, it can be */
  { uint8_t *f = &M->flat[(cy - M->oy) * NEAR_N + cx - M->ox]; if (*f == NEAR_UNSEEN) *f = NEAR_LIKELY; }
  /* how far each cell is from anything solid: over the grid and back (5, 7, 11: within 2 %) */
  const float q = M->cell / 5; float *d = M->d;
  for (int i = 0; i < CELLS; i++) d[i] = M->flat[i] == NEAR_SOLID ? 0 : 1e6f;
  static const int8_t step[8][3] = { { -1, 0, 5 }, { 0, -1, 5 }, { -1, -1, 7 }, { 1, -1, 7 }, { -2, -1, 11 }, { 2, -1, 11 }, { -1, -2, 11 }, { 1, -2, 11 } };
  for (int back = 0; back < 2; back++) for (int n = 0; n < CELLS; n++) {
    const int at = back ? CELLS - 1 - n : n, i = at % NEAR_N, j = at / NEAR_N;
    for (int m = 0; m < 8; m++) {
      const int a = i + (back ? -step[m][0] : step[m][0]), b = j + (back ? -step[m][1] : step[m][1]);
      if (a >= 0 && b >= 0 && a < NEAR_N && b < NEAR_N) d[at] = least(d[at], d[b * NEAR_N + a] + (float)step[m][2] * q);
    }
  }
  /* (from its middle to the near side of what is solid) */
  for (int i = 0; i < CELLS; i++) d[i] = d[i] > M->cell * 0.5f ? d[i] - M->cell * 0.5f : 0;
}
static int cell_at(const near_map *M, float x, float y) {
  const int i = down(x / M->cell) - M->ox, j = down(y / M->cell) - M->oy;
  return i >= 0 && j >= 0 && i < NEAR_N && j < NEAR_N ? j * NEAR_N + i : -1;
}
/* Whether nobody knows that a cell is free. To find its way alone, a drone none of whose cameras looks level doesn't take what is
 * likely free for it either: it saw the floor there, and not what stands out over it. It goes where it has been. */
static int unknown(const near_map *M, int i, int alone) { return M->flat[i] == NEAR_UNSEEN || (alone && !M->look && M->flat[i] == NEAR_LIKELY); }
/* How far from x, y towards (ux, uy) its middle can go: solid 0: until something solid or unseen is as near as it may be; 1: only
 * solid; 2: as 0, on its own (unknown). Nearer than that already, it may still go where that gets less. */
static float reach(const near_map *M, float x, float y, float ux, float uy, float far, int solid) {
  const float step = M->cell * 0.5f; const int at = cell_at(M, x, y); float was = at >= 0 ? M->d[at] : 1e6f, s;
  for (s = step; s <= far; s += step) {
    const int i = cell_at(M, x + ux * s, y + uy * s); if (i < 0) return solid == 1 ? far : s - step;
    if (solid != 1 && unknown(M, i, solid)) return s - step;
    if (M->d[i] < M->r && (M->d[i] < was - 1e-4f || M->flat[i] == NEAR_SOLID || was >= M->r)) return s - step;
    was = M->d[i];
  }
  return far;
}
static int clear_way(const near_map *M, float x, float y, float tx, float ty) {
  const float dx = tx - x, dy = ty - y, L = root(dx * dx + dy * dy); return L < 1e-3f || reach(M, x, y, dx / L, dy / L, L, 2) >= L - M->cell * 0.51f;
}

/* The heap: the cheapest cell on top */
static void heap_put(near_map *M, int c) {
  if (M->heaps >= CELLS * 2) return;
  int i = M->heaps++; while (i) { const int up = (i - 1) / 2; if (M->cost[M->heap[up]] <= M->cost[c]) break; M->heap[i] = M->heap[up]; i = up; }
  M->heap[i] = (int16_t)c;
}
static int heap_take(near_map *M) {
  const int top = M->heap[0], c = M->heap[--M->heaps]; int i = 0;
  for (;;) { int k = 2 * i + 1; if (k >= M->heaps) break; if (k + 1 < M->heaps && M->cost[M->heap[k + 1]] < M->cost[M->heap[k]]) k++; if (M->cost[M->heap[k]] >= M->cost[c]) break; M->heap[i] = M->heap[k]; i = k; }
  M->heap[i] = (int16_t)c; return top;
}
/* The way to the goal, or to where it gets nearest to it. It goes through what nobody has seen too, as three times as far:
 * it may well be free. But it is flown only as far as is known: up to there, to the farthest point that is straight ahead. */
#define UNSEEN_COST 3.f
static void plan(near_map *M, float x, float y) {
  const int start = cell_at(M, x, y); M->way = 0; if (!M->goal || start < 0) return;
  const float roomy = M->r + 2 * M->cell;
  for (int i = 0; i < CELLS; i++) { M->cost[i] = 1e9f; M->from[i] = -1; }
  M->heaps = 0; M->cost[start] = 0; heap_put(M, start);
  const float gx = M->gx / M->cell - (float)M->ox - 0.5f, gy = M->gy / M->cell - (float)M->oy - 0.5f;
  float best = 1e9f, first = 0; int to = start;
  while (M->heaps) {
    const int c = heap_take(M), i = c % NEAR_N, j = c / NEAR_N; if (M->from[c] >= 0 && M->cost[c] >= 1e9f) continue;
    const float ex = (float)i - gx, ey = (float)j - gy, far = root(ex * ex + ey * ey), worth = far + 0.02f * M->cost[c];
    if (c == start) first = far;
    if (worth < best) { best = worth; to = c; }
    if (far < 0.75f) break;
    for (int m = 0; m < 8; m++) {
      static const int8_t di[8] = { 1, -1, 0, 0, 1, 1, -1, -1 }, dj[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
      const int a = i + di[m], b = j + dj[m], n = b * NEAR_N + a; if (a < 0 || b < 0 || a >= NEAR_N || b >= NEAR_N) continue;
      if (M->flat[n] == NEAR_SOLID || (M->d[n] < M->r && !(M->d[c] < M->r && M->d[n] > M->d[c]))) continue;
      const float near = M->d[n] < roomy ? 1 + 3 * (roomy - M->d[n]) / (2 * M->cell) : 1, cost = M->cost[c] + (m < 4 ? 1.f : 1.41421f) * near * (unknown(M, n, 1) ? UNSEEN_COST : 1.f);
      if (cost < M->cost[n] - 1e-4f) { M->cost[n] = cost; M->from[n] = (int16_t)c; heap_put(M, n); }
    }
  }
  /* the last cell before the first unseen one on the way, and where the way goes from there */
  int edge = -1, past = to;
  for (int c = to; c != start && c >= 0; c = M->from[c]) if (unknown(M, c, 1)) edge = M->from[c];
  if (edge >= 0) {
    float all = root((gx - (float)(to % NEAR_N)) * (gx - (float)(to % NEAR_N)) + (gy - (float)(to / NEAR_N)) * (gy - (float)(to / NEAR_N)));
    for (int c = to; c != edge && c >= 0; c = M->from[c]) { const int f = M->from[c]; all += (c - f == 1 || f - c == 1 || c - f == NEAR_N || f - c == NEAR_N) ? 1.f : 1.41421f; }
    int c = to, n = 0; while (c != edge && c >= 0) { c = M->from[c]; n++; }
    c = to; while (n > 3) { c = M->from[c]; n--; } past = c;
    const float ax = ((float)(edge % NEAR_N + M->ox) + 0.5f) * M->cell, ay = ((float)(edge / NEAR_N + M->oy) + 0.5f) * M->cell, bx = ax - x, by = ay - y, near = root(bx * bx + by * by);
    M->left = near + all * M->cell;
    if (edge == start || near < M->cell || reach(M, x, y, bx / near, by / near, near, 2) < 0.5f * M->cell) {
      M->way = 4; M->wx = ((float)(past % NEAR_N + M->ox) + 0.5f) * M->cell; M->wy = ((float)(past / NEAR_N + M->oy) + 0.5f) * M->cell; return;
    }
    to = edge;
  }
  const float tx = ((float)(to % NEAR_N + M->ox) + 0.5f) * M->cell, ty = ((float)(to / NEAR_N + M->oy) + 0.5f) * M->cell;
  const float ex = M->gx - x, ey = M->gy - y, off = root(ex * ex + ey * ey), rx = M->gx - tx, ry = M->gy - ty, rest = root(rx * rx + ry * ry);
  const int there = rest < M->cell && clear_way(M, x, y, M->gx, M->gy);
  if (there || off < M->cell) { M->way = off < M->cell * 0.7f ? 2 : 1; M->wx = M->gx; M->wy = M->gy; M->left = off; return; }
  if (edge < 0 && (to == start || first - rest / M->cell < 1.0f)) { M->way = 3; M->wx = x; M->wy = y; M->left = off; return; }
  int c = to; float len = rest; M->wx = tx; M->wy = ty; int seen = 0;
  while (c != start && c >= 0) {
    const float ax = ((float)(c % NEAR_N + M->ox) + 0.5f) * M->cell, ay = ((float)(c / NEAR_N + M->oy) + 0.5f) * M->cell;
    if (!seen && clear_way(M, x, y, ax, ay)) { M->wx = ax; M->wy = ay; seen = 1; const float dx = ax - x, dy = ay - y; len += root(dx * dx + dy * dy); break; }
    const int f = M->from[c]; if (f < 0) break;
    len += ((c - f == 1 || f - c == 1 || c - f == NEAR_N || f - c == NEAR_N) ? 1.f : 1.41421f) * M->cell;
    if (f == start && !seen) { M->wx = ax; M->wy = ay; }
    c = f;
  }
  M->way = 1; if (edge < 0) M->left = len;
}

void near_step(near_map *M, float x, float y, float z, float c, float s, double t, near_out *O) {
  static const float way[NEAR_DIRS][2] = { { 1, 0 }, { .9238795f, .3826834f }, { .7071068f, .7071068f }, { .3826834f, .9238795f }, { 0, 1 }, { -.3826834f, .9238795f }, { -.7071068f, .7071068f }, { -.9238795f, .3826834f },
    { -1, 0 }, { -.9238795f, -.3826834f }, { -.7071068f, -.7071068f }, { -.3826834f, -.9238795f }, { 0, -1 }, { .3826834f, -.9238795f }, { .7071068f, -.7071068f }, { .9238795f, -.3826834f } };
  uint8_t *b = (uint8_t *)O; for (uint32_t i = 0; i < sizeof *O; i++) b[i] = 0;
  if (M->goal && t - M->goal_t > NEAR_GOAL) M->goal = M->way = 0;
  if (!M->lines) return;
  O->have = 1; O->age = (float)(t - M->t); O->body = M->r; O->look = (float)M->look;
  const float mx = x - M->px, my = y - M->py;
  const int old = M->dirty || t - M->plan_t > 0.5 || mx * mx + my * my > 0.25f * M->cell * M->cell || down((z - M->h) / M->cell) != M->k0 || down((z + M->h) / M->cell) != M->k1;
  if (t < M->plan_t || !M->planned || (old && t - M->plan_t > 0.08)) {   /* (a few milliseconds on a Pi: not with every line) */
    slice(M, x, y, z); plan(M, x, y); M->dirty = 0; M->planned = 1; M->plan_t = t; M->px = x; M->py = y;
  }
  for (int i = 0; i < NEAR_DIRS; i++) {
    const float ux = c * way[i][0] - s * way[i][1], uy = s * way[i][0] + c * way[i][1];
    O->free[i] = reach(M, x, y, ux, uy, NEAR_FAR, 0); O->solid[i] = reach(M, x, y, ux, uy, NEAR_FAR, 1);
  }
  /* the nearest solid cell, as near as its near side */
  float best = NEAR_FAR, bx = 0, by = 0; const float half = M->cell / 2;
  for (int j = 0; j < NEAR_N; j++) for (int i = 0; i < NEAR_N; i++) if (M->flat[j * NEAR_N + i] == NEAR_SOLID) {
    float dx = ((float)(i + M->ox) + 0.5f) * M->cell - x, dy = ((float)(j + M->oy) + 0.5f) * M->cell - y;
    dx = dx > half ? dx - half : dx < -half ? dx + half : 0; dy = dy > half ? dy - half : dy < -half ? dy + half : 0;
    const float far = root(dx * dx + dy * dy); if (far < best) { best = far; bx = dx; by = dy; }
  }
  O->nearest = best; if (best > 1e-3f && best < NEAR_FAR) { O->nf = (c * bx + s * by) / best; O->nl = (-s * bx + c * by) / best; }
  O->way = M->way; O->left = M->left;
  if (M->way == 1 || M->way > 2) {
    const float dx = (M->way == 3 ? M->gx : M->wx) - x, dy = (M->way == 3 ? M->gy : M->wy) - y, L = root(dx * dx + dy * dy);
    if (L > 1e-3f) { O->f = (c * dx + s * dy) / L; O->l = (-s * dx + c * dy) / L; }
  }
}
void near_floats(const near_out *O, float *o) {
  int k = 0; o[k++] = O->age; for (int i = 0; i < NEAR_DIRS; i++) o[k++] = O->free[i]; for (int i = 0; i < NEAR_DIRS; i++) o[k++] = O->solid[i];
  o[k++] = O->nearest; o[k++] = O->nf; o[k++] = O->nl; o[k++] = O->body; o[k++] = (float)O->way; o[k++] = O->f; o[k++] = O->l; o[k++] = O->left; o[k++] = O->look;
}
