/* The drone's drivers in code: see drv_core.h. */
#include "drv_core.h"
#include <string.h>

static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
uint32_t drv_split(const uint8_t *p, uint32_t len, uint32_t mark, const uint8_t **part, uint32_t *part_len) {
  *part = 0; *part_len = 0;
  if (len < 8 || get32(p + len - 4) != mark) return len;
  const uint32_t n = get32(p + len - 8);
  if (n == 0 || n > len - 8) return len;     /* (not a part: the program as it is, and its checks say) */
  *part = p + len - 8 - n; *part_len = n;
  return len - 8 - n;
}

/* imu_p0, baro_p40, mag_p10, dev2_p100: what it reads (k for a device) and every how many ms; 0, or −1 */
static int parse(const char *s, int *role, int *k, int *ms) {
  static const struct { const char *name; int role; } roles[] = { { "imu", DRV_IMU }, { "baro", DRV_BARO }, { "mag", DRV_MAG }, { "power", DRV_POWER } };
  *role = 0; *k = 0;
  for (int r = 0; r < 4; r++) { size_t n = strlen(roles[r].name); if (!strncmp(s, roles[r].name, n) && s[n] == '_') { *role = roles[r].role; s += n; break; } }
  if (!*role) {
    if (strncmp(s, "dev", 3) || s[3] < '0' || s[3] > '9') return -1;
    s += 3; while (*s >= '0' && *s <= '9' && *k < 100) *k = *k * 10 + (*s++ - '0');
    if (*k >= DRV_N) return -1;
    *role = DRV_DEV;
  }
  if (s[0] != '_' || s[1] != 'p' || s[2] < '0' || s[2] > '9') return -1;
  s += 2; *ms = 0; while (*s >= '0' && *s <= '9' && *ms < 100000) *ms = *ms * 10 + (*s++ - '0');
  return *s ? -1 : 0;
}
static int fmt(char *o, int n, const char *a, const char *b) {   /* a then b, no C library printf (portable) */
  int k = 0;
  for (; a && *a && k < n - 1; a++) o[k++] = *a;
  for (; b && *b && k < n - 1; b++) o[k++] = *b;
  if (n > 0) o[k] = 0;
  return -1;
}

int drv_load(drv_set *D, uint8_t *img, uint32_t len, float *arena, uint32_t arena_cap, char *why, int whyn) {
  memset(D, 0, sizeof *D); D->P.fn = D->fns; D->P.fn_cap = DRV_N;
  if (len > DRV_IMG_MAX) return fmt(why, whyn, "drivers: the image is too big", 0);
  if (((uintptr_t)img & 3) != 0) return fmt(why, whyn, "drivers: the image isn't aligned", 0);
  int e = rn_load(&D->P, img, len, arena, arena_cap, 0, 0);
  if (e) return fmt(why, whyn, "drivers: ", rn_error_text(e));
  int sizes[DRV_N] = { 0 }, have_dev[DRV_N] = { 0 };
  for (int i = 0; i < D->P.n_fn; i++) {
    const rn_fn *f = &D->P.fn[i]; int role, k, ms;
    if (parse(f->name, &role, &k, &ms)) return fmt(why, whyn, "drivers: a function that isn't one: ", f->name);
    if (D->n >= DRV_N) return fmt(why, whyn, "drivers: too many", 0);
    const int want = role == DRV_IMU ? 7 : role == DRV_BARO ? 2 : role == DRV_MAG ? 4 : 0;
    if (f->n_args != 2 || f->arg_addr[0] >= 0 || f->arg_size[1] != 1 || f->ret_size < 2 || f->ret_size > DRV_OUT_MAX || (want && f->ret_size != want)
        || (role == DRV_POWER && f->ret_size != 3 && f->ret_size != 5 && f->ret_size != 7))
      return fmt(why, whyn, "drivers: not driver(st, dt) → its reading: ", f->name);
    if (role == DRV_DEV) { if (have_dev[k]++) return fmt(why, whyn, "drivers: a device twice: ", f->name); sizes[k] = f->ret_size; }
    else if (drv_find(D, role, 0) >= 0) return fmt(why, whyn, "drivers: two for one sensor: ", f->name);
    else if (role != DRV_IMU && ms == 0) return fmt(why, whyn, "drivers: no rate: ", f->name);
    drv_fn *d = &D->f[D->n++]; d->fi = (int16_t)i; d->role = (int16_t)role; d->k = (int16_t)k; d->size = (int16_t)f->ret_size;
    d->period_us = (uint32_t)ms * 1000u; d->last_us = 0;
  }
  for (int k = 0; k < DRV_N; k++) {               /* the devices: dev0, dev1, … each once, in order */
    if (!have_dev[k]) { for (int j = k + 1; j < DRV_N; j++) if (have_dev[j]) return fmt(why, whyn, "drivers: the devices aren't dev0, dev1, … in order", 0); break; }
    D->dev_floats += sizes[k];
  }
  float worst = 0; e = rn_selftest(&D->P, img, len, 1e-2f, &worst);
  if (e) return fmt(why, whyn, "drivers: ", rn_error_text(e));
  D->img = img; D->arena = arena; D->len = len;
  return 0;
}
int drv_find(const drv_set *D, int role, int k) {
  for (int i = 0; i < D->n; i++) if (D->f[i].role == role && (role != DRV_DEV || D->f[i].k == k)) return i;
  return -1;
}
int drv_due(const drv_set *D, int i, int64_t now_us) {
  const drv_fn *d = &D->f[i];
  if (!d->period_us) return d->role == DRV_IMU;
  return !d->last_us || now_us - d->last_us >= (int64_t)d->period_us - 500;   /* (half a ms early: a 1 ms loop's jitter) */
}
int drv_run(drv_set *D, int i, int64_t now_us, int (*bus)(void *, int, int, const uint8_t *, int, uint8_t *, int), void *ctx,
            float *out, const char **why) {
  drv_fn *d = &D->f[i]; const rn_fn *f = &D->P.fn[d->fi]; float *A = D->P.arena;
  *why = 0;
  const float dt = d->last_us ? (float)(now_us - d->last_us) * 1e-6f : (d->period_us ? (float)d->period_us * 1e-6f : 0.001f);
  d->last_us = now_us ? now_us : 1;
  A[f->arg_addr[1]] = dt;
  D->P.bus = bus; D->P.bus_ctx = ctx; D->P.dbg = 0;
  const int e = rn_run(&D->P, d->fi);
  D->P.bus = 0; D->runs++;
  if (e) { D->traps++; for (int j = 0; j < d->size; j++) out[j] = 0; if (!d->said) { d->said = 1; *why = rn_error_text(e); } drv_restart(D, i); return -1; }
  const float *r = A + f->ret_addr; int ok = r[0] != 0;
  for (int j = 1; ok && j < d->size; j++) if (!(r[j] == r[j] && r[j] < 3.0e38f && r[j] > -3.0e38f)) ok = 0;
  for (int j = 0; j < d->size; j++) out[j] = ok ? (j ? r[j] : 1) : 0;
  return ok;
}
void drv_restart(drv_set *D, int i) {
  const rn_fn *f = &D->P.fn[D->f[i].fi]; float *A = D->P.arena;
  for (int k = 0; k < f->n_state; k++) {
    const rn_field *F = &f->state[k];
    A[F->flag] = 0;
    if (F->addr >= 0) memset(A + F->addr, 0, (size_t)F->size * sizeof(float));
  }
}
