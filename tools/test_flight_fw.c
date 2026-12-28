/* The whole flight firmware (runner/fc/esp32/main) on a computer, from power-on to a robot that moves: LiftLab's own wiring
 * lines and uploads (tools/test_flight_fw.js) come over the link, and at its pins are a servo, a gear motor with an
 * encoder, two Feetech servos and two Damiao motors, and on the sensors' bus an INA3221 whose driver is in code, written
 * here from their makers' manuals. Then the shipped robot that drives, with its own program: two gear motors with encoders
 * that carry it over a floor, and its gyro. And the one that balances, on an ESP32-S3: six Damiao motors on one CAN bus hold
 * a weight up over two wheels, which falls unless their torques come in time.
 *
 * ESP-IDF is stood in for (tools/esp-stubs, below). The tasks are threads of which one runs at a time, on a clock that only
 * goes on when they all wait, so a run is the same every time. Each core runs its task of the highest priority; which core
 * goes next, and where one task is interrupted by another, is drawn from a seed. Every start is a process of its own: the
 * flash, the saved wiring and the motors outlive it.
 *   the build: tools/test.py flight_fw;  ./a.out FILE BOARD [seeds]
 * FW_LOG=FILE keeps what the firmware prints, FW_SAY=1 says where the robot is beside where its program says it is. */
#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "driver/twai.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "driver/usb_serial_jtag.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_board.h"
#include "hw.h"
#include "mot_core.h"
#include "rn_link.h"
#include "rt_core.h"
#undef free

void app_main(void);

/* ── what outlives a start ── */
typedef struct { uint8_t id, r[80]; double pos, seen; int silent; uint32_t writes, reads; } sts;              /* [steps] */
typedef struct { uint8_t id, master; int on, silent; double pos, seen, a, v, kp, kd, tq, w, span; int carries; uint32_t frames, offs; } damiao;   /* carries: a wheel's, its shaft goes as the robot rolls (w [rad/s]) */
typedef struct {
  uint8_t flash[64 * 1024]; hw_config nvs; int saved, erased;
  sts S[2]; damiao D[6]; int one_wire, shorted, late;   /* the board hears itself; the CAN bus shorted; [us] a servo's answer comes this late */
  double wheel[2], turned[2];      /* the gear motors' shafts [rad] when they were last looked at, and as far as their encoders have counted */
  double speed[2], x, y, yaw, slope;   /* a robot on them: how fast they turn [rad/s], where it is [m, rad], the slope it is on [rad] */
  double lean, leans, rolls, at_x;     /* the one that balances: how its body leans forwards [rad, rad/s], and rolls [m/s, m] */
  int ina_silent; uint16_t ina_set; uint32_t ina_reads;
  size_t before; int starts; int64_t took;
} world;
static world *W;

/* ── checks ── */
static const char *CHIP = "", *LOGF = "/dev/null", *STAGE = ""; static uint32_t SEED;
static void complain(int line, const char *fmt, ...);
#define FAIL(...) complain(__LINE__, __VA_ARGS__)
#define CHECK(c, ...) do { if (!(c)) complain(__LINE__, __VA_ARGS__); } while (0)

/* ── tasks and the clock ── */
#define WORLD 2                    /* the core the world outside runs on: the Pi, by the test's script */
struct test_task { char name[16]; void (*f)(void *); void *arg; int prio, core, takes, dead, uart; int64_t wake; uint32_t notice; pthread_t th; pthread_cond_t cv; };
static struct test_task T[12], *cur; static int n_tasks, asleep; static pthread_mutex_t G = PTHREAD_MUTEX_INITIALIZER;
static int64_t now; static uint32_t dice;
static uint32_t draw(uint32_t n) { dice ^= dice << 13; dice ^= dice >> 17; dice ^= dice << 5; return dice % n; }
static int ready(const struct test_task *t) { return !t->dead && (t->wake <= now || (t->takes && t->notice)); }
static struct test_task *choose(void) {
  for (;;) {
    struct test_task *best[3] = { 0 }, *can[3]; int n = 0; int64_t next = INT64_MAX;
    for (int i = 0; i < n_tasks; i++) { struct test_task *t = &T[i]; if (ready(t)) { if (!best[t->core] || t->prio > best[t->core]->prio) best[t->core] = t; } else if (!t->dead && t->wake < next) next = t->wake; }
    for (int k = 0; k < 3; k++) if (best[k]) can[n++] = best[k];
    if (n) return can[n > 1 ? draw((uint32_t)n) : 0];
    CHECK(next < INT64_MAX, "every task waits for another");
    now = next;
  }
}
static void turn(void) {
  struct test_task *me = cur, *nx = choose(); if (nx == me) return;
  CHECK(!asleep || nx->core == WORLD || !strcmp(nx->name, "link"), "%s runs while the board sleeps", nx->name);
  cur = nx; pthread_cond_signal(&nx->cv); while (cur != me) pthread_cond_wait(&me->cv, &G);
}
static void until(int64_t t) { cur->wake = t; turn(); cur->wake = 0; }
/* A place where another task can come in: one above it on its core always does, one on the other core now and then */
static void place(void) {
  if (!cur) return;
  for (int i = 0; i < n_tasks; i++) if (T[i].core == cur->core && T[i].prio > cur->prio && ready(&T[i])) { turn(); return; }
  if (!draw(4)) turn();
}
void test_left_critical(void) { place(); }
static void spend(int us) { now += us; place(); }
static void *body(void *p) {
  struct test_task *t = p; pthread_mutex_lock(&G); while (cur != t) pthread_cond_wait(&t->cv, &G);
  t->f(t->arg); t->dead = 1; cur = choose(); pthread_cond_signal(&cur->cv); pthread_mutex_unlock(&G); return 0;
}
static struct test_task *start(void (*f)(void *), const char *name, void *arg, int prio, int core) {
  assert(n_tasks < 12); struct test_task *t = &T[n_tasks++]; snprintf(t->name, sizeof t->name, "%s", name); t->f = f; t->arg = arg; t->prio = prio; t->core = core; t->uart = -1; pthread_cond_init(&t->cv, 0);
  pthread_attr_t a; pthread_attr_init(&a); pthread_attr_setstacksize(&a, 8 << 20); assert(!pthread_create(&t->th, &a, body, t)); return t;
}
BaseType_t xTaskCreatePinnedToCore(void (*f)(void *), const char *name, uint32_t stack, void *arg, UBaseType_t prio, TaskHandle_t *h, BaseType_t core) {
  (void)stack; struct test_task *t = start(f, name, arg, (int)prio, core); if (h) *h = t;
  place(); return pdPASS;
}
static int64_t ticks(TickType_t t) { return t == portMAX_DELAY ? INT64_MAX : (now / 1000 + t) * 1000; }   /* (a wait of n ticks ends with the nth tick from here) */
void vTaskDelay(TickType_t t) { spend(1); if (t) until(ticks(t)); }
void vTaskDelayUntil(TickType_t *last, TickType_t period) { spend(1); *last += period; if ((int64_t)*last * 1000 > now) until((int64_t)*last * 1000); }
TickType_t xTaskGetTickCount(void) { return (TickType_t)(now / 1000); }
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t wait) {
  spend(1); struct test_task *me = cur; me->takes = 1; if (!me->notice && wait) until(ticks(wait));
  me->takes = 0; const uint32_t n = me->notice; me->notice = clear || !n ? 0 : n - 1; return n;
}
BaseType_t xTaskNotifyGive(TaskHandle_t h) { h->notice++; spend(1); return pdPASS; }
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t h) { (void)h; return 1234; }
int64_t esp_timer_get_time(void) { spend(1); return now; }
void esp_restart(void) { fflush(stdout); W->took += now; _exit(77); }

/* ── memory ── */
static size_t heap_cap = 280000, heap_now;
static int ram(uint32_t caps) { return !(caps & MALLOC_CAP_SPIRAM); }
void *heap_caps_malloc(size_t n, uint32_t caps) {
  if (!ram(caps) || heap_now + n + 16 > heap_cap) return NULL;
  size_t *p = malloc(n + 16); p[0] = n; p[1] = 0xA110C; heap_now += n + 16; memset(p + 2, 0xA5, n); return p + 2;
}
void *heap_caps_calloc(size_t k, size_t n, uint32_t caps) { void *p = heap_caps_malloc(k * n, caps); return p ? memset(p, 0, k * n) : p; }
void test_free(void *p) { if (!p) return; size_t *q = (size_t *)p - 2; CHECK(q[1] == 0xA110C, "freed what wasn't given"); heap_now -= q[0] + 16; q[1] = 0; free(q); }
size_t heap_caps_get_free_size(uint32_t caps) { return ram(caps) ? heap_cap - heap_now : 0; }
size_t heap_caps_get_total_size(uint32_t caps) { return ram(caps) ? heap_cap : 0; }
size_t heap_caps_get_largest_free_block(uint32_t caps) { return ram(caps) ? (heap_cap - heap_now) / 2 : 0; }
static esp_partition_t part = { sizeof W->flash };
const esp_partition_t *esp_partition_find_first(esp_partition_type_t t, esp_partition_subtype_t s, const char *label) { (void)s; return t == 0x40 && !strcmp(label, "prog") ? &part : NULL; }
esp_err_t esp_partition_read(const esp_partition_t *p, size_t at, void *b, size_t n) { if (at + n > p->size) return ESP_FAIL; memcpy(b, W->flash + at, n); return ESP_OK; }
esp_err_t esp_partition_write(const esp_partition_t *p, size_t at, const void *b, size_t n) { if (at + n > p->size) return ESP_FAIL; for (size_t i = 0; i < n; i++) W->flash[at + i] &= ((const uint8_t *)b)[i]; spend(2000); return ESP_OK; }
esp_err_t esp_partition_erase_range(const esp_partition_t *p, size_t at, size_t n) { if (at % 4096 || n % 4096 || at + n > p->size) return ESP_FAIL; memset(W->flash + at, 0xFF, n); W->erased++; spend(5000); return ESP_OK; }
esp_err_t nvs_flash_init(void) { return ESP_OK; }
esp_err_t nvs_flash_erase(void) { return ESP_OK; }
const esp_app_desc_t *esp_app_get_description(void) { static const esp_app_desc_t d = { "abc1234" }; return &d; }
const char *esp_err_to_name(esp_err_t e) { return e ? "ESP_FAIL" : "ESP_OK"; }

/* ── pins and PWM ── */
static int pin_level[64], pin_out[64];
int gpio_set_level(int pin, int level) { assert(pin >= 0 && pin < 64); pin_level[pin] = level; return ESP_OK; }
int gpio_get_level(int pin) { (void)pin; return 1; }
int gpio_set_pull_mode(int pin, int pull) { (void)pin; (void)pull; return ESP_OK; }
int gpio_set_direction(int pin, int mode) { pin_out[pin] = mode == GPIO_MODE_OUTPUT; return ESP_OK; }
int gpio_pullup_en(int pin) { (void)pin; return ESP_OK; }
int gpio_sleep_sel_dis(int pin) { (void)pin; return ESP_OK; }
int gpio_wakeup_enable(int pin, int kind) { (void)pin; (void)kind; return ESP_OK; }
int gpio_wakeup_disable(int pin) { (void)pin; return ESP_OK; }
static struct { int on, pin, timer, level; uint32_t duty, set; } pwm_ch[2][SOC_LEDC_CHANNEL_NUM]; static struct { int hz, bits; } pwm_t[2][4];
int ledc_timer_config(const ledc_timer_config_t *c) { pwm_t[c->speed_mode][c->timer_num].hz = (int)c->freq_hz; pwm_t[c->speed_mode][c->timer_num].bits = c->duty_resolution; return ESP_OK; }
int ledc_channel_config(const ledc_channel_config_t *c) { assert(c->channel < SOC_LEDC_CHANNEL_NUM); pwm_ch[c->speed_mode][c->channel].on = 1; pwm_ch[c->speed_mode][c->channel].pin = c->gpio_num; pwm_ch[c->speed_mode][c->channel].timer = c->timer_sel; pwm_ch[c->speed_mode][c->channel].level = -1; pwm_ch[c->speed_mode][c->channel].duty = pwm_ch[c->speed_mode][c->channel].set = c->duty; return ESP_OK; }
int ledc_set_duty(ledc_mode_t m, ledc_channel_t ch, uint32_t duty) { pwm_ch[m][ch].set = duty; return ESP_OK; }
int ledc_update_duty(ledc_mode_t m, ledc_channel_t ch) { pwm_ch[m][ch].duty = pwm_ch[m][ch].set; pwm_ch[m][ch].level = -1; return ESP_OK; }
int ledc_stop(ledc_mode_t m, ledc_channel_t ch, uint32_t idle) { pwm_ch[m][ch].level = (int)idle; return ESP_OK; }
/* How long a pin is high, as a share of the time; and a servo's pulse [us] */
static double high(int pin) {
  for (int m = 0; m < 2; m++) for (int c = 0; c < SOC_LEDC_CHANNEL_NUM; c++) if (pwm_ch[m][c].on && pwm_ch[m][c].pin == pin) return pwm_ch[m][c].level >= 0 ? pwm_ch[m][c].level : pwm_ch[m][c].duty / (double)(1 << pwm_t[m][pwm_ch[m][c].timer].bits);
  return pin >= 0 ? pin_level[pin] : 0;
}
static double pulse(int pin) { return high(pin) * 20000; }

/* ── the robot's wiring, by the names of its motors ── */
typedef struct { char name[24], set[48][128], out[16][24], show[40][32], knob[RT_KNOB_MAX][24]; float value[RT_KNOB_MAX]; int n_set, n_out, n_show, n_knob, drive[16][4], devs, counts; uint32_t cover; double radius, track, top, full, about, body[4], weights[3], bone, bend, tyre, side, wheel_span; char log[512][100]; uint8_t *up; uint32_t up_n; } design;
static design DS[8], *wired; static int n_ds;   /* wired: the one whose wiring the board has */
static design *the(const char *name) { for (int i = 0; i < n_ds; i++) if (!strcmp(DS[i].name, name)) return &DS[i]; FAIL("no design %s", name); return 0; }
static int out_of(const char *motor) { const design *d = wired; for (int i = 0; i < d->n_out; i++) if (!strcmp(d->out[i], motor)) return i; return -1; }
static int wire_pin(const char *motor, int k) { const int i = out_of(motor); return i < 0 ? -1 : wired->drive[i][1 + k]; }

/* ── the gear motors' shafts, and their encoders at the counter's inputs ── */
static const char *const SHAFTS[2][2] = { { "Wheel" }, { "Left_motor", "Right_motor" } };   /* by encoder: the robot with a motor of every kind; the one that drives */
struct pcnt_chan_t { int edge, level, pos, neg, hi, lo, unit; };
struct pcnt_unit_t { int lo, hi, count, chans, on; struct pcnt_chan_t ch[2]; };
static struct pcnt_unit_t PU[8]; static int n_pu, enc_state4[2];
static void enc_step(int e, int dir) {      /* a step of the shaft: one of the two signals changes. Forward: A leads B */
  static const int A[4] = { 0, 1, 1, 0 }, B[4] = { 0, 0, 1, 1 }; const int was = enc_state4[e], is = (was + dir + 4) & 3; enc_state4[e] = is;
  const int pa = W->nvs.enc_pin[0][e], pb = W->nvs.enc_pin[1][e];
  for (int u = 0; u < n_pu; u++) for (int c = 0; c < PU[u].chans && PU[u].on; c++) {
    const struct pcnt_chan_t *h = &PU[u].ch[c]; if (h->edge != pa && h->edge != pb) continue;
    const int e0 = h->edge == pa ? A[was] : B[was], e1 = h->edge == pa ? A[is] : B[is], l = h->level == pb ? B[is] : A[is];
    if (e0 == e1) continue;
    const int act = e1 ? h->pos : h->neg, way = act == PCNT_CHANNEL_EDGE_ACTION_INCREASE ? 1 : act == PCNT_CHANNEL_EDGE_ACTION_DECREASE ? -1 : 0, lv = l ? h->hi : h->lo;
    PU[u].count += lv == PCNT_CHANNEL_LEVEL_ACTION_KEEP ? way : lv == PCNT_CHANNEL_LEVEL_ACTION_INVERSE ? -way : 0;
    if (PU[u].count >= PU[u].hi || PU[u].count <= PU[u].lo) PU[u].count = 0;
  }
}
static int64_t wheel_at;
/* A motor's part of full, by how its bridge is wired: two PWMs, or a PWM and a line that is high the other way */
static double drive_at(const char *motor) {
  const int i = out_of(motor), a = wire_pin(motor, 0), b = wire_pin(motor, 1); if (i < 0) return 0;
  return wired->drive[i][0] == HW_DRIVE_PWM_DIR ? high(a) * (high(b) > 0.5 ? -1 : 1) : high(a) - high(b);
}
static double wheel_drive(void) { return drive_at("Wheel"); }
#define DRIVES (wired->radius > 0)   /* a robot that drives: its wheels carry it, the right one's motor the other way round */
#define SPEED (wired->radius * (W->speed[0] - W->speed[1]) / 2)               /* ahead [m/s] */
#define TURNING (-wired->radius * (W->speed[0] + W->speed[1]) / wired->track)   /* to its left [rad/s] */
static void wheel_run(void) {
  const double dt = (double)(now - wheel_at) * 1e-6, per = 2 * M_PI / wired->counts; wheel_at = now;
  for (int e = 0; e < 2; e++) {
    const char *motor = SHAFTS[DRIVES][e]; if (!motor || out_of(motor) < 0) continue;
    /* On a slope each wheel is pulled back, at 90° by a third of its motor's stall, and nothing but its motor holds it. It takes 40 ms to follow */
    double to = drive_at(motor) * wired->top / wired->full, w = to;
    if (DRIVES) { to -= (e ? -1 : 1) * wired->top / 3 * sin(W->slope); w = W->speed[e]; W->speed[e] = to + (w - to) * exp(-dt / 0.04); w = (w + W->speed[e]) / 2; }
    W->wheel[e] += w * dt;
    while (W->turned[e] + per <= W->wheel[e]) { W->turned[e] += per; enc_step(e, 1); }
    while (W->turned[e] - per >= W->wheel[e]) { W->turned[e] -= per; enc_step(e, -1); }
  }
  if (DRIVES) { W->yaw += TURNING * dt; W->x += SPEED * cos(W->yaw) * dt; W->y += SPEED * sin(W->yaw) * dt; }
}
esp_err_t pcnt_new_unit(const pcnt_unit_config_t *c, pcnt_unit_handle_t *u) { if (n_pu >= (int)LB_ENCODERS) return ESP_FAIL; PU[n_pu] = (struct pcnt_unit_t){ .lo = c->low_limit, .hi = c->high_limit }; *u = &PU[n_pu++]; return ESP_OK; }
esp_err_t pcnt_new_channel(pcnt_unit_handle_t u, const pcnt_chan_config_t *c, pcnt_channel_handle_t *ch) { assert(u->chans < 2); *ch = &u->ch[u->chans++]; (*ch)->edge = c->edge_gpio_num; (*ch)->level = c->level_gpio_num; return ESP_OK; }
esp_err_t pcnt_unit_set_glitch_filter(pcnt_unit_handle_t u, const pcnt_glitch_filter_config_t *c) { return !u->on && c->max_glitch_ns < 12000 ? ESP_OK : ESP_FAIL; }
esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t c, pcnt_channel_edge_action_t pos, pcnt_channel_edge_action_t neg) { c->pos = pos; c->neg = neg; return ESP_OK; }
esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t c, pcnt_channel_level_action_t high_, pcnt_channel_level_action_t low) { c->hi = high_; c->lo = low; return ESP_OK; }
static int pcnt_enabled; esp_err_t pcnt_unit_enable(pcnt_unit_handle_t u) { (void)u; pcnt_enabled = 1; return ESP_OK; }
esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t u) { u->count = 0; return ESP_OK; }
esp_err_t pcnt_unit_start(pcnt_unit_handle_t u) { if (!pcnt_enabled) return ESP_ERR_INVALID_STATE; wheel_at = now; u->on = 1; return ESP_OK; }
esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t u, int *n) { wheel_run(); *n = u->count; return ESP_OK; }

/* ── the Feetech servos (their protocol manual and memory table) ── */
#define TURN (4096 / (2 * M_PI))
static int sword(const uint8_t *r, int bit) { const int w = r[0] | r[1] << 8; return w & 1 << bit ? -(w & ((1 << bit) - 1)) : w; }
static void put_word(uint8_t *r, double v, int bit) { int m = (int)lround(fabs(v)); if (m >= 1 << bit) m = (1 << bit) - 1; if (v < 0) m |= 1 << bit; r[0] = m & 255; r[1] = m >> 8 & 255; }
static double sts_speed(sts *s) {    /* [steps/s] as it is driven now */
  if (s->r[40] != 1) return 0;
  if (s->r[33] == 1) return sword(s->r + 46, 15);
  const double off = sword(s->r + 42, 15) - s->pos; return off > 3 ? 3000 : off < -3 ? -3000 : 0;
}
static void sts_run(sts *s) {
  const double dt = ((double)now - s->seen) * 1e-6; s->seen = (double)now; if (!(dt > 0 && dt < 100)) return;
  const double v = sts_speed(s), g = sword(s->r + 42, 15); double to = s->pos + v * dt;
  if (s->r[33] != 1 && v != 0 && (v > 0) == (to > g)) to = g;
  s->pos = to;
}
static int sts_hears(sts *s, const uint8_t *p, int n, uint8_t *a) {
  int sum = 0; if (s->silent || n < 6 || p[0] != 0xFF || p[1] != 0xFF || p[2] != s->id || p[3] != n - 4) return 0;
  for (int i = 2; i < n - 1; i++) sum += p[i];
  CHECK((uint8_t)~sum == p[n - 1], "a packet to the servos with a wrong sum");
  sts_run(s); int k = 0, m = 0; uint8_t data[64];
  if (p[4] == 3) { CHECK(p[5] >= 5, "wrote what a servo doesn't let be written: %d", p[5]); for (int i = 6; i < n - 1; i++) s->r[p[5] + i - 6] = p[i]; s->writes++; }
  else if (p[4] == 2) { double pos = fmod(s->pos, 4096); if (pos < 0) pos += 4096; put_word(s->r + 56, pos, 15); put_word(s->r + 58, sts_speed(s), 15); put_word(s->r + 60, 0, 10); for (m = 0; m < p[6]; m++) data[m] = s->r[p[5] + m]; s->reads++; }
  else FAIL("a servo instruction %d", p[4]);
  a[k++] = 0xFF; a[k++] = 0xFF; a[k++] = s->id; a[k++] = (uint8_t)(m + 2); a[k++] = 0; for (int i = 0; i < m; i++) a[k++] = data[i];
  for (sum = 0, m = 2; m < k; m++) sum += a[m];
  a[k++] = (uint8_t)~sum; return k;
}

/* ── the UARTs: what comes in is there once a pause of two characters follows it (or 120 bytes) ── */
#define UQ 65536
typedef struct { int up, baud, tx, rx, dir, half; uint8_t q[UQ]; int64_t at[UQ], wired[UQ]; uint32_t w, r; int64_t busy; } uart;
static uart U[3]; static int clashes, bus_writes, asked[2];
static void heard_on(int port, uint8_t b, int64_t wired, int64_t at) {
  uart *u = &U[port]; assert(u->w - u->r < UQ); u->q[u->w % UQ] = b; u->wired[u->w % UQ] = wired; u->at[u->w % UQ] = at; u->w++;
  for (int i = 0; i < n_tasks; i++) if (T[i].uart == port && T[i].wake > at) T[i].wake = at;
}
esp_err_t uart_driver_install(uart_port_t p, int rx, int tx, int queue, void *q, int flags) { (void)rx; (void)tx; (void)queue; (void)q; (void)flags; if (U[p].up) return ESP_FAIL; U[p].up = 1; U[p].dir = U[p].tx = U[p].rx = -1; return ESP_OK; }
esp_err_t uart_param_config(uart_port_t p, const uart_config_t *c) { U[p].baud = c->baud_rate; return ESP_OK; }
esp_err_t uart_set_baudrate(uart_port_t p, uint32_t baud) { U[p].baud = (int)baud; return ESP_OK; }
esp_err_t uart_set_pin(uart_port_t p, int tx, int rx, int rts, int cts) { (void)cts; U[p].tx = tx; U[p].rx = rx; U[p].dir = rts; return ESP_OK; }
esp_err_t uart_set_mode(uart_port_t p, int mode) { U[p].half = mode == UART_MODE_RS485_HALF_DUPLEX; return ESP_OK; }
esp_err_t uart_set_rx_timeout(uart_port_t p, uint8_t symbols) { (void)p; CHECK(symbols == 2, "the bus's pause"); return ESP_OK; }
void uart_vfs_dev_use_driver(int port) { (void)port; }
int uart_read_bytes(uart_port_t p, void *b, uint32_t n, TickType_t wait) {
  uart *u = &U[p]; uint8_t *o = b; uint32_t got = 0; assert(u->up); spend(2); int64_t end = ticks(wait);
  while (got < n) {
    int some = 0; while (got < n && u->r != u->w && u->at[u->r % UQ] <= now) { o[got++] = u->q[u->r++ % UQ]; some = 1; }
    if (some) end = ticks(wait);     /* (each piece that comes starts the wait again, as in the driver) */
    if (got == n || now >= end) break;
    const int64_t next = u->r != u->w ? u->at[u->r % UQ] : INT64_MAX; cur->uart = p; until(next < end ? next : end); cur->uart = -1;
  }
  return (int)got;
}
esp_err_t uart_flush_input(uart_port_t p) { while (U[p].r != U[p].w && U[p].wired[U[p].r % UQ] <= now) U[p].r++; spend(2); return ESP_OK; }
esp_err_t uart_get_buffered_data_len(uart_port_t p, size_t *n) { *n = 0; for (uint32_t r = U[p].r; r != U[p].w && U[p].at[r % UQ] <= now; r++) (*n)++; return ESP_OK; }
esp_err_t uart_wait_tx_done(uart_port_t p, TickType_t wait) { const int64_t end = ticks(wait), done = U[p].busy; if (done > now) until(done < end ? done : end); return done <= now ? ESP_OK : ESP_ERR_TIMEOUT; }
static void pi_hears(const uint8_t *b, size_t n);
static int link_port(void) { return U[1].up && LB_LINK_UART == 1 ? 1 : 0; }
int uart_write_bytes(uart_port_t p, const void *b, size_t n) {
  if (p != LB_BUS_UART || (LB_LINK_UART < 0 && p == 0)) { if (p == link_port()) pi_hears(b, n); spend(3); return (int)n; }
  /* the motors' bus: out it goes, back comes what the line hears */
  uart *u = &U[p]; const double us = 1e7 / u->baud; static uint8_t line[256]; static double t[256]; int k = 0; assert(u->up && n <= 64);
  if (u->busy > now) clashes++;      /* (somebody still talks) */
  if (u->tx < 0 || u->baud != 1000000) FAIL("the servo bus isn't set up");
  const double from = (double)now, end = from + (double)n * us; bus_writes++; for (int i = 0; i < 2; i++) asked[i] += n > 2 && ((const uint8_t *)b)[2] == W->S[i].id;
  if (W->one_wire && !u->half) for (size_t i = 0; i < n; i++) { line[k] = ((const uint8_t *)b)[i]; t[k++] = from + (double)(i + 1) * us; }
  double done = end;
  for (int s = 0; s < 2; s++) {
    uint8_t a[80]; const int m = sts_hears(&W->S[s], b, (int)n, a); const double t0 = end + W->late + 20 + draw(300);
    for (int i = 0; i < m; i++) { line[k] = a[i]; t[k++] = done = t0 + (i + 1) * us; }
  }
  for (int i = 0; i < k; i++) { int e = i; while (e + 1 < k && t[e + 1] - t[e] < 3 * us) e++; heard_on(p, line[i], (int64_t)t[i], (int64_t)(t[e] + 2 * us) + 12); }
  u->busy = (int64_t)(done > end ? done : end); spend(4); return (int)n;
}
esp_err_t usb_serial_jtag_driver_install(usb_serial_jtag_driver_config_t *c) { (void)c; return ESP_OK; }
int usb_serial_jtag_read_bytes(void *b, uint32_t n, TickType_t wait) { (void)b; (void)n; (void)wait; return 0; }
int usb_serial_jtag_write_bytes(const void *b, size_t n, TickType_t wait) { (void)b; (void)n; (void)wait; return 0; }
bool usb_serial_jtag_is_connected(void) { return false; }

/* ── the CAN bus and the Damiao motors on it (their MIT mode) ── */
static twai_state_t can_state; static int can_in, can_waiting; static int64_t can_alert_at = INT64_MAX; static uint32_t can_alerts; static uint32_t can_said, can_opened;
static twai_message_t cq[64], cw[3]; static int64_t cq_at[64], cw_at[3]; static uint32_t cq_w, cq_r, can_stale;
static double unshare(int n, double span, int steps) { return (n / (double)steps * 2 - 1) * span; }
static int share(double x, double span, int steps) { double y = (x + span) / (2 * span); return (int)lround((y < 0 ? 0 : y > 1 ? 1 : y) * steps); }
static double dm_speed(const damiao *d) { if (d->carries) return d->w; if (!d->on) return 0; if (d->kp > 0) { const double v = (d->a - d->pos) * 20; return v > 30 ? 30 : v < -30 ? -30 : v; } return d->kd > 0 ? d->v : 0; }
static void dm_run(damiao *d) { const double dt = ((double)now - d->seen) * 1e-6; d->seen = (double)now; if (d->carries || !(dt > 0 && dt < 100)) return; for (double t = dt; t > 0; t -= 0.002) d->pos += dm_speed(d) * (t < 0.002 ? t : 0.002); }
/* The robot that balances: its weight over its two wheels, a pendulum on a cart, and nothing holds it up but their motors' torque.
 * How far over them it is comes from its legs, as their motors have them. Folded it sits on its feet. */
#define BALANCES (wired->tyre > 0)
static double felt[3];              /* what its IMU feels: ahead, up [m/s2], how fast it leans [rad/s] */
static double hips_up(void) { const design *R = wired; double h = 0; for (int k = 0; k < 2; k++) { const double s = k ? -R->side : R->side, hip = s * W->D[3 * k].pos, knee = s * W->D[3 * k + 1].pos; h += R->bone * (cos(R->bend + hip) + cos(hip + knee - R->bend)) / 2; } return h; }
static void balance_run(void) {
  static int64_t at; double dt = at && now > at ? (double)(now - at) * 1e-6 : 0; at = now; const design *R = wired; if (dt > 0.05) dt = 0.05;
  for (int i = 0; i < 6; i++) if (i % 3 != 2) dm_run(&W->D[i]);
  double m = R->body[0], x = m * R->body[1], z = m * R->body[2], wx = 0, wz = 0, turns = R->body[3] + m * (R->body[1] * R->body[1] + R->body[2] * R->body[2]);   /* (about its hips; then about its weight) */
  for (int k = 0; k < 2; k++) {
    const double s = k ? -R->side : R->side, thigh = R->bend + s * W->D[3 * k].pos, shin = s * (W->D[3 * k].pos + W->D[3 * k + 1].pos) - R->bend, kx = -R->bone * sin(thigh), kz = -R->bone * cos(thigh);
    m += R->weights[0]; turns += R->weights[0] * (kx * kx + kz * kz); x += R->weights[0] * kx; z += R->weights[0] * kz; wx += (kx - R->bone * sin(shin)) / 2; wz += (kz - R->bone * cos(shin)) / 2;
  }
  x /= m; z /= m; turns -= m * (x * x + z * z); const double l = hypot(x - wx, z - wz), ahead = atan2(x - wx, z - wz), g = 9.80665, r = R->tyre, high_ = -wz;
  const double torque = R->side * ((W->D[2].on ? W->D[2].tq : 0) - (W->D[5].on ? W->D[5].tq : 0)), all = m + 2 * (R->weights[1] + R->weights[2] / (r * r)), I = turns + m * l * l;
  for (; dt > 0; dt -= 1e-4) {
    const double t = dt < 1e-4 ? dt : 1e-4, over = W->lean + ahead, k = m * l * cos(over), p = torque / r + m * l * W->leans * W->leans * sin(over), q = -torque + m * g * l * sin(over), D = all * I - k * k;
    double a = (p * I - q * k) / D; const double b = (q * all - p * k) / D; W->rolls += a * t; W->leans += b * t; W->lean += W->leans * t; W->at_x += W->rolls * t;
    const double most = 0.02 + (high_ > 0.066 ? (high_ - 0.066) * 12 : 0); if (fabs(W->lean) > most) { W->lean = copysign(most, W->lean); W->leans = 0; if (fabs(torque) < 0.4 * m * g * r) a = W->rolls = 0; }   /* (its feet, and they don't slide) */
    felt[0] = a * cos(W->lean) - g * sin(W->lean); felt[1] = a * sin(W->lean) + g * cos(W->lean); felt[2] = W->leans;
  }
  for (int k = 0; k < 2; k++) { damiao *d = &W->D[3 * k + 2]; const double s = k ? -R->side : R->side; d->pos = s * (W->at_x / r - W->lean) - W->D[3 * k].pos - W->D[3 * k + 1].pos; d->w = s * (W->rolls / r - W->leans) - dm_speed(&W->D[3 * k]) - dm_speed(&W->D[3 * k + 1]); }
}
static int dm_hears(damiao *d, const twai_message_t *m, twai_message_t *a) {
  static const uint8_t FF[7] = { 255, 255, 255, 255, 255, 255, 255 }; const uint8_t *b = m->data;
  if (d->silent || m->extd || m->identifier != d->id) return 0;
  CHECK(m->data_length_code == 8, "a frame of %d bytes", m->data_length_code); if (BALANCES) balance_run(); dm_run(d); d->frames++;
  if (!memcmp(b, FF, 7) && b[7] >= 0xFB) { if (b[7] == 0xFC) d->on = 1; if (b[7] == 0xFD) { d->on = 0; d->offs++; } d->kp = d->kd = 0; }
  else { d->a = unshare(b[0] << 8 | b[1], 12.5, 65535); d->v = unshare(b[2] << 4 | b[3] >> 4, d->span, 4095); d->kp = ((b[3] & 15) << 8 | b[4]) / 4095.0 * 500; d->kd = (b[5] << 4 | b[6] >> 4) / 4095.0 * 5; d->tq = unshare((b[6] & 15) << 8 | b[7], 10, 4095); }
  const int p = share(d->carries ? remainder(d->pos, 25) : d->pos, 12.5, 65535), v = share(dm_speed(d), d->span, 4095), t = share(0, 10, 4095);
  memset(a, 0, sizeof *a); a->identifier = d->master; a->data_length_code = 8; const uint8_t r[8] = { (uint8_t)(d->on << 4 | d->id), (uint8_t)(p >> 8), (uint8_t)p, (uint8_t)(v >> 4), (uint8_t)((v & 15) << 4 | t >> 8), (uint8_t)t, 40, 41 };
  memcpy(a->data, r, 8); return 1;
}
esp_err_t twai_driver_install(const twai_general_config_t *g, const twai_timing_config_t *t, const twai_filter_config_t *f) {
  if (can_in) return ESP_ERR_INVALID_STATE;
  CHECK(g->tx_io == W->nvs.can_tx && g->rx_io == W->nvs.can_rx && t->quanta_resolution_hz == 1000 && f->acceptance_mask == 0xFFFFFFFF, "the CAN bus's setup");
  can_in = 1; can_opened++; can_state = TWAI_STATE_STOPPED; can_waiting = 0; can_alerts = 0; can_alert_at = INT64_MAX; cq_r = cq_w; return ESP_OK;
}
esp_err_t twai_driver_uninstall(void) { if (!can_in || can_state == TWAI_STATE_RUNNING) return ESP_ERR_INVALID_STATE; can_in = 0; return ESP_OK; }
esp_err_t twai_start(void) { if (!can_in || can_state != TWAI_STATE_STOPPED) return ESP_ERR_INVALID_STATE; can_state = TWAI_STATE_RUNNING; cq_r = cq_w; can_waiting = 0; return ESP_OK; }
esp_err_t twai_stop(void) { if (!can_in || can_state != TWAI_STATE_RUNNING) return ESP_ERR_INVALID_STATE; can_state = TWAI_STATE_STOPPED; can_waiting = 0; can_alert_at = INT64_MAX; return ESP_OK; }
static int64_t can_free;            /* (one frame at a time on the wire, 130 us each) */
static int64_t can_wire(int64_t from) { can_free = (from > can_free ? from : can_free) + 130; return can_free; }
static void can_goes(const twai_message_t *m, int64_t at) {
  for (int i = 0; i < 6; i++) { twai_message_t a; if (W->D[i].id && dm_hears(&W->D[i], m, &a)) { assert(cq_w - cq_r < 64); cq[cq_w % 64] = a; cq_at[cq_w++ % 64] = can_wire(at + 60 + draw(200)); } }
}
esp_err_t twai_transmit(const twai_message_t *m, TickType_t wait) {
  spend(5); assert(!wait); if (!can_in || can_state != TWAI_STATE_RUNNING) return ESP_ERR_INVALID_STATE;
  if (can_waiting && !(W->D[0].silent && W->D[1].silent)) { for (int i = 0; i < can_waiting; i++) { can_stale += now - cw_at[i] > 10000; can_goes(&cw[i], now); } can_waiting = 0; }   /* (what waited goes out first) */
  if (can_waiting >= 3) return ESP_ERR_TIMEOUT;
  can_said++;
  if (W->shorted) { can_waiting++; can_alerts = TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_OFF; can_alert_at = now + 900; can_state = TWAI_STATE_BUS_OFF; return ESP_OK; }
  if (W->D[0].silent && W->D[1].silent) { cw[can_waiting] = *m; cw_at[can_waiting++] = now; return ESP_OK; }     /* (nobody acknowledges: it tries again and again) */
  can_alerts |= TWAI_ALERT_TX_SUCCESS; can_alert_at = can_wire(now);
  can_goes(m, can_alert_at); return ESP_OK;
}
esp_err_t twai_read_alerts(uint32_t *a, TickType_t wait) {
  spend(1); const int64_t end = ticks(wait); if (!can_in) return ESP_ERR_INVALID_STATE;
  if (can_alert_at > now && wait) until(can_alert_at < end ? can_alert_at : end);
  if (can_alert_at > now || !can_alerts) return ESP_ERR_TIMEOUT;
  *a = can_alerts; can_alerts = 0; can_alert_at = INT64_MAX; return ESP_OK;
}
esp_err_t twai_receive(twai_message_t *m, TickType_t wait) {
  spend(1); const int64_t end = ticks(wait); if (!can_in) return ESP_ERR_INVALID_STATE;
  if (cq_r == cq_w || cq_at[cq_r % 64] > now) until(cq_r != cq_w && cq_at[cq_r % 64] < end ? cq_at[cq_r % 64] : end);
  if (cq_r == cq_w || cq_at[cq_r % 64] > now) return ESP_ERR_TIMEOUT;
  *m = cq[cq_r++ % 64]; return ESP_OK;
}
esp_err_t twai_get_status_info(twai_status_info_t *s) { if (!can_in) return ESP_ERR_INVALID_STATE; memset(s, 0, sizeof *s); s->state = can_state; return ESP_OK; }
esp_err_t twai_clear_receive_queue(void) { while (cq_r != cq_w && cq_at[cq_r % 64] <= now) cq_r++; return ESP_OK; }

/* ── the rest of the board (hw.c): an IMU lying still, no other sensor ── */
static int64_t imu_reads; static int slept;
int hw_load(hw_config *c) { if (!W->saved) { hw_defaults(c); return 0; } *c = W->nvs; return 0; }
int hw_save(const hw_config *c) { W->nvs = *c; W->saved = 1; spend(3000); return 0; }
int hw_sensors_init(const hw_config *c, hw_sensors *s, char *log, int logn) { (void)c; memset(s, 0, sizeof *s); s->imu = 1; snprintf(s->imu_name, sizeof s->imu_name, "a still IMU"); snprintf(log, (size_t)logn, "%s", ""); return 0; }
int hw_imu_read(hw_imu *m) {
  memset(m, 0, sizeof *m); imu_reads++; until(now + 350); m->acc[2] = 9.80665f + 0.001f * (float)draw(10); m->gyro[0] = 0.0001f * (float)draw(10); m->have_gyro = 1;
  if (BALANCES) {   /* (its gyro is off too) */
    balance_run(); m->acc[0] = (float)(felt[0] + 0.02 * (draw(21) - 10.0)); m->acc[2] = (float)(felt[1] + 0.02 * (draw(21) - 10.0)); m->gyro[1] = (float)(felt[2] + 0.012 + 0.0004 * (draw(21) - 10.0));
  }
  if (DRIVES) {     /* (it moves; its gyro is 1 °/s off, both are noisy) */
    static double was; static int64_t at; wheel_run(); const double v = SPEED, a = at && now > at ? (v - was) / ((double)(now - at) * 1e-6) : 0; was = v; at = now;
    m->gyro[2] = (float)(TURNING + 0.0175 + 0.0002 * (draw(21) - 10.0)); m->acc[0] = (float)(a + 9.80665 * sin(W->slope) + 0.01 * (draw(21) - 10.0)); m->acc[1] = (float)(v * TURNING); m->acc[2] *= (float)cos(W->slope);
  }
  return 0;
}
int hw_baro_read(float *alt) { (void)alt; return 0; }
int hw_tof_poll(int64_t t, float *r) { (void)t; (void)r; return 0; }
int hw_pmon_poll(int64_t t, float v[3], float a[3]) { (void)t; (void)v; (void)a; return 0; }
int hw_mag_read(float mag[3]) { (void)mag; return 0; }
void hw_gyro_calibrate(const float b[3]) { (void)b; }
void hw_acc_calibrate(float k) { (void)k; }
float hw_acc_gain(void) { return 1; }
int hw_acc_calibrated(void) { return 1; }
void hw_imu_uncal(const hw_imu *m, float acc[3], float gyro[3]) { memcpy(acc, m->acc, 12); memcpy(gyro, m->gyro, 12); }
int hw_imu_recover(hw_sensors *s, char *msg, int n) { (void)s; (void)msg; (void)n; return -1; }
int hw_i2c_scan(char *out, int n) { snprintf(out, (size_t)n, "nothing"); return 0; }
void hw_drivers(int (*read)(int, float *, int), void (*restart)(int)) { (void)read; (void)restart; }
/* The INA3221: the motors' pack on channel 1 (10 mΩ), the boards' on channel 3 (100 mΩ). Without power it forgets its setup. */
int hw_dev_xfer(void *ctx, int addr, int reg, const uint8_t *wr, int nw, uint8_t *rd, int nr) {
  static const double volts[3] = { 7.4, 0, 7.904 }, across[3] = { 2 * 0.01, 0, 0.3 * 0.1 };
  (void)ctx; until(now + 120); if (addr != 0x41 || W->ina_silent) { W->ina_set = 0; return -1; }
  if (nw) { CHECK(nw == 3 && wr[0] == 0, "%d bytes to its register %d", nw, wr[0]); W->ina_set = (uint16_t)(wr[1] << 8 | wr[2]); return 0; }
  const int k = (reg - 1) / 2; CHECK(nr == 2 && reg >= 1 && reg <= 6 && W->ina_set >> (14 - k) & 1, "%d bytes of its register %d, set up as %04x", nr, reg, W->ina_set);
  const int16_t w = (int16_t)(8 * lround(reg % 2 ? across[k] / 40e-6 : volts[k] / 8e-3)); rd[0] = (uint8_t)((uint16_t)w >> 8); rd[1] = (uint8_t)w; W->ina_reads++; return 0;
}
int hw_battery_init(const hw_config *c) { (void)c; return 0; }
float hw_battery_read(void) { return BALANCES ? 23 : DRIVES ? 7.9f : 0; }
float hw_battery2_read(void) { return 0; }
void hw_sleep_pins(const hw_config *c) { (void)c; }
/* Light sleep: only the world goes on, until a byte comes on the link or the time is up */
static esp_sleep_source_t woken; static uint64_t sleep_us;
esp_err_t esp_sleep_enable_gpio_wakeup(void) { return ESP_OK; }
esp_err_t esp_sleep_enable_timer_wakeup(uint64_t us) { sleep_us = us; return ESP_OK; }
esp_err_t esp_sleep_disable_wakeup_source(esp_sleep_source_t s) { (void)s; return ESP_OK; }
esp_sleep_source_t esp_sleep_get_wakeup_cause(void) { return woken; }
esp_err_t esp_light_sleep_start(void) {
  for (int m = 0; m < 2; m++) for (int c = 0; c < SOC_LEDC_CHANNEL_NUM; c++) if (pwm_ch[m][c].on) CHECK(pwm_ch[m][c].level == 0, "GPIO %d isn't low as the board falls asleep", pwm_ch[m][c].pin);
  uart *u = &U[link_port()]; const int64_t end = now + (int64_t)sleep_us; asleep = 1; slept++; cur->uart = link_port();
  until(u->r != u->w && u->at[u->r % UQ] < end ? u->at[u->r % UQ] : end); cur->uart = -1; asleep = 0;
  woken = now < end ? ESP_SLEEP_WAKEUP_GPIO : ESP_SLEEP_WAKEUP_TIMER; if (now < end) u->r = u->w;   /* (what woke it is lost) */
  return ESP_OK;
}

/* ── the Pi's side of the link ── */
static char said[600][520]; static int n_said, mark, tels; static float tel[RT_TEL_MAX]; static int n_tel; static int64_t tel_at;
static float knob[RT_KNOB_MAX]; static uint32_t knob_seq; static design *prog; static int covers;   /* covers: the page says when it may go on without it */
static void pi_hears(const uint8_t *b, size_t n) {
  static rn_link L; static uint8_t buf[8192]; if (!L.buf) rn_link_init(&L, buf, sizeof buf);
  for (size_t i = 0; i < n; i++) {
    const int type = rn_link_feed(&L, b[i]); if (!type) continue;
    CHECK(type > 0, "a damaged frame from the board");
    if (type == RN_LINK_EVENT || type == RN_LINK_REPORT) { assert(n_said < 600 && L.len < 520); memcpy(said[n_said], L.buf, L.len); said[n_said++][L.len] = 0; }
    else if (type == RN_LINK_RT_LOG) for (uint32_t q = 0; prog && q + 8 <= L.len;) {     /* a program's log lines: which one, and its numbers */
      uint16_t s, k; memcpy(&s, L.buf + q + 4, 2); memcpy(&k, L.buf + q + 6, 2); assert(n_said < 600); int at = snprintf(said[n_said], 200, "%s", s < 512 ? prog->log[s] : "");
      for (int i_ = 0; i_ < k && i_ < 8; i_++) { float v; memcpy(&v, L.buf + q + 8 + 4 * i_, 4); at += snprintf(said[n_said] + at, 24, " %g", (double)v); }
      n_said++; q += 8 + 4u * k;
    } else if (type == RN_LINK_RT_TEL) { n_tel = (int)L.len / 4; assert(n_tel <= RT_TEL_MAX); memcpy(tel, L.buf, L.len); tels++; tel_at = now; }
  }
}
static void send(uint8_t type, const void *p, uint32_t n) {
  static uint8_t f[60000]; const uint32_t k = rn_link_frame(f, sizeof f, type, p, n); assert(k); const double us = 1e7 / U[link_port()].baud; int64_t from = now;
  uart *u = &U[link_port()]; if (u->r != u->w && u->wired[(u->w - 1) % UQ] > from) from = u->wired[(u->w - 1) % UQ];
  for (uint32_t i = 0; i < k; i++) { const uint32_t e = i / 120 * 120 + 119, last = e < k - 1 ? e : k - 1; heard_on(link_port(), f[i], from + (int64_t)((i + 1) * us), from + (int64_t)((last + 1) * us) + 20); }
}
static const char *heard(const char *text) { for (int i = mark; i < n_said; i++) if (strstr(said[i], text)) return said[i]; return 0; }
static void ctl(uint32_t cmd, uint32_t arg) { const uint32_t c[2] = { cmd, arg }; send(RN_LINK_RT_CTL, c, 8); }
static void run(int ms) {            /* the page's controls come 20 times a second */
  static int64_t next, next_cover; for (const int64_t end = now + (int64_t)ms * 1000; now < end;) {
    if (covers && now >= next_cover) { next_cover = now + 1000000; ctl(RT_CTL_COVER, prog->cover); }
    if (now >= next) { next = now + 50000; uint8_t p[4 + 4 * RT_KNOB_MAX]; const int n = prog ? prog->n_knob : 0; knob_seq++; memcpy(p, &knob_seq, 4); memcpy(p + 4, knob, (size_t)n * 4); if (n) send(RN_LINK_RT_IN, p, (uint32_t)(4 + 4 * n)); }
    vTaskDelay(5);
  }
}
static const char *wait_for(const char *text, int ms) { for (const int64_t end = now + (int64_t)ms * 1000; !heard(text);) { CHECK(now < end, "the board didn't say \"%s\"", text); run(5); } return heard(text); }
static const char *ask(const char *line, const char *answer) { mark = n_said; send(RN_LINK_SETTING, line, (uint32_t)strlen(line)); return wait_for(answer, 1500); }
static const char *status(const char *answer) { mark = n_said; send(RN_LINK_STATUS, "", 0); wait_for("stack never used", 1500); return wait_for(answer, 0); }
#define LOADED "checked and self-tested"
static const char *upload(const char *name, const char *answer) { mark = n_said; design *d = the(name); send(RN_LINK_PROGRAM, d->up, d->up_n); return wait_for(answer, 3000); }
static void put(const char *motor, double v) { const int i = out_of(motor); if (i >= 0) { knob[2 * i] = (float)v; knob[2 * i + 1] = 0; } }
static void let_go(const char *motor) { const int i = out_of(motor); if (i >= 0) knob[2 * i + 1] = 1; }
static double sent(const char *motor) { return (double)tel[RT_T_S + RT_S_BASE + out_of(motor)]; }
static double show(const char *name) { for (int i = 0; i < prog->n_show; i++) if (!strcmp(prog->show[i], name)) return (double)tel[RT_T_S + RT_S_BASE + (int)tel[RT_T_NOUT] + i]; FAIL("no %s", name); return 0; }
static int flag(int f) { return ((int)tel[RT_T_FLAGS] & f) != 0; }
#define NEAR(a, b, d, what) do { const double a_ = (a), b_ = (b); CHECK(fabs(a_ - b_) <= (d), "%s: %g, not %g", what, a_, b_); } while (0)
#define NEAR_STS 0.006             /* [rad] these servos stop within 3 steps of where they should be */
static int has(const char *motor) { return out_of(motor) >= 0; }

/* What went wrong, and what the board said last */
static void complain(int line, const char *fmt, ...) {
  va_list v; va_start(v, fmt); fprintf(stderr, "%s, %s, seed %u, at %.3f s, line %d: ", CHIP, STAGE, SEED, (double)now * 1e-6, line); vfprintf(stderr, fmt, v); fputc('\n', stderr); va_end(v);
  for (int i = n_said > 14 ? n_said - 14 : 0; i < n_said; i++) fprintf(stderr, "  | %.300s\n", said[i]);
  fflush(stdout); _exit(1);
}

/* ── the scripts: one a start ── */
/* Steps of the loop that took too long, since the start (writing flash holds it up, and only happens while it is stopped) */
static int over_time(void) { int n = -1; const char *l = status("(over time "); sscanf(strstr(l, "(over time "), "(over time %d)", &n); return n; }
static void started(void) { wait_for("the runtime started: ", 4000); }
static void running(void) { ctl(RT_CTL_CLEAR, 0); run(60); CHECK(!flag(RT_F_PANIC), "it doesn't run: %s", said[n_said - 1]); }
/* Every motor told something, then: does each do it, and does the program hear it from them? */
static void all_move(double way) {
  put("Grip", 1500 + 300 * way); put("Wheel", 0.5 * way); put("Fan", 0.25); put("Hip", 0.6 * way); put("Knee", 2 * way); put("Yaw", 1.1 * way); put("Arm", 4 * way);
  run(1500);
  NEAR(pulse(W->nvs.servo_pin[0]), 1500 + 300 * way, 2, "the servo's pulse"); NEAR(high(wire_pin("Fan", 0)), 0.25, 0.002, "the fan's duty");
  if (has("Wheel")) {
    NEAR(wheel_drive(), 0.5 * way, 0.002, "the wheel's drive"); NEAR(show("wheel_speed"), 0.5 * way * 32.5, 0.4, "the wheel's speed");
    const double a = show("wheel_angle"), t = (double)tel_at; run(1000); NEAR(show("wheel_angle") - a, 0.5 * way * 32.5 * ((double)tel_at - t) * 1e-6, 0.12, "the wheel's way in a second");
  }
  for (int s = 0; s < 2; s++) CHECK(W->S[s].r[40] == 1, "servo %d is off", s + 1);
  sts_run(&W->S[0]); sts_run(&W->S[1]); dm_run(&W->D[0]); dm_run(&W->D[1]);
  NEAR((W->S[0].pos - 2048) / TURN, 0.6 * way, NEAR_STS, "Hip's angle"); NEAR(show("hip_angle"), 0.6 * way, NEAR_STS, "what Hip says"); NEAR(show("hip_volts"), 7.4, 0.01, "its volts"); NEAR(show("hip_temp"), 31, 0, "its heat");
  NEAR(sword(W->S[1].r + 46, 15) / TURN, 2 * way, 0.002, "Knee's speed"); NEAR(show("knee_speed"), 2 * way, 0.002, "what Knee says"); CHECK(W->S[1].r[33] == 1 && W->S[0].r[33] == 0, "their modes");
  NEAR(W->D[0].pos, 1.1 * way, 0.002, "Yaw's angle"); NEAR(show("yaw_angle"), 1.1 * way, 0.002, "what Yaw says"); NEAR(show("yaw_temp"), 41, 0, "its heat");
  NEAR(W->D[1].v, 4 * way, 0.01, "Arm's speed"); NEAR(show("arm_speed"), 4 * way, 0.02, "what Arm says"); CHECK(W->D[1].kp == 0 && W->D[1].kd > 0, "Arm goes by speed");
}
/* A program sent while another runs: that one goes on with its own motors, until the new one takes over and brings its own */
static void change_to(const char *name, int bring) {
  const int had = strcmp(prog->name, "no-buses") != 0, has_ina = strcmp(name, "no-buses") != 0;
  const int hip = !strcmp(prog->name, "no-buses") ? 0 : 1; upload(name, LOADED); const int m = mark;
  for (int k = 0; k < 300 && !heard("swapped"); k++) { run(5); if (!heard("swapped")) { CHECK(!hip || show("hip_volts") > 7, "the running program lost its motors"); CHECK(!heard("motors on a bus"), "the drivers changed before the program"); } }
  prog = the(name); CHECK(heard("swapped"), "it didn't take over"); if (bring) wait_for(bring > 0 ? "motors on a bus: 4, their drivers" : "motors on a bus: no drivers now", 100);
  run(400); mark = m; CHECK(bring || !heard("motors on a bus"), "the same drivers were changed"); CHECK(bring ? show("early") == 0 : show("early") > 0.85, "beside the old program it heard motors for %g s", show("early")); CHECK(!heard("s.dev reads null"), "s.dev");
  CHECK((heard("drivers in code: ") != 0) == (had != has_ina), "the power monitor's driver: %s", heard("drivers in code: ") ? heard("drivers in code: ") : "not taken");
  CHECK(has_ina || heard("the power monitor's driver is in code: it comes with the program (send one)"), "it doesn't say what's missing"); mark = n_said;
}
/* The power monitor by its driver in code: what "power" says, and the program's s.vbatt */
static double charge(void) { float v = 0, a = 0, m = 0; const char *l = strstr(ask("power", "power: driver in code at 0x41"), "(motors' pack)"); CHECK(l && sscanf(l, "(motors' pack) %f V %f A %f mAh", &v, &a, &m) == 3, "%s", l); return (double)m; }
enum { NO_DRIVER = -1, GONE, WELL };
static void power_read(int well) {
  ask("power", well == NO_DRIVER ? "power: driver in code at 0x41 not read (its driver comes" : well == GONE ? "power: driver in code at 0x41 not answering" : "power: driver in code at 0x41; channel 1");
  if (well == WELL) { CHECK(heard("channel 1 (motors' pack) 7.40 V 2.000 A") && heard("channel 3 (second pack) 7.90 V 0.300 A") && !heard("channel 2"), "what it reads"); CHECK(W->ina_set == 0x5327, "its setup is %04x", W->ina_set); }
  else CHECK(heard("channel 1 (motors' pack) 0.00 V 0.000 A"), "a chip that isn't heard says something");
  if (prog) NEAR(show("pack"), well == WELL ? 7.4 : 0, 0.005, "the program's battery volts");
}
/* The program stopped: each motor does what its stop says */
static void all_stopped(void) {
  NEAR(pulse(W->nvs.servo_pin[0]), 1500, 2, "the servo's middle"); NEAR(high(wire_pin("Fan", 0)), 0, 0, "the fan's stop");
  if (has("Wheel")) { NEAR(high(wire_pin("Wheel", 0)), 1, 0, "the wheel brakes"); NEAR(high(wire_pin("Wheel", 1)), 1, 0, "the wheel brakes"); }
  CHECK(W->S[0].r[40] == 1, "Hip holds"); CHECK(W->S[1].r[40] == 1 && sword(W->S[1].r + 46, 15) == 0, "Knee stands still"); CHECK(!W->D[0].on, "Yaw let go"); CHECK(W->D[1].on && fabs(W->D[1].v) < 0.01, "Arm stands still");
}
static void send_wiring(const design *d) { for (int i = 0; i < d->n_set; i++) { char want[160]; snprintf(want, sizeof want, "set %s", d->set[i]); ask(d->set[i], want); } }
static void new_board(void) {
  started(); CHECK(heard("the runtime started: 0 outputs"), "a new board drives something");
  upload("robot", "rejected: motors: Hip isn't wired like this here (send the wiring first)"); send_wiring(the("robot"));
  ask("show", "after a reboot: drives="); CHECK(heard("servo_bus=-1 can=-1") == 0, "the board shows joints it hasn't"); CHECK(heard(",1000000 can="), "its buses");
  ask("save", "saved"); send(RN_LINK_SETTING, "reboot", 6); run(1000); FAIL("it didn't start again");
}
static void first_program(void) {
  started(); char o[40]; snprintf(o, sizeof o, "started: %d outputs", DS[0].n_out); CHECK(heard(o), "not %s", o);
  /* before any program: what each stop says, and nothing on the buses */
  NEAR(pulse(W->nvs.servo_pin[0]), 1500, 2, "the servo at the start"); if (has("Wheel")) NEAR(wheel_drive(), 0, 0, "the wheel at the start");
  run(300); CHECK(!bus_writes && !can_said, "it talks to motors it has no drivers for");
  status("motors 16384-byte images, 4096 numbers"); power_read(NO_DRIVER);
  W->before = heap_now; upload("robot", LOADED); prog = the("robot"); wait_for("motors on a bus: 4, their drivers", 200); wait_for("drivers in code: 1, ", 4000); run(400);   /* (the sensors start with the gyro's offset) */
  power_read(WELL); const double mah = charge(); const int64_t from = now;
  CHECK(flag(RT_F_PANIC) && flag(RT_F_PROGRAM) && bus_writes > 10 && can_said > 100, "the motors are asked from the start (%d, %u)", bus_writes, can_said);
  /* held until it was sent something, let go, or standing still: a robot being set up doesn't move */
  CHECK(W->S[0].r[40] == 0 && !W->D[0].on && fabs(W->D[1].v) < 0.01 && sword(W->S[1].r + 46, 15) == 0, "a motor moves before Run"); NEAR(show("hip_angle"), (W->S[0].pos - 2048) / TURN, NEAR_STS, "but says where it is");
  running(); all_move(1); all_move(-1);
  /* a motor let go, and taken up again */
  let_go("Hip"); let_go("Arm"); let_go("Grip"); let_go("Wheel"); run(200); CHECK(W->S[0].r[40] == 0 && !W->D[1].on, "OFF lets go"); NEAR(pulse(W->nvs.servo_pin[0]), 0, 0, "no pulses"); CHECK(isnan(sent("Hip")), "and says so"); if (has("Wheel")) NEAR(high(wire_pin("Wheel", 0)) + high(wire_pin("Wheel", 1)), 0, 0, "the wheel's lines");
  put("Hip", 0.2); put("Arm", 1); put("Grip", 1500); put("Wheel", 0.3); run(500); CHECK(W->S[0].r[40] == 1 && W->D[1].on, "and takes up again"); NEAR(show("hip_angle"), 0.2, NEAR_STS, "Hip's angle");
  /* more than it may */
  put("Hip", 9); put("Wheel", -3); run(1500); NEAR(sent("Hip"), (double)W->nvs.drive_hi[out_of("Hip") - 1], 1e-3, "no further than its range"); if (has("Wheel")) NEAR(wheel_drive(), -1, 0.002, "no more than all");
  /* stopped by the page */
  put("Hip", 0.4); run(600); ctl(RT_CTL_PANIC, 0); run(300); CHECK(flag(RT_F_PANIC), "it stops"); all_stopped(); NEAR(show("hip_angle"), 0.4, NEAR_STS, "Hip holds where it was");
  run(300); CHECK(flag(RT_F_KEPT), "the program is kept");
  /* the page goes quiet */
  running(); all_move(1); vTaskDelay(1500); CHECK(flag(RT_F_PANIC) && heard("the knobs stopped coming"), "it runs on without its controls"); all_stopped(); run(200);
  /* one motor falls silent: the others go on as before, the program hears null, the page is told once */
  running(); put("Hip", 0.5); run(400); mark = n_said; W->S[0].silent = W->D[0].silent = 1; run(2500);
  CHECK(heard("no answer from Hip"), "Hip fell silent"); CHECK(heard("no answer from Yaw") || heard("no answer from Hip, Yaw"), "Yaw fell silent"); NEAR(show("hip_angle"), -99, 0, "a silent motor"); NEAR(show("yaw_angle"), -99, 0, "a silent motor");
  NEAR(show("knee_speed"), 2, 0.002, "Knee goes on"); NEAR(show("arm_speed"), 4, 0.02, "Arm goes on");
  { int n = 0; for (int i = mark; i < n_said; i++) n += strstr(said[i], "no answer") != 0; CHECK(n <= 2, "it says so %d times", n); const int a = asked[0], k = asked[1]; run(1000); CHECK(asked[1] - k > 150 && asked[0] - a < 40, "Knee is asked %d times a second, Hip, who is silent, %d", asked[1] - k, asked[0] - a); }
  mark = n_said; W->S[0].silent = W->D[0].silent = 0; W->S[0].r[40] = 0; W->D[0].on = 0;   /* (its plug was out) */
  run(1500); CHECK(heard("answer again"), "they are back"); NEAR(show("hip_angle"), 0.5, NEAR_STS, "Hip is back"); NEAR(show("yaw_angle"), 1.1, 0.002, "Yaw is back");
  /* nobody hears its CAN frames; then its wires are shorted */
  mark = n_said; W->D[0].silent = W->D[1].silent = 1; run(1500); CHECK(heard("no answer from"), "the CAN bus is empty"); NEAR(show("knee_speed"), 2, 0.002, "the other bus goes on");
  W->D[0].silent = W->D[1].silent = 0; run(800); NEAR(show("arm_speed"), 4, 0.02, "Arm is back"); W->shorted = 1; run(1500); W->shorted = 0; run(800); NEAR(show("arm_speed"), 4, 0.02, "Arm is back after a short");
  { unsigned long n = 0, off = 0; const char *l = status("motors on a bus: "); const char *c = strstr(l, "CAN: "); CHECK(c && sscanf(c, "CAN: %lu frames nobody heard, %lu times off the bus", &n, &off) == 2 && n > 10 && off > 3, "what the CAN bus went through: %s", l); }
  /* the loop, the sensors and the link had their time throughout */
  { const int o = over_time(); const int64_t r = imu_reads; const int t = tels; run(2000); CHECK(imu_reads - r > 1.9 * W->nvs.rate_hz && tels - t > 90, "%lld samples, %d telemetry frames in 2 s", (long long)(imu_reads - r), tels - t); CHECK(over_time() == o, "its loop was late"); }
  CHECK(!clashes && !can_stale, "it talked over a motor's answer %d times, and sent %u frames of long ago", clashes, can_stale);
  /* the power monitor: it counted the charge all along; it falls silent, and is found again */
  { const double drawn = 2.0 * (double)(now - from) / 3.6e6; NEAR(charge() - mah, drawn, 1.1, "the charge it counted"); }
  W->ina_silent = 1; run(700); power_read(GONE); { const uint32_t n = W->ina_reads; W->ina_silent = 0; run(1300); CHECK(W->ina_reads > n, "it isn't looked for again"); } power_read(WELL);
  send(RN_LINK_SETTING, "reboot", 6); run(1000); FAIL("it didn't start again");
}
/* It was rebooted as it ran: every motor got its stop first. Then the kept program, with its drivers. */
static void kept_program(void) {
  prog = the("robot"); CHECK(!W->D[0].on && W->D[1].on && fabs(W->D[1].v) < 0.01 && sword(W->S[1].r + 46, 15) == 0, "a motor on a bus ran on through the reboot");
  started(); wait_for("motors on a bus: 4, their drivers", 300); run(300); CHECK(flag(RT_F_PANIC) && flag(RT_F_PROGRAM) && flag(RT_F_KEPT), "it starts with its program"); run(200); running(); all_move(1);
  /* the same again: its drivers run on. Another program with the same drivers: so do they. */
  change_to("robot", 0); all_move(-1);
  change_to("counts-by-two", 0); { const double n = show("n"), t = (double)tel[RT_T_STEP]; run(500); NEAR((show("n") - n) / ((double)tel[RT_T_STEP] - t), 2, 0.01, "the other program runs"); } all_move(1);
  /* other drivers, back and forth: none is left behind. One sent too soon has to wait. */
  size_t was = 0; for (int k = 0; k < 6; k++) { change_to(k % 2 ? "robot" : "stiffer", 1); run(100); if (k == 1) was = heap_now; if (k == 5) CHECK(heap_now == was, "%zd bytes are left behind", (ssize_t)(heap_now - was)); }
  NEAR(W->D[0].kp, 40, 0.2, "Yaw's settings"); upload("stiffer", LOADED); { const int m = mark; upload("no-buses", "busy: the last program is still starting"); run(1500); mark = m; }
  CHECK(heard("swapped") && heard("motors on a bus: 4, their drivers"), "the first of the two"); prog = the("stiffer"); mark = n_said; NEAR(W->D[0].kp, 90, 0.2, "Yaw's other settings"); all_move(-1);
  /* a program for another wiring; one there is no memory for: the old one runs on */
  upload("other-order", "rejected: motors: "); run(300); CHECK(!flag(RT_F_PANIC), "it stopped"); all_move(1);
  { const size_t cap = heap_cap; heap_cap = heap_now + 600; upload("robot", "rejected: motors: no memory for their drivers"); heap_cap = cap; run(300); all_move(-1); }
  /* one with no motors on a bus: they are left alone, and the program reads what is there */
  change_to("no-buses", -1); { const int b = bus_writes; const uint32_t c = can_said; run(500); CHECK(b == bus_writes && c == can_said, "it still talks to them"); }
  power_read(NO_DRIVER);
  ctl(RT_CTL_PANIC, 0); run(400); CHECK(heap_now == W->before, "with no drivers, %zd bytes more are in use than before there were any", (ssize_t)(heap_now - W->before)); running();
  change_to("robot", 1); all_move(1); CHECK(!clashes, "it talked over a motor's answer"); power_read(WELL);
  /* asleep and awake */
  ctl(RT_CTL_PANIC, 0); run(600); mark = n_said; design *p = prog; prog = 0; send(RN_LINK_SETTING, "sleep", 5); wait_for("asleep", 800); { const int b = bus_writes; const uint32_t c = can_said; vTaskDelay(5200); CHECK(b == bus_writes && c == can_said && slept >= 2, "it doesn't sleep"); }
  for (int i = 0; i < 40 && !heard("awake"); i++) { static const uint8_t z[8]; for (int k = 0; k < 8; k++) heard_on(link_port(), z[k], now, now); vTaskDelay(10); }
  wait_for("awake: slept 5.", 500); vTaskDelay(100); prog = p; run(400); all_stopped(); running(); all_move(-1);
  const char *l = status("motors on a bus: "); unsigned long turns, no, traps; CHECK(sscanf(strstr(l, "bytes; "), "bytes; %lu turns, %lu unanswered, %lu traps", &turns, &no, &traps) == 3 && turns > 1000 && !no && !traps, "%s", l);
}

/* ── the shipped robot that drives ── */
static void set(const char *name, double v) { for (int i = 0; i < prog->n_knob; i++) if (!strcmp(prog->knob[i], name)) { knob[i] = (float)v; return; } FAIL("no control %s", name); }
static void press(const char *name) { set(name, 1); run(150); set(name, 0); run(100); }
static void its_controls(void) { prog = the("rover"); memcpy(knob, prog->value, sizeof knob); }
/* A move, until it has ended and it stands again: how far it is from where it should be then */
static void moves(const char *by, double how, const char *button) {
  set(by, how); mark = n_said; press(button); for (const int64_t end = now + 9000000; show("mode") == 3;) { CHECK(now < end, "%s doesn't end", button); run(20); }
  run(700); CHECK(show("mode") == 1 && fabs(SPEED) < 0.006, "after %s it doesn't stand: mode %g, %g m/s", button, show("mode"), SPEED);
}
static void it_is_at(double x, double y, double deg, const char *when) {
  /* (it says where its middle is, which is behind the place it turns about; W has that place) */
  const double mx = W->x + wired->about * (1 - cos(W->yaw)), my = W->y - wired->about * sin(W->yaw);
  if (getenv("FW_SAY")) fprintf(stderr, "%8.3f s %-20s true %.4f %.4f %.3f deg; says %.4f %.4f %.3f goal %.3f, slip %.3f, gyro %.3f off, turn %.3f, power %.3f\n", (double)now * 1e-6, when, W->x, W->y, W->yaw * 180 / M_PI, show("mapX"), show("mapY"), -show("heading"), -show("headingGoal"), show("slip"), show("gyroOff"), show("turnRate"), show("power"));
  CHECK(hypot(W->x - x, W->y - y) < 0.01, "%s: it is at %.4f, %.4f m, not %g, %g", when, W->x, W->y, x, y); NEAR(W->yaw * 180 / M_PI, deg, 0.6, when);
  CHECK(hypot(show("mapX") - mx, show("mapY") - my) < 0.01, "%s: it says it is at %.4f, %.4f m", when, show("mapX"), show("mapY")); NEAR(remainder(show("heading") + W->yaw * 180 / M_PI, 360), 0, 0.6, "its heading");
}
/* Stopped: its bridges brake, and its slope moves it no more than their motors let it */
static void it_is_stopped(void) { NEAR(high(wire_pin("Left_motor", 0)), 0, 0, "its left motor"); NEAR(high(wire_pin("Right_motor", 0)), 0, 0, "its right motor"); }
static void rover_new(void) { started(); send_wiring(the("rover")); ask("save", "saved"); send(RN_LINK_SETTING, "reboot", 6); run(1000); FAIL("it didn't start again"); }
static void rover_first(void) {
  started(); CHECK(heard("started: 2 outputs"), "its two motors"); status("runtime size: 5120 words of steps, 1536 numbers"); upload("rover", LOADED); its_controls(); run(400);
  CHECK(flag(RT_F_PANIC) && flag(RT_F_PROGRAM), "held until Run"); it_is_stopped(); NEAR(show("volts"), 7.9, 0.01, "its battery");
  /* no page: without a word from it that its program may go on, the runtime stops the motors */
  running(); run(1500); CHECK(show("mode") == 0 && W->x == 0, "it drives before it is armed"); mark = n_said; press("forward"); wait_for("command refused: Arm first", 100); set("arm", 1); wait_for("armed", 300);
  set("pitch", 1); run(1000); CHECK(SPEED > 0.5, "it doesn't drive by the stick: %g m/s", SPEED); vTaskDelay(900); CHECK(flag(RT_F_PANIC) && heard("the knobs stopped coming"), "it runs on without its page"); it_is_stopped(); set("pitch", 0); set("arm", 0); run(500);
  /* its page says that it may (the panel's cover): a square, by its own buttons, each turn to the right */
  covers = 1; ctl(RT_CTL_RESTART, 0); running(); W->x = W->y = W->yaw = 0; run(1500); set("arm", 1); mark = n_said; wait_for("armed", 300);   /* (started again: its place counts from where it is) */
  static const double AT[4][2] = { { 1, 0 }, { 1, -1 }, { 0, -1 }, { 0, 0 } };
  for (int k = 0; k < 4; k++) { moves("forwardBy", 1, "forward"); it_is_at(AT[k][0], AT[k][1], -90 * k, "a side"); moves("turnBy", 90, "turn"); it_is_at(AT[k][0], AT[k][1], -90 * (k + 1), "a corner"); }
  /* the sticks: as fast as they say, both ways; and straight on */
  set("pitch", 1); run(1500); NEAR(SPEED, 0.6, 0.01, "the speed of a full stick"); NEAR(W->yaw * 180 / M_PI, -360, 0.5, "straight on"); set("pitch", 0); set("yaw", -0.5); run(1000); CHECK(fabs(TURNING * 180 / M_PI - 83) < 8, "half a turn stick turns it at %g deg/s", TURNING * 180 / M_PI); set("yaw", 0); run(800);
  /* the page goes quiet: it stops by itself, holds its place, and drives on when the page is back */
  set("pitch", 1); run(1200); mark = n_said; vTaskDelay(1500); CHECK(!flag(RT_F_PANIC) && show("mode") == 5 && heard("no word from the page: it stops"), "without its page: mode %g", show("mode")); CHECK(fabs(SPEED) < 0.004, "it goes on at %g m/s", SPEED);
  W->slope = 12 * M_PI / 180; vTaskDelay(1500); { const double w0 = W->wheel[0], w1 = W->wheel[1]; vTaskDelay(1500); CHECK(fabs(W->wheel[0] - w0) + fabs(W->wheel[1] - w1) < 0.02, "it doesn't hold its place on a slope: its wheels turned %g, %g", W->wheel[0] - w0, W->wheel[1] - w1); }
  run(1500); CHECK(heard("the page is back"), "it doesn't say that the page is back"); NEAR(SPEED, 0.6, 0.01, "driving on, uphill"); NEAR(show("pitch"), -12, 0.6, "how steep it is"); set("pitch", 0); run(1000);
  /* disarmed, its motors are let be; and for good without its page, two minutes later */
  set("arm", 0); mark = n_said; wait_for("disarmed", 300); run(100); it_is_stopped(); W->slope = 0;
  if (SEED == 1) { set("arm", 1); run(300); vTaskDelay(118000); CHECK(!flag(RT_F_PANIC), "it stopped before two minutes"); mark = n_said; vTaskDelay(4000); CHECK(flag(RT_F_PANIC) && heard("the knobs stopped coming"), "two minutes without its page: it still runs"); it_is_stopped(); set("arm", 0); }
  { const int o = over_time(); run(1000); CHECK(over_time() == o, "its loop was late"); }
  send(RN_LINK_SETTING, "reboot", 6); run(1000); FAIL("it didn't start again");
}
/* The kept program: it stands until Run and Arm, and its place starts anew */
static void rover_kept(void) {
  its_controls(); started(); W->x = W->y = W->yaw = 0; memset(W->speed, 0, sizeof W->speed); run(600); CHECK(flag(RT_F_PANIC) && flag(RT_F_PROGRAM) && flag(RT_F_KEPT), "it starts with its program"); it_is_stopped();
  covers = 1; running(); run(1500); CHECK(W->x == 0, "it moves by itself"); set("arm", 1); mark = n_said; wait_for("armed", 300); moves("turnBy", -90, "turn"); it_is_at(0, 0, 90, "a turn to the left"); moves("forwardBy", -0.5, "forward"); it_is_at(0, -0.5, 90, "back");
  press("home"); run(9000); it_is_at(0, 0, 0, "home");
}

/* ── the shipped robot that balances ── */
static void strider_new(void) { started(); send_wiring(the("strider")); ask("save", "saved"); send(RN_LINK_SETTING, "reboot", 6); run(1000); FAIL("it didn't start again"); }
static void its_page(void) { prog = the("strider"); memcpy(knob, prog->value, sizeof knob); covers = 1; }
static void all_off(const char *when) { for (int i = 0; i < 6; i++) CHECK(!W->D[i].on || (i % 3 != 2 ? W->D[i].kp > 0 : fabs(W->D[i].tq) < 0.01), "%s motor %d isn't at rest", when, i + 1); }
static void still_up(double x, double by, const char *when) {
  double worst = 0; for (int i = 0; i < 100; i++) { run(10); worst = fmax(worst, fabs(W->leans)); }
  if (getenv("FW_SAY")) fprintf(stderr, "%8.3f s %-24s mode %g at %.3f m, %.3f m/s, leans %.2f deg (says %.2f), hips %.3f m, shakes %.3f rad/s\n", (double)now * 1e-6, when, show("mode"), W->at_x, W->rolls, W->lean * 180 / M_PI, show("pitch"), hips_up(), worst);
  CHECK(show("mode") == 2 && fabs(W->rolls) < 0.08, "%s: it doesn't stand still: mode %g, %g m/s", when, show("mode"), W->rolls); NEAR(W->at_x, x, by, when); CHECK(worst < 0.5, "%s: it shakes, %g rad/s", when, worst);
}
static void strider_first(void) {
  started(); CHECK(heard("started: 6 outputs"), "its six motors"); upload("strider", LOADED); its_page(); run(1500); CHECK(flag(RT_F_PANIC) && flag(RT_F_PROGRAM), "held until Run"); NEAR(show("volts"), 23, 0.1, "its battery"); all_off("before Run,");
  running(); run(1500); CHECK(show("mode") == 0, "it gets up before it is armed"); set("arm", 1); mark = n_said; wait_for("it stands", 6000); run(2500); NEAR(hips_up() + wired->tyre, 0.30, 0.02, "how high it stands"); still_up(0, 0.15, "standing");
  { unsigned long turns, no, traps; const char *l = status("motors on a bus: "); CHECK(sscanf(strstr(l, "bytes; "), "bytes; %lu turns, %lu unanswered, %lu traps", &turns, &no, &traps) == 3 && turns > 5000 && no * 200 < turns && !traps, "%s", l); }
  double x = W->at_x; set("forwardBy", 1.5); press("forward"); for (const int64_t end = now + 9000000; show("mode") != 2;) { CHECK(now < end, "it doesn't get there"); run(20); } run(700); still_up(x + 1.5, 0.12, "1.5 m ahead"); x = W->at_x; W->rolls += 0.6; run(4000); still_up(x, 0.12, "pushed");
  set("pitch", -1); run(2500); CHECK(W->rolls < -0.5 && show("mode") == 3, "back by the stick at %g m/s", W->rolls); mark = n_said; vTaskDelay(4000); CHECK(!flag(RT_F_PANIC) && show("mode") == 8 && fabs(W->rolls) < 0.08 && fabs(W->lean) < 0.1, "without its page it doesn't stand: mode %g, %g m/s, leans %g", show("mode"), W->rolls, W->lean); set("pitch", 0); run(1500);
  x = W->at_x; set("height", 9); run(2500); CHECK(hips_up() + wired->tyre < 0.21, "low: %g m", hips_up() + wired->tyre); still_up(x, 0.15, "low"); set("height", 20); run(2500);
  { const int o = over_time(); run(1000); CHECK(over_time() == o, "its loop was late"); }
  set("arm", 0); mark = n_said; wait_for("disarmed: it sits", 5000); run(300); all_off("sitting,"); CHECK(fabs(W->lean) < 0.05, "it sits askew");
  send(RN_LINK_SETTING, "reboot", 6); run(1000); FAIL("it didn't start again");
}
static void strider_kept(void) {
  its_page(); started(); W->rolls = W->leans = 0; run(1500); CHECK(flag(RT_F_PANIC) && flag(RT_F_PROGRAM) && flag(RT_F_KEPT), "it starts with its program"); all_off("started again,");
  const double x = W->at_x; running(); set("arm", 1); mark = n_said; wait_for("it stands", 8000); run(2500); still_up(x, 0.15, "standing again");
}

static void (*SCRIPT)(void);
static void pi_task(void *arg) { (void)arg; SCRIPT(); fflush(stdout); W->took += now; _exit(0); }
static void main_task(void *arg) { (void)arg; app_main(); }
static void boot(const char *stage, void (*script)(void), int want) {
  W->starts++; const pid_t pid = fork(); assert(pid >= 0);
  if (!pid) {
    if (!freopen(LOGF, "a", stdout)) _exit(3);
    STAGE = stage; SCRIPT = script; dice = SEED * 2654435761u + 77; U[0].up = 0;
    for (int i = 0; i < 2; i++) W->S[i].seen = 0;
    for (int i = 0; i < 6; i++) W->D[i].seen = 0;
    U[0].baud = 115200; start(main_task, "main", 0, 1, 0); start(pi_task, "pi", 0, 1, WORLD);
    pthread_mutex_lock(&G); cur = choose(); pthread_cond_signal(&cur->cv); pthread_mutex_unlock(&G); for (;;) pause();
  }
  int st; assert(waitpid(pid, &st, 0) == pid);
  if (!WIFEXITED(st) || WEXITSTATUS(st) != want) { fprintf(stderr, "%s: %s with seed %u failed (%s %d)\n", CHIP, stage, SEED, WIFEXITED(st) ? "it ended with" : "a signal,", WIFEXITED(st) ? WEXITSTATUS(st) : WTERMSIG(st)); exit(1); }
}

static void read_designs(const char *file, const char *board) {
  static char L[200000]; FILE *F = fopen(file, "r"); assert(F); design *d = 0; char b[16], name[24];
  while (fgets(L, sizeof L, F)) {
    L[strcspn(L, "\n")] = 0;
    if (sscanf(L, "design %15s %23s", b, name) == 2) { d = strcmp(b, board) ? 0 : &DS[n_ds++]; if (d) { snprintf(d->name, sizeof d->name, "%s", name); memset(d->drive, -1, sizeof d->drive); } continue; }
    if (!d) continue;
    if (!strncmp(L, "set ", 4)) { assert(d->n_set < 48 && strlen(L + 4) < 128); strcpy(d->set[d->n_set++], L + 4); }
    else if (sscanf(L, "out %23s", name) == 1) snprintf(d->out[d->n_out++], 24, "%s", name);
    else if (!strncmp(L, "drive ", 6)) { int v[4]; assert(sscanf(L, "drive %23s %d %d %d %d", name, &v[0], &v[1], &v[2], &v[3]) == 5); for (int i = 0; i < d->n_out; i++) if (!strcmp(d->out[i], name)) memcpy(d->drive[i], v, sizeof v); }
    else if (sscanf(L, "devs %d", &d->devs) == 1) { }
    else if (!strncmp(L, "knob ", 5)) { assert(d->n_knob < RT_KNOB_MAX && sscanf(L, "knob %23s %f", d->knob[d->n_knob], &d->value[d->n_knob]) == 2); d->n_knob++; }
    else if (sscanf(L, "cover %u", &d->cover) == 1) { }
    else if (!strncmp(L, "log ", 4)) { char *e; const long s = strtol(L + 4, &e, 10); assert(s >= 0 && s < 512); snprintf(d->log[s], sizeof d->log[s], "%s", e + 1); }
    else if (sscanf(L, "wheels %lf %lf %lf %lf %d %lf", &d->radius, &d->track, &d->top, &d->full, &d->counts, &d->about) == 6) { }
    else if (sscanf(L, "balances %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", &d->body[0], &d->body[1], &d->body[2], &d->body[3], &d->weights[0], &d->weights[1], &d->weights[2], &d->bone, &d->bend, &d->tyre, &d->side, &d->wheel_span) == 12) { }
    else if (!strncmp(L, "show ", 5)) { assert(strlen(L + 5) < 32); snprintf(d->show[d->n_show++], 32, "%.31s", L + 5); }
    else if (!strncmp(L, "up ", 3)) { const size_t n = strlen(L + 3) / 2; d->up = malloc(n); d->up_n = (uint32_t)n; for (size_t i = 0; i < n; i++) { unsigned x; sscanf(L + 3 + 2 * i, "%2x", &x); d->up[i] = (uint8_t)x; } }
  }
  fclose(F); assert(n_ds >= 5);
  for (int i = 0; i < n_ds; i++) if (!DS[i].n_knob) { DS[i].counts = 1632; DS[i].top = 32.5; DS[i].full = 1; DS[i].n_knob = 2 * DS[i].n_out; }
}
int main(int argc, char **argv) {
  assert(argc >= 3); read_designs(argv[1], CHIP = argv[2]); const int seeds = argc > 3 ? atoi(argv[3]) : 3; if (getenv("FW_LOG")) LOGF = getenv("FW_LOG");
  W = mmap(0, sizeof *W, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANON, -1, 0); assert(W != MAP_FAILED);
  int64_t took = 0; int starts = 0, drives = 0, balances = 0; for (int i = 0; i < n_ds; i++) { drives |= DS[i].radius > 0; balances |= DS[i].tyre > 0; }
  for (SEED = 1; SEED <= (uint32_t)seeds; SEED++) {
    memset(W, 0, sizeof *W); memset(W->flash, 0xFF, sizeof W->flash); W->one_wire = SEED % 3 != 2;   /* (an adapter that keeps the echo back is as good) */
    for (int i = 0; i < 2; i++) { sts *s = &W->S[i]; s->id = (uint8_t)(i + 1); s->pos = 2100; put_word(s->r + 42, 2048, 15); s->r[7] = 250; s->r[55] = 1; s->r[62] = 74; s->r[63] = 31; W->D[i].id = (uint8_t)(i + 1); W->D[i].master = (uint8_t)(17 + i); W->D[i].span = 30; }
    wired = &DS[0]; boot("a new board", new_board, 77); boot("its first program", first_program, 77); boot("the kept program", kept_program, 0); took += W->took; starts += W->starts;
    if (balances) {
      memset(W, 0, sizeof *W); memset(W->flash, 0xFF, sizeof W->flash); wired = the("strider"); for (int i = 0; i < 6; i++) { W->D[i].id = (uint8_t)(i + 1); W->D[i].master = 17; W->D[i].carries = i % 3 == 2; W->D[i].span = i % 3 == 2 ? wired->wheel_span : 30; }
      boot("the robot that balances, a new board", strider_new, 77); boot("the robot that balances", strider_first, 77); boot("the robot that balances, its kept program", strider_kept, 0); took += W->took; starts += W->starts;
    }
    if (!drives) continue;
    /* another board, with less memory to spare: it takes the middle size of program */
    memset(W, 0, sizeof *W); memset(W->flash, 0xFF, sizeof W->flash); wired = the("rover"); heap_cap = 235000;
    boot("the robot that drives, a new board", rover_new, 77); boot("the robot that drives", rover_first, 77); boot("the robot that drives, its kept program", rover_kept, 0); took += W->took; starts += W->starts; heap_cap = 280000;
  }
  printf("%s: the whole firmware, %d starts, %.0f s of its time: wiring, program, drivers, both buses, encoder, power monitor, stops, sleep%s.\n", CHIP, starts, (double)took * 1e-6, drives ? "; the shipped rover drives a square, holds on a slope, stops without its page" : balances ? "; the shipped Strider stands up on its two wheels, goes, is pushed, sits down" : "");
  return 0;
}
