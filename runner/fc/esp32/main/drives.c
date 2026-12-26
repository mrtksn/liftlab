/* What the joints' motors need beside their outputs (outputs.c): the encoders, counted by the chip's pulse counters, and
 * the buses the motors with a controller of their own are on, a serial one and a CAN one. What is said on a bus is the
 * business of each motor type's driver, code that comes with the program (mot_core.h): here only bytes and frames pass.
 * The encoders are read by the runtime's task, the buses by the motors' task. */
#include "hw.h"
#include "esp_board.h"
#include "driver/gpio.h"
#include "driver/twai.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#if LB_ENCODERS
#include "driver/pulse_cnt.h"
#endif
#include "mot_core.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ── encoders ── */
#define ENC_LIMIT 32000        /* a counter starts again from 0 at ±this (16 bits; mot_core.h enc_moved) */
static int enc_n;
#if LB_ENCODERS
static pcnt_unit_handle_t enc_unit[HW_MAX_ENC]; static int enc_last[HW_MAX_ENC];
/* All four edges: A's say which way by B's level, and B's by A's. */
static int enc_start(int i, int a, int b) {
  const pcnt_unit_config_t uc = { .low_limit = -ENC_LIMIT, .high_limit = ENC_LIMIT };
  if (pcnt_new_unit(&uc, &enc_unit[i]) != ESP_OK) return -1;
  const pcnt_glitch_filter_config_t gf = { .max_glitch_ns = 1000 };
  const pcnt_chan_config_t ca = { .edge_gpio_num = a, .level_gpio_num = b }, cb = { .edge_gpio_num = b, .level_gpio_num = a };
  pcnt_channel_handle_t A, B; pcnt_unit_handle_t u = enc_unit[i];
  return pcnt_unit_set_glitch_filter(u, &gf) == ESP_OK && pcnt_new_channel(u, &ca, &A) == ESP_OK && pcnt_new_channel(u, &cb, &B) == ESP_OK
      && pcnt_channel_set_edge_action(A, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE) == ESP_OK
      && pcnt_channel_set_level_action(A, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE) == ESP_OK
      && pcnt_channel_set_edge_action(B, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE) == ESP_OK
      && pcnt_channel_set_level_action(B, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE) == ESP_OK
      && pcnt_unit_enable(u) == ESP_OK && pcnt_unit_clear_count(u) == ESP_OK && pcnt_unit_start(u) == ESP_OK ? 0 : -1;
}
int hw_encoder_moved(int i) {
  int now; if (i < 0 || i >= enc_n || pcnt_unit_get_count(enc_unit[i], &now) != ESP_OK) return 0;
  const int d = enc_moved(now, enc_last[i], ENC_LIMIT); enc_last[i] = now; return d;
}
#else
static int enc_start(int i, int a, int b) { (void)i; (void)a; (void)b; return -1; }
int hw_encoder_moved(int i) { (void)i; return 0; }
#endif
int hw_encoders(void) { return enc_n; }

/* ── the serial bus ──
 * On one wire (TX and RX joined, as these servos' data wire is), the board hears itself: what it just sent comes back
 * before any answer, and is skipped, recognised by its content. An adapter that keeps it back is as good. */
static struct { int up, baud; int64_t sent_us; uint8_t echo[RN_SER_MAX], held[RN_SER_MAX]; int echo_n, held_n; } ser;
#define SER ((uart_port_t)LB_BUS_UART)
static int ticks_of(float ms) { const int t = (int)ceilf(ms); return (t < 0 ? 0 : t) + 1; }   /* (CONFIG_FREERTOS_HZ is 1000; one more: a tick may be nearly over) */
static int ser_start(const hw_config *c) {
  uart_config_t uc = { .baud_rate = c->bus_baud, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT };
  if (uart_driver_install(SER, 512, 0, 0, NULL, 0) != ESP_OK || uart_param_config(SER, &uc) != ESP_OK) return -1;
  if (uart_set_pin(SER, c->bus_tx, c->bus_rx, c->bus_dir >= 0 ? c->bus_dir : UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) return -1;
  if (c->bus_dir >= 0 && uart_set_mode(SER, UART_MODE_RS485_HALF_DUPLEX) != ESP_OK) return -1;   /* (the driver turns the line round as the last bit leaves) */
  gpio_pullup_en((gpio_num_t)c->bus_rx);                                                         /* (nobody talking: the line rests high) */
  uart_set_rx_timeout(SER, 2);                                                                   /* an answer is here two characters after its last */
  ser.up = 1; ser.baud = c->bus_baud; ser.sent_us = 0; ser.echo_n = ser.held_n = 0;
  return 0;
}
static void ser_fresh(void) { if (ser.up) { uart_flush_input(SER); ser.echo_n = ser.held_n = 0; } }
int hw_bus_serial(void *ctx, const uint8_t *wr, int nw, uint8_t *rd, int nr, float ms) {
  (void)ctx; if (!ser.up) return nw > 0 ? -1 : 0;
  const int64_t now = esp_timer_get_time(); const float left = ser.sent_us > now ? (float)(ser.sent_us - now) * 1e-3f : 0;   /* [ms] the last bytes still going out */
  if (nw > 0) {
    if (nw > RN_SER_MAX || (left > 0 && uart_wait_tx_done(SER, ticks_of(left)) != ESP_OK)) return -1;
    ser_fresh();
    if (uart_write_bytes(SER, wr, (size_t)nw) != nw) return -1;
    memcpy(ser.echo, wr, (size_t)nw); ser.echo_n = nw; ser.sent_us = esp_timer_get_time() + (int64_t)nw * 10 * 1000000 / ser.baud;
    return 0;
  }
  if (nr <= 0) return 0;
  const int wait = ticks_of(left + ms);
  while (ser.echo_n > 0) {
    int want = ser.echo_n - ser.held_n; if (want > nr) want = nr;
    const int n = uart_read_bytes(SER, ser.held + ser.held_n, (uint32_t)want, (TickType_t)wait);
    if (n > 0) ser.held_n += n;
    if (memcmp(ser.held, ser.echo, (size_t)ser.held_n)) ser.echo_n = 0;              /* the answer already */
    else if (ser.held_n == ser.echo_n) ser.echo_n = ser.held_n = 0;                  /* all of what it sent: gone */
    else if (n < want) return 0;                                                     /* nothing more came */
  }
  int got = ser.held_n < nr ? ser.held_n : nr;
  memcpy(rd, ser.held, (size_t)got); ser.held_n -= got; memmove(ser.held, ser.held + got, (size_t)ser.held_n);
  if (got < nr) { const int n = uart_read_bytes(SER, rd + got, (uint32_t)(nr - got), (TickType_t)wait); if (n > 0) got += n; }
  return got;
}

/* ── the CAN bus ──
 * The chip's own controller; the transceiver (SN65HVD230, TJA1051) is outside. A frame nobody acknowledges would be sent
 * again for ever: after CAN_HEARD_MS it is taken back. A bus shorted or at another speed throws the controller off it:
 * then it starts afresh with the next frame. */
#define CAN_HEARD_MS 3
static struct { int up; twai_general_config_t g; twai_timing_config_t t; uint32_t unheard, off; } can;
static int can_open(void) {
  const twai_filter_config_t all = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&can.g, &can.t, &all) != ESP_OK) return -1;
  if (twai_start() != ESP_OK) { twai_driver_uninstall(); return -1; }
  return 0;
}
static int can_start(const hw_config *c) {
  can.g = (twai_general_config_t)TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)c->can_tx, (gpio_num_t)c->can_rx, TWAI_MODE_NORMAL);
  can.g.rx_queue_len = 24; can.g.tx_queue_len = 2; can.g.alerts_enabled = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_OFF;
  can.t = c->can_kbps == 125 ? (twai_timing_config_t)TWAI_TIMING_CONFIG_125KBITS() : c->can_kbps == 250 ? (twai_timing_config_t)TWAI_TIMING_CONFIG_250KBITS()
        : c->can_kbps == 500 ? (twai_timing_config_t)TWAI_TIMING_CONFIG_500KBITS() : (twai_timing_config_t)TWAI_TIMING_CONFIG_1MBITS();
  can.up = !can_open(); return can.up ? 0 : -1;
}
/* The bus as new, whatever it was in: nothing waits to be sent */
static int can_again(void) {
  twai_status_info_t s; if (twai_get_status_info(&s) == ESP_OK) {
    if (s.state == TWAI_STATE_RUNNING && twai_stop() == ESP_OK && twai_start() == ESP_OK) return 0;
    if (s.state == TWAI_STATE_BUS_OFF || s.state == TWAI_STATE_RECOVERING) can.off++;
    if (s.state == TWAI_STATE_RUNNING) twai_stop();
    twai_driver_uninstall();
  }
  return can_open();
}
int hw_bus_can(void *ctx, int write, rn_can_frame *f, float ms) {
  (void)ctx; if (!can.up) return -1;
  if (write) {
    twai_message_t m; memset(&m, 0, sizeof m); m.extd = f->ext; m.identifier = f->id; m.data_length_code = f->n; memcpy(m.data, f->data, f->n);
    uint32_t a; while (twai_read_alerts(&a, 0) == ESP_OK) { }                 /* (what is left of the last ones) */
    if (twai_transmit(&m, 0) != ESP_OK && (can_again() || twai_transmit(&m, 0) != ESP_OK)) return -1;
    if (twai_read_alerts(&a, pdMS_TO_TICKS(CAN_HEARD_MS) + 1) == ESP_OK && (a & TWAI_ALERT_TX_SUCCESS)) return 0;
    can.unheard++; can_again(); return -1;
  }
  const int64_t end = esp_timer_get_time() + (int64_t)(ms * 1000);
  for (;;) {
    const int64_t left = end - esp_timer_get_time(); twai_message_t m;
    if (twai_receive(&m, left > 0 ? (TickType_t)ticks_of((float)left * 1e-3f) : 0) != ESP_OK) return -1;
    if (m.rtr) continue;                                                      /* (a request for a frame: no motor's answer) */
    f->id = m.identifier; f->ext = m.extd; f->n = m.data_length_code < 8 ? m.data_length_code : 8; memset(f->data, 0, sizeof f->data); memcpy(f->data, m.data, f->n);
    return 0;
  }
}
void hw_bus_count(uint32_t *unheard, uint32_t *off) { *unheard = can.unheard; *off = can.off; }
void hw_bus_fresh(int bus) {
  if (bus == MOT_SERIAL) ser_fresh();
  else if (bus == MOT_CAN && can.up) twai_clear_receive_queue();
}

int hw_drives_init(const hw_config *c, char *log, int logn) {
  int bad = 0, k = 0; log[0] = 0;
  #define SAY(...) do { if (k < logn) { const int w = snprintf(log + k, (size_t)(logn - k), __VA_ARGS__); if (w > 0) k += w; } } while (0)
  for (int i = 0; i < HW_MAX_ENC && c->enc_counts[i] > 0; i++) {
    if (enc_start(i, c->enc_pin[0][i], c->enc_pin[1][i])) { SAY("%sencoder %d didn't start", k ? "; " : "", i + 1); bad = 1; break; }
    enc_n = i + 1;
  }
  if (enc_n) SAY("%s%d encoders", k ? "; " : "", enc_n);
  if (c->bus_tx >= 0) {
    if (ser_start(c)) { SAY("%sthe servo bus didn't start", k ? "; " : ""); bad = 1; }
    else SAY("%sservo bus on GPIO %d, %d%s at %ld baud", k ? "; " : "", c->bus_tx, c->bus_rx, c->bus_dir >= 0 ? " with a direction pin" : "", (long)c->bus_baud);
  }
  if (c->can_tx >= 0) {
    if (can_start(c)) { SAY("%sthe CAN bus didn't start", k ? "; " : ""); bad = 1; }
    else SAY("%sCAN bus on GPIO %d, %d at %d kbit/s", k ? "; " : "", c->can_tx, c->can_rx, c->can_kbps);
  }
  #undef SAY
  return bad ? -1 : 0;
}
