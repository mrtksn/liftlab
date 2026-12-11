/* Bluetooth LE: see radio.h. The drone's ESP32 is a peripheral with one GATT service: the ground writes its packets to
 * one characteristic (write without response), the drone notifies its own on the other. The ground's is the central: it
 * scans for that service with this phrase's mark in the advertisement (so it finds your drone, not another's), connects
 * (7.5-15 ms connection interval, 1 s supervision timeout), asks for a 256-byte MTU, finds the two characteristics and
 * subscribes. Lost, it scans again; the drone advertises again. NimBLE, Espressif's lighter Bluetooth host; on the
 * ESP32-S3 and C3. */
#include "radio.h"
#include "sdkconfig.h"
#if CONFIG_BT_NIMBLE_ENABLED
#include "esp_bt.h"
#include "esp_mac.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "freertos/FreeRTOS.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* the service and its two characteristics: LiftLab's own 128-bit UUIDs (only their being the same at both ends matters) */
static const ble_uuid128_t SVC = BLE_UUID128_INIT(0x62, 0x6c, 0x74, 0x66, 0x69, 0x6c, 0x7e, 0x9a, 0x8b, 0x4e, 0x3d, 0x6b, 0x01, 0x00, 0x1f, 0x6c);
static const ble_uuid128_t CHR_UP = BLE_UUID128_INIT(0x62, 0x6c, 0x74, 0x66, 0x69, 0x6c, 0x7e, 0x9a, 0x8b, 0x4e, 0x3d, 0x6b, 0x02, 0x00, 0x1f, 0x6c);
static const ble_uuid128_t CHR_DOWN = BLE_UUID128_INIT(0x62, 0x6c, 0x74, 0x66, 0x69, 0x6c, 0x7e, 0x9a, 0x8b, 0x4e, 0x3d, 0x6b, 0x03, 0x00, 0x1f, 0x6c);
#define MFG_ID 0xFFFF            /* (the "no company" ID: the mark is ours) */

static int ground;
static uint8_t own_addr_type, mark[4];
static volatile uint16_t conn = BLE_HS_CONN_HANDLE_NONE, h_up, h_down;
static volatile int ready;       /* connected, and (the ground) found the characteristics and subscribed */
static volatile int rssi_now;
static char devname[20];
static void start(void);

static void got_mbuf(struct os_mbuf *om) { uint8_t b[RADIO_MTU]; uint16_t n = 0; if (!ble_hs_mbuf_to_flat(om, b, sizeof b, &n)) radio_got(b, n, rssi_now); }

/* ── the drone: a peripheral ── */
static int chr_access(uint16_t c, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
  (void)c; (void)attr; (void)arg;
  if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) got_mbuf(ctxt->om);
  return 0;
}
static uint16_t down_val;
static const struct ble_gatt_svc_def svcs[] = {
  { .type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &SVC.u, .characteristics = (struct ble_gatt_chr_def[]) {
      { .uuid = &CHR_UP.u, .access_cb = chr_access, .flags = BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE },
      { .uuid = &CHR_DOWN.u, .access_cb = chr_access, .val_handle = &down_val, .flags = BLE_GATT_CHR_F_NOTIFY },
      { 0 } } },
  { 0 } };
static int gap_event(struct ble_gap_event *ev, void *arg);
static void advertise(void) {
  struct ble_hs_adv_fields f; memset(&f, 0, sizeof f);
  static uint8_t mfg[6]; mfg[0] = MFG_ID & 0xFF; mfg[1] = MFG_ID >> 8; memcpy(mfg + 2, mark, 4);
  f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  f.uuids128 = (ble_uuid128_t *)&SVC; f.num_uuids128 = 1; f.uuids128_is_complete = 1;
  f.mfg_data = mfg; f.mfg_data_len = sizeof mfg;
  ble_gap_adv_set_fields(&f);
  struct ble_hs_adv_fields r; memset(&r, 0, sizeof r);
  r.name = (uint8_t *)devname; r.name_len = (uint8_t)strlen(devname); r.name_is_complete = 1;
  ble_gap_adv_rsp_set_fields(&r);
  struct ble_gap_adv_params ap; memset(&ap, 0, sizeof ap);
  ap.conn_mode = BLE_GAP_CONN_MODE_UND; ap.disc_mode = BLE_GAP_DISC_MODE_GEN;
  ap.itvl_min = BLE_GAP_ADV_ITVL_MS(30); ap.itvl_max = BLE_GAP_ADV_ITVL_MS(50);     /* (found within a tenth of a second) */
  ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &ap, gap_event, NULL);
}

/* ── the ground: a central ── */
static int adv_ours(const struct ble_gap_disc_desc *d) {
  struct ble_hs_adv_fields f;
  if (ble_hs_adv_parse_fields(&f, d->data, d->length_data)) return 0;
  int svc = 0; for (int i = 0; i < f.num_uuids128; i++) if (!ble_uuid_cmp(&f.uuids128[i].u, &SVC.u)) svc = 1;
  return svc && f.mfg_data_len == 6 && f.mfg_data[0] == (MFG_ID & 0xFF) && f.mfg_data[1] == (MFG_ID >> 8) && !memcmp(f.mfg_data + 2, mark, 4);
}
static void scan(void) {
  struct ble_gap_disc_params dp; memset(&dp, 0, sizeof dp); dp.passive = 1; dp.filter_duplicates = 0; dp.itvl = 0x60; dp.window = 0x50;
  ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &dp, gap_event, NULL);
}
static int on_subscribed(uint16_t c, const struct ble_gatt_error *e, struct ble_gatt_attr *a, void *arg) {
  (void)c; (void)a; (void)arg;
  if (e->status == 0) { ready = 1; radio_say(""); }
  else ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
  return 0;
}
static int on_chr(uint16_t c, const struct ble_gatt_error *e, const struct ble_gatt_chr *chr, void *arg) {
  (void)arg;
  if (e->status == 0 && chr) {
    if (!ble_uuid_cmp(&chr->uuid.u, &CHR_UP.u)) h_up = chr->val_handle;
    if (!ble_uuid_cmp(&chr->uuid.u, &CHR_DOWN.u)) h_down = chr->val_handle;
    return 0;
  }
  if (e->status == BLE_HS_EDONE && h_up && h_down) {          /* subscribe: its CCCD follows its value (NimBLE's layout, as the drone's) */
    uint8_t v[2] = { 1, 0 }; ble_gattc_write_flat(c, (uint16_t)(h_down + 1), v, 2, on_subscribed, NULL); return 0;
  }
  ble_gap_terminate(c, BLE_ERR_REM_USER_CONN_TERM);
  return 0;
}
static int on_svc(uint16_t c, const struct ble_gatt_error *e, const struct ble_gatt_svc *s, void *arg) {
  (void)arg;
  if (e->status == 0 && s) { ble_gattc_disc_all_chrs(c, s->start_handle, s->end_handle, on_chr, NULL); }
  return 0;
}
static int on_mtu(uint16_t c, const struct ble_gatt_error *e, uint16_t mtu, void *arg) {
  (void)arg; (void)e; (void)mtu;
  if (ground) ble_gattc_disc_svc_by_uuid(c, &SVC.u, on_svc, NULL);
  return 0;
}

static int gap_event(struct ble_gap_event *ev, void *arg) {
  (void)arg;
  switch (ev->type) {
    case BLE_GAP_EVENT_DISC:
      if (ground && conn == BLE_HS_CONN_HANDLE_NONE && adv_ours(&ev->disc)) {
        ble_gap_disc_cancel();
        struct ble_gap_conn_params cp; memset(&cp, 0, sizeof cp);
        cp.scan_itvl = 0x10; cp.scan_window = 0x10; cp.itvl_min = 6; cp.itvl_max = 12; cp.latency = 0; cp.supervision_timeout = 100;   /* (7.5–15 ms; 1 s) */
        if (ble_gap_connect(own_addr_type, &ev->disc.addr, 3000, &cp, gap_event, NULL)) scan();
      }
      return 0;
    case BLE_GAP_EVENT_CONNECT:
      if (ev->connect.status) { start(); return 0; }
      conn = ev->connect.conn_handle; h_up = h_down = 0; rssi_now = 0;
      ble_gattc_exchange_mtu(conn, on_mtu, NULL);                     /* (23 bytes, what it starts with, carry no packet) */
      if (!ground) {                                      /* and asks for a quick connection, whatever the other end chose */
        struct ble_gap_upd_params up; memset(&up, 0, sizeof up);
        up.itvl_min = 6; up.itvl_max = 12; up.latency = 0; up.supervision_timeout = 100;
        ble_gap_update_params(conn, &up);
      }
      return 0;
    case BLE_GAP_EVENT_DISCONNECT:
      conn = BLE_HS_CONN_HANDLE_NONE; ready = 0;
      radio_say("not connected: %s", ground ? "looking for the drone" : "waiting for the ground");
      start(); return 0;
    case BLE_GAP_EVENT_DISC_COMPLETE: case BLE_GAP_EVENT_ADV_COMPLETE:
      if (conn == BLE_HS_CONN_HANDLE_NONE) start();
      return 0;
    case BLE_GAP_EVENT_SUBSCRIBE:
      if (ev->subscribe.attr_handle == down_val) { ready = ev->subscribe.cur_notify; if (ready) radio_say(""); }
      return 0;
    case BLE_GAP_EVENT_NOTIFY_RX:
      if (ground && ev->notify_rx.attr_handle == h_down) got_mbuf(ev->notify_rx.om);
      return 0;
  }
  return 0;
}
static void start(void) { if (ground) scan(); else advertise(); }
static void on_sync(void) {
  ble_hs_util_ensure_addr(0); ble_hs_id_infer_auto(0, &own_addr_type);
  radio_say("not connected: %s", ground ? "looking for the drone" : "waiting for the ground");
  start();
}
static void on_reset(int reason) { (void)reason; conn = BLE_HS_CONN_HANDLE_NONE; ready = 0; }
static void host_task(void *p) { (void)p; nimble_port_run(); nimble_port_freertos_deinit(); }

/* ── packets ── */
int radio_ble_send(const uint8_t *p, int n) {
  if (!ready || conn == BLE_HS_CONN_HANDLE_NONE || n > ble_att_mtu(conn) - 3) return -1;
  if (ground) return ble_gattc_write_no_rsp_flat(conn, h_up, p, (uint16_t)n) ? -1 : 0;
  struct os_mbuf *om = ble_hs_mbuf_from_flat(p, (uint16_t)n); if (!om) return -1;
  return ble_gatts_notify_custom(conn, down_val, om) ? -1 : 0;
}
void radio_ble_tick(void) { int8_t v; if (ready && conn != BLE_HS_CONN_HANDLE_NONE && !ble_gap_conn_rssi(conn, &v)) rssi_now = v; }
int radio_ble_start(int at_ground, const uint8_t key[8]) {
  ground = at_ground; memcpy(mark, key, 4);
  uint8_t mac[6] = { 0 }; esp_read_mac(mac, ESP_MAC_BT);
  snprintf(devname, sizeof devname, "LiftLab-%02X%02X", mac[4], mac[5]);
  esp_err_t e = nimble_port_init();
  if (e != ESP_OK) { radio_say("Bluetooth didn't start: %s", esp_err_to_name(e)); return -1; }
  ble_hs_cfg.sync_cb = on_sync; ble_hs_cfg.reset_cb = on_reset;
  ble_att_set_preferred_mtu(256);
  if (!ground) {
    ble_svc_gap_init(); ble_svc_gatt_init();
    if (ble_gatts_count_cfg(svcs) || ble_gatts_add_svcs(svcs)) { radio_say("Bluetooth: the service didn't register"); return -1; }
  }
  ble_svc_gap_device_name_set(devname);
  nimble_port_freertos_init(host_task);
  return 0;
}
#else
int radio_ble_start(int at_ground, const uint8_t key[8]) { (void)at_ground; (void)key; radio_say("this ESP32 has no Bluetooth LE firmware: use an S3 or C3"); return -1; }
int radio_ble_send(const uint8_t *p, int n) { (void)p; (void)n; return -1; }
void radio_ble_tick(void) {}
#endif
