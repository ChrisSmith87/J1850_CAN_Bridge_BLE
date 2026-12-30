#include "ble_uart.h"

#include <stdatomic.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "ble";
void ble_store_config_init(void);

/* Nordic UART Service 6E40000x-B5A3-F393-E0A9-E50E24DCCA9E, bytes in reverse order */
#define NUS_UUID(x) BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, \
                                     0x93, 0xF3, 0xA3, 0xB5, (x), 0x00, 0x40, 0x6E)
static const ble_uuid128_t UUID_SVC = NUS_UUID(0x01), UUID_RX = NUS_UUID(0x02), UUID_TX = NUS_UUID(0x03);

#define NO_CONN 0xFFFF
static atomic_uint s_conn = NO_CONN;     /* written by the BLE task, read by the main loop */
static atomic_bool s_authed;
static atomic_uint s_session;            /* goes up with every connection */
static atomic_uint s_pin;
static uint16_t s_tx_handle;
static uint8_t s_addr_type;
static StreamBufferHandle_t s_rx;

static char s_tx[8192];                  /* waiting to be sent; main loop only */
static size_t s_tx_len;
static unsigned s_seen_session;

static void advertise(void);

static int on_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn; (void)attr; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_UNLIKELY;
    uint8_t buf[256];
    uint16_t n = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof buf, &n) != 0) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    if (xStreamBufferSpacesAvailable(s_rx) < n) return BLE_ATT_ERR_INSUFFICIENT_RES;
    xStreamBufferSend(s_rx, buf, n, 0);
    return 0;
}

/* Writes need a link paired with the PIN; the stack refuses them otherwise. Notifications
 * are only sent on such a link too (see ble_uart_service). */
static const struct ble_gatt_svc_def SERVICES[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &UUID_SVC.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = &UUID_RX.u, .access_cb = on_access,
              .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP |
                       BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN },
            { .uuid = &UUID_TX.u, .access_cb = on_access, .val_handle = &s_tx_handle,
              .flags = BLE_GATT_CHR_F_NOTIFY },
            { 0 },
        },
    },
    { 0 },
};

static int on_gap(struct ble_gap_event *ev, void *arg)
{
    (void)arg;
    struct ble_gap_conn_desc desc;
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status != 0) { advertise(); return 0; }
        atomic_store(&s_authed, false);
        atomic_store(&s_conn, ev->connect.conn_handle);
        atomic_fetch_add(&s_session, 1);
        ble_gap_security_initiate(ev->connect.conn_handle);      /* ask for the PIN straight away */
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        atomic_store(&s_authed, false);
        atomic_store(&s_conn, NO_CONN);
        advertise();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        return 0;

    case BLE_GAP_EVENT_ENC_CHANGE:
        if (ev->enc_change.status == 0 && ble_gap_conn_find(ev->enc_change.conn_handle, &desc) == 0)
            atomic_store(&s_authed, desc.sec_state.encrypted && desc.sec_state.authenticated);
        else if (ev->enc_change.status == BLE_HS_ETIMEOUT)
            ESP_LOGW(TAG, "pairing timed out: disconnect, connect again and enter the PIN within 30 s");
        else
            ESP_LOGW(TAG, "pairing failed (%d): wrong PIN or cancelled?", ev->enc_change.status);
        return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING:                           /* the phone forgot us: pair again */
        if (ble_gap_conn_find(ev->repeat_pairing.conn_handle, &desc) == 0) ble_store_util_delete_peer(&desc.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;

    case BLE_GAP_EVENT_PASSKEY_ACTION:
        if (ev->passkey.params.action == BLE_SM_IOACT_DISP) {
            struct ble_sm_io io = { .action = BLE_SM_IOACT_DISP, .passkey = atomic_load(&s_pin) };
            ble_sm_inject_io(ev->passkey.conn_handle, &io);
        }
        return 0;

    default:
        return 0;
    }
}

static void advertise(void)
{
    struct ble_hs_adv_fields adv = {0}, rsp = {0};
    adv.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    adv.uuids128 = &UUID_SVC;
    adv.num_uuids128 = 1;
    adv.uuids128_is_complete = 1;
    const char *name = ble_svc_gap_device_name();
    rsp.name = (const uint8_t *)name;
    rsp.name_len = strlen(name);
    rsp.name_is_complete = 1;
    const struct ble_gap_adv_params p = { .conn_mode = BLE_GAP_CONN_MODE_UND, .disc_mode = BLE_GAP_DISC_MODE_GEN };
    int rc = ble_gap_adv_set_fields(&adv);
    if (rc == 0) rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc == 0) rc = ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER, &p, on_gap, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) ESP_LOGE(TAG, "advertising failed: %d", rc);
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    if (ble_hs_id_infer_auto(0, &s_addr_type) == 0) advertise();
}

static void host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_uart_init(const char *name, uint32_t pin)
{
    atomic_store(&s_pin, pin);
    s_rx = xStreamBufferCreate(1024, 1);
    ESP_ERROR_CHECK(s_rx ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_DISP_ONLY;              /* the phone types our PIN */
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(SERVICES) == 0 && ble_gatts_add_svcs(SERVICES) == 0 ? ESP_OK : ESP_FAIL);
    ble_svc_gap_device_name_set(name);
    ble_store_config_init();
    nimble_port_freertos_init(host_task);
}

void ble_uart_set_pin(uint32_t pin)
{
    atomic_store(&s_pin, pin);
    ble_store_clear();
}

bool ble_uart_ready(void) { return atomic_load(&s_conn) != NO_CONN && atomic_load(&s_authed); }

void ble_uart_service(void)
{
    const unsigned session = atomic_load(&s_session);
    if (session != s_seen_session) { s_seen_session = session; s_tx_len = 0; }
    if (!ble_uart_ready()) return;
    const uint16_t conn = (uint16_t)atomic_load(&s_conn);
    for (int k = 0; k < 4 && s_tx_len; k++) {
        const uint16_t mtu = ble_att_mtu(conn);
        size_t n = mtu > 23 ? mtu - 3 : 20;
        if (n > s_tx_len) n = s_tx_len;
        struct os_mbuf *om = ble_hs_mbuf_from_flat(s_tx, n);
        if (!om || ble_gatts_notify_custom(conn, s_tx_handle, om) != 0) return;   /* buffers full: next pass */
        s_tx_len -= n;
        memmove(s_tx, s_tx + n, s_tx_len);
    }
}

size_t ble_uart_read(char *out, size_t n) { return xStreamBufferReceive(s_rx, out, n, 0); }

bool ble_uart_write(const char *s, size_t n)
{
    if (!ble_uart_ready() || n > sizeof s_tx - s_tx_len) return false;
    memcpy(s_tx + s_tx_len, s, n);
    s_tx_len += n;
    return true;
}
