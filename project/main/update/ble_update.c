#include "ble_update.h"

#include <string.h>
#include "host/ble_att.h"
#include "update.h"

// a725xxxx-cdb1-4f0a-9045-3b413411711a, least significant byte first
#define UPDATE_UUID(n) BLE_UUID128_INIT( \
    0x1a, 0x71, 0x11, 0x34, 0x41, 0x3b, 0x45, 0x90, \
    0x0a, 0x4f, 0xb1, 0xcd, (n), 0x00, 0x25, 0xa7)

static const ble_uuid128_t s_svc_uuid     = UPDATE_UUID(0x10);
static const ble_uuid128_t s_control_uuid = UPDATE_UUID(0x11);
static const ble_uuid128_t s_data_uuid    = UPDATE_UUID(0x12);
static const ble_uuid128_t s_status_uuid  = UPDATE_UUID(0x13);
static uint16_t s_status_handle;          // 0 until the service is registered

enum { OP_BEGIN = 1, OP_CANCEL = 2 };
#define FLAG_SKIP_MISSING 0x01
#define LEAVE_OUT(flags)  (((flags) >> 4) << GU_POWER)     // bits 4-7: screens 1-4

static int control_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    uint8_t  d[10];
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len < 1 || len > sizeof(d)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    if (os_mbuf_copydata(ctxt->om, 0, len, d) != 0) return BLE_ATT_ERR_UNLIKELY;

    if (d[0] == OP_BEGIN && len == 10) {
        if (!update_begin(gu_get_u32(d + 1), gu_get_u32(d + 5), d[9] & FLAG_SKIP_MISSING, LEAVE_OUT(d[9])))
            return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
        // Both only speed things up, so a refusal doesn't matter.
        ble_gap_set_prefered_le_phy(conn, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, 0);
        ble_gap_set_data_len(conn, 251, 2120);
        return 0;
    }
    if (d[0] == OP_CANCEL && len == 1) return update_cancel() ? 0 : BLE_ATT_ERR_VALUE_NOT_ALLOWED;
    return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
}

static int data_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    static uint8_t d[BLE_ATT_ATTR_MAX_LEN];       // only the host task gets here
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len < 5 || len > sizeof(d)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    if (os_mbuf_copydata(ctxt->om, 0, len, d) != 0) return BLE_ATT_ERR_UNLIKELY;
    update_data(gu_get_u32(d), d + 4, len - 4);
    return 0;
}

static int status_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    uint8_t status[UPDATE_STATUS_SIZE];
    update_status(status);
    return os_mbuf_append(ctxt->om, status, sizeof(status)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static const struct ble_gatt_svc_def s_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid      = &s_control_uuid.u,
                .access_cb = control_access,
                .flags     = BLE_GATT_CHR_F_WRITE,
            },
            {
                .uuid      = &s_data_uuid.u,
                .access_cb = data_access,
                .flags     = BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid       = &s_status_uuid.u,
                .access_cb  = status_access,
                .val_handle = &s_status_handle,
                .flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            { 0 }
        }
    },
    { 0 }
};

const struct ble_gatt_svc_def *ble_update_services(void) { return s_services; }

void ble_update_notify(void) {
    if (s_status_handle) ble_gatts_chr_updated(s_status_handle);
}

void ble_update_gap_event(const struct ble_gap_event *event) {
    if (event->type == BLE_GAP_EVENT_CONNECT)         update_phone_present(event->connect.status == 0);
    else if (event->type == BLE_GAP_EVENT_DISCONNECT) update_phone_present(false);
}
