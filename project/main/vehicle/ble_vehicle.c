#include "ble_vehicle.h"

#include "host/ble_att.h"
#include "vehicle.h"

// a725xxxx-cdb1-4f0a-9045-3b413411711a, least significant byte first
#define VEHICLE_UUID(n) BLE_UUID128_INIT( \
    0x1a, 0x71, 0x11, 0x34, 0x41, 0x3b, 0x45, 0x90, \
    0x0a, 0x4f, 0xb1, 0xcd, (n), 0x00, 0x25, 0xa7)

static const ble_uuid128_t s_svc_uuid     = VEHICLE_UUID(0x20);
static const ble_uuid128_t s_request_uuid = VEHICLE_UUID(0x21);
static const ble_uuid128_t s_status_uuid  = VEHICLE_UUID(0x22);
static const ble_uuid128_t s_live_uuid    = VEHICLE_UUID(0x23);
static uint16_t s_status_handle;          // 0 until the service is registered

static int request_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    uint8_t  d[VEHICLE_REQUEST_MAX];
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len > sizeof(d)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    if (os_mbuf_copydata(ctxt->om, 0, len, d) != 0) return BLE_ATT_ERR_UNLIKELY;
    return vehicle_request(d, len) ? 0 : BLE_ATT_ERR_VALUE_NOT_ALLOWED;
}

static int status_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    uint8_t status[VEHICLE_STATUS_SIZE];
    vehicle_status(status);
    return os_mbuf_append(ctxt->om, status, sizeof(status)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int live_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    uint8_t live[LIVE_SIZE];
    vehicle_live(live);
    return os_mbuf_append(ctxt->om, live, sizeof(live)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static const struct ble_gatt_svc_def s_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid      = &s_request_uuid.u,
                .access_cb = request_access,
                .flags     = BLE_GATT_CHR_F_WRITE,
            },
            {
                .uuid       = &s_status_uuid.u,
                .access_cb  = status_access,
                .val_handle = &s_status_handle,
                .flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                .uuid      = &s_live_uuid.u,
                .access_cb = live_access,
                .flags     = BLE_GATT_CHR_F_READ,
            },
            { 0 }
        }
    },
    { 0 }
};

const struct ble_gatt_svc_def *ble_vehicle_services(void) { return s_services; }

void ble_vehicle_notify(void) {
    if (s_status_handle) ble_gatts_chr_updated(s_status_handle);
}

void ble_vehicle_gap_event(const struct ble_gap_event *event) {
    if (event->type == BLE_GAP_EVENT_CONNECT)         vehicle_phone_present(event->connect.status == 0);
    else if (event->type == BLE_GAP_EVENT_DISCONNECT) vehicle_phone_present(false);
}
