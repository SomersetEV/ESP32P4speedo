#include "ble_style.h"

#include <stdatomic.h>
#include <string.h>
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "hosted_os_abstraction.h"
#include "update/ble_update.h"
#include "vehicle/ble_vehicle.h"

static const char *TAG = "BLE";

// esp_hosted keeps this header private. Unlike its public
// esp_hosted_connect_to_slave() it returns an error instead of aborting.
esp_err_t transport_drv_reconfigure(void);

#define NO_REQUEST (-1)

static uint8_t          s_count;
static const char      *s_names;
static _Atomic uint8_t  s_current;
static _Atomic int      s_request = NO_REQUEST;
static _Atomic(TaskHandle_t) s_task;      // set once the service is running
static volatile bool    s_running;        // has advertised
static uint16_t         s_style_handle;
static uint8_t          s_addr_type;

//-------------KEEP RUNNING WITHOUT THE RADIO-------------//
// esp_hosted's answer to a C6 that is missing or stops responding is to
// restart the P4, or to return from its read task, which makes FreeRTOS
// abort. For a speedometer losing BLE is the better outcome, so these hooks
// stop only the esp_hosted task that hit the fault. BLE is then off until the
// next power-up.
#define CARD_INIT_RETRIES 3
#define MAX_READ_FAILURES 20

static int (*s_card_init)(void *ctx);
static int (*s_read_reg)(void *ctx, uint32_t reg, uint8_t *data, uint16_t size, bool lock);

static void park_task(const char *why) {
    ESP_LOGE(TAG, "%s: BLE is off until the next power-up", why);
    while (1) vTaskSuspend(NULL);
}

static int on_restart_host(void) {
    park_task("C6 radio stopped responding");
    return 0;
}

static int on_card_init(void *ctx) {
    int rc = s_card_init(ctx);
    for (int i = 0; rc != ESP_OK && i < CARD_INIT_RETRIES; i++) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        // A failed init releases the SDIO host, so set that up again first.
        ctx = g_hosted_osi_funcs._h_bus_init();
        if (ctx) rc = s_card_init(ctx);
    }
    if (rc != ESP_OK) park_task("C6 radio not found");
    return rc;
}

static int on_read_reg(void *ctx, uint32_t reg, uint8_t *data, uint16_t size, bool lock) {
    static _Atomic int failures;
    int rc = s_read_reg(ctx, reg, data, size, lock);
    if (rc == ESP_OK) {
        failures = 0;
    } else if (++failures >= MAX_READ_FAILURES) {   // the read task would retry forever
        park_task("C6 radio link lost");
    }
    return rc;
}

static void install_fault_hooks(void) {
    s_card_init = g_hosted_osi_funcs._h_sdio_card_init;
    s_read_reg  = g_hosted_osi_funcs._h_sdio_read_reg;
    g_hosted_osi_funcs._h_sdio_card_init = on_card_init;
    g_hosted_osi_funcs._h_sdio_read_reg  = on_read_reg;
    g_hosted_osi_funcs._h_restart_host   = on_restart_host;
}

//-------------GATT SERVICE-------------//
// a725xxxx-cdb1-4f0a-9045-3b413411711a, least significant byte first
#define STYLE_UUID(n) BLE_UUID128_INIT( \
    0x1a, 0x71, 0x11, 0x34, 0x41, 0x3b, 0x45, 0x90, \
    0x0a, 0x4f, 0xb1, 0xcd, (n), 0x00, 0x25, 0xa7)

static const ble_uuid128_t s_svc_uuid   = STYLE_UUID(0x01);
static const ble_uuid128_t s_style_uuid = STYLE_UUID(0x02);
static const ble_uuid128_t s_names_uuid = STYLE_UUID(0x03);

static int style_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        uint8_t style = s_current;
        return os_mbuf_append(ctxt->om, &style, 1) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    uint8_t style;
    if (OS_MBUF_PKTLEN(ctxt->om) != 1) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    if (os_mbuf_copydata(ctxt->om, 0, 1, &style) != 0) return BLE_ATT_ERR_UNLIKELY;
    if (style >= s_count) return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
    s_request = style;
    return 0;
}

static int names_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    return os_mbuf_append(ctxt->om, s_names, strlen(s_names)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static const struct ble_gatt_svc_def s_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid       = &s_style_uuid.u,
                .access_cb  = style_access,
                .val_handle = &s_style_handle,
                .flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                .uuid      = &s_names_uuid.u,
                .access_cb = names_access,
                .flags     = BLE_GATT_CHR_F_READ,
            },
            { 0 }
        }
    },
    { 0 }
};

//-------------ADVERTISING AND CONNECTIONS-------------//
enum { WAKE_STYLE = 1, WAKE_UPDATE = 2, WAKE_VEHICLE = 4 };

static void wake_task(uint32_t what) {
    TaskHandle_t task = s_task;
    if (task) xTaskNotify(task, what, eSetBits);
}

static int on_gap_event(struct ble_gap_event *event, void *arg);

static void advertise(void) {
    const struct ble_gap_adv_params params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };
    int rc = ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER, &params, on_gap_event, NULL);
    if (rc != 0) ESP_LOGW(TAG, "advertising did not start: %d", rc);
    else         s_running = true;
}

static int on_gap_event(struct ble_gap_event *event, void *arg) {
    ble_update_gap_event(event);
    ble_vehicle_gap_event(event);
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(TAG, "connect: status %d", event->connect.status);
        if (event->connect.status != 0) advertise();
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "disconnect: reason %d", event->disconnect.reason);
        advertise();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        // Send the style at once, in case it changed after the phone read it.
        if (event->subscribe.cur_notify) wake_task(WAKE_STYLE | WAKE_UPDATE | WAKE_VEHICLE);
        break;
    default:
        break;
    }
    return 0;
}

static void on_sync(void) {
    int rc = ble_hs_util_ensure_addr(0);
    if (rc == 0) rc = ble_hs_id_infer_auto(0, &s_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "no BLE address: %d", rc);
        return;
    }
    // Flags and name take 23 of the 31 bytes, so the service UUID (18 bytes)
    // goes in the scan response.
    struct ble_hs_adv_fields adv = {
        .flags            = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP,
        .name             = (const uint8_t *)BLE_STYLE_DEVICE_NAME,
        .name_len         = strlen(BLE_STYLE_DEVICE_NAME),
        .name_is_complete = 1,
    };
    struct ble_hs_adv_fields rsp = {
        .uuids128             = &s_svc_uuid,
        .num_uuids128         = 1,
        .uuids128_is_complete = 1,
    };
    rc = ble_gap_adv_set_fields(&adv);
    if (rc == 0) rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        ESP_LOGE(TAG, "advertising data rejected: %d", rc);
        return;
    }
    advertise();
    ESP_LOGI(TAG, "advertising as \"%s\"", BLE_STYLE_DEVICE_NAME);
}

static void on_reset(int reason) {
    ESP_LOGW(TAG, "host reset: reason %d", reason);
}

static void host_task(void *arg) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

//-------------START-UP-------------//
static esp_err_t service_start(void) {
    // Bring the link up here. nimble_port_init() would abort on a failure.
    esp_err_t err = transport_drv_reconfigure();
    if (err == ESP_OK) err = nimble_port_init();
    if (err != ESP_OK) return err;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    int rc = ble_svc_gap_device_name_set(BLE_STYLE_DEVICE_NAME);
    if (rc == 0) rc = ble_gatts_count_cfg(s_services);
    if (rc == 0) rc = ble_gatts_add_svcs(s_services);
    if (rc == 0) rc = ble_gatts_count_cfg(ble_update_services());
    if (rc == 0) rc = ble_gatts_add_svcs(ble_update_services());
    if (rc == 0) rc = ble_gatts_count_cfg(ble_vehicle_services());
    if (rc == 0) rc = ble_gatts_add_svcs(ble_vehicle_services());
    if (rc != 0) {
        ESP_LOGE(TAG, "GATT service rejected: %d", rc);
        return ESP_FAIL;
    }
    ble_hs_cfg.sync_cb  = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    return ESP_OK;
}

static void ble_task(void *arg) {
    esp_err_t err = service_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "not started: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
    }
    s_task = xTaskGetCurrentTaskHandle();
    nimble_port_freertos_init(host_task);

    // Notifications are sent from here, because the BLE host can block if the
    // radio link stalls and the display must not wait for it.
    while (1) {
        uint32_t what = 0;
        xTaskNotifyWait(0, UINT32_MAX, &what, portMAX_DELAY);
        if (what & WAKE_STYLE)  ble_gatts_chr_updated(s_style_handle);   // subscribed phones only
        if (what & WAKE_UPDATE) ble_update_notify();
        if (what & WAKE_VEHICLE) ble_vehicle_notify();
    }
}

void ble_style_start(uint8_t count, const char *names, uint8_t current) {
    s_count   = count;
    s_names   = names;
    s_current = current;
    install_fault_hooks();   // nothing talks to the C6 until ble_task runs
    xTaskCreatePinnedToCore(ble_task, "ble_style", 6144, NULL, 2, NULL, 0);
}

bool ble_style_take_request(uint8_t *style) {
    int request = atomic_exchange(&s_request, NO_REQUEST);
    if (request == NO_REQUEST) return false;
    *style = (uint8_t)request;
    return true;
}

void ble_style_set_current(uint8_t style) {
    if (atomic_exchange(&s_current, style) != style) wake_task(WAKE_STYLE);
}

void ble_style_notify_update(void) { wake_task(WAKE_UPDATE); }

void ble_style_notify_vehicle(void) { wake_task(WAKE_VEHICLE); }

bool ble_style_running(void) { return s_running; }
