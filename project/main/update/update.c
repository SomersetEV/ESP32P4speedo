#include "update.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbedtls/sha256.h"
#include "miniz.h"          // zlib decompression in the chip's ROM
#include "gu_sender.h"
#include "update_bundle.h"
#include "update_key.h"

static const char *TAG = "UPDATE";

#define FRAMES_PER_MS       2         // about half the bus
#define CONFIRM_TIMEOUT_MS  180000    // to be parked
#define START_DELAY_MS      3000      // parked for this long, then it starts
#define QUERY_EVERY_MS      1000
#define ONLINE_MS           4000      // a gauge not heard for this long is offline
#define RESULT_SHOWN_MS     5000
#define REPORT_EVERY_MS     250       // status to the phone, at most
#define REPORT_EVERY_BYTES  16384     // and during an upload: the phone waits for these
#define TRIAL_MS            60000
#define FLASH_CHUNK         16384

static update_hooks_t    s_hooks;
static gu_version_t      s_version;
static SemaphoreHandle_t s_lock;      // guards everything below that isn't volatile
static QueueHandle_t     s_replies;
static TaskHandle_t      s_task;

static volatile uint8_t  s_phase = UPDATE_IDLE;
static volatile bool     s_phone;
static volatile bool     s_can_heard;
static volatile bool     s_report;    // tell the phone now
static uint8_t           s_error;
static uint32_t          s_phase_ms;
static bool              s_waiting_safe;
static uint32_t          s_safe_ms;   // the vehicle has been safe since

static uint8_t          *s_file;      // the uploaded file, kept after a failure for another try
static uint32_t          s_size, s_crc, s_received;
static bool              s_skip_missing;
static uint8_t           s_leave_out;  // bit n: not screen n
static bundle_t          s_bundle;
static gu_tx_t           s_tx;

static uint8_t          *s_firmware;  // our own new image, decompressed
static uint8_t           s_own_error;
static int               s_own_percent;
static bool              s_own_wanted;
static bool              s_on_trial;

static uint32_t ms_now(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static void lock(void)   { xSemaphoreTake(s_lock, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(s_lock); }

static void set_phase(uint8_t phase, uint8_t error) {
    s_phase_ms     = ms_now();
    s_error        = error;
    s_waiting_safe = false;
    s_phase        = phase;
    s_report       = true;
    ESP_LOGI(TAG, "phase %u, error %u", phase, error);
}

static void drop_firmware(void) {
    heap_caps_free(s_firmware);
    s_firmware = NULL;
}

static void drop_file(void) {
    drop_firmware();
    heap_caps_free(s_file);
    s_file = NULL;
    s_size = s_received = 0;
    memset(&s_bundle, 0, sizeof(s_bundle));
}

//-------------UPLOAD (BLE host task)-------------//
bool update_begin(uint32_t size, uint32_t crc, bool skip_missing, uint8_t leave_out) {
    if (!s_lock || size < BUNDLE_MIN_SIZE || size > BUNDLE_MAX_SIZE) return false;
    lock();
    bool ok = s_phase == UPDATE_IDLE || s_phase == UPDATE_UPLOADING || s_phase == UPDATE_CONFIRM ||
              s_phase == UPDATE_DONE || s_phase == UPDATE_FAILED;
    if (ok) {
        if (!s_file || s_size != size || s_crc != crc) {
            gu_tx_clear(&s_tx);
            drop_file();
            s_file = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            s_size = s_file ? size : 0;
            s_crc  = crc;
        }
        s_skip_missing = skip_missing;
        s_leave_out    = leave_out;
        s_own_error    = GU_OK;
        s_own_percent  = 0;
        s_own_wanted   = false;
        if (!s_file)                   set_phase(UPDATE_FAILED, UPDATE_ERR_MEMORY);
        else if (s_received == s_size) set_phase(UPDATE_CHECKING, UPDATE_OK);   // another try
        else                           set_phase(UPDATE_UPLOADING, UPDATE_OK);
    }
    unlock();
    return ok;
}

void update_data(uint32_t offset, const uint8_t *data, uint32_t len) {
    if (!s_lock) return;
    lock();
    // Anything else follows a lost write. The phone notices that the count
    // has stopped and goes back to it.
    if (s_phase == UPDATE_UPLOADING && offset == s_received && len <= s_size - s_received) {
        memcpy(s_file + offset, data, len);
        s_received += len;
        if (s_received / REPORT_EVERY_BYTES != offset / REPORT_EVERY_BYTES) s_report = true;
        if (s_received == s_size) set_phase(UPDATE_CHECKING, UPDATE_OK);
    }
    bool wake = s_report;
    unlock();
    if (wake) xTaskNotifyGive(s_task);
}

bool update_cancel(void) {
    if (!s_lock) return false;
    lock();
    bool ok = true;
    switch (s_phase) {
        case UPDATE_UPLOADING:
        case UPDATE_CONFIRM:
            drop_file();
            set_phase(UPDATE_FAILED, UPDATE_ERR_CANCELLED);
            break;
        case UPDATE_SENDING:
            ok = gu_tx_abort(&s_tx);
            if (ok) set_phase(UPDATE_FAILED, UPDATE_ERR_CANCELLED);
            break;
        case UPDATE_CHECKING:
        case UPDATE_GAUGES:
        case UPDATE_SPEEDO:
            ok = false;
            break;
        default:
            break;
    }
    unlock();
    return ok;
}

void update_phone_present(bool present) { s_phone = present; }

//-------------CHECKING THE FILE (update task; nothing else touches it then)-------------//
static bool hash_matches(const uint8_t *data, size_t size, const uint8_t *want) {
    uint8_t hash[32];
    return mbedtls_sha256(data, size, hash, 0) == 0 && memcmp(hash, want, sizeof(hash)) == 0;
}

// Decompress and check our own image now, so that a bad one stops the update
// before any gauge has changed.
static uint8_t unpack_own(const bundle_t *b) {
    const gu_header_t *h = &b->info[GU_SPEEDO];
    const esp_partition_t *slot = esp_ota_get_next_update_partition(NULL);
    if (!slot || h->raw_size > slot->size) return GU_ERR_SIZE;

    drop_firmware();
    s_firmware = heap_caps_malloc(h->raw_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    tinfl_decompressor *inflator = malloc(sizeof(tinfl_decompressor));
    if (!s_firmware || !inflator) {
        free(inflator);
        drop_firmware();
        return GU_ERR_NO_MEMORY;
    }
    size_t in = h->comp_size, out = h->raw_size;
    tinfl_init(inflator);
    tinfl_status status = tinfl_decompress(inflator, b->payload[GU_SPEEDO], &in, s_firmware, s_firmware, &out,
                                           TINFL_FLAG_PARSE_ZLIB_HEADER | TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
    free(inflator);
    uint8_t error = GU_OK;
    if (status != TINFL_STATUS_DONE || out != h->raw_size || !hash_matches(s_firmware, out, h->raw_sha256)) {
        error = GU_ERR_HASH;
    } else if (!gu_marker_in_image(s_firmware, out, GU_SPEEDO)) {
        error = GU_ERR_WRONG_IMAGE;
    }
    if (error) drop_firmware();
    return error;
}

static bool chosen(const bundle_t *b, uint8_t target) {
    return b->header[target] && !(s_leave_out & (1 << target));
}

static void check_file(void) {
    bundle_t b;
    bundle_result_t result = bundle_open(s_file, s_size, UPDATE_PUBLIC_KEY, &b);
    uint8_t own_error = GU_OK;
    if (result == BUNDLE_OK && chosen(&b, GU_SPEEDO)) own_error = unpack_own(&b);

    lock();
    if (result != BUNDLE_OK) {
        drop_file();
        set_phase(UPDATE_FAILED, result == BUNDLE_BAD_SIGNATURE ? UPDATE_ERR_SIGNATURE : UPDATE_ERR_FILE);
    } else {
        s_bundle     = b;
        s_own_wanted = chosen(&b, GU_SPEEDO);
        s_own_error  = own_error;
        s_safe_ms    = ms_now();
        if (own_error) set_phase(UPDATE_FAILED, UPDATE_ERR_SCREEN);
        else           set_phase(UPDATE_CONFIRM, UPDATE_OK);
    }
    unlock();
}

//-------------SENDING AND INSTALLING (update task)-------------//
static bool can_send(uint16_t id, const uint8_t *data, uint8_t len) {
    twai_message_t msg = { .identifier = id, .data_length_code = len };
    memcpy(msg.data, data, len);
    return twai_transmit(&msg, 0) == ESP_OK;
}

static bool online(uint8_t target, uint32_t now) {
    const gu_tx_gauge_t *g = &s_tx.gauge[target];
    return g->seen && now - g->seen_ms < ONLINE_MS;
}

static void start_sending(uint32_t now) {
    bool any = false;
    gu_tx_clear(&s_tx);
    for (uint8_t t = 1; t <= GU_GAUGE_COUNT; t++) {
        if (!chosen(&s_bundle, t) || (s_skip_missing && !online(t, now))) continue;
        any |= gu_tx_add(&s_tx, s_bundle.header[t], s_bundle.payload[t]);
    }
    if (any) {
        gu_tx_start(&s_tx, (uint8_t)(esp_random() % 255 + 1), now);
        set_phase(UPDATE_SENDING, UPDATE_OK);
    } else if (s_own_wanted) {
        set_phase(UPDATE_SPEEDO, UPDATE_OK);
    } else {
        set_phase(UPDATE_FAILED, UPDATE_ERR_SCREEN);    // nothing left to update
    }
}

static void poll_confirm(uint32_t now) {
    bool unsafe = s_hooks.unsafe();
    if (unsafe != s_waiting_safe) s_report = true;
    s_waiting_safe = unsafe;
    if (unsafe) s_safe_ms = now;
    if (now - s_phase_ms > CONFIRM_TIMEOUT_MS)    set_phase(UPDATE_FAILED, UPDATE_ERR_NOT_PARKED);
    else if (now - s_safe_ms >= START_DELAY_MS)   start_sending(now);
}

// One line for each change, to tell afterwards which gauge went wrong and how.
static void log_gauges(uint32_t now) {
    static uint32_t last[GU_GAUGE_COUNT + 1];
    for (uint8_t t = 1; t <= GU_GAUGE_COUNT; t++) {
        const gu_tx_gauge_t *g = &s_tx.gauge[t];
        bool     on  = online(t, now);
        uint32_t key = (uint32_t)on | g->ready << 1 | g->applied << 2 | g->finished << 3 | g->unconfirmed << 4 |
                       (uint32_t)g->state << 8 | (uint32_t)g->error << 16 | (uint32_t)g->reported_error << 24;
        if (key == last[t]) continue;
        last[t] = key;
        ESP_LOGI(TAG, "%s: %s %u.%u.%u%s, state %u, %d%%%s%s%s, error %u, its own %u", gu_target_name(t),
                 on ? "online" : "silent", g->version.major, g->version.minor, g->version.patch,
                 g->unconfirmed ? " on trial" : "", g->state, gu_tx_percent(&s_tx, t), g->ready ? ", ready" : "",
                 g->applied ? ", installing" : "", g->finished ? ", finished" : "", g->error, g->reported_error);
    }
}

static void poll_gauges(uint32_t now) {
    if (s_phase == UPDATE_SENDING && s_hooks.unsafe() && gu_tx_abort(&s_tx)) {
        set_phase(UPDATE_FAILED, UPDATE_ERR_UNSAFE);
        return;
    }
    gu_tx_poll(&s_tx, now, FRAMES_PER_MS);
    if (s_tx.phase == GU_TX_FAILED) {
        set_phase(UPDATE_FAILED, UPDATE_ERR_SCREEN);    // the file is kept for another try
    } else if (s_tx.phase == GU_TX_DONE) {
        if (s_own_wanted) {
            set_phase(UPDATE_SPEEDO, UPDATE_OK);
        } else {
            set_phase(UPDATE_DONE, UPDATE_OK);
            drop_file();
        }
    } else if (s_tx.phase >= GU_TX_APPLYING && s_phase == UPDATE_SENDING) {
        set_phase(UPDATE_GAUGES, UPDATE_OK);
    }
}

static esp_err_t write_own(void) {
    uint32_t size = s_bundle.info[GU_SPEEDO].raw_size;
    const esp_partition_t *slot = esp_ota_get_next_update_partition(NULL);
    if (!slot || !s_firmware) return ESP_ERR_INVALID_STATE;
    esp_ota_handle_t ota;
    esp_err_t err = esp_ota_begin(slot, OTA_WITH_SEQUENTIAL_WRITES, &ota);
    if (err != ESP_OK) return err;
    for (uint32_t at = 0; at < size && err == ESP_OK; at += FLASH_CHUNK) {
        uint32_t n = size - at;
        err = esp_ota_write(ota, s_firmware + at, n < FLASH_CHUNK ? n : FLASH_CHUNK);
        s_own_percent = (int)((uint64_t)at * 100 / size);
        s_hooks.notify_phone();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (err != ESP_OK) {
        esp_ota_abort(ota);
        return err;
    }
    err = esp_ota_end(ota);             // reads the image back and checks it
    return err == ESP_OK ? esp_ota_set_boot_partition(slot) : err;
}

static void install_own(void) {
    esp_err_t err = write_own();
    if (err == ESP_OK) {
        s_own_percent = 100;
        s_hooks.notify_phone();
        s_hooks.before_restart();
        vTaskDelay(pdMS_TO_TICKS(1000));    // let the phone hear about it
        esp_restart();
    }
    ESP_LOGE(TAG, "install: %s", esp_err_to_name(err));
    lock();
    s_own_error = GU_ERR_FLASH;
    set_phase(UPDATE_FAILED, UPDATE_ERR_SCREEN);
    unlock();
}

//-------------TRIAL OF NEW FIRMWARE-------------//
static void trial_begin(void) {
    esp_ota_img_states_t state;
    s_on_trial = esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
                 state == ESP_OTA_IMG_PENDING_VERIFY;
    // Set until the failed copy is overwritten by the next update
    if (esp_ota_get_last_invalid_partition()) s_own_error = GU_ERR_ROLLED_BACK;
}

static void trial_tick(uint32_t now) {
    if (s_hooks.screen_running() && s_hooks.ble_running() && s_can_heard) {
        if (esp_ota_mark_app_valid_cancel_rollback() != ESP_OK) return;     // try again next time
        ESP_LOGI(TAG, "new firmware accepted");
        s_on_trial = false;
        s_report   = true;
    } else if (now > TRIAL_MS) {
        ESP_LOGE(TAG, "going back to the old firmware: screen %d, BLE %d, CAN %d",
                 s_hooks.screen_running(), s_hooks.ble_running(), s_can_heard);
        s_hooks.before_restart();
        esp_ota_mark_app_invalid_rollback_and_reboot();
        s_on_trial = false;             // only reached if there is nothing to go back to
    }
}

//-------------TASK-------------//
static void update_task(void *arg) {
    uint32_t query_ms = 0, report_ms = 0;
    uint8_t  last[UPDATE_STATUS_SIZE] = { 0 };

    while (1) {
        if (update_sending()) vTaskDelay(pdMS_TO_TICKS(1));
        else                  ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        uint32_t now = ms_now();

        lock();
        twai_message_t msg;
        while (xQueueReceive(s_replies, &msg, 0) == pdTRUE)
            gu_tx_frame(&s_tx, (uint16_t)msg.identifier, msg.data, msg.data_length_code, now);
        // On trial this also gives the CAN bus a reason to answer.
        if ((s_phone || s_on_trial || s_phase == UPDATE_CONFIRM) && now - query_ms >= QUERY_EVERY_MS) {
            query_ms = now;
            gu_tx_query(&s_tx);         // does nothing while sending
        }
        if (s_phase == UPDATE_CONFIRM) poll_confirm(now);
        else if (update_sending())     poll_gauges(now);
        log_gauges(now);
        uint8_t phase = s_phase;
        unlock();

        if (phase == UPDATE_CHECKING)    check_file();
        else if (phase == UPDATE_SPEEDO) install_own();
        if (s_on_trial) trial_tick(now);

        if (s_phone && (s_report || now - report_ms >= REPORT_EVERY_MS)) {
            bool changed = s_report;
            s_report  = false;
            report_ms = now;
            uint8_t status[UPDATE_STATUS_SIZE];
            update_status(status);
            if (changed || memcmp(status, last, sizeof(last)) != 0) {
                memcpy(last, status, sizeof(last));
                s_hooks.notify_phone();
            }
        }
    }
}

void update_start(const update_hooks_t *hooks) {
    uint8_t target;
    s_hooks = *hooks;
    if (!gu_marker_parse(hooks->marker, &target, &s_version) || target != GU_SPEEDO) {
        ESP_LOGE(TAG, "bad marker \"%s\": updates are off", hooks->marker);
        return;
    }
    gu_tx_init(&s_tx, can_send);
    trial_begin();
    ESP_LOGI(TAG, "%s%s", hooks->marker, s_on_trial ? " (on trial)" : "");
    s_replies = xQueueCreate(32, sizeof(twai_message_t));
    SemaphoreHandle_t mutex = xSemaphoreCreateMutex();
    if (!s_replies || !mutex) return;
    s_lock = mutex;             // the functions above do nothing until this is set
    xTaskCreatePinnedToCore(update_task, "update", 8192, NULL, 6, &s_task, 0);
}

//-------------CAN TASK-------------//
bool update_can_frame(const twai_message_t *msg) {
    s_can_heard = true;
    if (!s_lock || msg->identifier <= GU_ID_REPLY_BASE ||
        msg->identifier > GU_ID_REPLY_BASE + GU_GAUGE_COUNT) return false;
    xQueueSend(s_replies, msg, 0);
    return true;
}

bool update_sending(void) { return s_phase == UPDATE_SENDING || s_phase == UPDATE_GAUGES; }

//-------------DISPLAY-------------//
bool update_view(char *text, size_t size, int *percent) {
    *percent = -1;
    text[0]  = '\0';
    if (!s_lock || s_phase == UPDATE_IDLE) return false;
    if (xSemaphoreTake(s_lock, 0) != pdTRUE) return true;     // the display never waits
    bool show = true;
    uint32_t age = ms_now() - s_phase_ms;
    switch (s_phase) {
        case UPDATE_CONFIRM:
            // Only a signed file gets this far, but even so never cover the
            // speed of a moving vehicle.
            show = !s_hooks.unsafe();
            snprintf(text, size, "Update\nstarting");
            break;
        case UPDATE_SENDING:
            if (s_tx.current) {
                snprintf(text, size, "Updating\n%s", gu_target_name(s_tx.current));
                *percent = gu_tx_percent(&s_tx, s_tx.current);
            } else {
                snprintf(text, size, "Updating");
            }
            break;
        case UPDATE_GAUGES:
            show = !s_hooks.unsafe();
            snprintf(text, size, "Gauges are\nrestarting");
            break;
        case UPDATE_SPEEDO:
            show = !s_hooks.unsafe();
            snprintf(text, size, "Updating\nSPEEDO");
            *percent = s_own_percent;
            break;
        case UPDATE_DONE:
            show = age < RESULT_SHOWN_MS && !s_hooks.unsafe();
            snprintf(text, size, "Update finished");
            break;
        case UPDATE_FAILED:
            show = age < RESULT_SHOWN_MS && s_error == UPDATE_ERR_SCREEN && !s_hooks.unsafe();
            snprintf(text, size, "Update failed\nSee the phone");
            break;
        default:                // uploading and checking: nothing to see yet
            show = false;
            break;
    }
    unlock();
    return show;
}

//-------------STATUS FOR THE PHONE-------------//
static void put_screen(uint8_t *d, uint8_t flags, int percent, uint8_t error, gu_version_t v) {
    d[0] = flags;
    d[1] = (uint8_t)percent;
    d[2] = error;
    d[3] = 0;
    d[4] = v.major;
    d[5] = v.minor;
    d[6] = (uint8_t)v.patch;
    d[7] = (uint8_t)(v.patch >> 8);
}

void update_status(uint8_t out[UPDATE_STATUS_SIZE]) {
    memset(out, 0, UPDATE_STATUS_SIZE);
    out[0] = 1;
    if (!s_lock) return;
    lock();
    uint32_t now = ms_now();
    out[1] = s_phase;
    out[2] = s_error;
    out[3] = s_waiting_safe;
    gu_put_u32(out + 4, s_received);
    for (uint8_t t = 1; t <= GU_GAUGE_COUNT; t++) {
        const gu_tx_gauge_t *g = &s_tx.gauge[t];
        uint8_t flags = 0;
        if (online(t, now)) flags |= UPDATE_FLAG_ONLINE;
        if (g->wanted)      flags |= UPDATE_FLAG_INCLUDED;
        if (g->unconfirmed) flags |= UPDATE_FLAG_ON_TRIAL;
        if (g->finished)    flags |= UPDATE_FLAG_FINISHED;
        uint8_t error = g->error;
        if (!g->wanted && g->reported_error == GU_ERR_ROLLED_BACK) error = GU_ERR_ROLLED_BACK;
        put_screen(out + 8 * t, flags, gu_tx_percent(&s_tx, t), error, g->version);
    }
    uint8_t flags = UPDATE_FLAG_ONLINE;
    flags |= UPDATE_FLAG_CAN_CHOOSE;
    if (s_own_wanted) flags |= UPDATE_FLAG_INCLUDED;
    if (s_on_trial)   flags |= UPDATE_FLAG_ON_TRIAL;
    put_screen(out + 8 * GU_SPEEDO, flags, s_own_percent, s_own_error, s_version);
    unlock();
}
