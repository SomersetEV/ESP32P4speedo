#include "vehicle.h"

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbedtls/md.h"
#include "nvs.h"
#include "odometer/odometer.h"
#include "update/update.h"

static const char *TAG = "VEHICLE";

#define ODOMETER_MAX_M  1609344000u     // 1,000,000 miles: more than the display shows
#define ODOMETER_STEP_M 160             // tell the phone every tenth of a mile
#define TICK_MS         250             // immobiliser_tick()
#define CODE_MS         120000          // how long a code is shown and works
#define CODE_TRIES      3
#define WRONG_PIN_MS    2000            // makes trying out PINs slow

typedef struct { uint32_t session; uint8_t data[VEHICLE_REQUEST_MAX]; } request_t;
typedef struct { uint16_t id; uint8_t result; int32_t value; } setting_t;

static vehicle_hooks_t   s_hooks;
static QueueHandle_t     s_requests, s_replies;
static SemaphoreHandle_t s_lock;        // guards what follows
static uint8_t           s_tag, s_result;
static bool              s_unsaved;
static setting_t         s_settings[ZOMBIE_SETTING_COUNT];
static uint8_t           s_challenge[VEHICLE_CHALLENGE_SIZE];

static immobiliser_t     s_immobiliser;         // vehicle task; others only look at its state
static volatile uint32_t s_session = 1;         // changes as phones come and go
static volatile uint32_t s_trusted_session;     // the one that gave the right proof
static volatile uint16_t s_code;                // on the screen now, or 0
static uint32_t          s_code_ms;
static int               s_code_tries;

static charge_test_t     s_charge_test;
static uint32_t          s_charge_session;      // the phone that asked for it
static light_test_t      s_light_test;
static uint32_t          s_light_session;

static live_t            s_live;                // guarded by s_live_mux: the CAN task must not wait long
static portMUX_TYPE      s_live_mux = portMUX_INITIALIZER_UNLOCKED;

//-------------CAN-------------//
static uint32_t ms_now(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// Single shot, or a request nobody acknowledges would be repeated for ever and
// hold up the style frame. zombie.c asks again if there is no answer.
static bool can_send(uint16_t id, const uint8_t data[8]) {
    twai_message_t msg = { .ss = 1, .identifier = id, .data_length_code = 8 };
    memcpy(msg.data, data, 8);
    return twai_transmit(&msg, 0) == ESP_OK;
}

static bool can_receive(uint8_t data[8], uint32_t timeout_ms) {
    return xQueueReceive(s_replies, data, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

static const zombie_ops_t OPS = { can_send, can_receive, ms_now };

bool vehicle_can_frame(const twai_message_t *msg) {
    if (msg->identifier != ZOMBIE_REPLY_ID) return false;
    if (s_replies && msg->data_length_code == 8) xQueueSend(s_replies, msg->data, 0);
    return true;
}

bool vehicle_charge_test(void) { return s_charge_test.on; }

bool vehicle_light_test(void) { return s_light_test.on; }

void vehicle_can_tick(void) {
    if (!s_requests) return;
    charge_test_send(&s_charge_test);
    light_test_send(&s_light_test);
}

void vehicle_watch_frame(const twai_message_t *msg) {
    if (s_requests) {
        charge_test_heard(&s_charge_test, msg->identifier);
        light_test_heard(&s_light_test, msg->identifier);
    }
    if (msg->identifier != LIGHT_STATUS_ID && msg->identifier != LIGHT_THERMAL_ID) return;
    uint32_t now = ms_now();
    taskENTER_CRITICAL(&s_live_mux);
    live_frame(&s_live, msg->identifier, msg->data, msg->data_length_code, now);
    taskEXIT_CRITICAL(&s_live_mux);
}

//-------------IMMOBILISER (vehicle task)-------------//
static bool store_config(const immobiliser_config_t *config) {
    nvs_handle_t nvs;
    if (nvs_open("immobiliser", NVS_READWRITE, &nvs) != ESP_OK) return false;
    bool ok = nvs_set_blob(nvs, "config", config, sizeof(*config)) == ESP_OK && nvs_commit(nvs) == ESP_OK;
    nvs_close(nvs);
    return ok;
}

static immobiliser_config_t load_config(void) {
    immobiliser_config_t config = { 0 };
    nvs_handle_t nvs;
    size_t size = sizeof(config);
    if (nvs_open("immobiliser", NVS_READONLY, &nvs) != ESP_OK) return config;     // never turned on
    if (nvs_get_blob(nvs, "config", &config, &size) != ESP_OK || size != sizeof(config))
        memset(&config, 0, sizeof(config));
    nvs_close(nvs);
    return config;
}

static bool moving(void) { return s_hooks.moving(); }

static const immobiliser_ops_t IMMOBILISER_OPS = { &OPS, store_config, moving };

static bool immobiliser_on(void) { return s_immobiliser.state != IMMOBILISER_OFF; }

static void new_challenge(void) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_fill_random(s_challenge, sizeof(s_challenge));
    xSemaphoreGive(s_lock);
}

static zombie_result_t show_code(void) {
    if (immobiliser_on()) return ZOMBIE_REFUSED;
    if (s_hooks.in_gear()) return ZOMBIE_NOT_PARKED;
    s_code_ms    = ms_now();
    s_code_tries = CODE_TRIES;
    s_code       = (uint16_t)(1000 + esp_random() % 9000);
    return ZOMBIE_OK;
}

static zombie_result_t enable(const request_t *q, uint16_t code) {
    if (immobiliser_on()) return ZOMBIE_REFUSED;
    if (s_code == 0) return ZOMBIE_WRONG_CODE;
    if (code != s_code) {
        if (--s_code_tries <= 0) s_code = 0;
        return ZOMBIE_WRONG_CODE;
    }
    zombie_result_t r = q->data[0] == VEHICLE_ENABLE_BENCH
                            ? immobiliser_enable_bench(&s_immobiliser, q->data + 4)
                            : immobiliser_enable(&s_immobiliser, q->data + 4);
    ESP_LOGW(TAG, "immobiliser on: result %d", r);
    if (r == ZOMBIE_OK) {
        s_code            = 0;
        s_trusted_session = q->session;
        s_unsaved         = false;
    }
    return r;
}

static zombie_result_t unlock(const request_t *q) {
    if (!immobiliser_on()) return ZOMBIE_REFUSED;
    uint8_t message[6 + VEHICLE_CHALLENGE_SIZE] = "unlock", proof[32], different = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(message + 6, s_challenge, sizeof(s_challenge));
    xSemaphoreGive(s_lock);
    new_challenge();                    // a proof works once
    if (mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), s_immobiliser.config.key,
                        IMMOBILISER_KEY_SIZE, message, sizeof(message), proof) != 0) return ZOMBIE_REFUSED;
    for (int i = 0; i < 16; i++) different |= proof[i] ^ q->data[2 + i];
    if (different) {
        ESP_LOGW(TAG, "wrong PIN");
        vTaskDelay(pdMS_TO_TICKS(WRONG_PIN_MS));
        return ZOMBIE_WRONG_PIN;
    }
    s_trusted_session = q->session;
    immobiliser_unlock(&s_immobiliser);
    return ZOMBIE_OK;
}

bool vehicle_view(char *text, size_t size) {
    uint16_t code = s_code;
    if (!code) return false;
    snprintf(text, size, "Phone code\n%u", code);
    return true;
}

vehicle_lock_t vehicle_lock(void) {
    if (!s_requests || s_hooks.moving()) return VEHICLE_UNLOCKED;       // the speed matters more
    if (s_immobiliser.state == IMMOBILISER_UNLOCKING) return VEHICLE_UNLOCKING;
    if (s_immobiliser.state != IMMOBILISER_LOCKED) return VEHICLE_UNLOCKED;
    bool bench = immobiliser_is_bench(&s_immobiliser);
    if (s_immobiliser.held) return bench ? VEHICLE_HELD_BENCH : VEHICLE_HELD;
    return bench ? VEHICLE_LOCKED_BENCH : VEHICLE_LOCKED;
}

//-------------REQUESTS (vehicle task)-------------//
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t get_u32(const uint8_t *p) { return get_u16(p) | (uint32_t)get_u16(p + 2) << 16; }

static void store(uint16_t id, zombie_result_t result, int32_t value) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < ZOMBIE_SETTING_COUNT; i++)
        if (s_settings[i].id == id) s_settings[i] = (setting_t) { id, result, value };
    xSemaphoreGive(s_lock);
}

static zombie_result_t read_settings(void) {
    zombie_result_t all = ZOMBIE_OK;
    for (int i = 0; i < ZOMBIE_SETTING_COUNT; i++) {
        int32_t value = 0;
        // Once it doesn't answer, don't wait for each of the others too.
        zombie_result_t r = all == ZOMBIE_NO_ANSWER ? all : zombie_read(&OPS, s_settings[i].id, &value);
        store(s_settings[i].id, r, value);
        if (r != ZOMBIE_OK) all = r;
    }
    return all;
}

static zombie_result_t set_setting(uint16_t id, int32_t value) {
    int32_t wanted = value;
    zombie_result_t r = zombie_set(&OPS, id, &value);
    ESP_LOGI(TAG, "setting %u = %ld/32: result %d", id, (long)wanted, r);
    if (r == ZOMBIE_OK || r == ZOMBIE_NOT_STORED) {
        store(id, ZOMBIE_OK, value);
        s_unsaved = true;
    }
    return r;
}

static zombie_result_t set_odometer(uint32_t metres) {
    ESP_LOGW(TAG, "odometer: %llu m, now set to %lu m",
             (unsigned long long)odometer_get_meters(), (unsigned long)metres);
    return odometer_set_meters(metres) ? ZOMBIE_OK : ZOMBIE_NOT_STORED;
}

static zombie_result_t ask_live(void) {
    live_t next = { 0 };
    zombie_result_t r = live_ask(&next, &OPS);
    charge_test_asked(&s_charge_test, r);
    if (s_charge_test.on) {
        next = (live_t) { .result = ZOMBIE_OK, .opmode = 4 };       // Charge
        r    = ZOMBIE_OK;
    }
    taskENTER_CRITICAL(&s_live_mux);
    next.light   = s_live.light;
    next.thermal = s_live.thermal;
    s_live       = next;
    taskEXIT_CRITICAL(&s_live_mux);
    return r;
}

static zombie_result_t carry_out(const request_t *q) {
    const uint8_t op = q->data[0];
    // Its data would hold up the answers, and the gauges are about to restart.
    if (update_sending()) return ZOMBIE_UPDATING;
    if (op == VEHICLE_READ) return read_settings();
    if (op == VEHICLE_ASK_LIVE) return ask_live();
    if (op == VEHICLE_UNLOCK) return unlock(q);
    if (immobiliser_on() && q->session != s_trusted_session) return ZOMBIE_LOCKED;
    if (op == VEHICLE_RELEASE) {
        if (!immobiliser_on()) return ZOMBIE_REFUSED;
        immobiliser_release(&s_immobiliser);
        return ZOMBIE_OK;
    }
    if (op == VEHICLE_LIGHT_TEST) {             // dimming does no harm, whatever the car is doing
        s_light_session = q->session;
        return light_test_set(&s_light_test, q->data[2] != 0);
    }
    if (s_hooks.moving()) return ZOMBIE_NOT_PARKED;
    if (op == VEHICLE_CODE) return show_code();
    if (op == VEHICLE_ENABLE || op == VEHICLE_ENABLE_BENCH) return enable(q, get_u16(q->data + 2));
    if (op == VEHICLE_ODOMETER) return set_odometer(get_u32(q->data + 2));
    if (s_hooks.in_gear()) return ZOMBIE_NOT_PARKED;
    if (op == VEHICLE_CHARGE_TEST) {
        if (!q->data[2]) {
            charge_test_stop(&s_charge_test);
            return ZOMBIE_OK;
        }
        s_charge_session = q->session;
        return charge_test_start(&s_charge_test);
    }
    if (op == VEHICLE_LOCK) return immobiliser_lock(&s_immobiliser);
    if (op == VEHICLE_SET) return set_setting(get_u16(q->data + 2), (int32_t)get_u32(q->data + 4));
    zombie_result_t r = op == VEHICLE_DISABLE ? immobiliser_disable(&s_immobiliser)
                                              : immobiliser_save_settings(&s_immobiliser);
    if (op == VEHICLE_DISABLE) ESP_LOGW(TAG, "immobiliser off: result %d", r);
    if (r == ZOMBIE_OK) s_unsaved = false;
    return r;
}

static void set_result(uint8_t tag, zombie_result_t result) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_tag    = tag;
    s_result = result;
    xSemaphoreGive(s_lock);
    s_hooks.notify_phone();
}

static void vehicle_task(void *arg) {
    request_t q;
    uint32_t  shown_tenths = 0;
    bool      shown_parked = false;
    int       shown_state  = -1;
    while (1) {
        if (!update_sending()) immobiliser_tick(&s_immobiliser);        // first: it may have to lock
        if (s_charge_test.on && (s_charge_session != s_session || s_hooks.moving() || s_hooks.in_gear()))
            charge_test_stop(&s_charge_test);
        if (s_light_test.on && s_light_session != s_session) light_test_set(&s_light_test, false);
        if (xQueueReceive(s_requests, &q, pdMS_TO_TICKS(TICK_MS)) == pdTRUE) {
            set_result(q.data[1], ZOMBIE_WORKING);
            set_result(q.data[1], carry_out(&q));
        }
        charge_test_tick(&s_charge_test);
        if (s_code && ms_now() - s_code_ms > CODE_MS) s_code = 0;
        uint32_t tenths = (uint32_t)(odometer_get_meters() / ODOMETER_STEP_M);
        bool     parked = !s_hooks.moving() && !s_hooks.in_gear();
        int      state  = s_immobiliser.state;
        if (tenths != shown_tenths || parked != shown_parked || state != shown_state) {
            shown_state  = state;
            shown_tenths = tenths;
            shown_parked = parked;
            s_hooks.notify_phone();
        }
    }
}

void vehicle_start(const vehicle_hooks_t *hooks) {
    static const uint16_t ids[ZOMBIE_SETTING_COUNT] = ZOMBIE_SETTINGS;
    for (int i = 0; i < ZOMBIE_SETTING_COUNT; i++) s_settings[i].id = ids[i];
    s_hooks    = *hooks;
    s_replies  = xQueueCreate(8, 8);
    s_lock     = xSemaphoreCreateMutex();
    QueueHandle_t requests = xQueueCreate(4, sizeof(request_t));
    if (!s_replies || !s_lock || !requests) return;
    s_charge_test.can = &OPS;
    s_light_test.can  = &OPS;
    new_challenge();
    const immobiliser_config_t config = load_config();
    esp_reset_reason_t reason = esp_reset_reason();
    immobiliser_start(&s_immobiliser, &IMMOBILISER_OPS, &config,
                      reason == ESP_RST_POWERON || reason == ESP_RST_UNKNOWN);
    s_requests = requests;          // last: vehicle_request() refuses until this is set
    xTaskCreatePinnedToCore(vehicle_task, "vehicle", 6144, NULL, 3, NULL, 0);
}

//-------------BLE-------------//
bool vehicle_request(const uint8_t *data, size_t len) {
    static const uint8_t lengths[] = { 0, 2, 8, 2, 6, 2, 20, 18, 2, 20, 2, 2, 2, 3, 3 };     // by operation
    if (!s_requests || len < 2 || data[0] < VEHICLE_READ || data[0] > VEHICLE_LIGHT_TEST ||
        len != lengths[data[0]]) return false;
    if (data[0] == VEHICLE_SET && !zombie_is_setting(get_u16(data + 2))) return false;
    if (data[0] == VEHICLE_ODOMETER && get_u32(data + 2) >= ODOMETER_MAX_M) return false;
    request_t q = { .session = s_session };
    memcpy(q.data, data, len);
    return xQueueSend(s_requests, &q, 0) == pdTRUE;
}

void vehicle_phone_present(bool present) {
    if (!s_requests) return;
    s_session = s_session + 1;          // whoever comes next has to prove itself again
    if (present) new_challenge();
}

static void put_u32(uint8_t *p, uint32_t v) {
    for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}

void vehicle_live(uint8_t out[LIVE_SIZE]) {
    uint32_t now = ms_now();
    taskENTER_CRITICAL(&s_live_mux);
    live_t live = s_live;
    taskEXIT_CRITICAL(&s_live_mux);
    live_pack(&live, s_requests ? s_hooks.brightness() : 0, now, out);
    out[3] |= LIVE_FLAG_CAN_TEST | LIVE_FLAG_CAN_LIGHTS;
    if (s_light_test.on)  out[3] |= LIVE_FLAG_LIGHT_TEST;
    if (s_charge_test.on) out[3] |= LIVE_FLAG_CHARGE_TEST;
}

void vehicle_status(uint8_t out[VEHICLE_STATUS_SIZE]) {
    memset(out, 0, VEHICLE_STATUS_SIZE);
    out[0] = 1;
    if (!s_requests) return;
    if (s_hooks.moving() || s_hooks.in_gear()) out[1] |= VEHICLE_FLAG_NOT_PARKED;
    if (s_unsaved)                             out[1] |= VEHICLE_FLAG_UNSAVED;
    put_u32(out + 4, (uint32_t)odometer_get_meters());
    out[8] = ZOMBIE_SETTING_COUNT;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    out[2] = s_tag;
    out[3] = s_result;
    for (int i = 0; i < ZOMBIE_SETTING_COUNT; i++) {
        uint8_t *p = out + 12 + 8 * i;
        p[0] = (uint8_t)s_settings[i].id;
        p[1] = (uint8_t)(s_settings[i].id >> 8);
        p[2] = s_settings[i].result;
        put_u32(p + 4, (uint32_t)s_settings[i].value);
    }
    uint8_t *p = out + 12 + 8 * ZOMBIE_SETTING_COUNT;
    p[0] = (uint8_t)s_immobiliser.state;
    p[1] = s_session == s_trusted_session;
    p[2] = immobiliser_is_bench(&s_immobiliser);
    p[3] = 0x80 | s_immobiliser.held;
    memcpy(p + 4, s_challenge, sizeof(s_challenge));
    xSemaphoreGive(s_lock);
}
