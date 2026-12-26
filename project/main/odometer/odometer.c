#include "odometer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>

#define ODO_NAMESPACE   "odometer"
#define ODO_KEY_A       "odo_a"
#define ODO_KEY_B       "odo_b"

#define SAVE_INTERVAL_M 100

static const char *TAG = "ODOMETER";

typedef struct {
    uint64_t meters;
    uint32_t version;
    uint32_t crc;
} odo_record_t;

static nvs_handle_t odo_handle;

static uint64_t total_meters = 0;   // compiled default
static uint64_t last_saved_meters = 0;
static uint32_t current_version = 0;
static bool use_slot_a = true;

// The total is 64 bits, which this chip reads and writes in two halves.
static portMUX_TYPE total_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t save_lock;     // several tasks save

/* ===============================
   CRC Helper
   =============================== */

static uint32_t calculate_crc(const odo_record_t *rec)
{
    return esp_crc32_le(0,
                        (const uint8_t *)rec,
                        sizeof(odo_record_t) - sizeof(uint32_t));
}

static bool record_valid(odo_record_t *rec)
{
    uint32_t crc = calculate_crc(rec);
    return (crc == rec->crc);
}

/* ===============================
   INIT
   =============================== */

void odometer_init(void)
{
    save_lock = xSemaphoreCreateMutex();
    configASSERT(save_lock);

    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    ESP_ERROR_CHECK(nvs_open(ODO_NAMESPACE, NVS_READWRITE, &odo_handle));

    odo_record_t rec_a = {0};
    odo_record_t rec_b = {0};

    bool valid_a = false;
    bool valid_b = false;

    if (nvs_get_blob(odo_handle, ODO_KEY_A, &rec_a, &(size_t){sizeof(rec_a)}) == ESP_OK)
        valid_a = record_valid(&rec_a);

    if (nvs_get_blob(odo_handle, ODO_KEY_B, &rec_b, &(size_t){sizeof(rec_b)}) == ESP_OK)
        valid_b = record_valid(&rec_b);

    if (valid_a && valid_b) {
        if (rec_a.version >= rec_b.version) {
            total_meters = rec_a.meters;
            current_version = rec_a.version;
            use_slot_a = false;
        } else {
            total_meters = rec_b.meters;
            current_version = rec_b.version;
            use_slot_a = true;
        }
        ESP_LOGI(TAG, "Loaded dual copy: %llu meters (v%u)",
                 total_meters, current_version);
    }
    else if (valid_a) {
        total_meters = rec_a.meters;
        current_version = rec_a.version;
        use_slot_a = false;
        ESP_LOGW(TAG, "Recovered from slot A only");
    }
    else if (valid_b) {
        total_meters = rec_b.meters;
        current_version = rec_b.version;
        use_slot_a = true;
        ESP_LOGW(TAG, "Recovered from slot B only");
    }
    else {
        ESP_LOGW(TAG, "No valid record found. Using default: %llu meters",
                 total_meters);
        current_version = 1;
    }

    last_saved_meters = total_meters;
}

/* ===============================
   ADD DISTANCE
   =============================== */

void odometer_add_meters(uint32_t meters)
{
    taskENTER_CRITICAL(&total_mux);
    total_meters += meters;
    taskEXIT_CRITICAL(&total_mux);
}

/* ===============================
   INTERNAL SAVE
   =============================== */

static bool save_locked(void)
{
    odo_record_t rec = {0};

    rec.meters = odometer_get_meters();
    rec.version = current_version + 1;
    rec.crc = calculate_crc(&rec);

    const char *key = use_slot_a ? ODO_KEY_A : ODO_KEY_B;

    // Don't abort on a flash error while driving; keep the state and retry on
    // the next periodic save instead.
    esp_err_t err = nvs_set_blob(odo_handle, key, &rec, sizeof(rec));
    if (err == ESP_OK) {
        err = nvs_commit(odo_handle);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Save to %s failed: %s", key, esp_err_to_name(err));
        return false;
    }

    current_version = rec.version;
    use_slot_a = !use_slot_a;
    last_saved_meters = rec.meters;

    ESP_LOGI(TAG, "Saved %llu meters (v%u) to %s",
             rec.meters, rec.version, key);
    return true;
}

static bool save_record(void)
{
    xSemaphoreTake(save_lock, portMAX_DELAY);
    bool saved = save_locked();
    xSemaphoreGive(save_lock);
    return saved;
}

/* ===============================
   PERIODIC SAVE
   =============================== */

void odometer_periodic_save(void)
{
    if ((odometer_get_meters() - last_saved_meters) >= SAVE_INTERVAL_M)
    {
        save_record();
    }
}

/* ===============================
   FORCE SAVE
   =============================== */

void odometer_force_save(void)
{
    save_record();
}

/* ===============================
   SET
   =============================== */

bool odometer_set_meters(uint64_t meters)
{
    taskENTER_CRITICAL(&total_mux);
    total_meters = meters;
    taskEXIT_CRITICAL(&total_mux);
    // Both copies, so that losing one can't bring the old distance back.
    bool saved = save_record();
    return save_record() && saved;
}

/* ===============================
   RESET
   =============================== */

void odometer_reset(void)
{
    total_meters = 0;
    last_saved_meters = 0;
    save_record();
    ESP_LOGI(TAG, "Odometer reset to 0");
}

/* ===============================
   GETTERS
   =============================== */

uint64_t odometer_get_meters(void)
{
    taskENTER_CRITICAL(&total_mux);
    uint64_t meters = total_meters;
    taskEXIT_CRITICAL(&total_mux);
    return meters;
}

double odometer_get_miles(void)
{
    return (double)odometer_get_meters() / 1609.344;
}