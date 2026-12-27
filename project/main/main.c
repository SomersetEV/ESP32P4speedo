#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_memory_utils.h"
#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "bsp_board_extra.h"
#include "lvgl.h"
#include "ui.h"
#include "driver/gpio.h"
#include "driver/twai.h"
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "esp_timer.h"
#include "odometer/odometer.h"
#include "ble_style.h"
#include "update/update.h"
#include "vehicle/vehicle.h"

// This screen and its firmware version, for updates from the phone (update/update.h).
// Raise the version for every release. The format is fixed: tools read it from
// the finished firmware.
#define FW_MARKER "SEVFW:SPEEDO:1.0.13"

//-----Pin Assignment---------//

// CAN bus (MCP2551 transceiver)
// NOTE: MCP2551 RXD output is 5V — use 10kΩ+20kΩ voltage divider before ESP32 RX pin.
//       MCP2551 TXD input accepts 3.3V logic directly from ESP32.
// The holes marked 22 and 21 face each other on the board's 40-pin header, and
// the board itself uses neither. Change these if it is wired elsewhere.
#define CAN_TX_PIN   22          // ESP32 TX → MCP2551 TXD
#define CAN_RX_PIN   21          // MCP2551 RXD → (voltage divider) → ESP32 RX
#if (CAN_TX_PIN < 0) || (CAN_RX_PIN < 0) || (CAN_TX_PIN == CAN_RX_PIN)
#error "Set CAN_TX_PIN / CAN_RX_PIN in main.c to the GPIOs wired to the MCP2551"
#endif
#define CAN_TX_GPIO  ((gpio_num_t)CAN_TX_PIN)
#define CAN_RX_GPIO  ((gpio_num_t)CAN_RX_PIN)
#define CAN_RX_QUEUE_LEN 32
#define CAN_TX_QUEUE_LEN 32     // firmware updates to the gauges send 2 frames per ms

// ZombieVerter mapped CAN messages
// Direction: Zombie "dir" spot value, TX map: pos 0, 8 bits, gain 1
//            -1=R  0=N  1=D  (2=Park shown as N)
#define ZOMBIE_DIR_CAN_ID    0x7F0
#define ZOMBIE_DIR_BYTE      0
// Road speed: Zombie "Veh_Speed" (kph), TX map: pos 0, 16 bits, gain 1
#define ZOMBIE_SPEED_CAN_ID  0x7F1
#define ZOMBIE_SPEED_BYTE    0
#define ZOMBIE_SPEED_GAIN    1.0f   // raw * gain = speed in km/h (or mph, see below)
#define ZOMBIE_SPEED_IN_KMH  1      // 1 = value is km/h, 0 = value is already mph
// Motor RPM: Zombie "speed" (rpm), TX map: pos 0, 16 bits, gain 1. Signed, so
// reverse reads negative; the arc shows the magnitude.
#define ZOMBIE_RPM_CAN_ID    0x7F2
#define ZOMBIE_RPM_BYTE      0

// Light ECU status frame (statid, default 0x310): byte 0 bit 0 = side lights (IN1)
#define LIGHTECU_STATUS_ID   0x310
#define LIGHTECU_SIDELIGHT_BIT 0x01
#define SIDELIGHT_TIMEOUT_MS 1000   // no status frame → normal brightness

// FOCCCI charge port frame (ZombieVerter-written map): byte 3 = PortState
// 3 = ChargingAC, 4 = ChargingDC. The screen goes dark while charging.
#define FOCCCI_PORT_ID       0x357
#define FOCCCI_PORTSTATE_BYTE 3
#define CHARGE_TIMEOUT_MS    2000

#define GEAR_TIMEOUT_MS      1000   // no dir frame → N

//--------------------------//

// Gear pill index from Zombie dir: 0=R 1=N 2=D  (default N until first CAN frame)
static volatile int      g_can_gear_idx = 1;
static volatile uint32_t g_can_gear_ms  = 0;     // time of last dir frame
static volatile bool     g_gear_seen    = false;
// Motor RPM from the Zombie CAN map (ZOMBIE_RPM_CAN_ID)
static volatile uint32_t g_can_rpm      = 0;
static volatile uint32_t g_can_rpm_ms   = 0;     // time of last RPM frame
#define RPM_TIMEOUT_MS  500    // no RPM frame for this long → RPM = 0

// Backlight levels
#define BL_NORMAL  100
#define BL_DIM      50
#define BL_OFF       0

// Sidelights (light ECU status frame) and charging (FOCCCI PortState)
static volatile bool     g_sidelights_on = false;
static volatile uint32_t g_sidelights_ms = 0;
static volatile bool     g_charging      = false;
static volatile uint32_t g_charging_ms   = 0;

//-------------ROAD SPEED (ZombieVerter road speed over CAN)-------------//
#define SPEED_MAX_MPH        150.0f   // display clamp; above this is not road speed
#define SPEED_TIMEOUT_MS     1000     // no speed frame for 1 s → 0 mph
#define SPEED_FILTER_ALPHA   0.20f    // EMA, ~250 ms settle at the 20 Hz task rate
#define METRES_PER_MILE      1609.344f

static volatile float    g_can_speed_mph = 0.0f;  // latest value from CAN
static volatile uint32_t g_can_speed_ms  = 0;     // time of last speed frame

volatile float g_speed_mph = 0.0f;                // filtered, for display

//-------------DISPLAY STYLE (phone or IN3 button, sent to the gauges, saved in NVS)-------------//
// can_task counts presses of the style button (UI_STYLE_BTN_*, see
// ui_style.h). gauge_timer (LVGL context) steps the style once per press,
// after the boot screen has gone; presses during boot are applied then.
// can_task sends the result to the gauge screens (UI_STYLE_CAN_ID).
// A phone can also pick a style over BLE (ble_style.h), by number.
// Set DEBUG_STYLE_CYCLE to 1 to cycle the styles every STYLE_CYCLE_MS on the
// bench, with no button. The style is not saved while that is on.
#define DEBUG_STYLE_CYCLE 0
#define STYLE_CYCLE_MS    5000

#define STYLE_NONE        0xFF
static volatile uint8_t g_style_presses = 0;          // counted by can_task
static volatile uint8_t g_style_shown   = STYLE_NONE; // what can_task sends; NONE until the boot screen has gone
static bool             g_ui_ready  = false;  // set when the startup sweep begins
static nvs_handle_t     s_ui_nvs;
static bool             s_ui_nvs_ok = false;

// Call after odometer_init(), which initialises NVS.
static uint8_t style_load(void) {
    uint8_t s = UI_STYLE_DEFAULT;
    s_ui_nvs_ok = (nvs_open("ui", NVS_READWRITE, &s_ui_nvs) == ESP_OK);
    if (s_ui_nvs_ok) nvs_get_u8(s_ui_nvs, "style", &s);
    return s < UI_STYLE_COUNT ? s : UI_STYLE_DEFAULT;
}

//------------------------------//

//-----------Road speed / odometer task-------------------------------------//
// Speed comes from ZombieVerter over CAN (see can_task). This task applies the
// timeout, filters the value for display and integrates it for the odometer.

void speed_task(void *arg) {
    static float meter_frac = 0.0f;   // sub-metre accumulator
    uint64_t lastUs = esp_timer_get_time();

    while (true) {
        uint64_t nowUs = esp_timer_get_time();
        float dt_s = (float)(nowUs - lastUs) / 1000000.0f;
        lastUs = nowUs;

        float mph_raw = g_can_speed_mph;
        uint32_t now_ms = (uint32_t)(nowUs / 1000);
        if (now_ms - g_can_speed_ms > SPEED_TIMEOUT_MS) {
            mph_raw = 0.0f;
        }

        // ── Speed (display) ───────────────────────────────────────────────
        if (mph_raw == 0.0f) {
            g_speed_mph = 0.0f;
        } else {
            g_speed_mph += SPEED_FILTER_ALPHA * (mph_raw - g_speed_mph);
        }

        // ── Odometer (integrate unfiltered speed → metres) ────────────────
        meter_frac += mph_raw * (METRES_PER_MILE / 3600.0f) * dt_s;
        uint32_t whole = (uint32_t)meter_frac;
        if (whole > 0) {
            odometer_add_meters(whole);
            meter_frac -= whole;
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

//--------------------------------------------------------------------------//

//-----------CAN bus (RPM, gear, speed: ZombieVerter CAN map)--------------//
// RPM:   ZOMBIE_RPM_CAN_ID, int16 little-endian rpm (magnitude shown)
// Gear:  ZOMBIE_DIR_CAN_ID, signed byte — -1=R  0=N  1=D
//        Pill index: 0=R 1=N 2=D
// Speed: ZOMBIE_SPEED_CAN_ID, int16 little-endian × ZOMBIE_SPEED_GAIN
//        (signed, so reverse doesn't wrap to ~65000; magnitude shown)
// Sidelights: light ECU status, byte 0 bit 0.  Charging: FOCCCI PortState.

static uint32_t ms_now(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static volatile uint8_t g_brightness = BL_NORMAL;     // what it is set to now, for the phone

// Only touches the LEDC (and the BSP's log line) when the level actually changes.
// Called every can_task pass, so the timeouts below take effect on their own.
static void update_backlight(void) {
    static int last_level = -1;
    uint32_t t = ms_now();
    bool side = vehicle_light_test() || (g_sidelights_on && (t - g_sidelights_ms) <= SIDELIGHT_TIMEOUT_MS);
    bool chg  = vehicle_charge_test() || (g_charging && (t - g_charging_ms) <= CHARGE_TIMEOUT_MS);
    int level = chg ? BL_OFF : (side ? BL_DIM : BL_NORMAL);
    if (level != last_level) {
        bsp_display_brightness_set(level);
        last_level = level;
        g_brightness = (uint8_t)level;
    }
}

static void can_init(void) {
    // Normal mode, because the speedo sends the style frame.
    twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(
        CAN_TX_GPIO, CAN_RX_GPIO, TWAI_MODE_NORMAL);
    g_cfg.rx_queue_len = CAN_RX_QUEUE_LEN;
    g_cfg.tx_queue_len = CAN_TX_QUEUE_LEN;
    // Adjust baud rate macro to match your CAN network (500K is most common):
    twai_timing_config_t  t_cfg = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t  f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    ESP_ERROR_CHECK(twai_driver_install(&g_cfg, &t_cfg, &f_cfg));
    ESP_ERROR_CHECK(twai_start());
}

// A node that sends can be forced off the bus by errors (a short, a wiring
// fault). It then receives nothing either, so without this the speed and RPM
// would stay dead until a power cycle.
static void can_recover(const twai_status_info_t *st) {
    if (st->state == TWAI_STATE_BUS_OFF) {
        ESP_LOGW("CAN", "bus off, recovering");
        twai_initiate_recovery();       // ends in STOPPED
    } else if (st->state == TWAI_STATE_STOPPED) {
        twai_start();
    }
}

// Send the style on a change and every UI_STYLE_CAN_PERIOD_MS. Single shot, so
// nothing is resent forever when the bus is unplugged. The driver then also
// drops a frame that loses arbitration, which is likely for an ID this low in
// priority, so a failed send is tried again a few times.
static void style_send(const twai_status_info_t *st) {
    enum { RETRIES = 10, RETRY_MS = 10 };
    static uint8_t  sent = STYLE_NONE;
    static uint32_t sent_ms, failed;
    static int      retries;

    uint8_t  style = g_style_shown;
    uint32_t now   = ms_now();
    if (style == STYLE_NONE || st->state != TWAI_STATE_RUNNING) return;
    // During an update the queue is rarely empty, and the gauges still need the style.
    if (st->msgs_to_tx > 0 && !update_sending()) return;

    if (style != sent || now - sent_ms >= UI_STYLE_CAN_PERIOD_MS) {
        retries = RETRIES;
    } else if (st->tx_failed_count != failed && retries > 0 && now - sent_ms >= RETRY_MS) {
        retries--;
    } else {
        return;
    }
    twai_message_t out = {
        .ss = 1, .identifier = UI_STYLE_CAN_ID, .data_length_code = 1, .data = { style },
    };
    failed = st->tx_failed_count;
    if (twai_transmit(&out, 0) == ESP_OK) {
        sent    = style;
        sent_ms = now;
    }
}

void can_task(void *arg) {
    twai_message_t msg;

    while (true) {
        bool got = twai_receive(&msg, pdMS_TO_TICKS(100)) == ESP_OK;
        update_backlight();     // also runs on timeouts
        vehicle_can_tick();

        twai_status_info_t st;
        if (twai_get_status_info(&st) == ESP_OK) {
            can_recover(&st);
            style_send(&st);
        }
        if (!got)
            continue;

        // Only standard data frames carry anything we decode.
        if (msg.extd || msg.rtr)
            continue;
        if (update_can_frame(&msg))     // a gauge's answer about a firmware update
            continue;
        if (vehicle_can_frame(&msg))    // the ZombieVerter's answer about a setting
            continue;
        vehicle_watch_frame(&msg);

        // ── Motor RPM (Zombie "speed", int16 little-endian) ──────────────
        if (msg.identifier == ZOMBIE_RPM_CAN_ID &&
            msg.data_length_code >= ZOMBIE_RPM_BYTE + 2) {
            int16_t raw_rpm = (int16_t)(msg.data[ZOMBIE_RPM_BYTE] |
                                        (msg.data[ZOMBIE_RPM_BYTE + 1] << 8));
            int32_t rpm_val = raw_rpm < 0 ? -(int32_t)raw_rpm : raw_rpm;
            g_can_rpm    = (uint32_t)rpm_val;
            g_can_rpm_ms = ms_now();
        }

        // ── Gear position (Zombie dir: -1=R 0=N 1=D 2=P) ─────────────────
        // No P on the display, so Park (and anything unexpected) shows N.
        if (msg.identifier == ZOMBIE_DIR_CAN_ID &&
            msg.data_length_code > ZOMBIE_DIR_BYTE) {
            int8_t dir = (int8_t)msg.data[ZOMBIE_DIR_BYTE];
            g_can_gear_idx = (dir == -1) ? 0 : (dir == 1) ? 2 : 1;   // unsafe_to_update() relies on 1 = not in gear
            g_can_gear_ms  = ms_now();
            g_gear_seen    = true;
        }

        // ── Road speed (Zombie, int16 little-endian) ─────────────────────
        if (msg.identifier == ZOMBIE_SPEED_CAN_ID &&
            msg.data_length_code >= ZOMBIE_SPEED_BYTE + 2) {
            int16_t raw = (int16_t)(msg.data[ZOMBIE_SPEED_BYTE] |
                                    (msg.data[ZOMBIE_SPEED_BYTE + 1] << 8));
            float spd = fabsf(raw * ZOMBIE_SPEED_GAIN);
#if ZOMBIE_SPEED_IN_KMH
            spd *= 0.621371f;
#endif
            if (spd > SPEED_MAX_MPH) spd = SPEED_MAX_MPH;
            g_can_speed_mph = spd;
            g_can_speed_ms  = ms_now();
        }

        // ── Sidelights (light ECU status, byte 0 bit 0) ──────────────────
        if (msg.identifier == LIGHTECU_STATUS_ID && msg.data_length_code >= 1) {
            g_sidelights_on = (msg.data[0] & LIGHTECU_SIDELIGHT_BIT) != 0;
            g_sidelights_ms = ms_now();
            update_backlight();
        }

        // ── Style button (same frame, byte 0 bit 2 = IN3): count presses ─
        if (msg.identifier == UI_STYLE_BTN_CAN_ID &&
            msg.data_length_code > UI_STYLE_BTN_BYTE) {
            static int8_t   btn_prev    = -1;   // -1 until the first frame
            static uint32_t btn_last_ms = 0;
            int8_t   on  = (msg.data[UI_STYLE_BTN_BYTE] & UI_STYLE_BTN_MASK) ? 1 : 0;
            uint32_t now = ms_now();
            if (btn_prev == 0 && on && now - btn_last_ms >= UI_STYLE_BTN_LOCKOUT_MS) {
                g_style_presses++;
                btn_last_ms = now;
            }
            btn_prev = on;
        }

        // ── Charging (FOCCCI PortState 3 = AC, 4 = DC) ───────────────────
        if (msg.identifier == FOCCCI_PORT_ID &&
            msg.data_length_code > FOCCCI_PORTSTATE_BYTE) {
            uint8_t ps = msg.data[FOCCCI_PORTSTATE_BYTE];
            g_charging    = (ps == 3 || ps == 4);
            g_charging_ms = ms_now();
            update_backlight();
        }
    }
}

//--------------------------------------------------------------------------//

// Apply the phone's choice, then one step per button press (or bench cycle). Runs in gauge_timer,
// so it holds the LVGL lock. Waits until the boot screen has gone; presses
// made before then are kept and applied at that point.
static void apply_style_request(void) {
    if (!g_ui_ready) return;
    static uint8_t seen = 0;
    uint8_t presses = g_style_presses;
    uint8_t steps   = (uint8_t)(presses - seen);   // wraps correctly
    seen = presses;
#if DEBUG_STYLE_CYCLE
    static uint32_t last_cycle = 0;
    uint32_t now = ms_now();
    if (now - last_cycle >= STYLE_CYCLE_MS) {
        last_cycle = now;
        steps++;
    }
#endif
    uint8_t style = ui_get_style();
    ble_style_take_request(&style);
    uint8_t next = (uint8_t)((style + steps) % UI_STYLE_COUNT);
    g_style_shown = next;
    ble_style_set_current(next);
    if (next == ui_get_style()) return;
    ui_set_style(next);
#if !DEBUG_STYLE_CYCLE
    if (s_ui_nvs_ok) {   // only on a change, so flash wear stays low
        nvs_set_u8(s_ui_nvs, "style", next);
        nvs_commit(s_ui_nvs);
    }
#endif
}


//-------------FIRMWARE UPDATES (update/update.h)-------------//
// An update only runs while the vehicle is still, out of gear and not
// charging. A frame that isn't arriving says nothing either way, so on a
// bench with no ZombieVerter nothing is checked: starting the update on the
// phone is then the only say anyone has in it.
#define UPDATE_STILL_MPH  0.5f
#define UPDATE_STILL_RPM  50

// Reads the time after the stamp: the other way round, a frame arriving in
// between would look 49 days old.
static bool recent(const volatile uint32_t *stamp, uint32_t timeout) {
    uint32_t at = *stamp;
    return ms_now() - at <= timeout;
}

static bool vehicle_moving(void) {
    bool moving  = g_can_speed_mph > UPDATE_STILL_MPH && recent(&g_can_speed_ms, SPEED_TIMEOUT_MS);
    bool turning = g_can_rpm > UPDATE_STILL_RPM && recent(&g_can_rpm_ms, RPM_TIMEOUT_MS);
    return moving || turning;
}

static uint8_t screen_brightness(void) { return g_brightness; }

static bool vehicle_in_gear(void) {
    return g_gear_seen && g_can_gear_idx != UI_GEAR_N && recent(&g_can_gear_ms, GEAR_TIMEOUT_MS);
}

static bool unsafe_to_update(void) {
    bool chg = vehicle_charge_test() || (g_charging && recent(&g_charging_ms, CHARGE_TIMEOUT_MS));
    return vehicle_moving() || vehicle_in_gear() || chg;
}

static bool screen_running(void) { return g_ui_ready; }

// Messages over the gauge: updates, and the code for the phone. Runs in gauge_timer, so it holds the LVGL lock.
static void show_update(void) {
    static lv_obj_t *cover, *label, *bar;
    char text[64];
    int  percent;
    if (!g_ui_ready) return;
    if (!update_view(text, sizeof(text), &percent) && !vehicle_view(text, sizeof(text))) {
        if (cover) lv_obj_del(cover);
        cover = NULL;
        return;
    }
    if (text[0] == '\0') return;      // no news
    if (!cover) {
        cover = lv_obj_create(lv_layer_top());
        lv_obj_remove_style_all(cover);
        lv_obj_set_size(cover, LV_PCT(100), LV_PCT(100));
        lv_obj_set_style_bg_color(cover, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(cover, LV_OPA_COVER, 0);
        label = lv_label_create(cover);
        lv_obj_set_style_text_font(label, &lv_font_montserrat_44, 0);
        lv_obj_set_style_text_color(label, lv_color_white(), 0);
        lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_align(label, LV_ALIGN_CENTER, 0, -40);
        bar = lv_bar_create(cover);
        lv_obj_set_size(bar, 440, 24);
        lv_obj_align(bar, LV_ALIGN_CENTER, 0, 90);
    }
    if (strcmp(lv_label_get_text(label), text) != 0) lv_label_set_text(label, text);
    if (percent < 0) {
        if (!lv_obj_has_flag(bar, LV_OBJ_FLAG_HIDDEN)) lv_obj_add_flag(bar, LV_OBJ_FLAG_HIDDEN);
    } else {
        if (lv_obj_has_flag(bar, LV_OBJ_FLAG_HIDDEN)) lv_obj_clear_flag(bar, LV_OBJ_FLAG_HIDDEN);
        lv_bar_set_value(bar, percent, LV_ANIM_OFF);      // does nothing if unchanged
    }
}

// ── Startup sweep ─────────────────────────────────────────────────────────
// Called by ui.c once the boot screen transition fires.
// gauge_timer runs the sweep, then hands off to live data. It goes by the
// clock, not by timer calls: those wait for the screen to redraw, which would
// stretch the sweep. The gauge screens sweep at the same time with the same
// times (GS_SWEEP_*_MS in their gs_style_input.h): keep in step.

#define SWEEP_UP_MS   1500
#define SWEEP_DOWN_MS 1500

static bool     g_startup_active = false;
static bool     g_startup_peaked = false;   // the top of the sweep has been shown
static uint32_t g_startup_ms     = 0;       // when the sweep began

void startup_sweep_begin(void)
{
    g_startup_active = true;
    g_startup_peaked = false;
    g_startup_ms     = ms_now();
    g_ui_ready       = true;   // boot screen gone: style changes may apply now
}

// Gear sequence: R→N→D→N  (4 stages, one per quarter of sweep time)
static const int sweep_gear_seq[] = {0, 1, 2, 1};
#define SWEEP_GEAR_STAGES (int)(sizeof(sweep_gear_seq) / sizeof(sweep_gear_seq[0]))

// The ui_set_* setters skip unchanged values, so this calls them every tick
// and only real changes reach the screen, whatever the style.
void gauge_timer(lv_timer_t * t) {

    apply_style_request();
    show_update();

    // ── Startup sweep ─────────────────────────────────────────────────────
    if (g_startup_active) {
        uint32_t elapsed = ms_now() - g_startup_ms;
        if (elapsed >= SWEEP_UP_MS + SWEEP_DOWN_MS) {
            g_startup_active = false;   // live data takes over next tick
            ui_set_rpm(0);
            ui_set_speed_mph(0);
            return;
        }
        if (elapsed >= SWEEP_UP_MS && !g_startup_peaked) {
            g_startup_peaked = true;
            elapsed = SWEEP_UP_MS;      // always show full scale, even if a slow redraw skipped it
        }
        float frac     = (float)elapsed / (float)(SWEEP_UP_MS + SWEEP_DOWN_MS); // 0→1
        float progress = (elapsed <= SWEEP_UP_MS)                               // 0→1→0
            ? (float)elapsed / (float)SWEEP_UP_MS
            : 1.0f - (float)(elapsed - SWEEP_UP_MS) / (float)SWEEP_DOWN_MS;

        ui_set_rpm((int32_t)(progress * (float)UI_RPM_MAX));
        ui_set_speed_mph((int32_t)(progress * 60.0f));

        int stage = (int)(frac * SWEEP_GEAR_STAGES);
        if (stage > SWEEP_GEAR_STAGES - 1) stage = SWEEP_GEAR_STAGES - 1;
        ui_set_gear(sweep_gear_seq[stage]);
        return;
    }

    // ── Live data ─────────────────────────────────────────────────────────
    // Round, don't truncate: the speed EMA settles a hair below its target
    // (e.g. 59.999996 for 60), which (int) would show as 59.
    ui_set_speed_mph((int32_t)lroundf(g_speed_mph));

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    uint32_t rpm = g_can_rpm;
    if (now_ms - g_can_rpm_ms > RPM_TIMEOUT_MS) {
        rpm = 0;
    }
    ui_set_rpm((int32_t)rpm);

    ui_set_odo_tenths((int32_t)lround(odometer_get_miles() * 10.0));

    // Gear: N when the dir frame goes quiet
    int active_idx = g_can_gear_idx;
    if (!g_gear_seen || (now_ms - g_can_gear_ms) > GEAR_TIMEOUT_MS) {
        active_idx = UI_GEAR_N;
    }
    ui_set_gear(active_idx);

    // Only now, so that the startup sweep isn't covered. The car is locked long before.
    static const uint8_t lock_view[] = {
        [VEHICLE_UNLOCKED] = UI_LOCK_NONE,       [VEHICLE_LOCKED]    = UI_LOCK_WAITING,
        [VEHICLE_LOCKED_BENCH] = UI_LOCK_BENCH,  [VEHICLE_UNLOCKING] = UI_LOCK_NEUTRAL,
        [VEHICLE_HELD]     = UI_LOCK_APP,        [VEHICLE_HELD_BENCH] = UI_LOCK_APP_BENCH,
    };
    ui_set_lock(lock_view[vehicle_lock()]);
}

//------------------------------------------------------------------------//


void save_miles_task(void *arg){
    while (1){
        odometer_periodic_save();
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

//------------------------------------------------------------------------//

// Same as bsp_display_start_with_config() minus the touch controller. The
// speedo has no touch input, and the BSP aborts the whole boot whenever the
// GT911 misses its I2C init (seen on roughly half of resets).
static lv_display_t *display_start_no_touch(void) {
    lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_cfg.task_affinity = 1;   // core 1 to itself; speed/CAN/save tasks are pinned to core 0
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));

    ESP_ERROR_CHECK(bsp_display_brightness_init());

    bsp_lcd_handles_t lcd;
    ESP_ERROR_CHECK(bsp_display_new_with_handles(NULL, &lcd));

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle      = lcd.io,
        .panel_handle   = lcd.panel,
        .control_handle = lcd.control,
        .buffer_size    = BSP_LCD_DRAW_BUFF_SIZE,
        .double_buffer  = BSP_LCD_DRAW_BUFF_DOUBLE,
        .hres           = BSP_LCD_H_RES,
        .vres           = BSP_LCD_V_RES,
        .monochrome     = false,
        .rotation = {
            .swap_xy  = false,
            .mirror_x = false,
            .mirror_y = false,
        },
        .flags = {
            .buff_dma    = true,
            .buff_spiram = false,
            .sw_rotate   = true,   // DSI panel has no hardware rotation
        },
    };
    const lvgl_port_display_dsi_cfg_t dsi_cfg = {
        .flags = {
            .avoid_tearing = false,   // not supported together with sw_rotate
        },
    };
    lv_display_t *disp = lvgl_port_add_disp_dsi(&disp_cfg, &dsi_cfg);
    assert(disp);
    return disp;
}

void app_main(void) {
    lv_display_t *disp = display_start_no_touch();

    can_init();
    odometer_init();                    // also initialises NVS
    uint8_t style = style_load();

    // The LVGL task is already running, so every LVGL call from here must hold the lock.
    bsp_display_lock(0);
    bsp_display_rotate(disp, LV_DISPLAY_ROTATION_270);
    ui_init(style);
    lv_timer_create(gauge_timer, 10, NULL);
    bsp_display_unlock();

    // Set the backlight before can_task starts, so a sidelight frame that
    // arrives early isn't overridden here.
    bsp_display_backlight_off();
    vTaskDelay(pdMS_TO_TICKS(100));
    update_backlight();

    xTaskCreatePinnedToCore(speed_task, "speed_task", 4096, NULL, 9, NULL, 0);
    xTaskCreatePinnedToCore(can_task,  "can_task",  4096, NULL,  8, NULL, 0);
    xTaskCreatePinnedToCore(save_miles_task, "save_miles_task", 4096, NULL, 4, NULL, 0);

    update_start(&(update_hooks_t) {
        .marker         = FW_MARKER,
        .unsafe         = unsafe_to_update,
        .screen_running = screen_running,
        .ble_running    = ble_style_running,
        .notify_phone   = ble_style_notify_update,
        .before_restart = odometer_force_save,
    });
    vehicle_start(&(vehicle_hooks_t) {
        .moving       = vehicle_moving,
        .in_gear      = vehicle_in_gear,
        .brightness   = screen_brightness,
        .notify_phone = ble_style_notify_vehicle,
    });
    ble_style_start(UI_STYLE_COUNT, UI_STYLE_NAMES, style);   // last: the gauge works without it
}
