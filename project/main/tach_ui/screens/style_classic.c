// LT230 Speedometer — Classic style
// Black face, cream numerals and chrome bezel. Speed dial 0-120 mph with a
// digital mph window, a rev-counter sub-dial with a red zone, R/N/D lamps
// and a drum odometer with the tenths digit inverted.
// The needles give the look; the window and drum keep the exact numbers.

#include "../ui.h"
#include <stdio.h>
#include <string.h>

#define CX          400
#define CY          400
#define SPD_MAX     120
#define SPD_A0      135
#define SPD_SWEEP   270
#define REV_CY      262
#define REV_R       92
#define ODO_DIGITS  7     // 6 whole miles + tenths

static us_needle_t s_spd_needle, s_rev_needle;
static lv_obj_t   *s_mph, *s_win, *s_unit;
static lv_obj_t   *s_lock, *s_lock_txt;
static lv_obj_t   *s_lamp[UI_GEAR_COUNT], *s_lamp_txt[UI_GEAR_COUNT];
static lv_obj_t   *s_odo_digit[ODO_DIGITS];
static char        s_odo_shown[ODO_DIGITS];
static int32_t     s_gear_lit;

static lv_obj_t *ring(lv_obj_t *parent, lv_coord_t inset, lv_coord_t border, uint32_t color) {
    lv_obj_t *o = us_box(parent, inset, inset, 800 - 2 * inset, 800 - 2 * inset, 0, LV_RADIUS_CIRCLE);
    lv_obj_set_style_bg_opa(o, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(o, border, LV_PART_MAIN);
    lv_obj_set_style_border_color(o, lv_color_hex(color), LV_PART_MAIN);
    lv_obj_set_style_border_opa(o, LV_OPA_COVER, LV_PART_MAIN);
    return o;
}

// Static round scale (ticks and numbers) drawn by lv_meter; no indicators.
static void scale(lv_obj_t *parent, lv_coord_t cx, lv_coord_t cy, lv_coord_t r,
                  int32_t min, int32_t max, uint16_t ticks, uint16_t major_nth,
                  uint16_t minor_len, uint16_t major_len, const lv_font_t *font, int16_t gap) {
    lv_obj_t *m = lv_meter_create(parent);
    lv_obj_remove_style_all(m);
    lv_obj_clear_flag(m, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(m, cx - r, cy - r);
    lv_obj_set_size(m, 2 * r, 2 * r);
    lv_obj_set_style_text_font(m, font, LV_PART_TICKS);
    lv_obj_set_style_text_color(m, lv_color_hex(CL_CREAM), LV_PART_TICKS);
    lv_meter_scale_t *s = lv_meter_add_scale(m);
    lv_color_t cream = lv_color_hex(CL_CREAM);
    lv_meter_set_scale_ticks(m, s, ticks, 3, minor_len, cream);
    lv_meter_set_scale_major_ticks(m, s, major_nth, 6, major_len, cream, gap);
    lv_meter_set_scale_range(m, s, min, max, SPD_SWEEP, SPD_A0);
    us_arc_band(parent, cx, cy, r + 2, 3, SPD_A0, SPD_A0 + SPD_SWEEP, CL_CREAM);
}

static void build(lv_obj_t *scr)
{
    lv_obj_set_style_bg_color(scr, lv_color_hex(CL_FACE), LV_PART_MAIN);
    ring(scr, 6, 26, CL_CHROME);
    ring(scr, 32, 3, CL_RIM);

    // Speed: 5 mph ticks, numbered every 20
    scale(scr, CX, CY, 345, 0, SPD_MAX, 25, 4, 18, 40, &ui_font_Montserrat_48, 18);

    // Rev counter: 0-12 x1000 rpm, red from 9000
    us_arc_band(scr, CX, REV_CY, REV_R + 8, 8,
                SPD_A0 + us_map(9000, 0, UI_RPM_MAX, SPD_SWEEP), SPD_A0 + SPD_SWEEP, CL_RED);
    scale(scr, CX, REV_CY, REV_R, 0, 12, 13, 3, 7, 13, &lv_font_montserrat_20, 6);
    // Two short lines fit in the gap between the 0 and 12 labels
    us_label(scr, 0, REV_CY + 28, 800, LV_TEXT_ALIGN_CENTER, &lv_font_montserrat_14, CL_CREAM, "RPM\nx1000");
    us_needle_create(&s_rev_needle, scr, CX, REV_CY, 80, 4, 10, SPD_A0, SPD_SWEEP, 0, UI_RPM_MAX);
    lv_obj_t *t;

    us_needle_create(&s_spd_needle, scr, CX, CY, 325, 9, 22, SPD_A0, SPD_SWEEP, 0, SPD_MAX);

    // Digital mph window, over the needle so the number is always readable
    lv_obj_t *win = s_win = us_box(scr, 315, 440, 170, 70, 0x000000, 6);
    lv_obj_set_style_border_width(win, 3, LV_PART_MAIN);
    lv_obj_set_style_border_color(win, lv_color_hex(CL_CREAM), LV_PART_MAIN);
    lv_obj_set_style_border_opa(win, LV_OPA_COVER, LV_PART_MAIN);
    s_mph = us_label(win, 0, 0, 164, LV_TEXT_ALIGN_CENTER, &lv_font_montserrat_44, CL_CREAM, "");
    lv_obj_align(s_mph, LV_ALIGN_CENTER, 0, 0);
    t = us_label(scr, 0, 516, 800, LV_TEXT_ALIGN_CENTER, &lv_font_montserrat_16, CL_CREAM, "MPH");
    lv_obj_set_style_text_letter_space(t, 3, LV_PART_MAIN);
    s_unit = t;

    // In its place while the immobiliser is locked: an enamel warning plate
    s_lock = us_group(scr);
    lv_obj_t *plate = us_box(s_lock, 236, 428, 328, 120, CL_RED, 10);
    lv_obj_set_style_border_width(plate, 3, LV_PART_MAIN);
    lv_obj_set_style_border_color(plate, lv_color_hex(CL_CREAM), LV_PART_MAIN);
    lv_obj_set_style_border_opa(plate, LV_OPA_COVER, LV_PART_MAIN);
    us_padlock(s_lock, 266, 442, 40, CL_CREAM, CL_RED);
    us_label(s_lock, 316, 438, 220, LV_TEXT_ALIGN_CENTER, &lv_font_montserrat_44, CL_CREAM, "LOCKED");
    s_lock_txt = us_label(s_lock, 236, 493, 328, LV_TEXT_ALIGN_CENTER, &lv_font_montserrat_20, CL_CREAM, "");

    // Gear lamps
    static const char *gear_str[UI_GEAR_COUNT] = {"R", "N", "D"};
    for (int i = 0; i < UI_GEAR_COUNT; i++) {
        s_lamp[i] = us_box(scr, 308 + i * 67, 556, 50, 50, CL_LAMP_OFF, LV_RADIUS_CIRCLE);
        lv_obj_set_style_border_width(s_lamp[i], 2, LV_PART_MAIN);
        lv_obj_set_style_border_color(s_lamp[i], lv_color_hex(0x55554f), LV_PART_MAIN);
        lv_obj_set_style_border_opa(s_lamp[i], LV_OPA_COVER, LV_PART_MAIN);
        s_lamp_txt[i] = us_label(s_lamp[i], 0, 0, 46, LV_TEXT_ALIGN_CENTER, &lv_font_montserrat_28, 0x55554f, gear_str[i]);
        lv_obj_align(s_lamp_txt[i], LV_ALIGN_CENTER, 0, 0);
    }
    s_gear_lit = -1;

    // Drum odometer: cream on black, tenths inverted
    for (int i = 0; i < ODO_DIGITS; i++) {
        bool tenths = (i == ODO_DIGITS - 1);
        lv_obj_t *cell = us_box(scr, 265 + i * 39, 625, 36, 50, tenths ? CL_CREAM : 0x000000, 2);
        lv_obj_set_style_border_width(cell, 1, LV_PART_MAIN);
        lv_obj_set_style_border_color(cell, lv_color_hex(0x55554f), LV_PART_MAIN);
        lv_obj_set_style_border_opa(cell, LV_OPA_COVER, LV_PART_MAIN);
        s_odo_digit[i] = us_label(cell, 0, 0, 34, LV_TEXT_ALIGN_CENTER, &lv_font_montserrat_32,
                                  tenths ? 0x000000 : CL_CREAM, "0");
        lv_obj_align(s_odo_digit[i], LV_ALIGN_CENTER, 0, 0);
        s_odo_shown[i] = '0';
    }
    t = us_label(scr, 0, 682, 800, LV_TEXT_ALIGN_CENTER, &lv_font_montserrat_14, CL_CREAM, "MILES");
    lv_obj_set_style_text_letter_space(t, 3, LV_PART_MAIN);
}

static void update(const ui_model_t *m, uint32_t dirty)
{
    if (dirty & UI_DIRTY_SPEED) {
        us_needle_set(&s_spd_needle, m->mph < 0 ? 0 : m->mph);
        if (m->mph < 0) lv_label_set_text(s_mph, "--");
        else            lv_label_set_text_fmt(s_mph, "%d", (int)m->mph);
    }
    if (dirty & UI_DIRTY_RPM) us_needle_set(&s_rev_needle, m->rpm);
    if ((dirty & UI_DIRTY_GEAR) && m->gear != s_gear_lit) {
        s_gear_lit = m->gear;
        for (int i = 0; i < UI_GEAR_COUNT; i++) {
            bool on = (i == m->gear);
            uint32_t c = on ? (i == UI_GEAR_N ? CL_LAMP_AMB : CL_LAMP_GRN) : CL_LAMP_OFF;
            lv_obj_set_style_bg_color(s_lamp[i], lv_color_hex(c), LV_PART_MAIN);
            lv_obj_set_style_text_color(s_lamp_txt[i], lv_color_hex(on ? 0x111111 : 0x55554f), LV_PART_MAIN);
        }
    }
    if (dirty & UI_DIRTY_ODO) {
        char buf[16];
        int32_t t = m->odo_tenths < 0 ? 0 : m->odo_tenths % 10000000;   // drum rolls over
        snprintf(buf, sizeof(buf), "%07ld", (long)t);
        for (int i = 0; i < ODO_DIGITS; i++) {
            if (buf[i] == s_odo_shown[i]) continue;   // only the digits that roll
            s_odo_shown[i] = buf[i];
            char d[2] = { buf[i], 0 };
            lv_label_set_text(s_odo_digit[i], d);
        }
    }
    if (dirty & UI_DIRTY_LOCK) {
        bool locked = m->lock != UI_LOCK_NONE;
        us_show(s_lock, locked);
        us_show(s_win, !locked);
        us_show(s_unit, !locked);
        if (locked) lv_label_set_text(s_lock_txt, us_lock_text(m->lock));
    }
}

static void reset(void)
{
    s_mph = s_win = s_unit = s_lock = s_lock_txt = NULL;
    for (int i = 0; i < UI_GEAR_COUNT; i++) s_lamp[i] = s_lamp_txt[i] = NULL;
    for (int i = 0; i < ODO_DIGITS; i++) s_odo_digit[i] = NULL;
}

const ui_style_ops_t ui_style_classic = { build, update, reset };
