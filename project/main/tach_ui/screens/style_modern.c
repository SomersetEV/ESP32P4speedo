// LT230 Speedometer — Modern style (the original look)
// Target: Waveshare ESP32-P4-WIFI6-Touch-LCD-3.4C   (800 x 800 circular display)
//
// Layout (all coordinates are relative to screen centre 400,400):
//
//   • RPM arc    760 x 760  — bg rail #1a2a1a, active green→amber→red
//   • Tick labels  0/2/4/6/8/10/12 (×1000 RPM) inside the arc (montserrat_28)
//   • "RPM x 1000" descriptor label     dy = -260
//   • Speed number (Gill Sans 150 px)   dy =  -75
//   • "M P H" unit label                dy =  +30
//   • Gear pill row  R N D              dy = +130
//   • Odometer "ODO  0000.0  mi"        dy = +235

#include "../ui.h"
#include <stdio.h>

#define ARC_SWEEP_DEG 260   // RPM arc range, one unit per degree of sweep
#define GEAR_OFF      0x1e2e1e
#define GEAR_GREEN    0x28FF00
#define GEAR_ORANGE   0xFF9800   // lv_palette_main(LV_PALETTE_ORANGE)

static lv_obj_t *s_arc, *s_mph, *s_odo;
static lv_obj_t *s_gear[UI_GEAR_COUNT];
static uint32_t  s_arc_color;
static int32_t   s_gear_lit;

// Common style helper: transparent bg + border, no scroll
static void make_transparent(lv_obj_t *obj) {
    lv_obj_set_style_bg_opa(obj, LV_OPA_TRANSP, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_border_opa(obj, LV_OPA_TRANSP, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
}

static void build(lv_obj_t *scr)
{
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0a0d0a), LV_PART_MAIN | LV_STATE_DEFAULT);

    // ── RPM ARC (outer ring) ─────────────────────────────────────────────
    //   760 x 760, bg_angles(140, 40) = 260° sweep, gap at the bottom.
    //   Range is in degrees (0-260), not RPM: the arc can only draw whole
    //   degrees, so sub-degree RPM changes don't invalidate it.
    s_arc = lv_arc_create(scr);
    lv_obj_set_size(s_arc, 760, 760);
    lv_obj_align(s_arc, LV_ALIGN_CENTER, 0, 0);
    lv_arc_set_bg_angles(s_arc, 140, 40);
    lv_arc_set_range(s_arc, 0, ARC_SWEEP_DEG);
    lv_arc_set_value(s_arc, 0);
    lv_obj_clear_flag(s_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_color(s_arc, lv_color_hex(0x1a2a1a), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_arc_width(s_arc, 22, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(s_arc, LV_OPA_TRANSP, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_border_opa(s_arc, LV_OPA_TRANSP, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_arc_color(s_arc, lv_color_hex(0x00cc44), LV_PART_INDICATOR | LV_STATE_DEFAULT);
    lv_obj_set_style_arc_width(s_arc, 22, LV_PART_INDICATOR | LV_STATE_DEFAULT);
    lv_obj_set_style_arc_rounded(s_arc, true, LV_PART_INDICATOR | LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(s_arc, LV_OPA_TRANSP, LV_PART_INDICATOR | LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(s_arc, LV_OPA_TRANSP, LV_PART_KNOB | LV_STATE_DEFAULT);
    s_arc_color = 0x00cc44;

    // ── TICK RPM LABELS (0 2 4 6 8 10 12 ×1000 RPM) at R = 315 px ────────
    static const char   *spd_str[] = {"0","2","4","6","8","10","12"};
    static const int16_t tick_dx[] = {-241, -314, -216,    0, +216, +314, +241};
    static const int16_t tick_dy[] = { +202,  -18, -229, -315, -229,  -18, +202};
    for (int i = 0; i < 7; i++) {
        lv_obj_t *tl = lv_label_create(scr);
        lv_label_set_text(tl, spd_str[i]);
        lv_obj_set_style_text_color(tl, lv_color_hex(0x556655), LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_text_font(tl, &lv_font_montserrat_28, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_align(tl, LV_ALIGN_CENTER, tick_dx[i], tick_dy[i]);
    }

    lv_obj_t *rpm_label = lv_label_create(scr);
    lv_label_set_text(rpm_label, "RPM x 1000");
    lv_obj_set_style_text_color(rpm_label, lv_color_hex(0x556655), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(rpm_label, &lv_font_montserrat_32, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_align(rpm_label, LV_ALIGN_CENTER, 0, -260);

    // ── SPEED NUMBER ─────────────────────────────────────────────────────
    s_mph = lv_label_create(scr);
    lv_label_set_text(s_mph, "0");
    lv_obj_set_style_text_color(s_mph, lv_color_hex(0xffffff), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(s_mph, &ui_font_Montserrat_120, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_align(s_mph, LV_ALIGN_CENTER, 0, -75);

    lv_obj_t *mph_unit = lv_label_create(scr);
    lv_label_set_text(mph_unit, "M P H");
    lv_obj_set_style_text_color(mph_unit, lv_color_hex(0x88aa88), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(mph_unit, &lv_font_montserrat_32, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_align(mph_unit, LV_ALIGN_CENTER, 0, +30);

    // ── GEAR PILL ROW  R N D ─────────────────────────────────────────────
    //   Active gear: N = orange, R/D = green. Inactive: very dark #1e2e1e.
    lv_obj_t *gear_cont = lv_obj_create(scr);
    lv_obj_set_size(gear_cont, 240, 70);
    lv_obj_align(gear_cont, LV_ALIGN_CENTER, 0, +130);
    lv_obj_set_style_bg_color(gear_cont, lv_color_hex(0x0d140d), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(gear_cont, 255, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_border_color(gear_cont, lv_color_hex(0x1e2e1e), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(gear_cont, 1, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_radius(gear_cont, 35, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_left(gear_cont, 14, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_right(gear_cont, 14, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_top(gear_cont, 10, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_bottom(gear_cont, 10, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_column(gear_cont, 0, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_clear_flag(gear_cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(gear_cont, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(gear_cont, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    static const char *gear_str[UI_GEAR_COUNT] = {"R","N","D"};
    for (int i = 0; i < UI_GEAR_COUNT; i++) {
        s_gear[i] = lv_label_create(gear_cont);
        lv_label_set_text(s_gear[i], gear_str[i]);
        lv_obj_set_style_text_font(s_gear[i], &ui_font_Montserrat_48, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_text_color(s_gear[i], lv_color_hex(GEAR_OFF), LV_PART_MAIN | LV_STATE_DEFAULT);
    }
    s_gear_lit = -1;

    // ── ODOMETER  "ODO  0000.0  mi" ──────────────────────────────────────
    lv_obj_t *odo_row = lv_obj_create(scr);
    lv_obj_set_size(odo_row, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_align(odo_row, LV_ALIGN_CENTER, 0, +235);
    make_transparent(odo_row);
    lv_obj_set_flex_flow(odo_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(odo_row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(odo_row, 10, LV_PART_MAIN | LV_STATE_DEFAULT);

    lv_obj_t *odo_hdr = lv_label_create(odo_row);
    lv_label_set_text(odo_hdr, "ODO");
    lv_obj_set_style_text_color(odo_hdr, lv_color_hex(0x446644), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(odo_hdr, &lv_font_montserrat_14, LV_PART_MAIN | LV_STATE_DEFAULT);

    s_odo = lv_label_create(odo_row);
    lv_label_set_text(s_odo, "000000.0");
    lv_obj_set_style_text_color(s_odo, lv_color_hex(0xaabbaa), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(s_odo, &ui_font_Montserrat_48, LV_PART_MAIN | LV_STATE_DEFAULT);

    lv_obj_t *odo_mi = lv_label_create(odo_row);
    lv_label_set_text(odo_mi, "mi");
    lv_obj_set_style_text_color(odo_mi, lv_color_hex(0x446644), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(odo_mi, &lv_font_montserrat_14, LV_PART_MAIN | LV_STATE_DEFAULT);
}

static void update(const ui_model_t *m, uint32_t dirty)
{
    if (dirty & UI_DIRTY_SPEED) {
        // The 150 px font holds digits only, so no "--" here
        lv_label_set_text_fmt(s_mph, "%d", (int)LV_MAX(m->mph, 0));
    }
    if (dirty & UI_DIRTY_RPM) {
        lv_arc_set_value(s_arc, (int16_t)us_map(m->rpm, 0, UI_RPM_MAX, ARC_SWEEP_DEG));
        // green < 6000, amber < 9000, red >= 9000
        uint32_t c = m->rpm < 6000 ? 0x00cc44 : (m->rpm < 9000 ? 0xffaa00 : 0xcc2222);
        if (c != s_arc_color) {
            s_arc_color = c;
            lv_obj_set_style_arc_color(s_arc, lv_color_hex(c), LV_PART_INDICATOR | LV_STATE_DEFAULT);
        }
    }
    if ((dirty & UI_DIRTY_GEAR) && m->gear != s_gear_lit) {
        s_gear_lit = m->gear;
        for (int i = 0; i < UI_GEAR_COUNT; i++) {
            uint32_t c = (i == m->gear) ? (i == UI_GEAR_N ? GEAR_ORANGE : GEAR_GREEN) : GEAR_OFF;
            lv_obj_set_style_text_color(s_gear[i], lv_color_hex(c), LV_PART_MAIN);
        }
    }
    if (dirty & UI_DIRTY_ODO) {
        char buf[16];
        us_format_odo(buf, sizeof(buf), m->odo_tenths);
        lv_label_set_text(s_odo, buf);
    }
}

static void reset(void)
{
    s_arc = s_mph = s_odo = NULL;
    for (int i = 0; i < UI_GEAR_COUNT; i++) s_gear[i] = NULL;
}

const ui_style_ops_t ui_style_modern = { build, update, reset };
