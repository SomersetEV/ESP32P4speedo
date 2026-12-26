// LT230 Speedometer — LCARS style
// Curved segmented RPM band (orange, then gold, then red), big speed, MPH
// pill, R/N/D pills and an ODO row.
//
// The band is three fixed-colour arcs over an unlit rail, with black spokes
// on top to cut it into segments. An RPM change only moves an arc's value,
// so LVGL redraws just the changed sliver instead of the whole ring.

#include "../ui.h"
#include <stdio.h>

#define CX        400
#define CY        400
#define BAND_R    345
#define BAND_W    46
#define SEGS      30
#define SEG_DEG   8           // 30 x 8 = 240 degrees
#define BAND_A0   150
#define SEG_GOLD  15          // segments 15-22 gold
#define SEG_RED   23          // segments 23-29 red

typedef struct { lv_obj_t *arc; int32_t from, to; } band_t;

static band_t     s_band[3];
static lv_point_t s_spoke_pts[SEGS - 1][2];
static lv_obj_t  *s_mph, *s_odo, *s_unit, *s_unit_txt;
static lv_obj_t  *s_lock, *s_lock_txt;
static lv_obj_t  *s_gear[UI_GEAR_COUNT], *s_gear_txt[UI_GEAR_COUNT];
static int32_t    s_gear_lit;

static void band_create(band_t *b, lv_obj_t *scr, int32_t from, int32_t to, uint32_t color) {
    b->from = from; b->to = to;
    b->arc = lv_arc_create(scr);
    lv_obj_remove_style_all(b->arc);
    lv_obj_clear_flag(b->arc, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(b->arc, CX - BAND_R, CY - BAND_R);
    lv_obj_set_size(b->arc, 2 * BAND_R, 2 * BAND_R);
    lv_arc_set_bg_angles(b->arc, (BAND_A0 + from * SEG_DEG) % 360, (BAND_A0 + to * SEG_DEG) % 360);
    lv_arc_set_range(b->arc, 0, to - from);
    lv_arc_set_value(b->arc, 0);
    lv_obj_set_style_arc_width(b->arc, BAND_W, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(b->arc, lv_color_hex(color), LV_PART_INDICATOR);
    lv_obj_set_style_arc_opa(b->arc, LV_OPA_COVER, LV_PART_INDICATOR);
}

static lv_obj_t *pill(lv_obj_t *p, lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_coord_t h,
                      uint32_t color, bool round_l, bool round_r) {
    lv_obj_t *o = us_box(p, x, y, w, h, color, h / 2);
    if (!round_l) us_box(p, x, y, w / 2, h, color, 0);
    if (!round_r) us_box(p, x + w / 2, y, w - w / 2, h, color, 0);
    return o;
}

static void build(lv_obj_t *scr)
{
    // RPM band: rail, lit arcs, then spokes
    us_arc_band(scr, CX, CY, BAND_R, BAND_W, BAND_A0, BAND_A0 + SEGS * SEG_DEG, LC_OFF);
    band_create(&s_band[0], scr, 0, SEG_GOLD, LC_ORANGE);
    band_create(&s_band[1], scr, SEG_GOLD, SEG_RED, LC_GOLD);
    band_create(&s_band[2], scr, SEG_RED, SEGS, LC_RED);
    for (int k = 1; k < SEGS; k++) {
        int32_t x0, y0, x1, y1;
        us_polar(CX, CY, BAND_R - BAND_W - 4, BAND_A0 + k * SEG_DEG, &x0, &y0);
        us_polar(CX, CY, BAND_R + 4, BAND_A0 + k * SEG_DEG, &x1, &y1);
        int32_t mx = LV_MIN(x0, x1), my = LV_MIN(y0, y1);
        lv_obj_t *l = lv_line_create(scr);
        lv_obj_remove_style_all(l);
        lv_obj_set_style_line_width(l, 5, LV_PART_MAIN);
        lv_obj_set_style_line_color(l, lv_color_black(), LV_PART_MAIN);
        lv_obj_set_style_line_opa(l, LV_OPA_COVER, LV_PART_MAIN);
        lv_obj_set_pos(l, mx, my);
        s_spoke_pts[k - 1][0].x = x0 - mx; s_spoke_pts[k - 1][0].y = y0 - my;
        s_spoke_pts[k - 1][1].x = x1 - mx; s_spoke_pts[k - 1][1].y = y1 - my;
        lv_line_set_points(l, s_spoke_pts[k - 1], 2);
    }

    static const struct { const char *t; int32_t seg; } marks[] = { {"0", 0}, {"6", 15}, {"12", 30} };
    for (int i = 0; i < 3; i++) {
        int32_t x, y;
        us_polar(CX, CY, 268, BAND_A0 + marks[i].seg * SEG_DEG, &x, &y);
        us_label(scr, x - 40, y - 19, 80, LV_TEXT_ALIGN_CENTER, &ui_font_antonio_36, LC_LILAC, marks[i].t);
    }
    us_label(scr, 0, 168, 800, LV_TEXT_ALIGN_CENTER, &ui_font_antonio_36, LC_LILAC, "RPM \xC3\x97 1000");

    // Speed and MPH pill
    s_mph = us_label(scr, 0, 252, 800, LV_TEXT_ALIGN_CENTER, &ui_font_antonio_200, LC_PEACH, "");
    s_unit = pill(scr, 340, 440, 120, 44, LC_LILAC, true, true);
    s_unit_txt = us_label(scr, 340, 443, 120, LV_TEXT_ALIGN_CENTER, &ui_font_antonio_36, 0x000000, "MPH");

    // In their place while the immobiliser is locked: a red alert bar
    s_lock = us_group(scr);
    pill(s_lock, 190, 274, 104, 92, LC_RED, true, false);
    us_box(s_lock, 302, 274, 196, 92, LC_RED, 0);
    pill(s_lock, 506, 274, 104, 92, LC_RED, false, true);
    us_padlock(s_lock, 222, 294, 52, 0x000000, LC_RED);
    us_label(s_lock, 302, 288, 196, LV_TEXT_ALIGN_CENTER, &ui_font_antonio_60, 0x000000, "LOCKED");
    s_lock_txt = us_label(s_lock, 0, 392, 800, LV_TEXT_ALIGN_CENTER, &ui_font_antonio_36, LC_PEACH, "");

    // Gear pills
    static const char *gear_str[UI_GEAR_COUNT] = {"R", "N", "D"};
    for (int i = 0; i < UI_GEAR_COUNT; i++) {
        s_gear[i] = pill(scr, 244 + i * 108, 510, 96, 66, LC_DIM, true, true);
        s_gear_txt[i] = us_label(scr, 244 + i * 108, 512, 96, LV_TEXT_ALIGN_CENTER, &ui_font_antonio_60, LC_DIMTXT, gear_str[i]);
    }
    s_gear_lit = -1;

    // Odometer row
    pill(scr, 160, 610, 130, 54, LC_BLUE, true, false);
    us_label(scr, 160, 619, 118, LV_TEXT_ALIGN_RIGHT, &ui_font_antonio_36, 0x000000, "ODO");
    s_odo = us_label(scr, 305, 606, 230, LV_TEXT_ALIGN_LEFT, &ui_font_antonio_60, LC_PEACH, "");
    us_label(scr, 540, 619, 80, LV_TEXT_ALIGN_LEFT, &ui_font_antonio_36, LC_LILAC, "MI");
}

static void update(const ui_model_t *m, uint32_t dirty)
{
    if (dirty & UI_DIRTY_SPEED) {
        if (m->mph < 0) lv_label_set_text(s_mph, "--");
        else            lv_label_set_text_fmt(s_mph, "%d", (int)m->mph);
    }
    if (dirty & UI_DIRTY_RPM) {
        int32_t lit = (m->rpm * SEGS + UI_RPM_MAX / 2) / UI_RPM_MAX;   // rounded
        for (int i = 0; i < 3; i++) {
            int32_t v = LV_CLAMP(0, lit - s_band[i].from, s_band[i].to - s_band[i].from);
            lv_arc_set_value(s_band[i].arc, (int16_t)v);   // no-op when unchanged
        }
    }
    if ((dirty & UI_DIRTY_GEAR) && m->gear != s_gear_lit) {
        s_gear_lit = m->gear;
        for (int i = 0; i < UI_GEAR_COUNT; i++) {
            bool on = (i == m->gear);
            uint32_t c = on ? (i == UI_GEAR_N ? LC_GOLD : LC_ORANGE) : LC_DIM;
            lv_obj_set_style_bg_color(s_gear[i], lv_color_hex(c), LV_PART_MAIN);
            lv_obj_set_style_text_color(s_gear_txt[i], lv_color_hex(on ? 0x000000 : LC_DIMTXT), LV_PART_MAIN);
        }
    }
    if (dirty & UI_DIRTY_ODO) {
        char buf[16];
        us_format_odo(buf, sizeof(buf), m->odo_tenths);
        lv_label_set_text(s_odo, buf);
    }
    if (dirty & UI_DIRTY_LOCK) {
        bool locked = m->lock != UI_LOCK_NONE;
        us_show(s_lock, locked);
        us_show(s_mph, !locked);
        us_show(s_unit, !locked);
        us_show(s_unit_txt, !locked);
        if (locked) lv_label_set_text(s_lock_txt, us_lock_text(m->lock));
    }
}

static void reset(void)
{
    for (int i = 0; i < 3; i++) s_band[i].arc = NULL;
    s_mph = s_odo = s_unit = s_unit_txt = s_lock = s_lock_txt = NULL;
    for (int i = 0; i < UI_GEAR_COUNT; i++) s_gear[i] = s_gear_txt[i] = NULL;
}

const ui_style_ops_t ui_style_lcars = { build, update, reset };
