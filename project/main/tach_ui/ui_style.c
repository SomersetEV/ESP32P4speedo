// Style dispatcher and drawing helpers. Keeps the latest values and hands
// them to the active style. A style change builds a fresh screen, so only one
// style's widgets exist at a time.

#include "ui_style.h"
#include <stdio.h>

static ui_model_t s_model = { 0, 0, UI_GEAR_N, 0, UI_LOCK_NONE };

static const ui_style_ops_t *const s_styles[UI_STYLE_COUNT] = {
    &ui_style_modern, &ui_style_classic, &ui_style_lcars,
};

static int       s_style = -1;
static lv_obj_t *s_scr   = NULL;

static lv_obj_t *new_screen(void) {
    lv_obj_t *scr = lv_obj_create(NULL);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
    return scr;
}

void ui_style_init(uint8_t style) {
    if (style >= UI_STYLE_COUNT) style = UI_STYLE_MODERN;
    s_scr   = new_screen();
    s_style = style;
    s_styles[style]->build(s_scr);
    s_styles[style]->update(&s_model, UI_DIRTY_ALL);
}

lv_obj_t *ui_style_screen(void) { return s_scr; }
uint8_t   ui_get_style(void)    { return (uint8_t)s_style; }

void ui_set_style(uint8_t style) {
    if (style >= UI_STYLE_COUNT || (int)style == s_style) return;

    // Load an empty screen and delete the old one before building, so the
    // two widget trees are never in memory together. Nothing is drawn until
    // the LVGL task runs, after the build (the caller holds the LVGL lock).
    lv_obj_t *scr = new_screen();
    lv_scr_load(scr);
    if (s_scr) {
        lv_obj_del(s_scr);
        s_styles[s_style]->reset();
    }
    s_scr   = scr;
    s_style = style;
    s_styles[style]->build(scr);
    s_styles[style]->update(&s_model, UI_DIRTY_ALL);
}

static void set_field(int32_t *field, int32_t value, uint32_t dirty) {
    if (*field == value) return;
    *field = value;
    s_styles[s_style]->update(&s_model, dirty);
}

void ui_set_speed_mph(int32_t mph)     { set_field(&s_model.mph, mph, UI_DIRTY_SPEED); }
void ui_set_rpm(int32_t rpm)           { set_field(&s_model.rpm, LV_CLAMP(0, rpm, UI_RPM_MAX), UI_DIRTY_RPM); }
void ui_set_gear(int32_t idx)          { set_field(&s_model.gear, idx, UI_DIRTY_GEAR); }
void ui_set_odo_tenths(int32_t tenths) { set_field(&s_model.odo_tenths, tenths, UI_DIRTY_ODO); }

void ui_set_lock(int32_t lock)          { set_field(&s_model.lock, lock, UI_DIRTY_LOCK); }

// ── Helpers ──────────────────────────────────────────────────────────────

lv_obj_t *us_box(lv_obj_t *parent, lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_coord_t h,
                 uint32_t color, lv_coord_t radius) {
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_color(o, lv_color_hex(color), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_radius(o, radius, LV_PART_MAIN);
    return o;
}

lv_obj_t *us_label(lv_obj_t *parent, lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_text_align_t align,
                   const lv_font_t *font, uint32_t color, const char *text) {
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_remove_style_all(l);
    lv_obj_set_pos(l, x, y);
    lv_obj_set_size(l, w, LV_SIZE_CONTENT);
    lv_obj_set_style_text_align(l, align, LV_PART_MAIN);
    lv_obj_set_style_text_font(l, font, LV_PART_MAIN);
    lv_obj_set_style_text_color(l, lv_color_hex(color), LV_PART_MAIN);
    lv_label_set_text(l, text);
    return l;
}

lv_obj_t *us_arc_band(lv_obj_t *parent, lv_coord_t cx, lv_coord_t cy, lv_coord_t r, lv_coord_t width,
                      int32_t a0, int32_t a1, uint32_t color) {
    lv_obj_t *a = lv_arc_create(parent);
    lv_obj_remove_style_all(a);
    lv_obj_clear_flag(a, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(a, cx - r, cy - r);
    lv_obj_set_size(a, 2 * r, 2 * r);
    lv_arc_set_bg_angles(a, a0 % 360, a1 % 360);
    lv_obj_set_style_arc_width(a, width, LV_PART_MAIN);
    lv_obj_set_style_arc_color(a, lv_color_hex(color), LV_PART_MAIN);
    lv_obj_set_style_arc_opa(a, LV_OPA_COVER, LV_PART_MAIN);
    return a;
}

lv_obj_t *us_group(lv_obj_t *parent) {
    lv_obj_t *o = us_box(parent, 0, 0, 800, 800, 0, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    return o;
}

void us_show(lv_obj_t *o, bool show) {
    if (show) lv_obj_clear_flag(o, LV_OBJ_FLAG_HIDDEN);
    else      lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

void us_padlock(lv_obj_t *parent, lv_coord_t x, lv_coord_t y, lv_coord_t w,
                uint32_t color, uint32_t hole) {
    lv_coord_t cx = x + w / 2, body = y + w * 42 / 100, r = w * 34 / 100, t = LV_MAX(w * 13 / 100, 3);
    us_arc_band(parent, cx, y + r, r, t, 180, 360, color);
    us_box(parent, cx - r, y + r, t, body - y - r + 2, color, 0);
    us_box(parent, cx + r - t, y + r, t, body - y - r + 2, color, 0);
    us_box(parent, x, body, w, y + w - body, color, w / 10);
    lv_coord_t k = w * 9 / 100, ky = body + w * 22 / 100;
    us_box(parent, cx - k, ky - k, 2 * k, 2 * k, hole, LV_RADIUS_CIRCLE);
    us_box(parent, cx - k / 2, ky, k, w * 20 / 100, hole, 0);
}

const char *us_lock_text(int32_t lock) {
    switch (lock) {
        case UI_LOCK_BENCH:     return "WAITING FOR PHONE\nBENCH TEST";
        case UI_LOCK_NEUTRAL:   return "SELECT NEUTRAL\nOR LIFT OFF PEDAL";
        case UI_LOCK_APP:       return "UNLOCK IN THE APP\n ";
        case UI_LOCK_APP_BENCH: return "UNLOCK IN THE APP\nBENCH TEST";
        default:                return "WAITING FOR PHONE\n ";
    }
}

int32_t us_map(int32_t value, int32_t min, int32_t max, int32_t span) {
    if (value <= min) return 0;
    if (value >= max) return span;
    return (int32_t)(((int64_t)(value - min) * span) / (max - min));
}

void us_polar(int32_t cx, int32_t cy, int32_t r, int32_t deg, int32_t *x, int32_t *y) {
    deg %= 360;
    if (deg < 0) deg += 360;
    *x = cx + (int32_t)(((int64_t)r * lv_trigo_cos((int16_t)deg)) >> LV_TRIGO_SHIFT);
    *y = cy + (int32_t)(((int64_t)r * lv_trigo_sin((int16_t)deg)) >> LV_TRIGO_SHIFT);
}

void us_format_odo(char *buf, size_t len, int32_t tenths) {
    if (tenths < 0) tenths = 0;
    snprintf(buf, len, "%04ld.%ld", (long)(tenths / 10), (long)(tenths % 10));
}

static lv_obj_t *needle_line(lv_obj_t *parent, int32_t width, uint32_t color) {
    lv_obj_t *l = lv_line_create(parent);
    lv_obj_remove_style_all(l);
    lv_obj_clear_flag(l, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_line_width(l, width, LV_PART_MAIN);
    lv_obj_set_style_line_color(l, lv_color_hex(color), LV_PART_MAIN);
    lv_obj_set_style_line_opa(l, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_line_rounded(l, true, LV_PART_MAIN);
    return l;
}

// The line object sits at the points' bounding box, so a move only redraws
// the area around the needle.
static void place_line(lv_obj_t *l, lv_point_t *pts, int32_t x0, int32_t y0, int32_t x1, int32_t y1) {
    int32_t mx = LV_MIN(x0, x1), my = LV_MIN(y0, y1);
    lv_obj_invalidate(l);
    lv_obj_set_pos(l, mx, my);
    pts[0].x = x0 - mx; pts[0].y = y0 - my;
    pts[1].x = x1 - mx; pts[1].y = y1 - my;
    lv_line_set_points(l, pts, 2);
}

void us_needle_create(us_needle_t *n, lv_obj_t *parent, int32_t cx, int32_t cy, int32_t len,
                      int32_t width, int32_t cap_r, int32_t a0, int32_t sweep,
                      int32_t min, int32_t max) {
    n->cx = cx; n->cy = cy; n->len = len; n->tail = len / 6;
    n->a0 = a0; n->sweep = sweep; n->min = min; n->max = max;
    n->last_deg = INT32_MIN;
    n->shaft = needle_line(parent, width, CL_CREAM);
    n->tip   = needle_line(parent, width, CL_ORANGE);
    n->cap = us_box(parent, cx - cap_r, cy - cap_r, 2 * cap_r, 2 * cap_r, CL_CAP, LV_RADIUS_CIRCLE);
    lv_obj_set_style_border_width(n->cap, 3, LV_PART_MAIN);
    lv_obj_set_style_border_color(n->cap, lv_color_hex(CL_CHROME), LV_PART_MAIN);
    lv_obj_set_style_border_opa(n->cap, LV_OPA_COVER, LV_PART_MAIN);
    us_needle_set(n, min);
}

void us_needle_set(us_needle_t *n, int32_t value) {
    int32_t deg = n->a0 + us_map(value, n->min, n->max, n->sweep);
    if (deg == n->last_deg) return;
    n->last_deg = deg;
    int32_t tx, ty, ex, ey, mx, my;
    us_polar(n->cx, n->cy, -n->tail, deg, &tx, &ty);
    us_polar(n->cx, n->cy, n->len, deg, &ex, &ey);
    us_polar(n->cx, n->cy, n->len * 72 / 100, deg, &mx, &my);
    place_line(n->shaft, n->shaft_pts, tx, ty, ex, ey);
    place_line(n->tip, n->tip_pts, mx, my, ex, ey);
}
