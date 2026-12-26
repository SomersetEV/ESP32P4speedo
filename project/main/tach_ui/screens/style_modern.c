// LT230 Speedometer — Modern style
// Ring of 60 RPM bars, white with an orange leading bar, then red from
// 9000 rpm. Big speed, R/N/D blocks and the odometer. Saira font.
//
// The ring is a single object that draws its own bars (LV_EVENT_DRAW_MAIN),
// and an RPM change redraws only the bars that changed.

#include "../ui.h"
#include <math.h>
#include <stdio.h>

#define CX         400
#define CY         400
#define BARS       60         // 200 rpm each
#define BAR_RED    45         // bars from here on are 9000 rpm and over
#define BAR_W      11
#define R_OUT      388
#define R_IN       322
#define R_TIP      312        // the leading bar reaches further in
#define R_NUM      282
#define RING_A     130        // the ring runs from -130 to +130 degrees, 0 = top

typedef struct { lv_point_t out, in, tip; } bar_t;

static bar_t      s_bar[BARS];
static uint32_t   s_bar_color[BARS];
static int32_t    s_lit;               // bars lit; the last one is the leading bar
static lv_obj_t  *s_ring, *s_mph, *s_unit;
static lv_obj_t  *s_lock, *s_lock_txt;
static lv_obj_t  *s_odo, *s_odo_unit;
static lv_obj_t  *s_gear[UI_GEAR_COUNT], *s_gear_txt[UI_GEAR_COUNT];
static int32_t    s_gear_lit;

// Degrees from the top, clockwise. Floats, because the bars are not a whole
// number of degrees apart.
static lv_point_t ring_point(float deg, int32_t r) {
    float a = deg * 3.14159265f / 180.0f;
    lv_point_t p = { (lv_coord_t)lroundf(CX + r * sinf(a)), (lv_coord_t)lroundf(CY - r * cosf(a)) };
    return p;
}

static uint32_t bar_color(int32_t i, int32_t lit) {
    if (i >= lit)     return MD_OFF;
    if (i >= BAR_RED) return MD_RED;
    return i == lit - 1 ? MD_ORANGE : MD_WHITE;
}

// The bar's own area on the screen, with room for its width
static void bar_area(int32_t i, lv_area_t *a) {
    const lv_coord_t m = BAR_W / 2 + 2;
    a->x1 = LV_MIN(s_bar[i].out.x, s_bar[i].tip.x) - m;
    a->y1 = LV_MIN(s_bar[i].out.y, s_bar[i].tip.y) - m;
    a->x2 = LV_MAX(s_bar[i].out.x, s_bar[i].tip.x) + m;
    a->y2 = LV_MAX(s_bar[i].out.y, s_bar[i].tip.y) + m;
}

static void ring_draw(lv_event_t *e) {
    lv_draw_ctx_t *ctx = lv_event_get_draw_ctx(e);
    const lv_area_t *clip = ctx->clip_area;
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.width = BAR_W;
    for (int32_t i = 0; i < BARS; i++) {
        lv_area_t a;
        bar_area(i, &a);
        if (a.x1 > clip->x2 || a.x2 < clip->x1 || a.y1 > clip->y2 || a.y2 < clip->y1) continue;
        d.color = lv_color_hex(s_bar_color[i]);
        lv_draw_line(ctx, &d, &s_bar[i].out, i == s_lit - 1 ? &s_bar[i].tip : &s_bar[i].in);
    }
}

static void ring_set(int32_t lit) {
    if (lit == s_lit) return;
    int32_t old = s_lit;
    s_lit = lit;
    for (int32_t i = 0; i < BARS; i++) {
        uint32_t c = bar_color(i, lit);
        bool tip_changed = (i == lit - 1) != (i == old - 1);
        if (c == s_bar_color[i] && !tip_changed) continue;
        s_bar_color[i] = c;
        lv_area_t a;
        bar_area(i, &a);
        lv_obj_invalidate_area(s_ring, &a);
    }
}

// Label placed by its baseline and centred on x
static lv_obj_t *text(lv_obj_t *p, lv_coord_t x, lv_coord_t baseline, lv_coord_t w,
                      const lv_font_t *font, uint32_t color, const char *t) {
    return us_label(p, x - w / 2, baseline - (font->line_height - font->base_line), w,
                    LV_TEXT_ALIGN_CENTER, font, color, t);
}

static lv_coord_t text_width(const char *t, const lv_font_t *font) {
    lv_point_t size;
    lv_txt_get_size(&size, t, font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    return size.x;
}

static void build(lv_obj_t *scr)
{
    lv_obj_set_style_bg_color(scr, lv_color_hex(MD_FACE), LV_PART_MAIN);

    // RPM ring and its scale
    for (int i = 0; i < BARS; i++) {
        float deg = -RING_A + 2.0f * RING_A * (i + 0.5f) / BARS;
        s_bar[i].out = ring_point(deg, R_OUT);
        s_bar[i].in  = ring_point(deg, R_IN);
        s_bar[i].tip = ring_point(deg, R_TIP);
        s_bar_color[i] = MD_OFF;
    }
    s_lit = 0;
    s_ring = us_box(scr, 0, 0, 2 * CX, 2 * CY, 0, 0);
    lv_obj_set_style_bg_opa(s_ring, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_add_event_cb(s_ring, ring_draw, LV_EVENT_DRAW_MAIN, NULL);

    static const char *num[] = {"0", "3", "6", "9", "12"};
    for (int i = 0; i < 5; i++) {
        lv_point_t p = ring_point(-RING_A + i * RING_A / 2.0f, R_NUM);
        text(scr, p.x, p.y + 14, 70, &ui_font_terrain_40, MD_GREY, num[i]);
    }
    text(scr, 400, 214, 240, &ui_font_terrain_30, MD_GREY, "RPM \xC3\x97" "1000");

    // Speed
    s_mph = text(scr, 400, 446, 460, &ui_font_terrain_250, MD_WHITE, "");
    s_unit = text(scr, 400, 500, 160, &ui_font_terrain_40, MD_GREY, "MPH");

    // In their place while the immobiliser is locked
    s_lock = us_group(scr);
    us_padlock(s_lock, 345, 246, 110, MD_ORANGE, MD_FACE);
    text(s_lock, 400, 440, 460, &ui_font_terrain_84, MD_WHITE, "LOCKED");
    s_lock_txt = text(s_lock, 400, 484, 460, &ui_font_terrain_30, MD_GREY, "");
    lv_obj_set_style_text_line_space(s_lock_txt, 6, LV_PART_MAIN);

    // Gear blocks
    static const char *gear_str[UI_GEAR_COUNT] = {"R", "N", "D"};
    for (int i = 0; i < UI_GEAR_COUNT; i++) {
        lv_coord_t x = 400 + (i - 1) * 92;
        s_gear[i]     = us_box(scr, x - 41, 540, 82, 70, MD_BLOCK, 8);
        s_gear_txt[i] = text(scr, x, 592, 82, &ui_font_terrain_48, MD_DIMTXT, gear_str[i]);
    }
    s_gear_lit = -1;

    // Odometer: number and unit, centred together in update()
    us_box(scr, 262, 646, 276, 2, MD_RULE, 0);
    s_odo      = text(scr, 400, 706, 10, &ui_font_terrain_48, MD_WHITE, "");
    s_odo_unit = text(scr, 400, 706, 60, &ui_font_terrain_30, MD_GREY, "MI");
    lv_obj_set_style_text_align(s_odo_unit, LV_TEXT_ALIGN_LEFT, LV_PART_MAIN);
}

static void update(const ui_model_t *m, uint32_t dirty)
{
    if (dirty & UI_DIRTY_SPEED) {
        if (m->mph < 0) lv_label_set_text(s_mph, "--");
        else            lv_label_set_text_fmt(s_mph, "%d", (int)m->mph);
    }
    if (dirty & UI_DIRTY_RPM) {
        ring_set((m->rpm * BARS + UI_RPM_MAX / 2) / UI_RPM_MAX);   // rounded
    }
    if ((dirty & UI_DIRTY_GEAR) && m->gear != s_gear_lit) {
        s_gear_lit = m->gear;
        for (int i = 0; i < UI_GEAR_COUNT; i++) {
            bool on = (i == m->gear);
            lv_obj_set_style_bg_color(s_gear[i], lv_color_hex(on ? MD_ORANGE : MD_BLOCK), LV_PART_MAIN);
            lv_obj_set_style_text_color(s_gear_txt[i], lv_color_hex(on ? 0x14100c : MD_DIMTXT), LV_PART_MAIN);
        }
    }
    if (dirty & UI_DIRTY_ODO) {
        const lv_coord_t gap = 8;
        char buf[16];
        us_format_odo(buf, sizeof(buf), m->odo_tenths);
        lv_coord_t w = text_width(buf, &ui_font_terrain_48);
        lv_coord_t x = 400 - (w + gap + text_width("MI", &ui_font_terrain_30)) / 2;
        lv_obj_set_x(s_odo, x);
        lv_obj_set_width(s_odo, w + 2);   // + 2 so that it never wraps
        lv_obj_set_x(s_odo_unit, x + w + gap);
        lv_label_set_text(s_odo, buf);
    }
    if (dirty & UI_DIRTY_LOCK) {
        bool locked = m->lock != UI_LOCK_NONE;
        us_show(s_lock, locked);
        us_show(s_mph, !locked);
        us_show(s_unit, !locked);
        if (locked) lv_label_set_text(s_lock_txt, us_lock_text(m->lock));
    }
}

static void reset(void)
{
    s_ring = s_mph = s_unit = s_lock = s_lock_txt = s_odo = s_odo_unit = NULL;
    for (int i = 0; i < UI_GEAR_COUNT; i++) s_gear[i] = s_gear_txt[i] = NULL;
}

const ui_style_ops_t ui_style_modern = { build, update, reset };
