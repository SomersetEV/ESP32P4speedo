// LT230 Speedometer — switchable display styles (800 x 800 round, LVGL 8.4)
//
// Styles, in cycle order. They match the Ultimate Gauge screens
// (SomersetEV/Ultimate_Gauge_Screens, shared/GaugeStyle/src/gauge_style.h):
//   0 Modern   ring of chunky white RPM bars led by an orange one, Saira font
//   1 Classic  black face, cream numerals, chrome bezel, needles
//   2 LCARS    black, coloured pills and a segmented RPM band, Antonio font
//
// Every style shows speed, RPM, gear and odometer. The look is secondary.
// main.c only calls the ui_set_* setters; each one skips work when the value
// hasn't changed, so calling them every gauge_timer tick is cheap.

#pragma once

#include "lvgl.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── Styles, style frame and button (keep in step with gs_style_input.h) ──
enum { UI_STYLE_MODERN = 0, UI_STYLE_CLASSIC = 1, UI_STYLE_LCARS = 2, UI_STYLE_COUNT };

// Shown until a style has been chosen and saved. Same as the gauges' GS_STYLE_DEFAULT.
#define UI_STYLE_DEFAULT UI_STYLE_LCARS

// The speedo is in charge of the style on every screen. It sends the style
// number in byte 0 of this frame on each change and once a second, and the
// gauge screens follow it. The first frame goes out as the startup sweep
// begins, and the gauges start their own sweeps on it: don't send it earlier.
// With no frame for 3 s they step on the button below by themselves.
#define UI_STYLE_CAN_ID          0x7F3
#define UI_STYLE_CAN_PERIOD_MS   1000

// A push button on the light ECU's IN3 input, reported in its status frame
// (0x310, every 50 ms by default): byte 0 is the digital input mask, IN3 =
// bit 2. Each press (0 -> 1) moves every screen to the next style. A press
// within UI_STYLE_BTN_LOCKOUT_MS of the last one is ignored (the light ECU
// does not debounce), and a button held at power-up is not a press.
#define UI_STYLE_BTN_CAN_ID      0x310
#define UI_STYLE_BTN_BYTE        0
#define UI_STYLE_BTN_MASK        0x04
#define UI_STYLE_BTN_LOCKOUT_MS  250

// ── Ranges ───────────────────────────────────────────────────────────────
#define UI_RPM_MAX     12000
#define UI_GEAR_R      0
#define UI_GEAR_N      1
#define UI_GEAR_D      2
#define UI_GEAR_COUNT  3

// ── Lifecycle ────────────────────────────────────────────────────────────
// Builds the style's screen without loading it (the boot screen is showing).
void      ui_style_init(uint8_t style);
lv_obj_t *ui_style_screen(void);          // current style's screen
void      ui_set_style(uint8_t style);    // rebuild and load; ignores bad numbers
uint8_t   ui_get_style(void);

// Style names for the phone app, in style-number order, separated by '\n'.
// Add to this with UI_STYLE_COUNT.
#define UI_STYLE_NAMES "Modern\nClassic\nLCARS"

// ── Values ───────────────────────────────────────────────────────────────
void ui_set_speed_mph(int32_t mph);
void ui_set_rpm(int32_t rpm);             // 0 .. UI_RPM_MAX
void ui_set_gear(int32_t idx);            // UI_GEAR_R / _N / _D
void ui_set_odo_tenths(int32_t tenths);   // odometer in 0.1 mile

// The immobiliser, shown in place of the speed while the car is locked
enum { UI_LOCK_NONE = 0, UI_LOCK_WAITING, UI_LOCK_BENCH, UI_LOCK_NEUTRAL, UI_LOCK_APP, UI_LOCK_APP_BENCH };
void ui_set_lock(int32_t lock);

// ── Private to the styles ────────────────────────────────────────────────
typedef struct {
    int32_t mph, rpm, gear, odo_tenths, lock;
} ui_model_t;

#define UI_DIRTY_SPEED (1u << 0)
#define UI_DIRTY_RPM   (1u << 1)
#define UI_DIRTY_GEAR  (1u << 2)
#define UI_DIRTY_ODO   (1u << 3)
#define UI_DIRTY_LOCK  (1u << 4)
#define UI_DIRTY_ALL   0xFFFFFFFFu

typedef struct {
    void (*build)(lv_obj_t *scr);
    void (*update)(const ui_model_t *m, uint32_t dirty);
    void (*reset)(void);
} ui_style_ops_t;

extern const ui_style_ops_t ui_style_modern;
extern const ui_style_ops_t ui_style_classic;
extern const ui_style_ops_t ui_style_lcars;

// Palettes (same values as gauge_style.h)
#define MD_FACE     0x0e100d
#define MD_WHITE    0xeef0ea
#define MD_GREY     0xa3a99c
#define MD_OFF      0x2a2e28   // unlit bar
#define MD_RULE     0x3a3f36
#define MD_ORANGE   0xff7a1f
#define MD_RED      0xff4b3a
#define MD_BLOCK    0x1d201b   // unlit gear block
#define MD_DIMTXT   0x7c8375

#define CL_FACE     0x11110f
#define CL_CREAM    0xefe6cf
#define CL_ORANGE   0xe8742a
#define CL_RED      0xc23b2a
#define CL_CHROME   0x8d8d88
#define CL_RIM      0x3a3a36
#define CL_CAP      0x2a2a27
#define CL_LAMP_OFF 0x262622
#define CL_LAMP_GRN 0x5fbf4a
#define CL_LAMP_AMB 0xf0a020

#define LC_ORANGE   0xff9c00
#define LC_PEACH    0xffcc99
#define LC_LILAC    0xcc99cc
#define LC_BLUE     0x9999ff
#define LC_RED      0xcc4444
#define LC_GOLD     0xffcc66
#define LC_OFF      0x2b2118
#define LC_DIM      0x262633
#define LC_DIMTXT   0x55557a

// Antonio Bold (SIL OFL, fonts/OFL-Antonio.txt). 200 px: digits and " -".
LV_FONT_DECLARE(ui_font_antonio_36);
LV_FONT_DECLARE(ui_font_antonio_60);
LV_FONT_DECLARE(ui_font_antonio_200);

// Saira Semi Condensed SemiBold (SIL OFL, fonts/OFL-Saira.txt). "-" is a true
// minus sign. 30 px: capitals, digits, " -×". 40 px: capitals, digits, " -".
// 48 px: digits, "RND", " .-". 84 px: only the letters of "LOCKED". 250 px: digits, " -".
LV_FONT_DECLARE(ui_font_terrain_30);
LV_FONT_DECLARE(ui_font_terrain_40);
LV_FONT_DECLARE(ui_font_terrain_48);
LV_FONT_DECLARE(ui_font_terrain_84);
LV_FONT_DECLARE(ui_font_terrain_250);

// Drawing helpers shared by the styles (ui_style.c)
lv_obj_t *us_box(lv_obj_t *parent, lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_coord_t h,
                 uint32_t color, lv_coord_t radius);
lv_obj_t *us_label(lv_obj_t *parent, lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_text_align_t align,
                   const lv_font_t *font, uint32_t color, const char *text);
lv_obj_t *us_arc_band(lv_obj_t *parent, lv_coord_t cx, lv_coord_t cy, lv_coord_t r, lv_coord_t width,
                      int32_t a0, int32_t a1, uint32_t color);
int32_t   us_map(int32_t value, int32_t min, int32_t max, int32_t span);
void      us_polar(int32_t cx, int32_t cy, int32_t r, int32_t deg, int32_t *x, int32_t *y);
void      us_format_odo(char *buf, size_t len, int32_t tenths);   // "0000.0", as before

// Invisible, full size: holds what is shown or hidden together. Starts hidden.
lv_obj_t *us_group(lv_obj_t *parent);
void      us_show(lv_obj_t *o, bool show);
// Closed padlock, w wide and as high. hole is the colour behind it.
void      us_padlock(lv_obj_t *parent, lv_coord_t x, lv_coord_t y, lv_coord_t w,
                     uint32_t color, uint32_t hole);
const char *us_lock_text(int32_t lock);     // two lines, in capitals

// Needle: cream shaft with an orange tip and a pivot cap. Redraws only the
// needle's own area, and only when the angle changes by a whole degree.
typedef struct {
    lv_obj_t *shaft, *tip, *cap;
    lv_point_t shaft_pts[2], tip_pts[2];
    int32_t cx, cy, len, tail, a0, sweep, min, max, last_deg;
} us_needle_t;

void us_needle_create(us_needle_t *n, lv_obj_t *parent, int32_t cx, int32_t cy, int32_t len,
                      int32_t width, int32_t cap_r, int32_t a0, int32_t sweep,
                      int32_t min, int32_t max);
void us_needle_set(us_needle_t *n, int32_t value);

#ifdef __cplusplus
}
#endif
