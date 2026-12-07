#include "ui.h"

#include <stdio.h>
#include <string.h>

#include "esp_lvgl_port.h"

/* To use a real logo: convert a PNG with LVGL's image converter to a C file
 * (e.g. ui_logo.c, variable name ui_logo), add it to main/CMakeLists.txt and
 * uncomment the next line. */
// #define UI_USE_LOGO_IMAGE

#ifdef UI_USE_LOGO_IMAGE
LV_IMAGE_DECLARE(ui_logo);
#endif

/* Fonts: enable the bigger Montserrat sizes in menuconfig for nicer readings. */
#if LV_FONT_MONTSERRAT_32
#define FONT_BIG (&lv_font_montserrat_32)
#elif LV_FONT_MONTSERRAT_24
#define FONT_BIG (&lv_font_montserrat_24)
#else
#define FONT_BIG (&lv_font_montserrat_14)
#endif
#if LV_FONT_MONTSERRAT_20
#define FONT_MED (&lv_font_montserrat_20)
#else
#define FONT_MED (&lv_font_montserrat_14)
#endif
#define FONT_SMALL (&lv_font_montserrat_14)

#define COL_BG      lv_color_hex(0x0B0F14)
#define COL_PANEL   lv_color_hex(0x16202A)
#define COL_TEXT    lv_color_hex(0xE8EEF4)
#define COL_DIM     lv_color_hex(0x7D8B99)
#define COL_ACCENT  lv_color_hex(0x00D084)
#define COL_CC      lv_color_hex(0xFF9F1C)
#define COL_OFF     lv_color_hex(0x4A5560)
#define COL_ERR     lv_color_hex(0xE5484D)

struct LvLock {
    LvLock() { lvgl_port_lock(0); }
    ~LvLock() { lvgl_port_unlock(); }
};

static bool s_tft_on = false;
static bool s_oled_on = false;

/* data shared by both displays */
static int s_prof_count = 0;
static int s_prof_sel = -1;
static char s_prof_text[UI_MAX_PROFILES][48];

/* ================================================================== */
/* TFT (ST7789) widgets                                                */
/* ================================================================== */
static lv_obj_t *s_scr_splash, *s_scr_wait, *s_scr_prof, *s_scr_run;
static lv_obj_t *s_list;
static lv_obj_t *s_prof_btn[UI_MAX_PROFILES];
static lv_obj_t *s_lbl_v, *s_lbl_i, *s_lbl_p, *s_lbl_t, *s_lbl_out;
static lv_obj_t *s_badge, *s_set_v, *s_set_i, *s_banner;

static lv_obj_t *make_screen(void)
{
    lv_obj_t *s = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(s, COL_BG, 0);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(s, COL_TEXT, 0);
    lv_obj_set_style_pad_all(s, 0, 0);
    lv_obj_set_style_border_width(s, 0, 0);
    lv_obj_remove_flag(s, LV_OBJ_FLAG_SCROLLABLE);
    return s;
}

static lv_obj_t *make_label(lv_obj_t *parent, const char *text, const lv_font_t *font, lv_color_t color)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, color, 0);
    return l;
}

static lv_obj_t *make_box_label(lv_obj_t *parent, const lv_font_t *font)
{
    lv_obj_t *l = make_label(parent, "", font, COL_TEXT);
    lv_obj_set_style_bg_color(l, COL_PANEL, 0);
    lv_obj_set_style_bg_opa(l, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(l, 6, 0);
    lv_obj_set_style_pad_all(l, 6, 0);
    lv_obj_set_style_border_color(l, COL_ACCENT, 0);
    lv_obj_set_style_border_width(l, 0, 0);
    return l;
}

static void load(lv_obj_t *scr)
{
    if (lv_screen_active() == scr) return;     /* already showing it */
    lv_screen_load_anim(scr, LV_SCREEN_LOAD_ANIM_FADE_IN, 150, 0, false);
}

static void build_splash(void)
{
    s_scr_splash = make_screen();
#ifdef UI_USE_LOGO_IMAGE
    lv_obj_t *img = lv_image_create(s_scr_splash);
    lv_image_set_src(img, &ui_logo);
    lv_obj_align(img, LV_ALIGN_CENTER, 0, -20);
#else
    lv_obj_t *icon = make_label(s_scr_splash, LV_SYMBOL_CHARGE, FONT_BIG, COL_ACCENT);
    lv_obj_align(icon, LV_ALIGN_CENTER, 0, -40);
    lv_obj_t *title = make_label(s_scr_splash, "POWER SUPPLY", FONT_MED, COL_TEXT);
    lv_obj_align(title, LV_ALIGN_CENTER, 0, 10);
#endif
    lv_obj_t *sub = make_label(s_scr_splash, "USB-C PD module", FONT_SMALL, COL_DIM);
    lv_obj_align(sub, LV_ALIGN_CENTER, 0, 70);
}

static void build_wait(void)
{
    s_scr_wait = make_screen();
    lv_obj_t *sp = lv_spinner_create(s_scr_wait);
    lv_spinner_set_anim_params(sp, 1000, 200);
    lv_obj_set_size(sp, 60, 60);
    lv_obj_align(sp, LV_ALIGN_CENTER, 0, -40);
    lv_obj_t *l = make_label(s_scr_wait, "Connect a USB-C\npower source", FONT_MED, COL_TEXT);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(l, LV_ALIGN_CENTER, 0, 40);
}

static void build_profiles(void)
{
    s_scr_prof = make_screen();
    lv_obj_t *title = make_label(s_scr_prof, "Select profile", FONT_MED, COL_DIM);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 6);

    s_list = lv_list_create(s_scr_prof);
    lv_obj_set_size(s_list, lv_pct(100), lv_pct(84));
    lv_obj_align(s_list, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(s_list, COL_BG, 0);
    lv_obj_set_style_border_width(s_list, 0, 0);
    lv_obj_set_style_pad_all(s_list, 4, 0);
}

static void build_run(void)
{
    s_scr_run = make_screen();

    s_lbl_out = make_label(s_scr_run, "OUT OFF", FONT_SMALL, COL_DIM);
    lv_obj_align(s_lbl_out, LV_ALIGN_TOP_LEFT, 8, 8);

    s_lbl_t = make_label(s_scr_run, "-- C", FONT_SMALL, COL_DIM);
    lv_obj_align(s_lbl_t, LV_ALIGN_TOP_MID, 0, 8);

    s_badge = make_box_label(s_scr_run, FONT_SMALL);
    lv_obj_set_width(s_badge, 56);
    lv_obj_set_style_pad_all(s_badge, 3, 0);
    lv_obj_set_style_text_align(s_badge, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_bg_color(s_badge, COL_OFF, 0);
    lv_label_set_text(s_badge, "OFF");
    lv_obj_align(s_badge, LV_ALIGN_TOP_RIGHT, -8, 4);

    s_lbl_v = make_label(s_scr_run, "0.00 V", FONT_BIG, COL_TEXT);
    lv_obj_align(s_lbl_v, LV_ALIGN_TOP_MID, 0, 36);
    s_lbl_i = make_label(s_scr_run, "0.000 A", FONT_BIG, COL_TEXT);
    lv_obj_align(s_lbl_i, LV_ALIGN_TOP_MID, 0, 84);
    s_lbl_p = make_label(s_scr_run, "0.0 W", FONT_MED, COL_DIM);
    lv_obj_align(s_lbl_p, LV_ALIGN_TOP_MID, 0, 132);

    s_set_v = make_box_label(s_scr_run, FONT_SMALL);
    lv_obj_align(s_set_v, LV_ALIGN_BOTTOM_LEFT, 8, -36);
    s_set_i = make_box_label(s_scr_run, FONT_SMALL);
    lv_obj_align(s_set_i, LV_ALIGN_BOTTOM_RIGHT, -8, -36);

    lv_obj_t *hint = make_label(s_scr_run, "A: back   B: output   knob: adjust", FONT_SMALL, COL_DIM);
    lv_obj_align(hint, LV_ALIGN_BOTTOM_MID, 0, -8);

    s_banner = make_label(s_scr_run, "", FONT_SMALL, COL_TEXT);
    lv_obj_set_width(s_banner, lv_pct(100));
    lv_obj_set_style_bg_color(s_banner, COL_ERR, 0);
    lv_obj_set_style_bg_opa(s_banner, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_banner, 4, 0);
    lv_obj_set_style_text_align(s_banner, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(s_banner, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_add_flag(s_banner, LV_OBJ_FLAG_HIDDEN);
}

/* ================================================================== */
/* OLED (SH1106, 1 bit): lit text on a dark background                 */
/* ================================================================== */
/* Set to 1 only if your panel shows the background lit and the text dark. */
#define OLED_INVERT_COLORS 0
#define OLED_BG   (OLED_INVERT_COLORS ? lv_color_white() : lv_color_black())
#define OLED_FG   (OLED_INVERT_COLORS ? lv_color_black() : lv_color_white())

#if LV_FONT_UNSCII_8                       /* crisp pixel font: enable in menuconfig */
#define OLED_FONT   (&lv_font_unscii_8)
#define OLED_ROW_H  14
#else
#define OLED_FONT   (&lv_font_montserrat_14)
#define OLED_ROW_H  16
#endif
#define OLED_ROWS   4

enum class OledMode { SPLASH, WAIT, PROFILES, RUN };
static OledMode s_oled_mode = OledMode::SPLASH;
static lv_obj_t *s_oled_row[OLED_ROWS];

/* last values of the run screen, so any update can redraw the whole OLED page */
static struct {
    int set_mv;
    int limit_ma;
    bool v_adj;
    ui_field_t field;
    ui_readings_t r;
    char banner[24];
} s_run;

static void build_oled(lv_display_t *oled)
{
    lv_obj_t *scr = lv_display_get_screen_active(oled);
    lv_obj_set_style_bg_color(scr, OLED_BG, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(scr, OLED_FG, 0);
    lv_obj_set_style_pad_all(scr, 0, 0);
    lv_obj_set_style_border_width(scr, 0, 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    const int w = lv_display_get_horizontal_resolution(oled);
    for (int i = 0; i < OLED_ROWS; i++) {
        lv_obj_t *l = lv_label_create(scr);
        lv_obj_set_width(l, w - 4);
        lv_obj_set_pos(l, 2, i * OLED_ROW_H + 1);
        lv_obj_set_style_text_font(l, OLED_FONT, 0);
        lv_obj_set_style_text_color(l, OLED_FG, 0);
        lv_label_set_text(l, "");
        s_oled_row[i] = l;
    }
}

/* only touches the label (and so only redraws the OLED) when the text changed */
static void oled_set(int row, const char *txt)
{
    if (strcmp(lv_label_get_text(s_oled_row[row]), txt) != 0) {
        lv_label_set_text(s_oled_row[row], txt);
    }
}

static void oled_render_run(void)
{
    char b[40];
    const ui_readings_t &r = s_run.r;

    if (s_run.banner[0]) {
        snprintf(b, sizeof b, "!%.14s", s_run.banner);
    } else {
        snprintf(b, sizeof b, "%s  %s", r.output_on ? "OUT ON" : "OUT OFF",
                 r.mode == UI_MODE_CC ? "CC" : (r.mode == UI_MODE_CV ? "CV" : "--"));
    }
    oled_set(0, b);

    snprintf(b, sizeof b, "%d.%02dV %d.%03dA", r.mv / 1000, (r.mv % 1000) / 10, r.ma / 1000, r.ma % 1000);
    oled_set(1, b);

    snprintf(b, sizeof b, "%d.%dW  %dC", r.mw / 1000, (r.mw % 1000) / 100, r.temp_c);
    oled_set(2, b);

    const bool v_sel = s_run.v_adj && s_run.field == UI_FIELD_VOLTAGE;
    snprintf(b, sizeof b, "%cV%d.%d %cI%d.%02d",
             v_sel ? '>' : ' ', s_run.set_mv / 1000, (s_run.set_mv % 1000) / 100,
             v_sel ? ' ' : '>', s_run.limit_ma / 1000, (s_run.limit_ma % 1000) / 10);
    oled_set(3, b);
}

static void oled_render(void)
{
    if (!s_oled_on) return;

    switch (s_oled_mode) {
    case OledMode::SPLASH:
        oled_set(0, "");
        oled_set(1, "USB-C PD");
        oled_set(2, "POWER SUPPLY");
        oled_set(3, "");
        break;
    case OledMode::WAIT:
        oled_set(0, "Connect USB-C");
        oled_set(1, "power source");
        oled_set(2, "");
        oled_set(3, "");
        break;
    case OledMode::PROFILES: {
        char b[24];
        snprintf(b, sizeof b, "Profile %d/%d", s_prof_sel + 1, s_prof_count);
        oled_set(0, b);
        oled_set(1, s_prof_sel >= 0 ? s_prof_text[s_prof_sel] : "");   /* wraps onto row 2 */
        oled_set(2, "");
        oled_set(3, "knob: select");
        break;
    }
    case OledMode::RUN:
        oled_render_run();
        break;
    }
}

/* ================================================================== */
/* public API                                                          */
/* ================================================================== */
void ui_init(lv_display_t *tft, lv_display_t *oled)
{
    LvLock lock;
    s_tft_on = tft != nullptr;
    s_oled_on = oled != nullptr;

    if (s_tft_on) {
        lv_display_set_default(tft);           /* TFT screens are created on the default display */
        build_splash();
        build_wait();
        build_profiles();
        build_run();
        lv_screen_load(s_scr_splash);
    }
    if (s_oled_on) {
        build_oled(oled);                      /* uses the OLED's own active screen */
    }
    s_oled_mode = OledMode::SPLASH;
    oled_render();
}

void ui_show_splash(void)
{
    LvLock l;
    if (s_tft_on) load(s_scr_splash);
    s_oled_mode = OledMode::SPLASH;
    oled_render();
}

void ui_show_wait_source(void)
{
    LvLock l;
    if (s_tft_on) load(s_scr_wait);
    s_oled_mode = OledMode::WAIT;
    oled_render();
}

static void select_locked(int idx)
{
    if (s_tft_on && s_prof_sel >= 0 && s_prof_sel < s_prof_count) {
        lv_obj_remove_state(s_prof_btn[s_prof_sel], LV_STATE_CHECKED);
    }
    s_prof_sel = (idx >= 0 && idx < s_prof_count) ? idx : -1;
    if (s_tft_on && s_prof_sel >= 0) {
        lv_obj_add_state(s_prof_btn[s_prof_sel], LV_STATE_CHECKED);
        lv_obj_scroll_to_view(s_prof_btn[s_prof_sel], LV_ANIM_ON);
    }
}

void ui_show_profiles(const ui_profile_t *items, int count, int selected)
{
    LvLock lock;
    s_prof_sel = -1;
    s_prof_count = count > UI_MAX_PROFILES ? UI_MAX_PROFILES : count;

    for (int i = 0; i < s_prof_count; i++) {
        strncpy(s_prof_text[i], items[i].text, sizeof(s_prof_text[i]) - 1);
        s_prof_text[i][sizeof(s_prof_text[i]) - 1] = '\0';
    }

    if (s_tft_on) {
        lv_obj_clean(s_list);
        for (int i = 0; i < s_prof_count; i++) {
            lv_obj_t *btn = lv_list_add_button(s_list, nullptr, items[i].text);
            lv_obj_set_style_bg_color(btn, COL_PANEL, 0);
            lv_obj_set_style_text_color(btn, COL_TEXT, 0);
            lv_obj_set_style_bg_color(btn, COL_ACCENT, LV_STATE_CHECKED);
            lv_obj_set_style_text_color(btn, COL_BG, LV_STATE_CHECKED);
            lv_obj_set_style_border_width(btn, 0, 0);
            s_prof_btn[i] = btn;
        }
    }
    select_locked(selected);
    if (s_tft_on) load(s_scr_prof);

    s_oled_mode = OledMode::PROFILES;
    oled_render();
}

void ui_profiles_select(int selected)
{
    LvLock lock;
    select_locked(selected);
    if (s_oled_mode == OledMode::PROFILES) oled_render();
}

void ui_show_run(void)
{
    LvLock lock;
    s_run.banner[0] = '\0';
    if (s_tft_on) {
        lv_obj_add_flag(s_banner, LV_OBJ_FLAG_HIDDEN);
        load(s_scr_run);
    }
    s_oled_mode = OledMode::RUN;
    oled_render();
}

void ui_run_set_setpoints(int set_mv, int limit_ma, bool voltage_adjustable, ui_field_t selected)
{
    LvLock lock;
    s_run.set_mv = set_mv;
    s_run.limit_ma = limit_ma;
    s_run.v_adj = voltage_adjustable;
    s_run.field = selected;

    if (s_tft_on) {
        lv_label_set_text_fmt(s_set_v, "SET %d.%d V", set_mv / 1000, (set_mv % 1000) / 100);
        lv_label_set_text_fmt(s_set_i, "LIM %d.%02d A", limit_ma / 1000, (limit_ma % 1000) / 10);

        const bool v_sel = voltage_adjustable && selected == UI_FIELD_VOLTAGE;
        lv_obj_set_style_border_width(s_set_v, v_sel ? 2 : 0, 0);
        lv_obj_set_style_border_width(s_set_i, v_sel ? 0 : 2, 0);
        lv_obj_set_style_text_color(s_set_v, voltage_adjustable ? COL_TEXT : COL_DIM, 0);
    }
    if (s_oled_mode == OledMode::RUN) oled_render();
}

void ui_run_update(const ui_readings_t *r)
{
    LvLock lock;
    s_run.r = *r;

    if (s_tft_on) {
        lv_label_set_text_fmt(s_lbl_v, "%d.%02d V", r->mv / 1000, (r->mv % 1000) / 10);
        lv_label_set_text_fmt(s_lbl_i, "%d.%03d A", r->ma / 1000, r->ma % 1000);
        lv_label_set_text_fmt(s_lbl_p, "%d.%d W", r->mw / 1000, (r->mw % 1000) / 100);
        lv_label_set_text_fmt(s_lbl_t, "%d C", r->temp_c);

        lv_label_set_text(s_lbl_out, r->output_on ? "OUT ON" : "OUT OFF");
        lv_obj_set_style_text_color(s_lbl_out, r->output_on ? COL_ACCENT : COL_DIM, 0);

        switch (r->mode) {
        case UI_MODE_CV:
            lv_label_set_text(s_badge, "CV");
            lv_obj_set_style_bg_color(s_badge, COL_ACCENT, 0);
            break;
        case UI_MODE_CC:
            lv_label_set_text(s_badge, "CC");
            lv_obj_set_style_bg_color(s_badge, COL_CC, 0);
            break;
        default:
            lv_label_set_text(s_badge, "OFF");
            lv_obj_set_style_bg_color(s_badge, COL_OFF, 0);
            break;
        }
    }
    if (s_oled_mode == OledMode::RUN) oled_render();
}

void ui_set_banner(const char *text)
{
    LvLock lock;
    if (text) {
        strncpy(s_run.banner, text, sizeof(s_run.banner) - 1);
        s_run.banner[sizeof(s_run.banner) - 1] = '\0';
    } else {
        s_run.banner[0] = '\0';
    }

    if (s_tft_on) {
        if (text) {
            lv_label_set_text(s_banner, text);
            lv_obj_remove_flag(s_banner, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_banner, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (s_oled_mode == OledMode::RUN) oled_render();
}