#pragma once

#include <stdbool.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UI_MAX_PROFILES 13

typedef enum { UI_MODE_OFF, UI_MODE_CV, UI_MODE_CC } ui_mode_t;
typedef enum { UI_FIELD_VOLTAGE, UI_FIELD_CURRENT } ui_field_t;

typedef struct {
    char text[48];                 /* e.g. "PPS 3.3-21.0 V 5.0 A" */
} ui_profile_t;

typedef struct {
    int mv, ma, mw;                /* measured */
    int temp_c;
    ui_mode_t mode;
    bool output_on;
} ui_readings_t;

/* All functions take the LVGL lock themselves, call them from any task
 * (never from inside an LVGL event callback).
 *
 * Every function updates whichever displays were passed to ui_init():
 *   tft  - full colour UI (ST7789), NULL if not used
 *   oled - compact text UI (SH1106), NULL if not used */
void ui_init(lv_display_t *tft, lv_display_t *oled);

void ui_show_splash(void);
void ui_show_wait_source(void);

void ui_show_profiles(const ui_profile_t *items, int count, int selected);
void ui_profiles_select(int selected);

void ui_show_run(void);
void ui_run_set_setpoints(int set_mv, int limit_ma, bool voltage_adjustable, ui_field_t selected);
void ui_run_update(const ui_readings_t *r);
void ui_set_banner(const char *text);      /* NULL hides the banner */

#ifdef __cplusplus
}
#endif