#pragma once

#include "esp_err.h"
#include "lvgl.h"

/* Builds the UI on whichever displays are given (either may be NULL, not both),
 * starts the input task, the AP33772S driver and the application task. */
esp_err_t app_start(lv_display_t *tft, lv_display_t *oled);