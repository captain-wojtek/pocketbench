#pragma once

#include "esp_err.h"
#include "lvgl.h"
#include "driver/spi_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================= WHICH DISPLAYS ARE ON THIS BOARD ================= */
#define DISPLAY_ENABLE_ST7789   0
#define DISPLAY_ENABLE_SH1106   1

/* ================= ST7789 (own SPI bus, own pins) =================== */
#define TFT_SPI_HOST        SPI2_HOST
#define PIN_TFT_MOSI        6
#define PIN_TFT_SCLK        7
#define PIN_TFT_CS          (-1)          /* module has no CS pin */
#define PIN_TFT_DC          9
#define PIN_TFT_RST         10
#define PIN_TFT_BLK         4            /* backlight, -1 if tied to 3V3 */

#define TFT_SPI_MODE        3             /* your module needs mode 3 */
#define TFT_SPI_HZ          (40 * 1000 * 1000)   /* raise to 40 MHz once it works */

#define TFT_W               240
#define TFT_H               240
#define TFT_BUF_LINES       40            /* LVGL buffer = TFT_W * TFT_BUF_LINES pixels */
#define TFT_SWAP_XY    0
#define TFT_MIRROR_X   1
#define TFT_MIRROR_Y   1
#define TFT_GAP_X           0             /* some 240x240 modules need Y gap 80 when flipped */
#define TFT_GAP_Y           80

/* ================= SH1106 (own SPI bus, own pins) =================== */
#if DISPLAY_ENABLE_ST7789 && DISPLAY_ENABLE_SH1106
#define OLED_SPI_HOST       SPI3_HOST     /* two buses needed when both are used */
#else
#define OLED_SPI_HOST       SPI2_HOST
#endif
#define PIN_OLED_MOSI       6
#define PIN_OLED_SCLK       7
#define PIN_OLED_CS         8
#define PIN_OLED_DC         9
#define PIN_OLED_RST        10

#define OLED_SPI_HZ         (10 * 1000 * 1000)
#define OLED_W              128
#define OLED_H              64
#define OLED_FULL_REFRESH   0             /* 0 = partial updates (try after the flicker is gone) */
#define OLED_MIRROR_X  1
#define OLED_MIRROR_Y  1
#define OLED_X_GAP     0 
/* ==================================================================== */

/* Each display can be initialised on its own. lvgl_port_init() must have run first. */
lv_display_t *display_st7789_init(void);
lv_display_t *display_sh1106_init(void);

/* Convenience: lvgl_port_init() + whichever displays are enabled above.
 * A disabled display is returned as NULL, so check before building its UI. */
esp_err_t display_hub_init(lv_display_t **tft, lv_display_t **oled);

#ifdef __cplusplus
}
#endif