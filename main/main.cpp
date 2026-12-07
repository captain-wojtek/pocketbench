#include "esp_log.h"
#include "app.h"
#include "display_hub.h"    /* choose the displays with DISPLAY_ENABLE_ST7789 / DISPLAY_ENABLE_SH1106 */

static const char *TAG = "main";

extern "C" void app_main(void)
{
    lv_display_t *tft = nullptr;
    lv_display_t *oled = nullptr;

    /* 1. SPI buses, LVGL port and the displays enabled in display_hub.h
     *    (a disabled display comes back as nullptr) */
    ESP_ERROR_CHECK(display_hub_init(&tft, &oled));
    ESP_LOGI(TAG, "displays ready (tft=%p oled=%p)", tft, oled);

    if (!tft && !oled) {
        ESP_LOGE(TAG, "no display enabled: set DISPLAY_ENABLE_ST7789 and/or DISPLAY_ENABLE_SH1106 to 1 in display_hub.h");
        return;
    }

    /* 2. UI (ui.cpp), input task, AP33772S and the application task (app.cpp).
     *    app_start() creates its own tasks, so app_main() can simply return. */
    ESP_ERROR_CHECK(app_start(tft, oled));
    ESP_LOGI(TAG, "application started");
}