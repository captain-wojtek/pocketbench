#include "display_hub.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lvgl_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if __has_include("esp_lcd_st7789.h")
#include "esp_lcd_st7789.h"          /* registry component espressif/esp_lcd_st7789 */
#else
#include "esp_lcd_panel_vendor.h"    /* ST7789 built into older ESP-IDF */
#endif

#include "esp_lcd_panel_sh1106.h"

static const char *TAG = "display_hub";

/* ================================================================== */
/* ST7789: own SPI bus, mode 3, no CS pin, backlight pin               */
/* ================================================================== */
lv_display_t *display_st7789_init(void)
{
    /* --- SPI bus dedicated to the TFT --- */
    const spi_bus_config_t bus = {
        .mosi_io_num = PIN_TFT_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = PIN_TFT_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = TFT_W * TFT_BUF_LINES * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(TFT_SPI_HOST, &bus, SPI_DMA_CH_AUTO));

    /* --- backlight: off until the panel is initialised --- */
#if PIN_TFT_BLK >= 0
    const gpio_config_t bl = {
        .pin_bit_mask = 1ULL << PIN_TFT_BLK,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&bl));
    gpio_set_level(PIN_TFT_BLK, 0);
#endif

    /* --- panel IO (CS = -1 because the module has none) --- */
    esp_lcd_panel_io_handle_t io = NULL;
    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = PIN_TFT_CS,
        .dc_gpio_num = PIN_TFT_DC,
        .spi_mode = TFT_SPI_MODE,
        .pclk_hz = TFT_SPI_HZ,
        .trans_queue_depth = 10,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)TFT_SPI_HOST, &io_cfg, &io));

    esp_lcd_panel_handle_t panel = NULL;
    const esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = PIN_TFT_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,   /* try BGR if red/blue are swapped */
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &pcfg, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel, true));   /* most ST7789 modules need this */
#if TFT_GAP_X || TFT_GAP_Y
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(panel, TFT_GAP_X, TFT_GAP_Y));
#endif
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));

    const lvgl_port_display_cfg_t dcfg = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = TFT_W * TFT_BUF_LINES,
        .double_buffer = true,
        .hres = TFT_W,
        .vres = TFT_H,
        .monochrome = false,
        .color_format = LV_COLOR_FORMAT_RGB565,
        .rotation = { .swap_xy = TFT_SWAP_XY, .mirror_x = TFT_MIRROR_X, .mirror_y = TFT_MIRROR_Y },
        .flags = {
            .buff_dma = true,
            .swap_bytes = true,
        },
    };
    lv_display_t *disp = lvgl_port_add_disp(&dcfg);

#if PIN_TFT_BLK >= 0
    gpio_set_level(PIN_TFT_BLK, 1);      /* backlight on */
#endif
    return disp;
}

/* ================================================================== */
/* SH1106: own SPI bus, mode 0                                         */
/* ================================================================== */

/* Every byte is sent as a COMMAND (DC low). The driver's init sends command
 * arguments as "parameters", which on SPI may be clocked in as display data, so
 * the clock / contrast / pre-charge settings can be silently lost. Re-sending the
 * whole sequence here guarantees they are applied. */
static esp_err_t sh1106_send_cmds(esp_lcd_panel_io_handle_t io, const uint8_t *cmds, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, cmds[i], NULL, 0), TAG, "oled cmd 0x%02X failed", cmds[i]);
    }
    return ESP_OK;
}

static const uint8_t SH1106_INIT_SEQ[] = {
    0xAE,           /* display off */
    0xD5, 0x80,     /* clock divide / oscillator frequency */
    0xA8, 0x3F,     /* multiplex ratio 1/64 */
    0xD3, 0x00,     /* display offset */
    0x40,           /* start line 0 */
    0xAD, 0x8B,     /* DC-DC (charge pump) on */
    0x32,           /* pump voltage 8.0 V */
    0xA1,           /* segment remap (upright) */
    0xC8,           /* COM scan direction (upright) */
    0xDA, 0x12,     /* COM pins */
    0x81, 0x80,     /* contrast (0xCF = brighter) */
    0xD9, 0x22,     /* pre-charge period (some Waveshare demos use 0x1F) */
    0xDB, 0x35,     /* VCOM deselect (some Waveshare demos use 0x40) */
    0xA4,           /* follow RAM content */
    0xA6,           /* normal (not inverted) */
};

lv_display_t *display_sh1106_init(void)
{
    /* --- SPI bus dedicated to the OLED --- */
    const spi_bus_config_t bus = {
        .mosi_io_num = PIN_OLED_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = PIN_OLED_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = OLED_W + 8,        /* one page per transfer */
    };
    ESP_ERROR_CHECK(spi_bus_initialize(OLED_SPI_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = NULL;
    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = PIN_OLED_CS,
        .dc_gpio_num = PIN_OLED_DC,
        .spi_mode = 0,
        .pclk_hz = OLED_SPI_HZ,
        .trans_queue_depth = 4,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)OLED_SPI_HOST, &io_cfg, &io));

    esp_lcd_panel_handle_t panel = NULL;
    const esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = PIN_OLED_RST,
        .bits_per_pixel = 1,
        .vendor_config = NULL,                /* defaults: height 64, contrast 128, column offset 2 */
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(io, &pcfg, &panel));

    vTaskDelay(pdMS_TO_TICKS(50));            /* let the supply settle */
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_ERROR_CHECK(sh1106_send_cmds(io, SH1106_INIT_SEQ, sizeof(SH1106_INIT_SEQ)));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));
    /* Do NOT call esp_lcd_panel_set_gap(panel, 2, 0): the driver already adds the 2-column offset. */

    const lvgl_port_display_cfg_t dcfg = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = OLED_W * OLED_H,
        .double_buffer = false,
        .hres = OLED_W,
        .vres = OLED_H,
        .monochrome = true,
        .color_format = LV_COLOR_FORMAT_I1,
        .rotation = { .swap_xy = false, .mirror_x = OLED_MIRROR_X, .mirror_y = OLED_MIRROR_Y },
        .flags = {
            /* The driver only accepts areas whose rows start/end on a multiple of 8.
             * 0 = partial updates (if the log shows "rows must be page aligned", use 1). */
            .full_refresh = OLED_FULL_REFRESH,
        },
    };
    return lvgl_port_add_disp(&dcfg);
}

/* ================================================================== */
esp_err_t display_hub_init(lv_display_t **tft, lv_display_t **oled)
{
    if (tft)  *tft  = NULL;
    if (oled) *oled = NULL;

    const lvgl_port_cfg_t lcfg = ESP_LVGL_PORT_INIT_CONFIG();
    ESP_RETURN_ON_ERROR(lvgl_port_init(&lcfg), TAG, "lvgl port init failed");   /* once only */

#if DISPLAY_ENABLE_ST7789
    lv_display_t *t = display_st7789_init();
    ESP_RETURN_ON_FALSE(t, ESP_FAIL, TAG, "ST7789 init failed");
    if (tft) *tft = t;
#endif

#if DISPLAY_ENABLE_SH1106
    lv_display_t *o = display_sh1106_init();
    ESP_RETURN_ON_FALSE(o, ESP_FAIL, TAG, "SH1106 init failed");
    if (oled) *oled = o;
#endif

    return ESP_OK;
}