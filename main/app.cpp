#include "app.h"

#include <stdio.h>

#include "ap33772s.h"
#include "display_hub.h"          /* only for the compile-time pin checks below */
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "inputs.h"
#include "ui.h"

static const char *TAG = "app";

/* ---------------- board settings ---------------- */
#define PIN_PD_SDA            0
#define PIN_PD_SCL            1

/* ---------------- behaviour / policy ------------- */
#define SPLASH_MS             2000
#define SOURCE_POLL_MS        500     /* how often to look for a USB source */
#define READ_PERIOD_MS        200     /* measurement refresh in the run screen */
#define SETPOINT_APPLY_MS     300     /* wait after the last knob turn before re-requesting */
#define MAX_READ_FAILS        5       /* failed reads before we assume the source is gone */
#define LOG_EVERY_N_POLLS     5       /* serial log of the readings: every N * READ_PERIOD_MS */
#define DEBUG_RAW_REGS        1       /* 1 = also log the raw VOLTAGE / CURRENT register bytes */

#define OVP_OFFSET_MV         1500    /* OVP trips this far above the requested voltage */
#define OCP_MARGIN_MA         500     /* OCP trips this far above the current limit */
#define OTP_DEGC              85

/* 1 = hide the I2C driver's NACK errors while no USB source is attached */
#define SILENCE_I2C_ERRORS    0

/* ---- compile-time guard: I2C pins must not be used by an ENABLED display ---- */
#define PIN_IN_TFT(p)  ((p) == PIN_TFT_MOSI || (p) == PIN_TFT_SCLK || (p) == PIN_TFT_CS || \
                        (p) == PIN_TFT_DC || (p) == PIN_TFT_RST || (p) == PIN_TFT_BLK)
#define PIN_IN_OLED(p) ((p) == PIN_OLED_MOSI || (p) == PIN_OLED_SCLK || (p) == PIN_OLED_CS || \
                        (p) == PIN_OLED_DC || (p) == PIN_OLED_RST)
#if DISPLAY_ENABLE_ST7789
static_assert(!PIN_IN_TFT(PIN_PD_SDA) && !PIN_IN_TFT(PIN_PD_SCL),
              "AP33772S I2C pins collide with the ST7789 pins in display_hub.h");
#endif
#if DISPLAY_ENABLE_SH1106
static_assert(!PIN_IN_OLED(PIN_PD_SDA) && !PIN_IN_OLED(PIN_PD_SCL),
              "AP33772S I2C pins collide with the SH1106 pins in display_hub.h");
#endif

enum class State { SPLASH, WAIT_SOURCE, PROFILES, RUN };

static State s_state = State::SPLASH;
static QueueHandle_t s_q;
static AP33772S *s_pd;

/* profile list */
static int s_pdo_of_item[AP33772S_MAX_PDO];
static int s_item_count = 0;
static int s_sel = 0;

/* run screen */
static Ap33772sPdo s_pdo;
static int s_pdo_index = 0;
static int s_set_mv = 0;
static int s_set_ma = 0;
static bool s_out_on = false;
static ui_field_t s_field = UI_FIELD_VOLTAGE;
static bool s_dirty = false;
static TickType_t s_dirty_since = 0;
static TickType_t s_last_rot = 0;
static int s_fail_count = 0;
static int s_log_div = 0;

/* ------------------------------------------------------------------ */
static i2c_master_bus_handle_t i2c_bus_init(void)
{
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port = I2C_NUM_0;
    cfg.sda_io_num = (gpio_num_t)PIN_PD_SDA;
    cfg.scl_io_num = (gpio_num_t)PIN_PD_SCL;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = true;

    i2c_master_bus_handle_t bus = nullptr;
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));
    return bus;
}

static int clampi(int v, int lo, int hi)
{
    if (lo > hi) lo = hi;
    return v < lo ? lo : (v > hi ? hi : v);
}

static bool voltage_adjustable(void)
{
    return s_pdo.type == Ap33772sPdoType::PPS || s_pdo.type == Ap33772sPdoType::AVS;
}

static void format_profile(const Ap33772sPdo &p, char *buf, size_t n)
{
    const int vmax = p.voltage_max_mv;
    const int amp10 = p.current_max_ma / 100;          /* 30 -> 3.0 A */
    switch (p.type) {
    case Ap33772sPdoType::FIXED:
        snprintf(buf, n, "%d.%d V  %d.%d A", vmax / 1000, (vmax % 1000) / 100, amp10 / 10, amp10 % 10);
        break;
    case Ap33772sPdoType::PPS:
    case Ap33772sPdoType::AVS: {
        const int vmin = p.voltage_min_mv == 0xFFFF ? 0 : p.voltage_min_mv;
        snprintf(buf, n, "%s %d.%d-%d.%d V %d.%d A",
                 p.type == Ap33772sPdoType::AVS ? "AVS" : "PPS",
                 vmin / 1000, (vmin % 1000) / 100, vmax / 1000, (vmax % 1000) / 100,
                 amp10 / 10, amp10 % 10);
        break;
    }
    default:
        snprintf(buf, n, "?");
        break;
    }
}

/* ------------------------------------------------------------------ */
/* chip actions                                                        */
/* ------------------------------------------------------------------ */
static esp_err_t apply_request(void)
{
    switch (s_pdo.type) {
    case Ap33772sPdoType::FIXED: return s_pd->setFixPDO(s_pdo_index, s_set_ma);
    case Ap33772sPdoType::PPS:   return s_pd->setPPSPDO(s_pdo_index, s_set_mv, s_set_ma);
    case Ap33772sPdoType::AVS:   return s_pd->setAVSPDO(s_pdo_index, s_set_mv, s_set_ma);
    default:                     return ESP_ERR_INVALID_STATE;
    }
}

static void apply_protection(void)
{
    s_pd->setUVPTHR(80);
    s_pd->setOVPTHR(OVP_OFFSET_MV);
    s_pd->setOCPTHR(s_set_ma + OCP_MARGIN_MA);
    s_pd->setOTPTHR(OTP_DEGC);
}

/* The AP33772S has no CC/CV status. This only INFERS it: the source is in
 * current limit when the load pulls (almost) the whole current limit and the
 * voltage has sagged. Replace with a real signal if a downstream regulator
 * provides one. */
static ui_mode_t compute_mode(int mv, int ma)
{
    if (!s_out_on) return UI_MODE_OFF;
    const bool near_limit = ma >= (s_set_ma * 95) / 100;
    const bool sagging = mv < s_set_mv - 300;
    return (near_limit && sagging) ? UI_MODE_CC : UI_MODE_CV;
}

/* ------------------------------------------------------------------ */
/* state transitions                                                   */
/* ------------------------------------------------------------------ */
static void go_wait_source(void)
{
    if (s_pd) s_pd->cancelAVSTimer();                  /* stop re-sending AVS requests to a dead bus */
    s_out_on = false;
    s_dirty = false;
    s_fail_count = 0;
    ui_show_wait_source();
    s_state = State::WAIT_SOURCE;
}

static bool try_connect(void)
{
    if (s_pd->begin(true) != ESP_OK) return false;     /* output is forced off */
    const int n = s_pd->getNumPDO();
    if (n > 0) ESP_LOGI(TAG, "source connected, %d profiles", n);
    return n > 0;
}

static void enter_profiles(void)
{
    ui_profile_t items[AP33772S_MAX_PDO];
    s_item_count = 0;
    for (int i = 1; i <= AP33772S_MAX_PDO; i++) {
        Ap33772sPdo p = s_pd->getPDO(i);
        if (p.type == Ap33772sPdoType::NONE) continue;
        format_profile(p, items[s_item_count].text, sizeof(items[0].text));
        s_pdo_of_item[s_item_count++] = i;
    }
    s_sel = 0;
    s_fail_count = 0;
    ui_show_profiles(items, s_item_count, s_sel);
    s_state = State::PROFILES;
}

static void enter_run(int item)
{
    s_pdo_index = s_pdo_of_item[item];
    s_pdo = s_pd->getPDO(s_pdo_index);

    /* starting current limit: the profile's maximum (code 0 = below 1.25 A) */
    s_set_ma = s_pdo.current_max_ma < 1250 ? 1000 : s_pdo.current_max_ma;
    if (voltage_adjustable()) {
        s_set_mv = clampi(5000, s_pdo.voltage_min_mv, s_pdo.voltage_max_mv);
        s_field = UI_FIELD_VOLTAGE;
    } else {
        s_set_mv = s_pdo.voltage_max_mv;
        s_field = UI_FIELD_CURRENT;
    }
    s_out_on = false;
    s_dirty = false;
    s_fail_count = 0;

    s_pd->setOutput(false);
    const esp_err_t err = apply_request();
    apply_protection();

    ui_show_run();
    ui_run_set_setpoints(s_set_mv, s_set_ma, voltage_adjustable(), s_field);
    ui_set_banner(err == ESP_OK ? nullptr : "REQUEST FAILED");
    s_state = State::RUN;
}

static void leave_run(void)
{
    s_pd->cancelAVSTimer();
    s_pd->setOutput(false);
    s_out_on = false;
    enter_profiles();
}

/* ------------------------------------------------------------------ */
/* run screen                                                          */
/* ------------------------------------------------------------------ */
static void run_poll(void)
{
    const int mv = s_pd->readVoltage();
    const int ma = s_pd->readCurrent();
    const int temp = s_pd->readTemp();
    if (mv < 0 || ma < 0) {
        ESP_LOGW(TAG, "measurement read failed (%d/%d)", s_fail_count + 1, MAX_READ_FAILS);
        if (++s_fail_count >= MAX_READ_FAILS) {
            ESP_LOGW(TAG, "source lost");
            go_wait_source();
        }
        return;
    }
    s_fail_count = 0;

    if (++s_log_div >= LOG_EVERY_N_POLLS) {              /* serial copy of what the screens show */
        s_log_div = 0;
        ESP_LOGI(TAG, "%d mV  %d mA  %d C  output=%s", mv, ma, temp, s_out_on ? "on" : "off");
#if DEBUG_RAW_REGS
        uint8_t rv[2] = {}, rc[2] = {};
        s_pd->readReg(AP33772S_REG_VOLTAGE, rv, 2);
        s_pd->readReg(AP33772S_REG_CURRENT, rc, 2);
        ESP_LOGI(TAG, "raw: VOLTAGE=0x%02X%02X  CURRENT=0x%02X (2nd byte 0x%02X)", rv[1], rv[0], rc[0], rc[1]);
#endif
    }

    /* STATUS is read-to-clear, so always read it. Under-voltage is only meaningful
     * while the output is on. */
    const int status = s_pd->readStatus();
    int fatal = 0;
    if (status > 0) {
        fatal = status & (AP33772S_STATUS_OVP | AP33772S_STATUS_OCP | AP33772S_STATUS_OTP);
        if (s_out_on) fatal |= status & AP33772S_STATUS_UVP;
    }
    if (fatal) {
        s_pd->setOutput(false);
        s_out_on = false;
        const char *msg = (fatal & AP33772S_STATUS_OCP) ? "OVER CURRENT"
                        : (fatal & AP33772S_STATUS_OVP) ? "OVER VOLTAGE"
                        : (fatal & AP33772S_STATUS_OTP) ? "OVER TEMP"
                                                        : "UNDER VOLTAGE";
        ESP_LOGW(TAG, "protection event 0x%02X: %s", status, msg);
        ui_set_banner(msg);
    }

    ui_readings_t r = {};
    r.mv = mv;
    r.ma = ma;
    r.mw = mv * ma / 1000;
    r.temp_c = temp < 0 ? 0 : temp;
    r.mode = compute_mode(mv, ma);
    r.output_on = s_out_on;
    ui_run_update(&r);
}

static void toggle_output(void)
{
    if (!s_out_on) {
        if (apply_request() != ESP_OK) {
            ui_set_banner("REQUEST FAILED");
            return;
        }
        apply_protection();
        vTaskDelay(pdMS_TO_TICKS(200));                  /* let the source settle */
        if (s_pd->setOutput(true) == ESP_OK) {
            s_out_on = true;
            ui_set_banner(nullptr);
        }
    } else {
        s_pd->setOutput(false);
        s_out_on = false;
    }
    run_poll();
}

static void adjust(int dir)
{
    const TickType_t now = xTaskGetTickCount();
    const bool fast = (now - s_last_rot) < pdMS_TO_TICKS(60);   /* quick turning = bigger steps */
    s_last_rot = now;

    if (s_field == UI_FIELD_VOLTAGE && voltage_adjustable()) {
        const int step = (s_pdo.type == Ap33772sPdoType::AVS ? 200 : 100) * (fast ? 10 : 1);
        s_set_mv = clampi(s_set_mv + dir * step, s_pdo.voltage_min_mv, s_pdo.voltage_max_mv);
    } else {
        const int hi = s_pdo.current_max_ma < 1250 ? 1000 : s_pdo.current_max_ma;
        const int lo = s_pdo.current_max_ma < 1250 ? 1000 : 1250;
        s_set_ma = clampi(s_set_ma + dir * 250, lo, hi);
    }
    ui_run_set_setpoints(s_set_mv, s_set_ma, voltage_adjustable(), s_field);
    s_dirty = true;
    s_dirty_since = now;
}

/* ------------------------------------------------------------------ */
/* input                                                               */
/* ------------------------------------------------------------------ */
static void handle_input(input_event_t ev)
{
    switch (s_state) {
    case State::PROFILES:
        if (ev == IN_ENC_CW && s_sel < s_item_count - 1) {
            ui_profiles_select(++s_sel);
        } else if (ev == IN_ENC_CCW && s_sel > 0) {
            ui_profiles_select(--s_sel);
        } else if (ev == IN_ENC_PRESS && s_item_count > 0) {
            enter_run(s_sel);
        }
        break;

    case State::RUN:
        switch (ev) {
        case IN_ENC_CW:    adjust(+1); break;
        case IN_ENC_CCW:   adjust(-1); break;
        case IN_ENC_PRESS:
            if (voltage_adjustable()) {
                s_field = (s_field == UI_FIELD_VOLTAGE) ? UI_FIELD_CURRENT : UI_FIELD_VOLTAGE;
                ui_run_set_setpoints(s_set_mv, s_set_ma, true, s_field);
            }
            break;
        case IN_BTN_OUT:   toggle_output(); break;
        case IN_BTN_BACK:  leave_run(); break;
        }
        break;

    default:
        break;
    }
}

/* ------------------------------------------------------------------ */
static void app_task(void *)
{
    ESP_LOGI(TAG, "Application task started");

    ui_show_splash();
    vTaskDelay(pdMS_TO_TICKS(SPLASH_MS));
    xQueueReset(s_q);                                    /* drop presses made during the splash */

    go_wait_source();
    ESP_LOGI(TAG, "Waiting for USB-C source");

    TickType_t last_poll = 0;
    while (true) {
        input_event_t ev;
        if (xQueueReceive(s_q, &ev, pdMS_TO_TICKS(20)) == pdTRUE) handle_input(ev);

        const TickType_t now = xTaskGetTickCount();
        switch (s_state) {
        case State::WAIT_SOURCE:
            if (now - last_poll >= pdMS_TO_TICKS(SOURCE_POLL_MS)) {
                last_poll = now;
                if (try_connect()) enter_profiles();
            }
            break;

        case State::PROFILES:
            if (now - last_poll >= pdMS_TO_TICKS(SOURCE_POLL_MS)) {   /* is the source still there? */
                last_poll = now;
                if (s_pd->readTemp() >= 0) s_fail_count = 0;
                else if (++s_fail_count >= MAX_READ_FAILS) go_wait_source();
            }
            break;

        case State::RUN:
            if (s_dirty && (now - s_dirty_since) >= pdMS_TO_TICKS(SETPOINT_APPLY_MS)) {
                s_dirty = false;
                if (apply_request() != ESP_OK) ui_set_banner("REQUEST FAILED");
                apply_protection();
            }
            if (now - last_poll >= pdMS_TO_TICKS(READ_PERIOD_MS)) {
                last_poll = now;
                run_poll();
            }
            break;

        default:
            break;
        }
    }
}

esp_err_t app_start(lv_display_t *tft, lv_display_t *oled)
{
    if (!tft && !oled) {
        ESP_LOGE(TAG, "no display given");
        return ESP_ERR_INVALID_ARG;
    }
    
#if SILENCE_I2C_ERRORS
    esp_log_level_set("i2c.master", ESP_LOG_NONE);
#endif

    ESP_LOGI(TAG, "Initializing UI (tft=%p oled=%p)", tft, oled);
    ui_init(tft, oled);

    s_q = xQueueCreate(16, sizeof(input_event_t));
    if (s_q == nullptr) {
        ESP_LOGE(TAG, "Failed to create application queue");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Initializing inputs");
    input_init(s_q);

    ESP_LOGI(TAG, "Initializing I2C bus (SDA=%d SCL=%d)", PIN_PD_SDA, PIN_PD_SCL);
    i2c_master_bus_handle_t bus = i2c_bus_init();

    s_pd = new AP33772S(bus);
    if (s_pd == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate AP33772S driver");
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(app_task, "app", 6144, nullptr, 5, nullptr) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create application task");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "Application task created");
    return ESP_OK;
}