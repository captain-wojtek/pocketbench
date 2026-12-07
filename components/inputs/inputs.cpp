#include "inputs.h"

#include "esp_log.h"
#include "freertos/task.h"
#include "pushbutton.h"
#include "rotary_encoder.h"

static const char *TAG = "input";

/* ---------------- EDIT FOR YOUR BOARD ---------------- */
#define PIN_ENC_A        21
#define PIN_ENC_B        20
#define PIN_ENC_SW       5
#define PIN_BTN_BACK     3     /* button A: active low, internal pull-up (Pushbutton class) */
#define PIN_BTN_OUT      4     /* button B */

/* Quadrature counts per click of the knob. Most encoders give 4 with your
 * decoder table; if one click moves the UI two steps, set 2 (or 1 if four). */
#define ENC_COUNTS_PER_DETENT   4
/* Set to 1 if turning clockwise moves the selection the wrong way. */
#define ENC_INVERT              0
/* ------------------------------------------------------ */

static QueueHandle_t s_q;
static Pushbutton *s_btn_back;
static Pushbutton *s_btn_out;
static Rotary_encoder *s_enc;

static void post(input_event_t e)
{
    xQueueSend(s_q, &e, 0);
}

/* The classes already debounce: held_time() is > 0 while a button is (debounced)
 * pressed, and sw_state() is true while the encoder switch is pressed. */
static bool back_down(void) { return s_btn_back->held_time() > 0; }
static bool out_down(void)  { return s_btn_out->held_time() > 0; }
static bool enc_down(void)  { return s_enc->sw_state(); }

static void input_task(void *)
{
    bool back_prev = back_down();
    bool out_prev = out_down();
    bool enc_prev = enc_down();

    /* The encoder ISR keeps a running int8_t count. Instead of resetting it (which could
     * drop a step that arrives in between), keep the last value and use the difference;
     * the int8_t cast handles wrap-around. */
    int8_t last_count = s_enc->get_count();
    int acc = 0;

    while (true) {
        const int8_t cur = s_enc->get_count();
        const int8_t diff = (int8_t)(cur - last_count);
        last_count = cur;
        acc += ENC_INVERT ? -diff : diff;
        while (acc >= ENC_COUNTS_PER_DETENT)  { post(IN_ENC_CW);  acc -= ENC_COUNTS_PER_DETENT; }
        while (acc <= -ENC_COUNTS_PER_DETENT) { post(IN_ENC_CCW); acc += ENC_COUNTS_PER_DETENT; }

        const bool back = back_down();
        const bool out = out_down();
        const bool enc = enc_down();
        if (back && !back_prev) post(IN_BTN_BACK);       /* only on the press, not on release */
        if (out && !out_prev)   post(IN_BTN_OUT);
        if (enc && !enc_prev)   post(IN_ENC_PRESS);
        back_prev = back;
        out_prev = out;
        enc_prev = enc;

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void input_init(QueueHandle_t queue)
{
    s_q = queue;

    s_btn_back = new Pushbutton();
    s_btn_out = new Pushbutton();
    s_enc = new Rotary_encoder();      /* heap allocated: its init() calls free(this) on one error path */

    ESP_ERROR_CHECK(s_btn_back->init((gpio_num_t)PIN_BTN_BACK));
    ESP_ERROR_CHECK(s_btn_out->init((gpio_num_t)PIN_BTN_OUT));
    ESP_ERROR_CHECK(s_enc->init((gpio_num_t)PIN_ENC_A, (gpio_num_t)PIN_ENC_B, (gpio_num_t)PIN_ENC_SW));
    ESP_LOGI(TAG, "buttons and encoder ready");

    xTaskCreate(input_task, "input", 3072, nullptr, 5, nullptr);
}
