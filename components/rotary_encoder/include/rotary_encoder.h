#ifndef ROTARY_ENCODER_H
#define ROTARY_ENCODER_H

#include "esp_err.h"
#include "driver/gpio.h"
#include <stdint.h>

// #ifdef __cplusplus
// extern "C" {
// #endif

class Rotary_encoder{
    public:

    Rotary_encoder() = default;

    esp_err_t init(gpio_num_t enc_a, gpio_num_t enc_b, gpio_num_t enc_sw);
    int8_t get_dir();
    int8_t get_count();
    void reset_count();
    bool sw_state();
    uint32_t sw_held_time();

    private:

    static void isr_handler(void *arg);
    static void button_logic(void *arg);

    gpio_num_t a = GPIO_NUM_NC;
    gpio_num_t b = GPIO_NUM_NC;
    gpio_num_t sw = GPIO_NUM_NC;
    volatile int8_t count = 0;
    volatile int8_t dir = 0;
    int8_t prev = 0;
    bool sw_value = false;
    volatile uint32_t time_pressed = 0;
    volatile uint32_t press_start = 0;
    int8_t sw_count = 0;

};

// typedef struct rotary_encoder *rotary_encoder_handle_t;

// esp_err_t rot_enc_init(gpio_num_t enc_a, gpio_num_t enc_b, gpio_num_t enc_sw, rotary_encoder_handle_t *enc);

// int8_t rot_enc_get_dir(rotary_encoder_handle_t enc);

// int8_t rot_enc_get_count(rotary_encoder_handle_t enc);

// void rot_enc_reset_count(rotary_encoder_handle_t enc);

// bool rot_enc_sw_pressed(rotary_encoder_handle_t enc);

// uint32_t rot_enc_sw_held_time(rotary_encoder_handle_t enc);

// #ifdef __cplusplus
// }
// #endif

#endif