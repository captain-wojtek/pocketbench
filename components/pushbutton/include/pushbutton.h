#ifndef PUSHBUTTON_H
#define PUSHBUTTON_H
 
#include "esp_err.h"
#include "driver/gpio.h"
#include <stdint.h>

class Pushbutton {
public:
    Pushbutton() = default;
 
    esp_err_t init(gpio_num_t butn_pin);
    bool state();
    uint32_t held_time();
 
private:
    static void pushbutton_logic(void *arg);
 
    gpio_num_t butn_pin = GPIO_NUM_NC;
    bool butn_state = false;
    volatile uint32_t time_pressed = 0;
    volatile uint32_t press_start = 0;
    int8_t count = 0;
};
 
#endif
