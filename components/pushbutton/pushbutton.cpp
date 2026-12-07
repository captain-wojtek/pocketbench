#include "pushbutton.h"
#include "esp_timer.h"
 
#define DEBOUNCE_COUNT 3
 
void Pushbutton::pushbutton_logic(void *arg){
 
    Pushbutton *e = static_cast<Pushbutton *>(arg);
    bool raw_read = (gpio_get_level(e->butn_pin) == 0);
    if(raw_read!=e->butn_state){
        e->count++;
        if(e->count >= DEBOUNCE_COUNT){
            e->count = 0;
            e->butn_state = raw_read;
            e->press_start = (uint32_t)(esp_timer_get_time()/1000);
        }
    }else{
        e->count = 0;
    }
 
    uint32_t time_now = (uint32_t)(esp_timer_get_time()/1000);
    e->time_pressed = e->butn_state ? (time_now - e->press_start) : 0;
 
}
 
esp_err_t Pushbutton::init(gpio_num_t butn_pin){
 
    this->butn_pin = butn_pin;
 
    gpio_config_t io_butn_pin = {
        .pin_bit_mask = 1ULL << butn_pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_butn_pin);
 
    const esp_timer_create_args_t args = {
        .callback = pushbutton_logic,
        .arg = this,
        .name = "btn",
    };
    esp_timer_handle_t timer;
    esp_timer_create(&args, &timer);
    esp_timer_start_periodic(timer, 10000);   
 
    return ESP_OK;
}
 
bool Pushbutton::state() { return gpio_get_level(butn_pin) == 0; }

uint32_t Pushbutton::held_time() { return time_pressed; }