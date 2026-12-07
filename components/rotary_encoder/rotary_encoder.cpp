#include "rotary_encoder.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "esp_attr.h"
#include "esp_timer.h"

#define DEBOUNCE_COUNT 3

static const int8_t enc_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

IRAM_ATTR void Rotary_encoder::isr_handler(void *arg)    
{
    Rotary_encoder *e = static_cast<Rotary_encoder *>(arg);
    uint8_t curr = (gpio_get_level(e->a) << 1) | gpio_get_level(e->b);
    int8_t step = enc_table[(e->prev << 2) | curr];
    e->prev = curr;
    if (step) {
        e->count += step;
        e->dir = step;
    }
}

void Rotary_encoder::button_logic(void *arg){

    Rotary_encoder *e = static_cast<Rotary_encoder *>(arg);
    bool raw_read = (gpio_get_level(e->sw) == 1);
    
    
    if(raw_read!=e->sw_value){
        e->sw_count++;
        if(e->sw_count >= DEBOUNCE_COUNT){
            e->sw_count = 0;
            e->sw_value = raw_read;
            e->press_start = (uint32_t)(esp_timer_get_time()/1000);
        }
    }else{
        e->sw_count = 0;
    }

    uint32_t time_now = (uint32_t)(esp_timer_get_time()/1000);
    e->time_pressed = e->sw_value ? (time_now - e->press_start) : 0;

}

esp_err_t Rotary_encoder::init(gpio_num_t a, gpio_num_t b, gpio_num_t sw)
{
    this->a = a;
    this->b = b;
    this->sw = sw;    

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << a) | (1ULL << b),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    gpio_config(&io);

    gpio_config_t io_sw = {
        .pin_bit_mask = 1ULL << sw,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_sw);

    this->prev = (gpio_get_level(a) << 1) | gpio_get_level(b);

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) { free(this); return err; } // already installed is fine
    gpio_isr_handler_add(a, isr_handler, this);
    gpio_isr_handler_add(b, isr_handler, this);

    const esp_timer_create_args_t args = {
        .callback = button_logic,
        .arg = this,
        .name = "rot_enc",
    };
    esp_timer_handle_t timer;
    esp_timer_create(&args, &timer);
    esp_timer_start_periodic(timer, 10000);   

    return ESP_OK;
}

void Rotary_encoder::reset_count()
{
    portENTER_CRITICAL(&s_mux);
    this->count = 0;
    portEXIT_CRITICAL(&s_mux);
}

int8_t Rotary_encoder::get_count() { return count; }
int8_t Rotary_encoder::get_dir() { return dir; }
bool Rotary_encoder::sw_state() { return sw_value; }
uint32_t Rotary_encoder::sw_held_time() { return time_pressed; }