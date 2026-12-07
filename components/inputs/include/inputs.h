#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

typedef enum {
    IN_ENC_CW,       /* encoder one step clockwise */
    IN_ENC_CCW,      /* encoder one step counter-clockwise */
    IN_ENC_PRESS,    /* encoder push button */
    IN_BTN_BACK,     /* button A */
    IN_BTN_OUT,      /* button B */
} input_event_t;

/* Starts the input task. Events are posted to `queue` (items of input_event_t). */
void input_init(QueueHandle_t queue);
