#pragma once
#include "app_context.h"
#include "iot_servo.h"
#include "esp_log.h"

#define SERVO_TIMER                 LEDC_TIMER_0
#define SERVO_LED_SPEED_MODE        LEDC_LOW_SPEED_MODE

// Index within iot_servo driver (0 and 1)
#define SERVO_INDEX_1               0
#define SERVO_INDEX_2               1
#ifdef __cplusplus
extern "C" {
#endif

void servo_task_start(app_context_t *ctx);
void servo_task_stop(void);

#ifdef __cplusplus
}
#endif
