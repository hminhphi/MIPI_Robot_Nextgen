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
/**
* @brief Set servo angle (0-180 degrees) for servo index (0 or 1)
*/
esp_err_t servo_set_angle_idx(int idx, float angle);

/**
* @brief Set desired target angle; actual move can be handled smoothly by a task.
*/
esp_err_t servo_set_target_idx(int idx, float angle);

/**
* @brief Get the last commanded hardware angle (current).
*/
float servo_get_current_idx(int idx);

/**
* @brief Get the desired target angle.
*/
float servo_get_target_idx(int idx);



#ifdef __cplusplus
}
#endif
