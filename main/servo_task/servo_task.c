#include "servo_task.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static TaskHandle_t servo_task_handle = NULL;

static void servo_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    while (1) {
        // ... điều khiển servo của robot
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void servo_task_start(app_context_t *ctx) {
    xTaskCreate(servo_task, "servo_task", 2048, ctx, 5, &servo_task_handle);
}

void servo_task_stop(void) {
    if (servo_task_handle) {
        vTaskDelete(servo_task_handle);
        servo_task_handle = NULL;
    }
}
