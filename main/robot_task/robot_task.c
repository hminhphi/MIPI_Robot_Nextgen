#include "robot_task.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static TaskHandle_t robot_task_handle = NULL;

static void robot_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    while (1) {
        // ... điều khiển động cơ
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void robot_task_start(app_context_t *ctx) {
    xTaskCreate(robot_task, "robot_task", 2048, ctx, 5, &robot_task_handle);
}

void robot_task_stop(void) {
    if (robot_task_handle) {
        vTaskDelete(robot_task_handle);
        robot_task_handle = NULL;
    }
}
