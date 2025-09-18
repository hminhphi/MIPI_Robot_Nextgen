#include "command_task.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static TaskHandle_t command_task_handle = NULL;

static void command_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    while (1) {
        // ... nhận command qua serial
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void command_task_start(app_context_t *ctx) {
    xTaskCreate(command_task, "command_task", 2048, ctx, 5, &command_task_handle);
}

void command_task_stop(void) {
    if (command_task_handle) {
        vTaskDelete(command_task_handle);
        command_task_handle = NULL;
    }
}
