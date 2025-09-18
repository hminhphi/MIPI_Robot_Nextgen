#include "display_task.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static TaskHandle_t display_task_handle = NULL;

static void display_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    while (1) {
        // ... hiển thị trạng thái robot qua màn hình
        vTaskDelay(200 / portTICK_PERIOD_MS);
    }
}

void display_task_start(app_context_t *ctx) {
    xTaskCreate(display_task, "display_task", 2048, ctx, 4, &display_task_handle);
}

void display_task_stop(void) {
    if (display_task_handle) {
        vTaskDelete(display_task_handle);
        display_task_handle = NULL;
    }
}
