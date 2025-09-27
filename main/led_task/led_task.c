#include "led_task.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>



static TaskHandle_t led_task_handle = NULL;

static void led_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    while (1) {
        // ... hiển thị trạng thái module qua led rgb
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void led_task_start(app_context_t *ctx) {
    xTaskCreate(led_task, "led_task", 2048, ctx, 5, &led_task_handle);
}

void led_task_stop(void) {
    if (led_task_handle) {
        vTaskDelete(led_task_handle);
        led_task_handle = NULL;
    }
}
