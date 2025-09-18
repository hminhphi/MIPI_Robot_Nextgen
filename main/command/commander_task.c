#include "app_context.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>

static const char *TAG = "Commander";
static TaskHandle_t commander_task_handle = NULL;

static void commander_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    while (1) {
        // TODO: replace with UART/USB-CDC reading
        // Simulate periodic command
        vTaskDelay(pdMS_TO_TICKS(1000));
        // app_message_t msg = { .type = APP_MSG_COMMAND, .code = 1 };
        // xQueueSend(ctx->command_queue, &msg, 0);
        // ESP_LOGI(TAG, "Simulated command sent");
    }
}

void commander_task_start(app_context_t *ctx) {
    if (!commander_task_handle) {
        xTaskCreate(commander_task, "commander", 3072, ctx, 6, &commander_task_handle);
    }
}

void commander_task_stop(void) {
    if (commander_task_handle) {
        vTaskDelete(commander_task_handle);
        commander_task_handle = NULL;
    }
}
