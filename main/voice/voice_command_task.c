#include "app_context.h"
#include "esp_log.h"

static const char *TAG = "Voice";
static TaskHandle_t voice_task_handle = NULL;

static void voice_command_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    while (1) {
        // TODO: integrate esp_sr pipeline
        vTaskDelay(pdMS_TO_TICKS(5000));
        app_message_t wake = { .type = APP_MSG_VOICE_EVENT, .code = 100 }; // wake event
        xQueueSend(ctx->command_queue, &wake, 0);
        xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_VOICE_WAKE);
        ESP_LOGI(TAG, "Simulated voice wake");
    }
}

void voice_command_task_start(app_context_t *ctx) {
    if (!voice_task_handle) {
        xTaskCreate(voice_command_task, "voice_cmd", 4096, ctx, 7, &voice_task_handle);
    }
}

void voice_command_task_stop(void) {
    if (voice_task_handle) {
        vTaskDelete(voice_task_handle);
        voice_task_handle = NULL;
    }
}
