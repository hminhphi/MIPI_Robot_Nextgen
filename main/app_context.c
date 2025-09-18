#include "app_context.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "AppContext";
static app_context_t g_app_ctx;

app_context_t *app_context_get(void) { return &g_app_ctx; }

esp_err_t app_context_init(void) {
    memset(&g_app_ctx, 0, sizeof(g_app_ctx));
    g_app_ctx.event_group = xEventGroupCreate();
    if (!g_app_ctx.event_group) return ESP_FAIL;
    g_app_ctx.main_queue = xQueueCreate(32, sizeof(app_message_t));
    g_app_ctx.command_queue = xQueueCreate(16, sizeof(app_message_t));
    if (!g_app_ctx.main_queue || !g_app_ctx.command_queue) return ESP_FAIL;
    g_app_ctx.state_lock = xSemaphoreCreateMutex();
    g_app_ctx.robot_state = ROBOT_STATE_INIT;
    // I2C bus init deferred to startup (app_main) to allow config
    ESP_LOGI(TAG, "App context initialized");
    return ESP_OK;
}

esp_err_t app_context_post(app_message_t *msg, TickType_t to_ticks) {
    if (!g_app_ctx.main_queue || !msg) return ESP_FAIL;
    return xQueueSend(g_app_ctx.main_queue, msg, to_ticks) == pdTRUE ? ESP_OK : ESP_FAIL;
}

BaseType_t app_context_receive(app_message_t *out, TickType_t to_ticks) {
    if (!g_app_ctx.main_queue || !out) return pdFALSE;
    return xQueueReceive(g_app_ctx.main_queue, out, to_ticks);
}
