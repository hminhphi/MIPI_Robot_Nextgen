#include "app_context.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include <string.h>

static const char *TAG = "AppContext";
static app_context_t g_app_ctx;
static uint8_t current_i2c_channel = 0xFF; // Cache current channel (0xFF = unknown)

app_context_t *app_context_get(void) { return &g_app_ctx; }

esp_err_t app_context_init(void) {
    memset(&g_app_ctx, 0, sizeof(g_app_ctx));

    // Initialize NVS - required for WiFi/BT PHY calibration data
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition truncated, erasing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG, "NVS initialized");

    g_app_ctx.event_group = xEventGroupCreate();
    if (!g_app_ctx.event_group) {
        return ESP_FAIL;
    }

    g_app_ctx.monitor_queue = xQueueCreate(32, sizeof(app_message_t));
    g_app_ctx.robot_queue = xQueueCreate(32, sizeof(app_message_t));
    g_app_ctx.servo_queue = xQueueCreate(16, sizeof(app_message_t));
    g_app_ctx.display_queue = xQueueCreate(16, sizeof(app_message_t));
    g_app_ctx.led_queue = xQueueCreate(8, sizeof(app_message_t));
    if (!g_app_ctx.servo_queue || !g_app_ctx.monitor_queue || !g_app_ctx.robot_queue || !g_app_ctx.display_queue || !g_app_ctx.led_queue) {
        return ESP_FAIL;
    }

    g_app_ctx.state_lock = xSemaphoreCreateMutex();
    g_app_ctx.i2c_mux_lock = xSemaphoreCreateMutex();
    if (!g_app_ctx.state_lock || !g_app_ctx.i2c_mux_lock) {
        return ESP_FAIL;
    }

    // I2C bus init deferred to startup (app_main) to allow config

    ESP_LOGI(TAG, "App context initialized");
    return ESP_OK;
}

esp_err_t app_context_post(app_message_t *msg, TickType_t to_ticks) {
    if (!g_app_ctx.monitor_queue || !msg) return ESP_FAIL;
    return xQueueSend(g_app_ctx.monitor_queue, msg, to_ticks) == pdTRUE ? ESP_OK : ESP_FAIL;
}

BaseType_t app_context_receive(app_message_t *out, TickType_t to_ticks) {
    if (!g_app_ctx.monitor_queue || !out) return pdFALSE;
    return xQueueReceive(g_app_ctx.monitor_queue, out, to_ticks);
}

esp_err_t app_context_i2c_mux_select_channel(uint8_t channel, TickType_t timeout_ticks) {
    // Take the mutex to ensure exclusive access
    if (xSemaphoreTake(g_app_ctx.i2c_mux_lock, timeout_ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT; // Reduced logging to minimize overhead
    }
    
    // Only switch channel if different from cached value
    if (current_i2c_channel != channel) {
        esp_err_t ret = tca9548_select_channel(g_app_ctx.i2c_mux, channel);
        if (ret != ESP_OK) {
            xSemaphoreGive(g_app_ctx.i2c_mux_lock);
            return ret;
        }
        current_i2c_channel = channel; // Update cache
    }
    
    // Note: Don't release mutex here - caller must call app_context_i2c_mux_release()
    // after finishing their I2C operations
    return ESP_OK;
}

void app_context_i2c_mux_release(void) {
    if (g_app_ctx.i2c_mux_lock) {
        xSemaphoreGive(g_app_ctx.i2c_mux_lock);
    }
}